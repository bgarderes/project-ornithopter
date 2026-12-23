"""Compare a real flight with the predictions.
python analysis/flight_log.py path/to/00000001.BIN -> prints a summary, writes results/flights/<name>.json
Uses steady level flight only. Needs an airspeed sensor or nearly calm air: without either, logged speed is an estimate and power cannot be judged."""
import sys
from model import *


def read(path):
    from pymavlink import DFReader
    m = DFReader.DFReader_binary(str(path)); s = {k: [] for k in ("CTUN", "BAT", "POS", "ATT")}; modes = []; sensor = False
    while (x := m.recv_match(type=["CTUN", "BAT", "POS", "ATT", "MODE", "ARSP"])) is not None:
        t = x.TimeUS / 1e6; k = x.get_type()
        if k == "MODE": modes.append((t, x.Mode))
        elif k == "CTUN": s[k].append((t, x.As * x.E2T, x.ThO, x.E2T))      # log speed is referred to sea level; E2T makes it true speed
        elif k == "BAT" and x.Inst == 0: s[k].append((t, x.Volt, x.Curr, x.CurrTot))
        elif k == "POS": s[k].append((t, x.RelHomeAlt))
        elif k == "ARSP": sensor = sensor or bool(x.U)
        elif k == "ATT": s[k].append((t, x.Roll))
    s = {k: np.array(v, float) for k, v in s.items()}
    if min(len(v) for v in s.values()) < 50: sys.exit("This log has no flight data (needs CTUN, BAT, POS and ATT records).")
    t = np.arange(max(v[0, 0] for v in s.values()), min(v[-1, 0] for v in s.values()), .2); f = lambda k, i: np.interp(t, s[k][:, 0], s[k][:, i])
    return dict(t=t, rho=1.225 / float(np.median(f("CTUN", 3)))**2, V=f("CTUN", 1), thr=f("CTUN", 2), volt=f("BAT", 1), amp=f("BAT", 2), mah=f("BAT", 3), h=f("POS", 1), roll=f("ATT", 1), sensor=sensor), modes


def analyse(d, c, mass, win=4.0):
    """Windows of `win` seconds with little climb, bank or speed change. Remaining climb and acceleration are corrected through the model's efficiency."""
    c = variant(c, environment__rho=d["rho"]); p = json.loads((ROOT / "results/summary.json").read_text())["polar"]; n = int(win / .2); rows = []; av = c["propulsion"]["avionics_power"]
    for i in range(0, len(d["t"]) - n, n):
        w = slice(i, i + n); V = d["V"][w].mean(); climb = (d["h"][i+n-1] - d["h"][i]) / win; acc = (d["V"][i+n-1] - d["V"][i]) / win
        if d["h"][w].min() < 15 or V < 8 or abs(climb) > .5 or np.abs(d["roll"][w]).max() > 12 or abs(acc) > .15: continue
        r = level_power(c, p, mass, V); T = r["D"] + mass * (9.81 * climb / V + acc)
        if T <= .2: continue
        rows.append((V, float((d["volt"][w] * d["amp"][w]).mean()), float(prop_electrical(c, T, V)["P"]) + av))
    if not rows: return dict(steady_windows=0)
    a = np.array(rows); ratio = float(a[:, 1].sum() / a[:, 2].sum()); bins = []
    for v in np.arange(8, 22): 
        q = a[(a[:, 0] >= v) & (a[:, 0] < v + 1)]
        if len(q) >= 3: bins.append(dict(speed=float(q[:, 0].mean()), measured_w=float(q[:, 1].mean()), predicted_w=float(q[:, 2].mean()), windows=len(q)))
    return dict(steady_windows=len(a), power_ratio=ratio, by_speed=bins, explain_needed=abs(ratio - 1) > .15, endurance_if_true_min=float(json.loads((ROOT / "results/summary.json").read_text())["loiter"]["t_min"] / ratio))


def main(path, mass=None):
    c = load(); mass = mass or float(total_mass(c)); d, modes = read(path); air = d["h"] > 5; o = analyse(d, c, mass)
    o.update(airspeed_sensor=d["sensor"], file=Path(path).name, mass_kg=mass, minutes_airborne=float(air.sum() * .2 / 60), used_mah=float(d["mah"][-1]), lowest_voltage=float(d["volt"].min()), highest_current=float(d["amp"].max()), highest_m=float(d["h"].max()), slowest_ms=float(d["V"][air].min()) if air.any() else None, mode_changes=modes)
    return o


if __name__ == "__main__":
    if len(sys.argv) < 2: sys.exit("Usage: python analysis/flight_log.py LOG.BIN [mass_kg]")
    o = main(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else None); (ROOT / "results/flights").mkdir(exist_ok=True); (ROOT / f"results/flights/{Path(sys.argv[1]).stem}.json").write_text(json.dumps(o, indent=1))
    for k, v in o.items():
        if k not in ("by_speed", "mode_changes"): print(f"{k:24} {v:.2f}" if isinstance(v, float) else f"{k:24} {v}")
    for b in o.get("by_speed", []): print(f"  {b['speed']:5.1f} m/s  measured {b['measured_w']:5.1f} W  predicted {b['predicted_w']:5.1f} W  ({b['windows']} windows)")
    if not o["airspeed_sensor"]: print("No airspeed sensor in use: speed is estimated, so treat the power comparison as rough.")
    if o.get("explain_needed"): print("Power differs by more than 15%. Explain it before flying again.")
