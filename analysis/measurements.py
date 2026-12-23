"""Compare bench measurements with the predictions. Fill the `measured` column of data/measurements.csv, then run:
python analysis/measurements.py   (it never edits aircraft.yaml; it tells you what to change)"""
import csv
from model import *


def predictions(c):
    S, L, K = (json.loads((ROOT / f"results/{f}.json").read_text()) for f in ("summary", "loads", "cad")); it = c["mass"]["items"]; b = c["components"]
    from sitl import thrust
    T, A = thrust(c, 1.0, 0.0, c["environment"]["rho"])
    w = lambda n: float(prop_electrical(c, n, 1e-3)["P"])
    return {"coupon_g": K["parts"]["wing_centre_segment"]["mass_g"], "motor_g": b["motor"]["m"]*1000, "propeller_hub_g": b["propeller"]["m"]*1000, "esc_g": b["esc"]["m"]*1000, "battery_g": b["battery"]["m"]*1000, "camera_g": b["camera"]["m"]*1000,
            "wing_kg": S["mass"]["items"]["wing_shell"] + S["mass"]["items"]["spar"] + S["mass"]["items"]["joiners"] + it["servos_wing"]["m"], "takeoff_kg": S["mass"]["total"], "cg_mm": S["balance"]["x_cg"]*1000, "charge_mah": c["battery"]["capacity_ah"]*1000,
            "static_thrust_N": T, "static_current_A": A, "power_at_1p2N_W": w(1.2), "power_at_1p6N_W": w(1.6), "power_at_6N_W": w(6.0), "wing_twist_stiffness_Nm2": L["wing"]["expected"]["GJ"], "camera_hfov_deg": 122.9}


def limits(c):
    L = json.loads((ROOT / "results/loads.json").read_text()); return {"coupon_g": ("max", 42), "takeoff_kg": ("max", c["mass"]["limit_total"]), "static_thrust_N": ("min", 12), "static_current_A": ("max", c["battery"]["max_current"]), "wing_twist_stiffness_Nm2": ("min", L["required_GJ"]), "cg_mm": ("max", 292)}


def compare(rows, c):
    P, M, out = predictions(c), limits(c), []
    for r in rows:
        if not r["measured"].strip(): continue
        n, m = r["name"], float(r["measured"]); p = P[n]; d = m / p - 1; k = M.get(n); fail = bool(k and (m > k[1] if k[0] == "max" else m < k[1]))
        out.append(dict(name=n, measured=m, predicted=p, difference=d, status="STOP" if fail else "CHECK" if abs(d) > .15 else "ok", limit=k, change=r["change_in_aircraft_yaml"]))
    return out


def main():
    rows = list(csv.DictReader(open(ROOT / "data/measurements.csv", encoding="utf-8"))); c = load(); o = compare(rows, c); print(f"{len(o)} of {len(rows)} measured")
    for x in o: print(f"{x['status']:6}{x['name']:26} measured {x['measured']:9.3f}  predicted {x['predicted']:9.3f}  {x['difference']:+.0%}" + (f"  limit {x['limit'][0]} {x['limit'][1]:g}" if x["limit"] else "") + ("" if x["status"] == "ok" else f"  -> {x['change']}"))


if __name__ == "__main__": sys_path = __import__("sys").path; sys_path[:0] = [str(ROOT / "autopilot"), str(ROOT / "sim")]; main()
