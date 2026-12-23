"""ArduPilot parameters and mission, generated from config/aircraft.yaml.

python autopilot/generate.py --lat 0 --lon 0 --wind-from 270 --wind 3
Writes ornithopter.param and mission.waypoints. The default position (0, 0) is a placeholder:
pass your real field position. Regenerate before every session, because the drop run must face the wind."""
import argparse, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "analysis"))
from model import *
HERE = Path(__file__).parent
RELEASE_CH, LOCKED, OPEN, LATENCY = 6, 1000, 1900, 0.15


def params(c):
    m = float(total_mass(c)); vs = float(stall_speed(c, m)); p = json.loads((ROOT / "results/summary.json").read_text())["polar"]
    thr = float(level_power(c, p, m, 12.0)["throttle"]); cap = c["battery"]["capacity_ah"] * 1000
    return [
        ("Speeds (m/s)", [("AIRSPEED_CRUISE", 12), ("AIRSPEED_MIN", math.ceil(1.2 * vs)), ("AIRSPEED_MAX", 20), ("AIRSPEED_STALL", round(1.05 * vs, 1)), ("STALL_PREVENTION", 1), ("SCALING_SPEED", 12)]),
        ("Attitude limits, gentle for first flights", [("ROLL_LIMIT_DEG", 40), ("PTCH_LIM_MAX_DEG", 20), ("PTCH_LIM_MIN_DEG", -20), ("KFF_RDDRMIX", 0.3)]),
        ("Height and speed control", [("TECS_CLMB_MAX", 3), ("TECS_SINK_MIN", 1), ("TECS_SINK_MAX", 3), ("TECS_SPDWEIGHT", 1), ("TRIM_THROTTLE", round(100 * thr)), ("THR_MAX", 90)]),
        ("Navigation", [("NAVL1_PERIOD", 14), ("WP_RADIUS", 25), ("WP_LOITER_RAD", 45), ("RTL_ALTITUDE", 60)]),
        ("Modes: Manual / FBWA / Auto on channel 5; channel 7 RTL; channel 8 forces Manual", [("FLTMODE_CH", 5), ("FLTMODE1", 0), ("FLTMODE2", 0), ("FLTMODE3", 5), ("FLTMODE4", 5), ("FLTMODE5", 10), ("FLTMODE6", 10), ("RC7_OPTION", 4), ("RC8_OPTION", 51)]),
        ("Radio-loss failsafe: circle at once, return after 3 s more", [("THR_FAILSAFE", 1), ("THR_FS_VALUE", 950), ("FS_SHORT_ACTN", 0), ("FS_LONG_ACTN", 1), ("FS_LONG_TIMEOUT", 3)]),
        ("Battery failsafe: return at 25%, repeat at 12%. 4S Li-ion voltages", [("BATT_CAPACITY", cap), ("BATT_LOW_MAH", cap * .25), ("BATT_CRT_MAH", cap * .12), ("BATT_LOW_VOLT", 12.8), ("BATT_CRT_VOLT", 12.0), ("BATT_LOW_TIMER", 10), ("BATT_ARM_VOLT", 15.6), ("BATT_FS_LOW_ACT", 1), ("BATT_FS_CRT_ACT", 1)]),
        ("Geofence: height and radius, active when armed, returns home", [("FENCE_TYPE", 3), ("FENCE_ACTION", 1), ("FENCE_RADIUS", 400), ("FENCE_ALT_MAX", 105), ("FENCE_MARGIN", 5), ("FENCE_AUTOENABLE", 3)]),
        ("Airspeed sensor: not fitted for the first flights. When fitted set ARSPD_TYPE to 1 and log only; after calibration in flight set ARSPD_USE to 1", [("ARSPD_TYPE", 0), ("ARSPD_USE", 0)]),
        ("Arming: keep every check on", [("ARMING_REQUIRE", 1), ("ARMING_SKIPCHK", 0)]),
        ("Outputs: CONFIRM numbering against the board page before connecting anything. Release servo follows transmitter channel 6, which must be fixed at 1000 (locked)", [("SERVO1_FUNCTION", 70), ("SERVO3_FUNCTION", 4), ("SERVO4_FUNCTION", 4), ("SERVO5_FUNCTION", 19), (f"SERVO{RELEASE_CH}_FUNCTION", 1), ("SERVO7_FUNCTION", 21)]),
    ]


def offset(lat, lon, n, e): return lat + math.degrees(n / 6378137), lon + math.degrees(e / (6378137 * math.cos(math.radians(lat))))


def mission(c, wind_from=0.0, wind=0.0, target=(40.0, -145.0)):
    """Local plan: list of (label, command, p1, p2, p3, p4, north, east, height). Home is the south edge centre of the field."""
    s, sv, d = c["mission"]["survey"], survey(c), c["mission"]["drop"]; n = sv["lines"]; f = s["field"]; items = []
    wp = lambda lab, N, E, h, acc=0: items.append((lab, 16, 0, acc, 0, 0, N, E, h)); do = lambda lab, cmd, *p: items.append((lab, cmd, *(list(p) + [0] * (4 - len(p))), None, None, 0))
    do("lock release", 183, RELEASE_CH, LOCKED); do("speed 13", 178, 0, 13, -1)
    items.append(("climb", 31, 1, 45, 0, 1, -70., 0., s["altitude"])); do("speed survey", 178, 0, s["speed"], -1)
    up = True
    for k in lane_order(n):
        E = -f[0] / 2 + k * sv["line_spacing"]; a, b = (-120, f[1] + 25) if up else (f[1] + 120, -25)
        wp(f"lane {k+1} start", a, E, s["altitude"]); wp(f"lane {k+1} end", b, E, s["altitude"]); up = not up
    h = math.radians(wind_from); ux, uy = math.cos(h), math.sin(h)                 # fly toward where the wind comes from
    lead = drop_trajectory(c, -wind)[0] + (d["speed"] - wind) * LATENCY
    at = lambda q: (target[0] + q * ux, target[1] + q * uy)
    do("speed drop", 178, 0, d["speed"], -1); items.append(("descend in orbit", 31, 1, 45, 0, 1, *at(-150), d["altitude"])); wp("drop run steady", *at(-80), d["altitude"], 10)
    wp("release point", *at(-lead), d["altitude"], 2); do("release payload", 183, RELEASE_CH, OPEN); wp("drop run exit", *at(70), d["altitude"], 15)
    do("speed return", 178, 0, 12, -1); do("lock release", 183, RELEASE_CH, LOCKED); do("return and orbit for pilot landing", 20)
    return items, dict(lead_m=lead, target=target, max_radius=max(math.hypot(i[6], i[7]) + (45 if i[1] == 31 else 0) for i in items if i[6] is not None))


def main():
    a = argparse.ArgumentParser(); [a.add_argument(x, type=float, default=0.0) for x in ("--lat", "--lon", "--wind-from", "--wind")]; a = a.parse_args()
    c = load(); out = [f"# {c['name']} starting parameters. PREDICTED, NOT FLOWN. Load in Mission Planner and review every line."]
    for t, ps in params(c): out += [f"# {t}"] + [f"{k},{v:g}" for k, v in ps]
    (HERE / "ornithopter.param").write_text("\n".join(out) + "\n")
    items, info = mission(c, a.wind_from, a.wind)
    if a.wind > 6: sys.exit("Wind above 6 m/s: do not fly.")
    if info["max_radius"] > 400 - 50: sys.exit("Mission is too close to the fence.")
    rows = ["QGC WPL 110", f"0\t1\t0\t16\t0\t0\t0\t0\t{a.lat:.7f}\t{a.lon:.7f}\t0\t1"]
    for i, (_, cmd, p1, p2, p3, p4, n, e, h) in enumerate(items, 1):
        la, lo = offset(a.lat, a.lon, n, e) if n is not None else (0, 0)
        rows.append(f"{i}\t0\t3\t{cmd}\t{p1:g}\t{p2:g}\t{p3:g}\t{p4:g}\t{la:.7f}\t{lo:.7f}\t{h:g}\t1")
    (HERE / "mission.waypoints").write_text("\n".join(rows) + "\n")
    print(f"{len(items)} mission items, release {info['lead_m']:.1f} m before target, farthest waypoint {info['max_radius']:.0f} m")


if __name__ == "__main__": main()
