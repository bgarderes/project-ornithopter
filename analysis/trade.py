"""Trade study: span x chord x battery x propeller/motor. Tail volume and boom held constant.
All propellers use the measured 10x6 coefficients, so sizes other than 10 in are approximate."""
import csv, itertools, sys
from model import *

BATT = {"4S1P": dict(mass=0.291, energy_wh=58.3, usd=67), "4S2P": dict(mass=0.582, energy_wh=116.6, usd=134)}
PROP = {"10in/880kv": (0.254, 880), "11in/880kv": (0.2794, 880), "12in/750kv": (0.3048, 750), "13in/650kv": (0.3302, 650)}


def run(c):
    base_vol = wing_area(c) * c["geometry"]["wing"]["chord"]
    rows = []
    for b, ch in itertools.product((1.6, 1.8, 2.0, 2.2), (0.18, 0.20, 0.22)):
        g = variant(c, geometry__wing__span=b, geometry__wing__chord=ch)
        g["geometry"]["htail"]["span"] = c["geometry"]["htail"]["span"] * wing_area(g) * ch / base_vol
        p = polar(g)
        for bn, bt in BATT.items():
            for pn, (d, kv) in PROP.items():
                k = variant(g, battery__mass=bt["mass"], battery__energy_wh=bt["energy_wh"],
                            propulsion__prop_diameter=d, propulsion__motor__kv=kv)
                m = float(total_mass(k)); e = endurance(k, p, m); s = structure(k, m)
                V = e["V"]; climb = prop_electrical(k, e["P"] * 0 + m * 9.81 * (3.0 / V + 1 / e["LD"]), V)
                usd = cost(c) - c["cost"]["battery"] + bt["usd"]
                ok = (m <= c["mass"]["limit_total"] and stall_speed(k, m) <= c["requirements"]["stall_max"]
                      and s["margin"] > 0 and s["tip_deflection_frac"] < c["structure"]["max_tip_deflection_frac"]
                      and climb["throttle"] < 0.90 and climb["I"] < c["battery"]["max_current"] and usd <= c["requirements"]["cost"])
                rows.append(dict(span=b, chord=ch, battery=bn, prop=pn, mass=round(m, 3), stall=round(float(stall_speed(k, m)), 2),
                                 V_loiter=round(V, 1), power_w=round(e["P"], 1), endurance_min=round(e["t_min"], 1),
                                 climb_throttle=round(float(climb["throttle"]), 2), cost=usd, feasible=bool(ok)))
    rows.sort(key=lambda r: (-r["feasible"], -r["endurance_min"]))
    with open(ROOT / "results/trade.csv", "w", newline="") as f:
        w = csv.DictWriter(f, rows[0]); w.writeheader(); w.writerows(rows)
    return rows


if __name__ == "__main__":
    r = run(load())
    print(len(r), "designs,", sum(x["feasible"] for x in r), "feasible")
    for x in r[:14]: print(x)
    print("best per span/chord (4S1P):")
    seen = set()
    for x in r:
        k = (x["span"], x["chord"])
        if x["battery"] == "4S1P" and k not in seen: seen.add(k); print(x)
    print("best infeasible"); [print(x) for x in sorted((x for x in r if not x["feasible"]), key=lambda x: -x["endurance_min"])[:4]]
