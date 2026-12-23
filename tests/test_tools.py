"""The two tools that take real data, checked on made-up inputs with known answers."""
import csv, json, sys
from pathlib import Path
import pytest
R = Path(__file__).resolve().parents[1]; sys.path[:0] = [str(R / p) for p in ("analysis", "autopilot", "sim")]
from model import *
import flight_log, measurements

@pytest.mark.parametrize("factor", [1.0, 1.3])
def test_flight_log_recovers_a_known_power_error(factor):
    c = variant(load(), environment__rho=1.19); m = float(total_mass(c)); p = json.loads((R / "results/summary.json").read_text())["polar"]; t = np.arange(0, 400, .2); V = np.where(t < 200, 11.0, 15.0)
    P = np.array([float(prop_electrical(c, level_power(c, p, m, v)["D"], v)["P"]) + c["propulsion"]["avionics_power"] for v in (11.0, 15.0)])[(t >= 200).astype(int)] * factor
    o = flight_log.analyse(dict(t=t, rho=1.19, V=V, volt=np.full_like(t, 15.0), amp=P / 15, h=np.full_like(t, 60.0), roll=np.zeros_like(t)), load(), m)
    assert o["power_ratio"] == pytest.approx(factor, rel=.02) and o["explain_needed"] == (factor > 1.15) and len(o["by_speed"]) == 2

def test_measurement_names_and_limits():
    c = load(); rows = list(csv.DictReader(open(R / "data/measurements.csv", encoding="utf-8"))); P = measurements.predictions(c); assert {r["name"] for r in rows} == set(P)
    for r in rows: r["measured"] = str(P[r["name"]])
    assert {x["status"] for x in measurements.compare(rows, c)} == {"ok"}                       # predictions themselves pass every limit
    bad = dict(wing_twist_stiffness_Nm2="5", takeoff_kg="2.1", coupon_g="50", motor_g="100")
    for r in rows: r["measured"] = bad.get(r["name"], "")
    s = {x["name"]: x["status"] for x in measurements.compare(rows, c)}; assert s == dict(wing_twist_stiffness_Nm2="STOP", takeoff_kg="STOP", coupon_g="STOP", motor_g="CHECK")
