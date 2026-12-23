import csv, json, math, sys
from pathlib import Path
import numpy as np, pytest
R = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(R / "analysis"), str(R / "sim")]
from model import *
import sixdof

rows = lambda f: list(csv.DictReader(open(R / f, encoding="utf-8")))
S = json.loads((R / "results/summary.json").read_text()); Q = json.loads((R / "results/sim_summary.json").read_text())


@pytest.fixture(scope="module")
def ac(): return sixdof.build()


# ---- traceability ----
def test_every_requirement_is_verified():
    req, ver = [r["id"] for r in rows("systems/requirements.csv")], [r["req"] for r in rows("systems/verification.csv")]
    assert sorted(req) == sorted(ver) and len(set(req)) == len(req)

def test_parents_exist():
    r = rows("systems/requirements.csv"); assert all(not x["parent"] or x["parent"] in {y["id"] for y in r} for x in r)

def test_predicted_items_point_at_real_evidence():
    for v in rows("systems/verification.csv"):
        assert v["procedure"] and v["status"] in {"Open", "Predicted", "Passed", "Failed"}
        if v["status"] in {"Predicted", "Passed"}:
            f, _, key = v["evidence"].partition(":"); assert (R / f).exists(), v["req"]
            if key: assert key in json.loads((R / f).read_text()), v["req"]

def test_parts_list_matches_config():
    c = load(); assert {r["config_key"]: float(r["budget_usd"]) for r in rows("docs/parts_list.csv")} == {k: float(v) for k, v in c["cost"].items()}

def test_mass_groups_match_components():
    c = load(); it = c["mass"]["items"]
    for g in ("motor_prop_esc", "avionics", "camera"):
        k = [v for v in c["components"].values() if v.get("group") == g]; m = sum(v["m"] for v in k); assert 0 <= it[g]["m"] - m <= .006 and abs(it[g]["x"] - sum(v["m"] * v["x"] for v in k) / m / 1000) < .004, g
    assert c["battery"]["mass"] == c["components"]["battery"]["m"] and it["servos_tail"]["m"] == 2 * c["components"]["servo"]["m"] <= it["servos_wing"]["m"]

def test_propeller_curve_matches_wind_tunnel():
    p = load()["propulsion"]; f = lambda k, J: k[0] + k[1] * J + k[2] * J * J
    for r in csv.DictReader(l for l in open(R / "data/uiuc_ancf_props.csv") if l[0] != "#"):
        if r["prop"] == "10x6": assert abs(f(p["ct"], float(r["J"])) - float(r["CT"])) < .0015 and abs(f(p["cp"], float(r["J"])) - float(r["CP"])) < .0012

def test_motor_current_limit():
    """Worst case: full throttle, not moving, fully charged pack."""
    sys.path.insert(0, str(R / "autopilot")); from sitl import thrust
    c = variant(load(), battery__voltage=16.6); T, amp = thrust(c, 1.0, 0.0, 1.19); assert amp <= c["battery"]["max_current"] and T > 12

def test_results_are_current():
    c = load(); assert S["mass"]["total"] == pytest.approx(float(total_mass(c))) and Q["trim"]["V"] == pytest.approx(S["loiter"]["V"], abs=.3)

# ---- requirements met by prediction ----
def test_requirements():
    c = load(); q = c["requirements"]
    assert S["mass"]["total"] <= c["mass"]["limit_total"] and S["cost"]["total"] <= q["cost"] and S["stall"]["V"] <= q["stall_max"]
    assert S["monte_carlo"]["prob_threshold"] >= .9 and S["survey"]["gsd_cm"] <= q["gsd_cm"] and S["drop"]["p_3_of_4"] >= .9
    assert .10 <= S["balance"]["static_margin"] <= .15 and S["balance"]["in_range"]
    assert S["structure"]["margin"] >= 0 and S["structure"]["tip_deflection_frac"] <= c["structure"]["max_tip_deflection_frac"]
    assert S["survey"]["photo_interval"] >= load()["mission"]["survey"]["camera_interval"]

def test_mission_simulations():
    r = json.loads((R / "results/robustness.json").read_text()); assert Q["mission"]["success"] and all(x["success"] for x in r)
    assert min(x["coverage"] for x in r) >= .95 and min(x["min_airspeed"] for x in r if math.hypot(*x["wind_ne"]) <= 6) > S["stall"]["V"]      # generate.py refuses wind above 6 m/s
    assert min(x["min_airspeed"] for x in json.loads((R / "results/gust_margin.json").read_text())) > 1.1 * S["stall"]["V"]
    assert max(x["crosstrack_p95_m"] for x in r) < S["survey"]["line_spacing"] / 2
    assert sum(x["drop_miss_m"] <= 10 for x in r) >= 6

def test_battery_clears_payload_bay():
    b = S["balance"]; assert b["x_cg"] - b["x_batt"] >= load()["components"]["battery"]["size"][0] / 2000 + .030      # half the pack + half a 60 mm bay

# ---- hand calculations ----
def test_stall_hand():
    c = load(); m = float(total_mass(c)); L = .5 * 1.19 * float(stall_speed(c, m))**2 * .4 * 1.2; assert L == pytest.approx(m * 9.81, rel=1e-6)

def test_spar_moment_hand():
    c = load(); m = float(total_mass(c)); mw = S["mass"]["items"]; w = mw["wing_shell"] + mw["spar"] + mw["servos_wing"]; b = c["geometry"]["wing"]["span"]
    hand = 4 * 9.81 * (m * 2 * b / (3 * math.pi) / 2 - w * b / 8); assert S["structure"]["root_moment_limit"] == pytest.approx(hand, rel=.01)

def np_hand(c, deda):
    g = c["geometry"]; w, h = g["wing"], g["htail"]; A, At = w["span"] / w["chord"], h["span"] / h["chord"]
    aw, at = (2 * math.pi * x / (2 + math.sqrt(4 + x * x)) for x in (A, At)); arm = h["x_le"] + .25 * h["chord"] - w["x_le"] - .25 * w["chord"]
    vh = h["span"] * h["chord"] * arm / (wing_area(c) * w["chord"])
    return w["x_le"] + w["chord"] * (.25 + .95 * vh * at / aw * (1 - deda)), arm, A, aw

def test_neutral_point_datcom():
    """Independent check with DATCOM downwash at the tail position."""
    c = load(); _, arm, A, _ = np_hand(c, 0); b = c["geometry"]["wing"]["span"]
    deda = 4.44 * ((1 / A - 1 / (1 + A**1.7)) * (1 - c["geometry"]["wing"]["z"] / b) / (2 * arm / b)**(1 / 3))**1.19
    assert abs(S["neutral_point"]["x_np_vlm"] - np_hand(c, deda)[0]) / c["geometry"]["wing"]["chord"] < .05

def test_still_stable_with_pessimistic_neutral_point():
    """Far-field downwash gives the most forward neutral point; the aircraft must stay stable even then."""
    c = load(); _, _, A, aw = np_hand(c, 0); ch = c["geometry"]["wing"]["chord"]
    x = np_hand(c, 2 * aw / math.pi / A)[0] + S["neutral_point"]["fuselage_shift_mac"] * ch
    assert (x - S["balance"]["x_cg"]) / ch > .03

def test_drop_without_drag():
    c = variant(load(), mission__drop__cda=0.0); x, t = drop_trajectory(c); assert t == pytest.approx(math.sqrt(60 / 9.81), rel=.01) and x == pytest.approx(13 * t, rel=.01)

# ---- simulation agrees with sizing ----
def test_power_copy(ac):
    c, a, _ = ac
    for T, V in ((1.2, 10), (5, 13), (9, 15)): assert a.elec(T, V) == pytest.approx(float(prop_electrical(c, T, V)["P"]), rel=1e-6)

def test_sim_power_matches_sizing(): assert Q["power_check"]["sim_w"] == pytest.approx(Q["power_check"]["sizing_w"], rel=.05)

def test_stable_modes():
    for k, v in Q["modes"].items():
        if "damping" in v: assert v["damping"] > .03, k
        elif k != "spiral": assert v["time_constant_s"] > 0
    t = Q["modes"]["spiral"]["time_constant_s"]; assert t > 0 or -t * math.log(2) > 12      # slow divergence is flyable

def test_energy_conserved_without_forces(ac):
    c, a, _ = ac; rho, a.rho = a.rho, 1e-9; x = [0, 0, 100, 12, 0, 0, .1, .1, 0, 0, 0, 0]; E = lambda x: .5 * sum(i * i for i in x[3:6]) + 9.81 * x[2]; e0 = E(x)
    for _ in range(100): x = a.step(x, (0, 0, 0, 0), (0, 0, 0), .01)[0]
    a.rho = rho; assert E(x) == pytest.approx(e0, rel=1e-6)
