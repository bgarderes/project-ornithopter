import math, sys
from pathlib import Path
import pytest
R = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(R / "analysis"), str(R / "autopilot")]
from model import *
import generate as G


def P(): return dict(kv for _, ps in G.params(load()) for kv in ps)

def test_param_file_is_current():
    f = dict(l.split(",") for l in (R / "autopilot/ornithopter.param").read_text().splitlines() if l and l[0] != "#")
    assert {k: float(v) for k, v in f.items()} == pytest.approx({k: float(v) for k, v in P().items()})

def test_failsafes_meet_requirements():
    p = P(); assert p["THR_FAILSAFE"] == 1 and p["FS_LONG_ACTN"] == 1 and p["FS_LONG_TIMEOUT"] <= 4        # R5.2
    assert .20 < p["BATT_LOW_MAH"] / p["BATT_CAPACITY"] <= .30 and p["BATT_FS_LOW_ACT"] == 1                  # R5.3
    assert p["FENCE_RADIUS"] == 400 and p["FENCE_ALT_MAX"] <= 110 and p["FENCE_ACTION"] == 1 and p["FENCE_AUTOENABLE"] == 3   # R5.4
    assert p["RC8_OPTION"] == 51 and p["ARMING_SKIPCHK"] == 0                                                # R5.1

def test_speed_margins():
    c, p = load(), P(); vs = float(stall_speed(c, float(total_mass(c)))); assert p["AIRSPEED_MIN"] >= 1.19 * vs and p["AIRSPEED_CRUISE"] >= 1.35 * vs

@pytest.mark.parametrize("wf", range(0, 360, 45))
@pytest.mark.parametrize("w", [0, 3, 5])
def test_mission(wf, w):
    c = load(); it, info = G.mission(c, wf, w); lab = [i[0] for i in it]; h = [i[8] for i in it if i[6] is not None]
    assert info["max_radius"] <= 350 and max(h) <= 80 and min(h) >= 30
    assert lab.count("release payload") == 1 and lab.index("release payload") == lab.index("release point") + 1 and lab[0] == "lock release"
    opens = [i for i in it if i[1] == 183 and i[3] == G.OPEN]; assert len(opens) == 1 and it[-1][1] == 20
    # release upwind-facing: a payload dropped at the release point (after latency) must land on the target
    rp = it[lab.index("release point")]; ux, uy = math.cos(math.radians(wf)), math.sin(math.radians(wf)); d = (c["mission"]["drop"]["speed"] - w) * G.LATENCY + drop_trajectory(c, -w)[0]
    assert math.hypot(rp[6] + d * ux - info["target"][0], rp[7] + d * uy - info["target"][1]) < .01

def test_survey_lanes_cover_field():
    c = load(); it, _ = G.mission(c); E = sorted({round(i[7], 3) for i in it if i[0].startswith("lane")}); assert E[0] == -100 and E[-1] == 100 and len(E) == survey(c)["lines"]
