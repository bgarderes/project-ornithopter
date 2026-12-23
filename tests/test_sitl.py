"""Checks on the saved ArduPilot-in-the-loop runs (regenerate with: sh autopilot/run_sitl.sh)."""
import json
from pathlib import Path
import pytest
R = Path(__file__).resolve().parents[1]; J = lambda n: json.loads((R / f"results/sitl/{n}.json").read_text())

@pytest.mark.parametrize("n", ["mission", "mission_w2", "mission_w3", "mission_w4", "mission_noas", "mission_noas_w4"])
def test_mission(n):
    d = J(n); assert d["passed"] and not d["crashed"] and d["coverage"] >= .95 and d["lane_error_p95"] < 5
    assert d["drop"]["miss"] <= 10 and 27 < d["drop"]["height"] < 34 and d["min_airspeed"] > 9 and d["max_radius"] < 395

@pytest.mark.parametrize("n", ["rc_fbwa", "rc_auto"])
def test_radio_loss(n): d = J(n); assert d["passed"] and d["seconds_to_rtl"] <= 5

def test_battery(): assert J("battery")["passed"]
def test_override(): d = J("override"); assert d["passed"] and max(d["override_switch_s"], d["mode_switch_s"]) <= .5
def test_fences():
    r, h = J("fence_radius"), J("fence_height"); assert r["passed"] and h["passed"] and h["max_height"] < 118 and r["max_radius"] < 460      # 118 m = 387 ft
def test_parameters_accepted(): assert J("release_lock")["parameters_not_accepted"] == [] and J("release_lock")["pwm_before"] == 1000

def test_known_limit_release_not_blocked_when_disarmed():
    """ArduPilot does NOT block the release while disarmed. The physical pin is the only interlock. If this changes, update the procedures."""
    assert J("release_lock")["pwm_after_disarmed_command"] == 1900
