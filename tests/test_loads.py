"""Wing flutter, launch, landing and motor heat."""
import json, sys
from pathlib import Path
import pytest
R = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(R / "analysis"))
from loads import *
D = json.loads((R / "results/loads.json").read_text())

def test_flutter_method_matches_goland_wing():
    """Published benchmark: about 137 m/s for the Goland wing at sea level."""
    m, I_ea, ch = 35.71, 8.64, 1.8288; xcg, ea = .43, .33; r = math.sqrt(I_ea / m - ((xcg - ea) * ch)**2)
    v, fh, ft = flutter(m, r, xcg, ea, 9.77e6, 0.987e6, 6.096, ch, 1.225); assert v == pytest.approx(137, rel=.08)
    assert fh == pytest.approx(49.5 / 2 / math.pi, rel=.03) and ft == pytest.approx(87 / 2 / math.pi, rel=.03)      # uncoupled bending and twist

def test_wing_flutter_margin_with_expected_stiffness():
    """The bench twist test decides; the pessimistic case must be caught by it."""
    w = D["wing"]; vmax = 20; assert w["expected"]["flutter_ms"] > 1.5 * vmax and w["expected"]["divergence_ms"] > 1.5 * vmax
    assert w["pessimistic"]["GJ"] < D["required_GJ"] < w["expected"]["GJ"]

def test_launch_speed_limit():
    s = D["launch"]["still"]; assert s["6"]["ok"] and not s["4"]["ok"] and D["launch"]["headwind_3"]["4"]["ok"] and not D["launch"]["late_throttle"]["6"]["ok"]

def test_firm_landing():
    x = {i["sink"]: i for i in D["landing"]}[2.0]; assert x["deck_stress_MPa"] < 8 and x["spar_stress_MPa"] < 600 and x["boom_stress_MPa"] < 600

def test_motor_heat(): m = D["motor"]; assert m["loiter"]["heat_W"] < 10 and m["climb_3ms"]["heat_W"] < 30
