import json, sys
from pathlib import Path
import pytest
R = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(R / "analysis"))
from model import *
D = json.loads((R / "results/cad.json").read_text())

def test_parts_are_valid_and_printable():
    for n, p in D["parts"].items():
        assert p["valid"] and p["fits_bed"] and p["solids"] == (2 if "sheet" in n else 1), n
        assert (R / f"cad/step/{n}.step").stat().st_size > 1000

def test_components_fit_without_clash():
    for n, f in D["fit"].items(): assert f["inside"] > .999 and not f["clash_mm3"] and f["hits_structure_mm3"] == 0, (n, f)

def test_cad_mass_matches_model():
    for n, m in D["mass_check"].items(): assert m["cad_kg"] <= m["config_kg"] * 1.03 and m["cad_kg"] >= m["config_kg"] * .9, n

def test_airframe_below_redesign_trigger(): assert airframe_mass(load()) <= .850

def test_battery_positions_are_reachable():
    b = D["battery"]; assert b["single"]["in_range"] and b["double"]["in_range"] and D["battery"]["first_flight"]["in_range"]

def test_motor_mount_fits_nose():
    c = load()["geometry"]["fuselage"]; _, y, z = D["parts"]["motor_mount"]["size_mm"]; assert y <= .35 * c["width"] * 1000 and z <= .35 * c["height"] * 1000

E = D["checks"]
def test_no_part_overlaps_another():
    for n, v in E["interference_mm3"].items(): assert v < 1, (n, v)

def test_release_mechanism_is_clear():
    assert E["payload_drop_path_mm3"] == E["release_pin_mm3"] == E["safety_pin_mm3"] == 0
    assert E["release_pin_travel_mm"] > E["release_pin_travel_needed_mm"] + 3

def test_skids_protect_the_belly():
    assert max(E["skid_mm3"].values()) < 1 and E["lens_height_above_skids_mm"] > 5

def test_batteries_can_be_loaded(): assert E["first_and_double_pack_loading_ok"]

def test_tail_controls():
    assert E["tail_servo_mm3"] == 0 and min(E["pushrod_clearance_mm"].values()) > 3 and E["rudder_rod_above_tailplane_mm"] > 5
    assert E["pushrod_buckling_N"] > 3 * E["pushrod_load_N"] and E["aileron_servo_torque_Nm"] < .7 * .196      # 2.0 kg-cm: ES08MA II at 6 V only

def test_real_servo_and_motor_fit():
    assert min(E["aileron_pocket_clearance_mm"]) >= 2 and E["motor_plate_covers_rotor"]

def test_fuselage_bending(): assert max(E["section_stress_MPa"].values()) < 4          # ultimate load; allows half of an ASSUMED 8 MPa across printed layers

def test_wing_bolts_load(): assert E["wing_bolt_load_N"] < 100           # M3 nylon, about 5 mm2 at an assumed 45 MPa is 225 N

def test_interference_check_can_fail():
    """Negative control: moving the payload 5 mm aft must hit the bay frame in the exported part."""
    sys.path.insert(0, str(R / "cad")); from build_parts import box, cq, vol
    mid = cq.importers.importStep(str(R / "cad/step/fuselage_mid.step")); x = D["battery"]["single"]["x_cg"] * 1000
    assert vol(box((60, 60, 23), (x, 0, -34)).intersect(mid)) == 0 and vol(box((60, 60, 23), (x + 5, 0, -34)).intersect(mid)) > 50

def test_print_files_are_watertight():
    import vtk
    for f in (R / "cad/stl").glob("*.stl"):
        r = vtk.vtkSTLReader(); r.SetFileName(str(f)); e = vtk.vtkFeatureEdges(); e.SetInputConnection(r.GetOutputPort())
        e.FeatureEdgesOff(); e.ManifoldEdgesOff(); e.BoundaryEdgesOn(); e.NonManifoldEdgesOn(); e.Update(); assert e.GetOutput().GetNumberOfCells() == 0, f.name
