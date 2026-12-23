"""The complete aircraft, as assembled by cad/assemble.py."""
import json
from pathlib import Path
R = Path(__file__).resolve().parents[1]; A = json.loads((R / "results/assembly.json").read_text())
JOINED = {("Motor", "Propeller hub")}                                      # the shaft sits inside the hub

def test_no_part_occupies_another():
    bad = {k: v for k, v in A["clash_mm3"].items() if tuple(k.split(" / ")) not in JOINED and not ("horn" in k and "pushrod" in k)}      # rods end inside their horn holes
    assert not {k: v for k, v in bad.items() if v > 20}, bad                 # up to 20 mm3: glue faces on curved skin

def test_overall_size():
    x, y, z = A["size_mm"]; assert 1970 < y < 2001 and 1200 < x < 1300 and z < 400
