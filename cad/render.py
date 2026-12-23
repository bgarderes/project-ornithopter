"""Part renders -> docs/figures/cad.png (overview) and docs/figures/fuselage.png (details)"""
from build_parts import *
import vtk
from vtkmodules.util.numpy_support import vtk_to_numpy
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
blue, org, tan, gry, grn, dk = (.62, .75, .9), (.8, .36, .12), (.93, .8, .45), (.45, .5, .56), (.35, .6, .4), (.25, .3, .38)


def shot(items, pos, up=(0, 0, 1), size=(1100, 620), zoom=1.3):
    ren = vtk.vtkRenderer(); ren.SetBackground(1, 1, 1)
    for s, col, op in items:
        pd = (s.combine().val() if s.solids().size() > 1 else s.val()).toVtkPolyData(.1, .3)
        m = vtk.vtkPolyDataMapper(); m.SetInputData(pd); m.ScalarVisibilityOff(); a = vtk.vtkActor(); a.SetMapper(m); a.GetProperty().SetColor(*col); a.GetProperty().SetOpacity(op); a.GetProperty().SetAmbient(.35); ren.AddActor(a)
    w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.SetSize(*size); w.SetMultiSamples(8); w.AddRenderer(ren)
    cam = ren.GetActiveCamera(); cam.SetPosition(*pos); cam.SetFocalPoint(0, 0, 0); cam.SetViewUp(*up); cam.ParallelProjectionOn(); ren.ResetCamera(); cam.Zoom(zoom); w.Render()
    f = vtk.vtkWindowToImageFilter(); f.SetInput(w); f.ReadFrontBufferOff(); f.Update(); im = f.GetOutput(); d = im.GetDimensions()
    return vtk_to_numpy(im.GetPointData().GetScalars()).reshape(d[1], d[0], -1)[::-1]


def page(name, ims):
    f, ax = plt.subplots(math.ceil(len(ims) / 2), 2, figsize=(12, 3.5 * math.ceil(len(ims) / 2)))
    for a in ax.flat: a.axis("off")
    for a, (t, im) in zip(ax.flat, ims): a.imshow(im); a.set_title(t, fontsize=11)
    f.tight_layout(); f.savefig(ROOT / f"docs/figures/{name}.png", dpi=110)


def main():
    c = load(); comp, _, _ = layout(c); fus = fuselage(c, comp); w = c["geometry"]["wing"]; cg_ = comp["payload"][1][0]; h = c["geometry"]["htail"]; v = c["geometry"]["vtail"]
    cov = {n: cover(c, n) for n in COVERS}; colour = {"battery_single": org, "payload": tan, "release": grn, "release_servo": dk}
    items = [(box(d, p), colour.get(n, gry), 1) for n, (d, p) in comp.items() if not n.endswith(("first_flight", "double"))]
    place = lambda s, y: s.translate((0, y, 0)).rotate((0, 0, 0), (0, 1, 0), w["incidence_deg"]).translate((w["x_le"]*1000, 0, w["z"]*1000 + 6))
    wing = place(wing_segment(c, 200, bolted=True), -100); inc = lambda s: s.rotate((0, 0, 0), (0, 1, 0), h["incidence_deg"]).translate((TAIL_X, 0, 0))
    tp = sheet(h["span"]*1000, h["chord"]*1000, 6, .35).translate((h["x_le"]*1000 + 60 - TAIL_X, 0, 12)); fin = sheet(v["height"]*1000, v["chord"]*1000, 6, .40, 16).rotate((0, 0, 0), (1, 0, 0), 90).translate((v["x_le"]*1000 + 75 - TAIL_X, 0, 125 + 16.2))
    boom = cq.Workplane("YZ").workplane(offset=440).circle(6).circle(5).extrude(680)
    rods = [cq.Workplane(cq.Plane(origin=a, normal=tuple(j - i for i, j in zip(a, b)))).circle(1).extrude(math.dist(a, b)) for a, b in ROD.values()]
    tail = [(tail_mount(c).translate((TAIL_X, 0, 0)), org, 1), (inc(tp), blue, 1), (inc(fin), blue, 1), (inc(fin_bracket().translate((0, 0, 15))), org, 1), (boom, dk, 1),
            (horn().rotate((0, 0, 0), (1, 0, 0), 180).translate((1128, 16, 7.9)), tan, 1), (horn().rotate((0, 0, 0), (1, 0, 0), 90).translate((1120, -3, 40)), tan, 1)] + [(r, dk, 1) for r in rods] + [(rod_guide(c, x).translate((x, 0, 0)), org, 1) for x in GUIDES]
    skids = [(skid(k).translate((SKIDS[k][0], s * 37, -47.5)), org, 1) for k in SKIDS for s in (-1, 1)]
    whole = [(fus, blue, 1), (wing, tan, .55)] + skids + [(s, gry, 1) for s in cov.values()] + tail + [(motor_mount().translate((-4, 0, 0)), org, 1)]
    half = lambda s: s.intersect(box((1300, 200, 400), (600, 100, 0))); rel = release().translate((cg_, 0, -7.6))
    pins = [(cq.Workplane("YZ").workplane(offset=cg_ - 32).center(0, PIN_Z).circle(1.5).extrude(42), dk, 1), (cq.Workplane("XZ").workplane(offset=-60).center(cg_, SAFETY_Z).circle(1.5).extrude(120), org, 1)]
    page("cad", [("Fuselage, centre wing and tail", shot(whole, (-6, -8, 5), zoom=1.7)), ("Cutaway: battery above, avionics and payload below", shot([(half(fus), blue, 1)] + items, (0, -10, 1.5), zoom=1.5)),
                 ("Tail: mount, fin bracket, horns, pushrods, guides", shot([(t.intersect(box((420, 600, 400), (1010, 0, 100))) if t.intersect(box((420, 600, 400), (1010, 0, 100))).solids().size() else t, k, o) for t, k, o in tail if t.val().BoundingBox().xmax > 850], (-6, -8, 5), zoom=1.3)),
                 ("Outer wing segment with aileron servo pocket (from below)", shot([(wing_segment(c, 175, "main", servo=True), blue, 1), (wing_segment(c, 175, "aileron").translate((6, 0, 0)), tan, 1)], (-4, -5, -6), zoom=1.3))])
    page("fuselage", [("From above, wing off", shot([(fus, blue, 1)], (-5, -5, 8), zoom=1.5)), ("From below, covers off", shot([(fus, blue, 1)], (-5, -5, -8), zoom=1.5)),
                      ("From below, covers on (orange: skids, safety pin)", shot([(fus, blue, 1)] + [(s, gry, 1) for s in cov.values()] + pins[1:] + skids + [(box(*comp["payload"]), tan, 1)], (-5, -5, -8), zoom=1.5)), ("Battery hatch, underside", shot([(cov["battery_hatch"], gry, 1)], (-5, -5, -8), zoom=1.2)),
                      ("Payload bay cut on the centreline", shot([(half(fus).intersect(box((150, 200, 200), (cg_, 0, 0))), blue, 1), (rel, grn, 1)] + pins + [(box(*comp["release_servo"]), dk, 1)], (-3, -10, 2), zoom=1.3)), ("Rear section: boom fins and servo pads", shot([(half(sections(c, fus)[2]), blue, 1)], (-6, -8, 4), zoom=1.3))])


if __name__ == "__main__": main()
