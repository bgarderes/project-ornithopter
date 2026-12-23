"""The complete aircraft, every part in its place.
Run cad/build_parts.py first: the printed parts are read from cad/step.
python cad/assemble.py -> cad/step/aircraft_assembly.step (SolidWorks, Fusion), results/assembly.json, cad/assembly/mesh.js (data for cad/assembly/index.html, the 3D viewer), docs/figures/aircraft.png
Bought parts are simplified shapes at their published size; printed parts are the real print geometry."""
import base64
from build_parts import *

COL = dict(wing="#eef1f4", fus="#e9edf1", cover="#c7d0d9", aileron="#e4572e", tail="#eef1f4", move="#e4572e", carbon="#23272e", print="#e4572e", battery="#2f6fdb", board="#2c8a57", motor="#4a5160", prop="#1c1f24", camera="#30343b", servo="#3b6ea8", payload="#f0b429", metal="#9aa3ad", foam="#8f98a3")
cyl = lambda plane, a, r, l, o=(0, 0, 0): cq.Workplane(plane).workplane(offset=a).circle(r).extrude(l).translate(o)
rx = lambda s, a: s.rotate((0, 0, 0), (1, 0, 0), a)
ry = lambda s, a: s.rotate((0, 0, 0), (0, 1, 0), a)


def blade(c, side):
    """Folding blade, shown open. Chord and twist are typical of a 10x6 folding propeller, for looks only."""
    R = c["propulsion"]["prop_diameter"] * 500; out = None; st = [(21, 9, 3.2, 40), (45, 21, 2.6, 28), (75, 20, 2.0, 19), (105, 15, 1.5, 14), (R, 6, 1.0, 11)]
    w = cq.Workplane("XZ", origin=(0, 0, 0)); last = 0
    for r, ch, t, tw in st:
        w = w.workplane(offset=-(r - last)); last = r; a = math.radians(tw); w = w.polyline([(x*math.sin(a) + z*math.cos(a), x*math.cos(a) - z*math.sin(a)) for x, z in ((-ch/2, 0), (-ch/6, t/2), (ch/2, 0), (-ch/6, -t/2))]).close()
    b = w.loft(ruled=True, combine=True); return b if side > 0 else b.rotate((0, 0, 0), (1, 0, 0), 180)


def servo_body(c):
    """Servo with its shaft up (+z), body centred on the origin."""
    a, b, h = c["components"]["servo"]["size"]; return box((a, b, h - 4), (0, 0, -2)).union(box((32, b, 1.6), (0, 0, h/2 - 8))).union(cyl("XY", h/2 - 4, 2.5, 4, (5.5, 0, 0))).union(box((5, 17, 1.4), (5.5, 6, h/2 - .7)))


def build(c=None):
    """List of (name, group, colour, solid in aircraft coordinates)."""
    c = c or load(); comp, _, _ = layout(c); g = c["geometry"]; w, h, v = g["wing"], g["htail"], g["vtail"]; cg_ = comp["payload"][1][0]; nc, no, Lc, Lo = sizes(c); P = []
    add = lambda n, grp, col, s: P.append((n, grp, COL[col], s)); R = lambda n: cq.importers.importStep(str(ROOT / f"cad/step/{n}.step")); S = [R(f"fuselage_{n}") for n in ("front", "mid", "rear")]
    for n, s in zip(("Front fuselage", "Middle fuselage", "Rear fuselage"), S): add(n, "fuselage", "fus", s)
    for n, t in (("battery_hatch", "Battery hatch"), ("avionics_cover", "Avionics cover"), ("camera_cover", "Camera cover")): add(t, "covers", "cover", R(n))
    for k in SKIDS:
        for s, t in ((-1, "left"), (1, "right")): add(f"Belly skid, {k} {t}", "fuselage", "print", skid(k).translate((SKIDS[k][0], s * 37, -47.5)))
    # ---- wing. Built flat along y from the root, bent up at the dihedral break, then set to its incidence on the saddle
    ch = w["chord"] * 1000; p = airfoil(w["airfoil"], ch); u, l = camber_z(p, .3 * ch); zs = (u + l) / 2; flat = w["flat_span"] * 500; di = w["dihedral_deg"]; so, si = c["structure"]["spar_od"] * 500, c["structure"]["spar_id"] * 500
    seat = lambda s: ry(s, w["incidence_deg"]).translate((w["x_le"] * 1000, 0, w["z"] * 1000 + 6))
    out = lambda s: s.translate((0, -flat, -zs)).rotate((0, 0, 0), (1, 0, 0), di).translate((0, flat, zs))      # hinge line through the spar centre
    side = lambda s, k: s if k > 0 else s.mirror("XZ")
    add("Centre wing, bolted", "wing", "wing", seat(R("wing_centre_bolted").translate((0, -Lc/2, 0)))); seg = R("wing_centre_segment")
    for k, t in ((1, "right"), (-1, "left")): add(f"Centre wing, {t}", "wing", "wing", seat(side(seg.translate((0, Lc/2, 0)), k)))
    plain, serv, ail, root = R("wing_outer_main"), R("wing_outer_servo"), R("aileron_segment"), R("wing_outer_root_right"); a, b, y0, y1 = POCKET; zp = min(camber_z(p, x)[1] for x in np.linspace(a, b, 30)); hb = horn(); hx = ch * (1 - w["aileron_chord_frac"])
    sv = rx(servo_body(c), -90)                       # lies on its side, shaft towards the wingtip, arm down through the cover
    for k, t in ((1, "right"), (-1, "left")):
        for i in range(no):
            y = flat + i * Lo; add(f"Outer wing {i + 1}, {t}", "wing", "wing", seat(side(out((root if i == 0 else serv if i == 1 else plain).translate((0, y, 0))), k))); add(f"Aileron {i + 1}, {t}", "ailerons", "aileron", seat(side(out(ail.translate((0, y, 0))), k)))
        ys = flat + Lo; add(f"Aileron servo, {t}", "controls", "servo", seat(side(out(sv.translate(((a + b)/2, ys + (y0 + y1)/2 - 1, zp + 5.85))), k)))
        add(f"Aileron servo cover, {t}", "covers", "cover", seat(side(out(servo_cover().translate(((a + b)/2, ys + (y0 + y1)/2, zp - .8))), k)))
        zh = camber_z(p, hx + 12)[1]; add(f"Aileron horn, {t}", "controls", "print", seat(side(out(rx(hb, 180).translate((hx + 1, ys + (y0 + y1)/2 + 9.5, zh))), k)))
        ya = (y0 + y1)/2 + 9.5; A, B = ((a + b)/2 + 5.5, ys + ya, zp - 6), (hx + 1, ys + ya, zh - 11); add(f"Aileron pushrod, {t}", "controls", "metal", seat(side(out(rod(A, B, .8)), k)))
        tube = cyl("XZ", 0, so, -(w["span"]*500 - flat - 1)).cut(cyl("XZ", 0, si, -(w["span"]*500 - flat - 1))); add(f"Outer wing spar, {t}", "structure", "carbon", seat(side(out(tube.translate((.3 * ch, flat + 1, zs))), k)))
        jl = 60; J = cyl("XZ", 0, si - .1, -jl); add(f"Dihedral joiner, {t}", "structure", "metal", seat(side(J.translate((.3*ch, flat - jl, zs)).union(out(J.translate((.3*ch, flat, zs)))), k)))
    add("Centre wing spar", "structure", "carbon", seat(cyl("XZ", -flat, so, 2*flat).cut(cyl("XZ", -flat, si, 2*flat)).translate((.3 * ch, 0, zs))))
    for i, (x, y) in enumerate(BOLTS): add(f"Wing bolt {i + 1}", "structure", "metal", cyl("XY", 38, 1.5, 34 if x < 300 else 22, (x, y, 0)))
    # ---- tail
    inc = lambda s: ry(s, h["incidence_deg"]).translate((TAIL_X, 0, 0)); hs, hc, vh, vc = h["span"]*1000, h["chord"]*1000, v["height"]*1000, v["chord"]*1000
    tp = sheet(hs, hc, 6, .35).translate((h["x_le"]*1000 + hc/2 - TAIL_X, 0, 12)); fin = rx(sheet(vh, vc, 6, .40, 16), 90).translate((v["x_le"]*1000 + vc/2 - TAIL_X, 0, vh/2 + 16.2))
    for s, n1, n2, xh in ((tp, "Tailplane", "Elevator", h["x_le"]*1000 + hc*.65 - TAIL_X), (fin, "Fin", "Rudder", v["x_le"]*1000 + vc*.60 - TAIL_X)):
        big = lambda x0, x1: box((x1 - x0, 900, 900), ((x0 + x1)/2, 0, 0)); add(n1, "tail", "tail", inc(s.intersect(big(-300, xh)))); add(n2, "tail", "move", inc(s.intersect(big(xh, 300))))
    add("Tail boom", "structure", "carbon", cyl("YZ", 440, 6, g["boom"]["x_end"]*1000 - 440).cut(cyl("YZ", 440, 5, 700))); add("Tail mount", "tail", "print", tail_mount(c).translate((TAIL_X, 0, 0))); add("Fin bracket", "tail", "print", inc(fin_bracket().translate((0, 0, 15))))
    add("Elevator horn", "controls", "print", inc(rx(horn(), 180).translate((1128 - TAIL_X, 16, 9)))); add("Rudder horn", "controls", "print", rx(horn(), 90).translate((1120, -3, 40)))
    for n in ROD: add(f"{n.capitalize()} pushrod", "controls", "carbon", rod(*ROD[n], 1))
    for i, x in enumerate(GUIDES): add(f"Pushrod guide {i + 1}", "controls", "print", rod_guide(c, x).translate((x, 0, 0)))
    ts = c["components"]["servo"]["size"]
    for s, n in ((1, "Elevator servo"), (-1, "Rudder servo")): add(n, "controls", "servo", on_wall((ts[0], ts[2] - 6, ts[1]), -(ts[2] - 6)/2 + 1, s).union(on_wall((32, 1.6, ts[1]), .8, s)).union(on_wall((5, 5, 14), 3.5, s)))
    # ---- power
    m = c["components"]["motor"]["size"]; add("Motor plate", "power", "print", motor_mount().translate((-4, 0, 0))); add("Motor", "power", "motor", cyl("YZ", -4 - m[0], m[1]/2, m[0] - 1).faces("<X").edges().fillet(2.5).union(cyl("YZ", -5, 8, 1)).union(cyl("YZ", -42, 1.6, 5)))
    xp = c["components"]["propeller"]["x"]; add("Propeller hub", "power", "metal", cyl("YZ", xp - 5, 9, 10).union(box((9, 42, 9), (xp, 0, 0))).union(cyl("YZ", xp - 13, 4.5, 8)))
    for s, t in ((1, "right"), (-1, "left")): add(f"Propeller blade, {t}", "power", "prop", blade(c, s).translate((xp, 0, 0)))
    name = dict(battery_single=("Battery", "battery"), esc=("Speed controller", "board"), flight_controller=("Flight controller", "board"), usb_extender=("USB board", "board"), receiver=("Radio receiver", "board"))
    for n, (t, col) in name.items(): add(t, "electronics", col, box(*comp[n]))
    d, q = comp["battery_single"]; add("Battery foam", "electronics", "foam", box((d[0], d[1], BATTERY_FOAM), (q[0], 0, DECK_TOP + BATTERY_FOAM/2)))
    d, q = comp["camera"]; add("Camera", "electronics", "camera", box((d[0], d[1], d[2] - 2), (q[0], 0, q[2] + 1)).edges("|Z").fillet(4).union(cyl("XY", q[2] - d[2]/2, 9, 3, (q[0], 0, 0))))
    d = c["components"]["gps"]["size"]; add("GPS and compass", "electronics", "board", ry(box(d, (0, 0, 0)), math.degrees(math.atan(47.5*.4/120))).translate((c["components"]["gps"]["x"], 0, 47.5*scale_at(c["components"]["gps"]["x"], 600) + d[2]/2 + 1.6)))
    # ---- payload
    add("Payload, 100 g", "payload", "payload", box(*comp["payload"])); add("Release mechanism", "payload", "print", release().translate((cg_, 0, -7.6))); add("Release servo", "payload", "servo", box(*comp["release_servo"]))
    add("Release pin", "payload", "metal", cyl("YZ", cg_ - 32, 1.5, 42, (0, 0, PIN_Z))); add("Safety pin: remove before flight", "payload", "aileron", cyl("XZ", -60, 1.5, 120, (cg_, 0, SAFETY_Z)))
    return P


def rod(a, b, r): return cq.Workplane(cq.Plane(origin=a, normal=tuple(j - i for i, j in zip(a, b)))).circle(r).extrude(math.dist(a, b))
def bbox(s): b = [x.BoundingBox() for x in s.solids().vals()]; return [min(getattr(q, k) for q in b) for k in ("xmin", "ymin", "zmin")] + [max(getattr(q, k) for q in b) for k in ("xmax", "ymax", "zmax")]


def clashes(P):
    """Volume shared by every pair of parts whose boxes touch."""
    B = [bbox(s) for *_, s in P]; o = {}
    for i in range(len(P)):
        for j in range(i + 1, len(P)):
            if all(min(B[i][k+3], B[j][k+3]) - max(B[i][k], B[j][k]) > .05 for k in range(3)):
                q = vol(P[i][3].intersect(P[j][3]))
                if q > .5: o[f"{P[i][0]} / {P[j][0]}"] = round(q, 1)
    return o


def mesh(s, tol=.25, ang=.35):
    V, T, n = [], [], 0
    for x in s.solids().vals():
        v, t = x.tessellate(tol, ang); V += [(q.x, q.y, q.z) for q in v]; T += [(a + n, b + n, d + n) for a, b, d in t]; n += len(v)
    V, T = np.array(V), np.array(T); a, b, d = (V[T[:, k]] for k in range(3))
    return V, T if np.einsum('ij,ij->i', a, np.cross(b, d)).sum() > 0 else T[:, ::-1]      # mirrored parts come out inside out


def main():
    import time; t = time.time(); c = load(); P = build(c); print(len(P), "parts", round(time.time() - t, 1), "s"); k = clashes(P); print("clashes", json.dumps(k, indent=1), round(time.time() - t, 1), "s")
    B = np.array([bbox(s) for *_, s in P]); lo, hi = B[:, :3].min(0), B[:, 3:].max(0); size = (hi - lo).round(1).tolist(); print("overall size mm", size)
    asm = cq.Assembly(name="ornithopter_1")
    for n, grp, col, s in P: asm.add(s, name=n.replace("/", "-"), color=cq.Color(*[int(col[i:i+2], 16)/255 for i in (1, 3, 5)]))
    asm.export(str(ROOT / "cad/step/aircraft_assembly.step")); print("step", round(time.time() - t, 1), "s"); out = []
    for n, grp, col, s in P:
        V, T = mesh(s); q = np.round((V - lo) / (hi - lo) * 65535).astype("<u2"); out.append(dict(name=n, group=grp, color=col, n=len(V), v=base64.b64encode(q.tobytes()).decode(), t=base64.b64encode(T.astype("<u4" if len(V) > 65535 else "<u2").tobytes()).decode()))
    (ROOT / "cad/assembly/mesh.js").write_text("window.MESH = " + json.dumps(dict(lo=lo.tolist(), hi=hi.tolist(), parts=out), indent=0) + ";\n")
    (ROOT / "results/assembly.json").write_text(json.dumps(dict(parts=len(P), names=[x[0] for x in P], size_mm=size, clash_mm3=k), indent=1)); print("triangles", sum(len(base64.b64decode(x["t"])) // (6 if x["n"] <= 65535 else 12) for x in out), "mesh MB", round((ROOT / "cad/assembly/mesh.js").stat().st_size / 1e6, 2), round(time.time() - t, 1), "s")
    if "--no-picture" in sys.argv: return
    from render import shot, plt; F = [(s, tuple(int(col[i:i+2], 16)/255 for i in (1, 3, 5)), 1) for _, _, col, s in P]
    ims = [("", shot(F, (-7, -8, 5), size=(1800, 1000), zoom=1.5)), ("Below", shot(F, (-6, 8, -7), size=(1100, 620), zoom=1.45)), ("Side", shot(F, (0, -10, .8), size=(1100, 620), zoom=1.5))]
    f = plt.figure(figsize=(13, 11)); gs = f.add_gridspec(2, 2, height_ratios=(1.9, 1))
    for a, (t_, im) in zip((f.add_subplot(gs[0, :]), f.add_subplot(gs[1, 0]), f.add_subplot(gs[1, 1])), ims): a.imshow(im); a.axis("off"); a.set_title(t_)
    f.tight_layout(); f.savefig(ROOT / "docs/figures/aircraft.png", dpi=110); print("done", round(time.time() - t, 1), "s")


if __name__ == "__main__": main()
