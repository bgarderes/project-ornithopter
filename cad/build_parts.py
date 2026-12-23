"""Parametric airframe parts from config/aircraft.yaml.
python cad/build_parts.py -> cad/step/*.step (SolidWorks), cad/stl/*.stl (slicer), results/cad.json
Units: mm. x aft from the nose, y right, z up from the fuselage centreline."""
import multiprocessing as mp, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "analysis"))
from model import *
import cadquery as cq

BED = (220, 220, 250)
FOAM_PLA, PETG, FOAM_SHEET = 0.62e-3, 1.27e-3, 0.075e-3       # g/mm3: foaming PLA as printed (assumption), PETG, foam sheet
SKIN, RIB, FUS_WALL, FIT = 0.6, 0.8, 1.0, 0.25                          # wing skin, fuselage wall, radial clearance on tubes
PROFILE = [(0, .35), (.12, .93), (.3, 1), (.65, 1), (.85, .6), (1, .15)]   # same stations as the aero model


def airfoil(name, chord, n=50):
    import aerosandbox as asb
    p = asb.Airfoil(name).repanel(n).coordinates
    p = np.array(p) / 1.0; p[:, 0] -= p[:, 0].min(); p = p / p[:, 0].max() * chord
    return p


def camber_z(p, x):
    i = int(np.argmin(p[:, 0])); up, lo = p[:i+1][::-1], p[i:]
    return (np.interp(x, up[:, 0], up[:, 1]), np.interp(x, lo[:, 0], lo[:, 1]))


def foil_solid(p, length):
    """Extruded along +y. Blunt 0.8 mm trailing edge so it prints."""
    q = [tuple(v) for v in p]; te = (q[0][0], (q[0][1] + q[-1][1]) / 2)
    pts = [(te[0], te[1] + .4)] + q[1:-1] + [(te[0], te[1] - .4)]
    return cq.Workplane("XZ").polyline(pts).close().extrude(-length)


BOLTS = [(214, 35), (214, -35), (360, 35), (360, -35)]       # wing bolts, fuselage x and y
POCKET = (69, 105, 74.5, 100.5)                               # aileron servo pocket in the outer segment: chord x0, x1, span y0, y1. Shaft points along the span so the arm swings fore and aft; centred, so left and right are the same print


def wing_segment(c, length, part="full", bolted=False, servo=False, mitre=0):
    """Hollow segment with spar tube, two end ribs and one web. part: full | main | aileron.
    bolted: sits on the fuselage. servo: has the aileron servo pocket. mitre: root end cut at this angle (deg) to meet the centre wing at the dihedral bend; y = 0 is then the bend at the spar."""
    if mitre: length += 3
    w, s = c["geometry"]["wing"], c["structure"]; ch = w["chord"] * 1000; p = airfoil(w["airfoil"], ch)
    outer = foil_solid(p, length); hinge = ch * (1 - w["aileron_chord_frac"]); xs = .30 * ch; u, l = camber_z(p, xs); zs = (u + l) / 2
    # inner cavity: airfoil offset inward by the skin thickness
    u_, l_ = [], []
    for x in np.linspace(.02 * ch, .955 * ch, 40):
        a, b = camber_z(p, x); 
        if a - b > 2 * SKIN + .3: u_.append((x, a - SKIN)); l_.append((x, b + SKIN))
    cav = cq.Workplane("XZ").polyline(u_ + l_[::-1]).close().extrude(-length)
    ribs = cq.Workplane("XY")
    keep = None
    for y in ((0, length/2 - 35, length/2 + 35, length) if bolted else (0, length / 2, length)):
        t = RIB; y0 = min(max(y - t / 2, 0), length - t)
        r = cq.Workplane("XY").box(ch, t, 60, centered=(False, False, True)).translate((0, y0, 0)); keep = r if keep is None else keep.union(r)
    if mitre: keep = keep.union(box((ch, RIB, 80), (ch/2, RIB/2, 0)).rotate((0, 0, 0), (1, 0, 0), -mitre).translate((0, 3, zs)))      # closing rib follows the cut
    web = cq.Workplane("XY").box(0.6, length, 60, centered=(True, False, True)).translate((xs, 0, 0))
    hw = cq.Workplane("XY").box(2.0, length, 60, centered=(True, False, True)).translate((hinge, 0, 0))
    keep = keep.union(web).union(hw)
    if bolted:
        for x, y in BOLTS: keep = keep.union(cq.Workplane("XY").center(x - w["x_le"]*1000, length/2 + y).circle(4.5).extrude(60, both=True))
    if servo:
        a, b, y0, y1 = POCKET
        for d, q in (((b - a + 2, .8, 60), ((a + b)/2, y0 - .4, 0)), ((b - a + 2, .8, 60), ((a + b)/2, y1 + .4, 0)), ((.8, y1 - y0, 60), (a - .4, (y0 + y1)/2, 0)), ((.8, y1 - y0, 60), (b + .4, (y0 + y1)/2, 0))): keep = keep.union(box(d, q))
    R = s["spar_od"] * 500 + FIT; cyl = lambda rad: cq.Workplane("XZ").center(xs, zs).circle(rad).extrude(-length)
    solid = outer.cut(cav.cut(keep.intersect(outer))).union(cyl(R + 0.7).intersect(outer)).cut(cyl(R))
    # 3 mm lightening / wiring holes through ribs
    for x, rr in ((.13 * ch, 3.0), (.50 * ch, 4.5), (.64 * ch, 3.0)):
        a, b = camber_z(p, x); solid = solid.cut(cq.Workplane("XZ").center(x, (a + b) / 2).circle(rr).extrude(-length))
    if bolted:
        for x, y in BOLTS: solid = solid.cut(cq.Workplane("XY").center(x - w["x_le"]*1000, length/2 + y).circle(2.0).extrude(60, both=True))
        for y in (-16, 16): solid = solid.cut(box((14, 18, 20), (100, length/2 + y, -10 + camber_z(p, 100)[1] + 3)))      # aileron and pitot wires drop into the fuselage
    if servo:
        a, b, y0, y1 = POCKET; solid = solid.cut(box((b - a, y1 - y0, 20), ((a + b)/2, (y0 + y1)/2, -10 + camber_z(p, a)[1] + 3))).cut(box((b - a, y1 - y0, 60), ((a + b)/2, (y0 + y1)/2, 0)).intersect(cav))      # opening in the skin, then the middle rib
    if mitre: solid = solid.intersect(box((400, 400, 200), (100, 200, 0)).rotate((0, 0, 0), (1, 0, 0), -mitre).translate((0, 3, zs))).translate((0, -3, 0)); length -= 3
    if part == "main": solid = solid.intersect(cq.Workplane("XY").box(hinge + .5, length + 3, 80, centered=(False, False, True)).translate((0, -3 if mitre else 0, 0)))
    if part == "aileron": solid = solid.intersect(cq.Workplane("XY").box(ch, length - 1, 80, centered=(False, False, True)).translate((hinge + 1.0, .5, 0)))
    return solid


def scale_at(x, L): return float(np.interp(x / L, *zip(*PROFILE)))


def fuselage_outer(c, inset=0.0, x0=0.0, x1=None):
    f = c["geometry"]["fuselage"]; L, W, H = (f[k] * 1000 for k in ("length", "width", "height")); x1 = L if x1 is None else x1
    xs = sorted({x0, x1, *[a * L for a, _ in PROFILE if x0 < a * L < x1]}); out = None
    for a, b in zip(xs, xs[1:]):
        w = cq.Workplane("YZ").workplane(offset=a)
        for i, x in enumerate((a, b)):
            k = scale_at(x, L); ww, hh = max(W * k - 2 * inset, 2), max(H * k - 2 * inset, 2)
            if i: w = w.workplane(offset=b - a)
            w = w.rect(ww, hh)
        s = w.loft(ruled=True, combine=True); out = s if out is None else out.union(s)
    return out


DECK_TOP, DECK_BOTTOM, BATTERY_FOAM = -4.2, -5.8, 5.0


def layout(c):
    """Component envelopes (dx, dy, dz) with centres. Sizes come from `components` in aircraft.yaml; battery centres from the balance calculation."""
    npx = json.loads((ROOT / "results/summary.json").read_text())["neutral_point"]["x_np"]; b1 = balance(c, npx); b0 = balance(variant(c, mass__target_static_margin=c["mass"]["target_static_margin"] + .05), npx)
    dbl = variant(c, battery__mass=2*c["battery"]["mass"], mass__target_static_margin=0.15); b2 = balance(dbl, npx); cg_ = b1["x_cg"] * 1000
    K = c["components"]; size = lambda n: tuple(K[n]["size"]); B = size("battery"); sv = K["servo"]["size"]; zb = DECK_TOP + BATTERY_FOAM + B[2]/2
    comp = dict(battery_first_flight=(B, (b0["x_batt"]*1000, 0, zb)), battery_single=(B, (b1["x_batt"]*1000, 0, zb)), battery_double=((2*B[0], B[1], B[2]), (b2["x_batt"]*1000, 0, zb)),
                payload=((60, 60, 23), (cg_, 0, -34)), release=((50, 24, 16.4), (cg_, 0, -14.3)), release_servo=((sv[1], sv[0], sv[2]), (cg_ - 41, -17.5, -20 - sv[2]/2)))
    under = lambda n: DECK_BOTTOM - 1 - size(n)[2]/2                         # 1 mm tape or foam against the deck
    for n, z in dict(flight_controller=under("flight_controller"), usb_extender=-35, esc=under("esc"), camera=-46 + size("camera")[2]/2, remote_id=-26, receiver=-6.5, airspeed_board=DECK_TOP + 1 + size("airspeed_board")[2]/2).items():
        comp[n] = (size(n), (K[n]["x"], 0, z))
    return comp, b1, b2


def box(d, p): return cq.Workplane("XY").box(*d).translate(p)
def hole_z(x, y, d, z0, z1): return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(d/2).extrude(z1 - z0)


def boss(x, y_in, side, z0, z1, half):
    """Screw boss grown from the side wall. The nose-side face slopes 45 degrees so it prints standing on end without support."""
    yw = 42.5; return cq.Workplane("XY").workplane(offset=z0).polyline([(x - half, side*y_in), (x + half, side*y_in), (x + half, side*yw), (x - half - (yw - y_in), side*yw)]).close().extrude(z1 - z0)


# removable covers: opening and cover (x0, x1, half width), screw positions (x, |y|)
COVERS = {"battery_hatch": dict(top=True, opening=(78, 166, 28), cover=(73, 172, 38.5), screws=[(160, 35)]),
          "avionics_cover": dict(top=False, opening=(187, 248, 28), cover=(181, 254, 41), screws=[(201, 36.5), (243, 36.5)]),
          "camera_cover": dict(top=False, opening=(327, 367, 31), cover=(321.5, 374, 41), screws=[(335, 36.5), (366, 36.5)])}
SERVO_X, SERVO_TILT = 462, math.degrees(math.atan(.4 * 42.5 / 120))              # tail servos sit flush on the tapering side walls


def on_wall(d, off, side):
    """Box centred on the tail servo station, tilted to the wall. off = distance outward from the skin."""
    k = scale_at(SERVO_X, 600) * 42.5; a = -SERVO_TILT * side
    return cq.Workplane("XY").box(*d).translate((0, side * off, 0)).rotate((0, 0, 0), (0, 0, 1), a).translate((SERVO_X, side * k, 0))


def joint_tabs(c, x, depth=2.6):
    """Corner tabs inside the skin that align and glue the fuselage sections."""
    end = lambda a, b, ins: fuselage_outer(c, ins, a, b).cut(fuselage_outer(c, depth, a - .01, b + .01))
    ring = end(x - 7, x, FUS_WALL - .1).union(end(x - .01, x + 9, FUS_WALL + .2)); keep = None
    for sy in (-1, 1):
        for sz in (-1, 1):
            b = box((40, 14, 14), (x, sy * 38, sz * 43)); keep = b if keep is None else keep.union(b)
    return ring.intersect(keep)


def wing_cutter(c, dz=0.0):
    """The wing section and everything above it."""
    w = c["geometry"]["wing"]; ch = w["chord"]*1000; p = airfoil(w["airfoil"], ch); xs = np.linspace(0, ch, 60)
    pts = [(float(x), float(camber_z(p, x)[1] - .4*(x > ch - 1))) for x in xs]; g = cq.Workplane("XZ").polyline(pts + [(ch, 45), (0, 45)]).close().extrude(-120)
    return g.translate((0, -60, 0)).rotate((0, 0, 0), (0, 1, 0), w["incidence_deg"]).translate((w["x_le"]*1000, 0, w["z"]*1000 + 6 + dz))


def fuselage(c, comp):
    f = c["geometry"]["fuselage"]; L, H, W = (f[k] * 1000 for k in ("length", "height", "width")); cg_ = comp["payload"][1][0]; outer = fuselage_outer(c); x0w = c["geometry"]["wing"]["x_le"] * 1000
    body = outer.cut(fuselage_outer(c, FUS_WALL, 1.5, L - 1.5))
    # nose block takes the motor plate screws
    body = body.union(outer.intersect(box((9, 100, 100), (4.5, 0, 0))).cut(box((6.1, 100, 14), (6, 0, 0)).union(box((6.1, 13, 100), (6, 0, 0))).intersect(fuselage_outer(c, 1.6))))
    # deck: battery above, avionics below. Holes avoid the glued flight controller and release
    deck = box((280, W, 1.6), (210, 0, -5.0)).intersect(outer)
    pts = [(x, y) for x in (84, 118, 152, 171, 243, 324, 341) for y in (-12, 12)]
    deck = deck.cut(cq.Workplane("XY").pushPoints(pts).circle(8).extrude(20, both=True))
    for x in (101, 135, 162, 200, 250): 
        for y in (-27, 27): deck = deck.cut(box((22, 3.2, 10), (x, y, -5)))                         # battery strap slots
    body = body.union(deck)
    # two webs carry the battery's landing load from the deck to the floor. The front edge slopes 45 degrees so it prints without support
    web = cq.Workplane("XZ").polyline([(76, -5.5), (116.8, -46.8), (185, -46.8), (185, -20), (236, -20), (236, -5.5)]).close().extrude(.6, both=True)
    for s in (-1, 1): body = body.union(web.translate((0, s*20, 0)).intersect(outer))
    # payload bay frames: locate the payload fore and aft
    for x in (cg_ - 32.5, cg_ + 32.5):
        fr = box((1.2, W, H/2 - 5), (x, 0, -H/4 - 2.5)).intersect(outer).cut(box((4, 20 if x < cg_ else 44, 40), (x, 12 if x < cg_ else 0, -45))); body = body.union(fr)      # front frame keeps the servo rails
    # wing saddle: two rails, front bar and a pan under the trailing edge
    for s in (-1, 1): body = body.union(box((190, 2.4, 16), (x0w + 100, s * 34.2, 53)))
    body = body.union(box((2.4, 70.8, 16), (x0w + 6.2, 0, 53))); up = wing_cutter(c, -.4)      # 0.4 mm for foam tape
    pan = wing_cutter(c, -1.6).intersect(box((42, W, 14), (374.5, 0, 44))); body = body.union(pan)
    for x, y in BOLTS: body = body.union(boss(x, 30.5, math.copysign(1, y), 35, 60, 4.5).intersect(box((60, 83, 60), (x, 0, 50))))
    body = body.cut(up)
    # screw bosses for the covers
    for n, k in COVERS.items():
        for x, y in k["screws"]:
            for s in (-1, 1): body = body.union((boss(x, 30.5, s, 34, 47.5, 4.5) if k["top"] else boss(x, 33, s, -47.5, -39, 3.6)).intersect(outer))
    # release servo rails on the front payload frame
    sx, sy, sz = comp["release_servo"][1]; zt = sz - comp["release_servo"][0][2]/2 + 16; xf = cg_ - 33.1
    for y in (sy - 14.6, sy + 14.6): body = body.union(box((xf - (sx - 5), 5, 8), ((xf + sx - 5)/2, y, zt - 4)))
    # tail boom socket on four diagonal fins that grow from the walls at 45 degrees
    R = c["geometry"]["boom"]["od"] * 500 + FIT; ang = math.degrees(math.atan2(H, W)); fins = None
    for a in (ang, -ang):
        k = box((L - 397, 150, .8), ((L + 397)/2, 0, 0)).rotate((0, 0, 0), (1, 0, 0), a); fins = k if fins is None else fins.union(k)
    cone = cq.Workplane("YZ").workplane(offset=390).circle(75).workplane(offset=52).circle(6).loft(); body = body.union(fins.intersect(outer).cut(cone).cut(box((20, 200, 200), (397, 0, 0))))
    body = body.union(cq.Workplane("YZ").workplane(offset=440).circle(R + 1.6).extrude(L - 440).intersect(outer)).cut(cq.Workplane("YZ").workplane(offset=430).circle(R).extrude(L))
    for s in (-1, 1): body = body.union(on_wall((38, 3, 17), -1.5, s).intersect(outer))                # tail servo pads
    # ------------------------------------------------ cuts
    for n, k in COVERS.items():
        a, b, h = k["opening"]; body = body.cut(box((b - a, 2*h, 20), ((a + b)/2, 0, (43 if k["top"] else -47.5) + (4 if k["top"] else 0))))
        for x, y in k["screws"]:
            for s in (-1, 1):
                if k["top"]: body = body.cut(hole_z(x, s*y, 3.4, 30, 60)).cut(box((5.8, 9, 2.8), (x, s*(y - 1.6), 40)))
                else: body = body.cut(hole_z(x, s*y, 2.1, -60, -37))
    body = body.cut(box((156, 54, 30), (280, 0, 59)))                                             # wing-off access
    for x, y in BOLTS:
        s = math.copysign(1, y); zn = 39.8; body = body.cut(hole_z(x, y, 3.4, 30, 70)).cut(box((5.8, 9, 2.8), (x, s*(35 - 1.6), zn)))   # captive M3 nuts, pushed in from the centre
    body = body.cut(box((63.8, 64, 20), (cg_, 0, -H/2)))                                         # payload opening, closed by the payload itself
    body = body.cut(cq.Workplane("XZ").center(cg_, SAFETY_Z).circle(1.75).extrude(100, both=True))    # remove-before-flight pin, wall to wall
    body = body.cut(box((60, 14, 8), (cg_ - 35, 0, PIN_Z)).intersect(box((8, 40, 40), (cg_ - 32.5, 0, PIN_Z))))      # release pin through the frame
    for y in (sy - 14, sy + 14): body = body.cut(cq.Workplane("XY").workplane(offset=zt - 9).center(sx, y).slot2D(2.6, 1.6, 90).extrude(10))      # slots: the maker gives no hole spacing
    for s in (-1, 1):
        body = body.cut(on_wall((c["components"]["servo"]["size"][0] + .6, 40, c["components"]["servo"]["size"][1] + .6), 0, s).cut(box((400, 32, 60), (462, 0, 0))))
        for x in (-14, 14): body = body.cut(cq.Workplane("XZ").center(x, 0).slot2D(2.6, 1.6).extrude(6, both=True).rotate((0, 0, 0), (0, 0, 1), -SERVO_TILT*s).translate((SERVO_X, s * scale_at(SERVO_X, 600) * 42.5, 0)))
        body = body.cut(box((22, 30, 6), (42, s * 30, -14)))                                       # cooling air in
        body = body.cut(box((26, 9, 30), (425, s * 12, -45)))                                       # cooling air out, GPS drain
    body = body.cut(hole_z(412, 0, 9, 30, 60)).cut(box((13, 16, 20), (18.5, 0, -24)))                  # GPS cable, motor wires
    body = body.cut(cq.Workplane("YZ").workplane(offset=-5).circle(5).extrude(20))
    for y, z in MOTOR_SCREWS: body = body.cut(cq.Workplane("YZ").workplane(offset=-5).center(y, z).circle(1.05).extrude(20))
    return body


PIN_Z, SAFETY_Z = -16.9, -20.8            # release pin and safety pin heights
MOTOR_SCREWS = [(sy * 11.6, sz * 13.4) for sy in (-1, 1) for sz in (-1, 1)]


SKIDS = {"front": (90, 176), "mid": (258, 318), "rear": (377, 395)}      # x range of the belly skids, between the covers


def skid(n):
    """Glued under the belly at y = +-37: keeps the camera lens, covers and payload bay off the ground. Replace when worn."""
    a, b = SKIDS[n]; L = b - a; return cq.Workplane("XZ").polyline([(0, 0), (L, 0), (L - 3, -5), (5, -5)]).close().extrude(2.5, both=True)


def cover(c, name):
    """1 mm cover on the outside of the skin. The battery hatch hooks under the skin at the front."""
    k = COVERS[name]; a, b, h = k["cover"]; o0, o1, oh = k["opening"]; s = 1 if k["top"] else -1
    zone = lambda x0, x1, hw: box((x1 - x0, 2*hw, 40), ((x0 + x1)/2, 0, s * 50))
    p = fuselage_outer(c, -1.0, a, b).cut(fuselage_outer(c, 0, a - .01, b + .01)).intersect(zone(a, b, h))
    if k["top"]:
        lay = lambda i, j, x0, x1: fuselage_outer(c, i, x0, x1).cut(fuselage_outer(c, j, x0 - .01, x1 + .01)).intersect(zone(x0, x1, 24))
        p = p.union(lay(-.5, 2.9, 78.4, 80.4)).union(lay(1.6, 2.9, 73.5, 80.4))
    for x, y in k["screws"]:
        for t in (-1, 1): p = p.cut(hole_z(x, t*y, 3.4 if k["top"] else 2.8, -60, 60))
    if name == "camera_cover": p = p.cut(box((34, 34, 40), (347, 0, -50)))
    return p


def cos45(i): return (math.cos(math.pi/4 + i*math.pi/2), math.sin(math.pi/4 + i*math.pi/2))


def cut_x(s, a, b): return s.intersect(box((b - a, 400, 400), ((a + b) / 2, 0, 0)))


def sections(c, fus):
    """Three printable sections, with glue tabs on the front and middle ones."""
    return cut_x(fus, 0, 178).union(joint_tabs(c, 178)), cut_x(fus, 178, 396).union(joint_tabs(c, 396, 4.0).cut(wing_cutter(c, -.4))), cut_x(fus, 396, 600)


TAIL_X, TAIL_BOLTS = 1086, [(x, y) for x in (-22, 22) for y in (-12, 12)]


def tail_mount(c):
    """Sleeve glued to the boom with a tilted plate for the tailplane. Four M3 nylon bolts."""
    h = c["geometry"]["htail"]; R = c["geometry"]["boom"]["od"] * 500 + FIT; n = 60
    s = cq.Workplane("YZ").workplane(offset=-n/2).circle(R + 1.8).extrude(n)
    s = s.union(box((n, 32, 1.8), (0, 0, 8.1)).rotate((0, 0, 0), (0, 1, 0), h["incidence_deg"])).union(box((n, 5, 3), (0, 0, 7)).cut(box((n*2, 40, 10), (0, 0, 13.5)).rotate((0, 0, 0), (0, 1, 0), h["incidence_deg"])))
    s = s.cut(cq.Workplane("YZ").workplane(offset=-n).circle(R).extrude(2 * n))
    for x, y in TAIL_BOLTS: s = s.cut(hole_z(x, y, 3.3, -20, 40))
    return s


def fin_bracket():
    """Bolts down with the tailplane; the 6 mm fin is glued between the cheeks."""
    p = box((60, 32, 1.2), (0, 0, .6))
    for s in (-1, 1): p = p.union(box((60, 1.2, 10), (0, s * 3.7, 5)))
    for x, y in TAIL_BOLTS: p = p.cut(hole_z(x, y, 3.3, -5, 20))
    return p


def horn():
    """Control horn for all surfaces. Pushrod holes 8, 11 and 14 mm above the surface; the hole line sits over the hinge."""
    p = box((22, 10, 1.2), (11, 0, .6)).union(cq.Workplane("XZ").polyline([(0, 0), (18, 0), (4, 16), (-4, 16), (-4, 7)]).close().extrude(.8, both=True))
    for z in (8, 11, 14): p = p.cut(cq.Workplane("XZ").center(0, z).circle(.65).extrude(5, both=True))
    return p


def horn_backplate(): return box((22, 10, 1.0), (11, 0, .5))


ROD = {"elevator": ((462, 43, -10), (1128, 16, -3)), "rudder": ((462, -43, 10), (1120, -14, 40))}     # servo arm to horn, straight 2 mm carbon rods
GUIDES = (683, 904)


def rod_at(n, x): a, b = ROD[n]; t = (x - a[0]) / (b[0] - a[0]); return a[1] + t*(b[1] - a[1]), a[2] + t*(b[2] - a[2])


def rod_guide(c, x):
    """Holds both pushrods at a third of the boom so they cannot buckle."""
    R = c["geometry"]["boom"]["od"] * 500 + .1; g = lambda: cq.Workplane("YZ"); p = g().circle(R + 1.4).extrude(3)
    for n in ROD:
        y, z = rod_at(n, x); d = math.hypot(y, z); p = p.union(box((3, d, 2.4), (1.5, d/2, 0)).rotate((0, 0, 0), (1, 0, 0), math.degrees(math.atan2(z, y)))).union(g().center(y, z).circle(2.6).extrude(3))
    p = p.cut(g().circle(R).extrude(3))
    for n in ROD: p = p.cut(g().center(*rod_at(n, x)).circle(1.3).extrude(3))
    return p


def servo_cover():
    """Taped over the aileron servo pocket. The slot clears the servo arm."""
    return box((46, 38, .8), (0, 0, .4)).cut(box((26, 7, 5), (0, 9.5, 0)))


def motor_mount():
    """Bolt the motor to this plate first (slots take any M3 pattern from 15.5 to 19.5 mm, from behind), then screw the plate to the nose beside the motor."""
    g = lambda: cq.Workplane("YZ"); p = g().rect(29.6, 33.0).extrude(4).cut(g().circle(4.4).extrude(4))
    for i in range(4): p = p.cut(g().center(*(8.75*v for v in cos45(i))).slot2D(5.3, 3.3, 45 + 90*i).extrude(4)).cut(g().center(*(8.75*v for v in cos45(i))).slot2D(8.0, 6.0, 45 + 90*i).extrude(1.8).translate((2.2, 0, 0)))
    for y, z in MOTOR_SCREWS: p = p.cut(g().center(y, z).circle(1.4).extrude(4))
    return p


def release():
    """Pin release: the servo pulls a 3 mm steel pin through two lugs; the payload loop hangs between them. Glued under the deck."""
    b = box((50, 24, 3), (0, 0, 0))
    for x in (-7, 7): b = b.union(box((5, 12, 13.8), (x, 0, -7.9)))
    b = b.cut(cq.Workplane("YZ").workplane(offset=-30).center(0, PIN_Z + 7.6).circle(1.65).extrude(60))
    for x in (-21, 21): b = b.cut(cq.Workplane("XY").center(x, 0).circle(1.7).extrude(10, both=True))
    return b


def sheet(span, chord, t, elevator, lift=0): 
    s = cq.Workplane("XY").box(chord, span, t); s = s.cut(cq.Workplane("XY").box(1, span, t).translate((chord/2 - chord*elevator, 0, 0)))
    return s.cut(box((chord*elevator + .5, lift, t), (chord/2 - chord*elevator/2 + .25, -span/2 + lift/2, 0))) if lift else s      # rudder starts above the moving elevator


WING = ("wing_centre_bolted", "wing_centre_segment", "wing_outer_root_right", "wing_outer_root_left", "wing_outer_servo", "wing_outer_main", "aileron_segment")


def part_table(c, comp, nc, no, Lc, Lo):
    g = c["geometry"]; F, P = FOAM_PLA, PETG
    t = {"wing_centre_bolted": (lambda: wing_segment(c, Lc, bolted=True), 1, F), "wing_centre_segment": (lambda: wing_segment(c, Lc), nc - 1, F), "wing_outer_servo": (lambda: wing_segment(c, Lo, "main", servo=True), 2, F),
         "wing_outer_root_right": (lambda: wing_segment(c, Lo, "main", mitre=g["wing"]["dihedral_deg"]), 1, F), "wing_outer_root_left": (lambda: wing_segment(c, Lo, "main", mitre=g["wing"]["dihedral_deg"]).mirror("XZ"), 1, F),
         "wing_outer_main": (lambda: wing_segment(c, Lo, "main"), 2*no - 4, F), "aileron_segment": (lambda: wing_segment(c, Lo, "aileron"), 2*no, F),
         "tail_mount": (lambda: tail_mount(c), 1, P), "fin_bracket": (fin_bracket, 1, P), "motor_mount": (motor_mount, 1, P), "payload_release": (release, 1, P), "horn": (horn, 4, P), "horn_backplate": (horn_backplate, 2, P),
         "rod_guide_front": (lambda: rod_guide(c, GUIDES[0]), 1, P), "rod_guide_rear": (lambda: rod_guide(c, GUIDES[1]), 1, P), "aileron_servo_cover": (servo_cover, 2, F), **{f"belly_skid_{k}": ((lambda k=k: skid(k)), 2, F) for k in SKIDS},
         "tailplane_foam_sheet": (lambda: sheet(g["htail"]["span"]*1000, g["htail"]["chord"]*1000, 6, .35), 1, FOAM_SHEET), "fin_foam_sheet": (lambda: sheet(g["vtail"]["height"]*1000, g["vtail"]["chord"]*1000, 6, .40, 16), 1, FOAM_SHEET)}
    for n in COVERS: t[n] = (lambda n=n: cover(c, n), 1, F)
    for i, n in enumerate(("fuselage_front", "fuselage_mid", "fuselage_rear")): t[n] = (i, 1, F)
    return t


def export(n, s, q, rho):
    bb = s.val().BoundingBox() if s.solids().size() == 1 else s.combine().val().BoundingBox(); dims = [bb.xlen, bb.ylen, bb.zlen]; vol = sum(x.Volume() for x in s.solids().vals())
    cq.exporters.export(s, str(ROOT / f"cad/step/{n}.step"))
    if "sheet" not in n: cq.exporters.export(s, str(ROOT / f"cad/stl/{n}.stl"), tolerance=.05, angularTolerance=.3)
    return dict(qty=q, size_mm=[round(v, 1) for v in dims], solids=s.solids().size(), valid=all(x.isValid() for x in s.solids().vals()), mass_g=round(vol * rho, 1), total_g=round(vol * rho * q, 1),
                fits_bed=bool("sheet" in n or all(a <= b for a, b in zip(sorted(dims), sorted(BED)))))


def vol(s): return sum(x.Volume() for x in s.solids().vals())


def sizes(c): w = c["geometry"]["wing"]; nc, no = round(w["flat_span"] / .2), 4; return nc, no, w["flat_span"] * 1000 / nc, (w["span"] - w["flat_span"]) * 500 / no


def make(names):
    c = load(); comp, _, _ = layout(c); t = part_table(c, comp, *sizes(c)); out = dict(parts={})
    if names != ["FUSELAGE"]:
        for n in names: out["parts"][n] = export(n, t[n][0](), *t[n][1:])
        return out
    fus = fuselage(c, comp); secs = sections(c, fus); cov = {n: cover(c, n) for n in COVERS}
    for n, s in zip(("fuselage_front", "fuselage_mid", "fuselage_rear"), secs): out["parts"][n] = export(n, s, *t[n][1:])
    out["fit"], out["extra"] = checks(c, comp, fus, secs, cov); asm = cq.Assembly(); asm.add(fus, name="fuselage", color=cq.Color(.85, .88, .92, .5))
    for n, s in cov.items(): asm.add(s, name=n, color=cq.Color(.6, .7, .8))
    for n, (d, p) in comp.items():
        if n not in ("battery_double", "battery_first_flight"): asm.add(box(d, p), name=n, color=cq.Color(.8, .4, .15))
    asm.add(release().translate((comp["release"][1][0], 0, -7.6)), name="release"+"_part"); asm.add(motor_mount().translate((-4, 0, 0)), name="motor_mount")
    asm.save(str(ROOT / "cad/step/fuselage_layout_assembly.step")); return out


def checks(c, comp, fus, secs, cov):
    """Fit of every component against the real solid, not just its envelope; part-to-part interference; mechanism clearances; section stress."""
    inner = fuselage_outer(c, FUS_WALL, 1.5, 598.5); fit = {}
    for n, (d, p) in comp.items():
        b = box(d, p); fit[n] = dict(inside=round(vol(b.intersect(inner)) / math.prod(d), 4), hits_structure_mm3=round(vol(b.intersect(fus)), 1),
                                     clash_mm3={m: round(ov(d, p, *comp[m]), 1) for m in comp if m != n and not (m[:7] == n[:7] == "battery") and ov(d, p, *comp[m]) > 0})
    cg_ = comp["payload"][1][0]; w = c["geometry"]["wing"]; e = {}
    wing = wing_segment(c, 200, bolted=True).translate((0, -100, 0)).rotate((0, 0, 0), (0, 1, 0), w["incidence_deg"]).translate((w["x_le"]*1000, 0, w["z"]*1000 + 6))
    e["interference_mm3"] = {"wing": vol(wing.intersect(fus)), "sections_1_2": vol(secs[0].intersect(secs[1])), "sections_2_3": vol(secs[1].intersect(secs[2])), "wing_hatch": vol(wing.intersect(cov["battery_hatch"])), **{n: vol(s.intersect(fus)) for n, s in cov.items()}}
    put = lambda k, s: skid(k).translate((SKIDS[k][0], s * 37, -47.5)); e["skid_mm3"] = {k: vol(put(k, 1).intersect(fus.union(cov["avionics_cover"]).union(cov["camera_cover"]).union(box((60, 60, 80), (cg_, 0, -62.5))))) for k in SKIDS}
    e["lens_height_above_skids_mm"] = 52.5 - 46
    e["payload_drop_path_mm3"] = vol(box((60, 60, 80), (cg_, 0, -62.5)).intersect(fus)); rel = release().translate((cg_, 0, -7.6)); cyl = lambda z, dia, ax, a, b: cq.Workplane(ax).workplane(offset=a).center(*((0, z) if ax == "YZ" else (cg_, z))).circle(dia/2).extrude(b - a)
    e["release_pin_mm3"] = vol(cyl(PIN_Z, 3, "YZ", cg_ - 46, cg_ + 10).intersect(fus.union(rel))); e["safety_pin_mm3"] = vol(cyl(SAFETY_Z, 3, "XZ", -60, 60).intersect(fus.union(rel)))
    e["release_pin_travel_mm"] = round(2 * 14 * math.sin(math.radians(45)), 1); e["release_pin_travel_needed_mm"] = 10 + 4.5
    e["first_and_double_pack_loading_ok"] = 156 >= comp["battery_double"][0][0] + 4 and 88 >= comp["battery_single"][0][0] + 4
    a_, b_, _ = c["components"]["servo"]["size"]; e["tail_servo_mm3"] = vol(on_wall((a_, 16, b_), -8, 1).union(on_wall((a_, 16, b_), -8, -1)).intersect(fus))
    e["aileron_pocket_clearance_mm"] = [round(POCKET[1] - POCKET[0] - c["components"]["servo"]["tab_length"], 1), round(POCKET[3] - POCKET[2] - c["components"]["servo"]["size"][2], 1)]
    e["motor_plate_covers_rotor"] = c["components"]["motor"]["size"][1] <= 28
    boomR = c["geometry"]["boom"]["od"] * 500; e["pushrod_clearance_mm"] = {n: round(min([math.hypot(*rod_at(n, x)) - boomR - 1 for x in range(600, 1118, 6)] + [max(abs(rod_at(n, x)[0]) - 42.5*scale_at(x, 600), abs(rod_at(n, x)[1]) - 47.5*scale_at(x, 600)) - 1 for x in range(484, 600, 6)]), 1) for n in ROD}
    e["rudder_rod_above_tailplane_mm"] = round(rod_at("rudder", 1050)[1] - 15 - 1, 1)
    # worst fuselage bending: tail at CL 0.8 and 20 m/s, plus 4 g inertia of the tail, with the 1.5 ultimate factor. Covers carry nothing.
    ge = c["geometry"]["htail"]; tail = .5 * 1.19 * 400 * .8 * ge["span"] * ge["chord"] + 4 * 9.81 * (c["mass"]["items"]["boom_tail"]["m"]); arm = (ge["x_le"] + .03) * 1000; e["section_stress_MPa"] = {}
    for x in (287, 335, 365, 385, 405, 425, 445):
        sl = fus.intersect(box((.5, 400, 400), (x, 0, 0))); A = I = Q = 0
        for v in sl.solids().vals():
            V, z = v.Volume(), v.Center().z; m = v.matrixOfInertia(v) if False else cq.Shape.matrixOfInertia(v); Ic = (m[0][0] + m[1][1] - m[2][2]) / 2; A += V; Q += V*z; I += Ic + V*z*z
        zc = Q / A; I = (I - A*zc*zc) / .5; bb = sl.combine().val().BoundingBox(); M = 1.5 * tail * (arm - max(x, 360)); e["section_stress_MPa"][x] = round(M * max(bb.zmax - zc, zc - bb.zmin) / I, 2)
    hinge = lambda S, cf, V, Ch=.3: .5*1.19*V*V*S*cf*Ch / .011; P = math.pi**2 * 120e9 * math.pi/64 * .002**4 / (.221**2)
    e["pushrod_load_N"] = round(hinge(ge["span"]*ge["chord"]*.35, ge["chord"]*.35, 20), 1); e["pushrod_buckling_N"] = round(P, 1); e["aileron_servo_torque_Nm"] = round(hinge(.7*.05, .05, 20) * .011, 3)
    e["wing_bolt_load_N"] = round(1.5 * 4 * 9.81 * (total_kg(c) - .5) / 4, 1); return fit, e


def total_kg(c): return sum(i[1] for i in mass_items(c))


def main():
    c = load(); g = c["geometry"]; comp, b1, b2 = layout(c); w = g["wing"]
    nc, no, Lc, Lo = sizes(c)
    names = part_table(c, comp, nc, no, Lc, Lo)
    for d in ("step", "stl"): (ROOT / "cad" / d).mkdir(exist_ok=True)
    groups = [["FUSELAGE"], ["wing_centre_bolted", "wing_centre_segment"], ["wing_outer_servo", "wing_outer_main", "aileron_segment"], ["wing_outer_root_right", "wing_outer_root_left"], [n for n in names if n not in WING and not n.startswith("fuselage_")]]
    with mp.get_context("spawn").Pool(5) as pool: res = pool.map(make, groups, chunksize=1)
    rep = {n: v for d in res for n, v in d["parts"].items()}; fit, extra = res[0]["fit"], res[0]["extra"]
    for n, v in rep.items(): print(n, {k: v[k] for k in ("qty", "size_mm", "solids", "valid", "total_g", "fits_bed")})
    print(json.dumps(fit)); print(json.dumps(extra))
    tot = lambda *k: sum(rep[n]["total_g"] for n in k) / 1000; m, bm = c["mass"], g["boom"]
    boom = m["spar_density"] * math.pi / 4 * (bm["od"]**2 - .010**2) * (bm["x_end"] - .440)
    rods = m["spar_density"] * math.pi / 4 * .002**2 * (2 * .67 + g["htail"]["span"] + g["vtail"]["height"])               # two pushrods, two leading-edge rods, all 2 mm carbon
    mass = {"wing_shell": (tot(*WING) + 2 * tot("horn") / 4 + .012, m["wing_areal"] * wing_area(c)),   # + glue and tape
            "fuselage": (tot("fuselage_front", "fuselage_mid", "fuselage_rear", "motor_mount", *COVERS, *[f"belly_skid_{k}" for k in SKIDS]) + .012, m["items"]["fuselage"]["m"]),     # + screws, nuts, glue
            "boom_tail": (tot("tail_mount", "fin_bracket", "rod_guide_front", "rod_guide_rear", "horn_backplate", "tailplane_foam_sheet", "fin_foam_sheet") + tot("horn") / 2 + boom + rods + .005, m["items"]["boom_tail"]["m"])}     # + bolts, glue
    mass = {k: dict(cad_kg=round(a, 4), config_kg=round(b, 4)) for k, (a, b) in mass.items()}; print(json.dumps(mass))
    (ROOT / "results/cad.json").write_text(json.dumps(dict(parts=rep, fit=fit, checks=extra, mass_check=mass, battery=dict(single=b1, double=b2, first_flight=balance(variant(c, mass__target_static_margin=c["mass"]["target_static_margin"] + .05), b1["x_np"]))), indent=1, default=float))


def ov(d, p, e, q): return math.prod(max(0, min(a + i/2, b + j/2) - max(a - i/2, b - j/2)) for i, a, j, b in zip(d, p, e, q))


if __name__ == "__main__": main()
