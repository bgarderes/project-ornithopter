"""Items the design report listed as not analysed: wing twist and flutter, hand launch, belly landing, motor heat.
python analysis/loads.py -> results/loads.json. Material stiffness values are assumptions, so each has a pessimistic case."""
import os, sys
for _k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS"): os.environ.setdefault(_k, "1")
from pathlib import Path
R = Path(__file__).resolve().parents[1]; sys.path[:0] = [str(R / "analysis"), str(R / "sim"), str(R / "autopilot")]
from model import *
from scipy.special import hankel2

CASES = dict(expected=dict(g_tube=8e9, g_skin=0.40e9, skin=0.5), pessimistic=dict(g_tube=4e9, g_skin=0.25e9, skin=0.0))
# g_tube: shear modulus of roll-wrapped carbon tube; g_skin: foaming PLA; skin: share of the printed box that works across glued joints


def section(c):
    """Closed printed box ahead of the aileron hinge: enclosed area and perimeter (m)."""
    import aerosandbox as asb
    w = c["geometry"]["wing"]; p = asb.Airfoil(w["airfoil"]).repanel(80).coordinates * w["chord"]; p = p[p[:, 0] <= (1 - w["aileron_chord_frac"]) * w["chord"]]
    q = np.vstack([p, p[:1]]); return abs(np.sum(q[:-1, 0]*q[1:, 1] - q[1:, 0]*q[:-1, 1])) / 2, float(np.sum(np.hypot(*np.diff(q, axis=0).T)))


def flutter(m, r_cg, xcg, ea, EI, GJ, l, ch, rho, lo=.02, hi=1.5):
    """Bending-torsion flutter speed of a uniform cantilever half wing: one bending and one twisting shape, unsteady strip loads (Theodorsen).
    Positions are fractions of the chord. Checked against the published Goland wing in the tests."""
    b = ch / 2; x = (xcg - ea) * 2; r2 = (r_cg / b)**2 + x*x; e = 2 * ea - 1; mu = m / (math.pi * rho * b*b)
    y = np.linspace(0, 1, 200); be = 1.8751; k0 = (math.sinh(be) - math.sin(be)) / (math.cosh(be) + math.cos(be)); fh = np.cosh(be*y) - np.cos(be*y) - k0 * (np.sinh(be*y) - np.sin(be*y)); fh /= fh[-1]; fa = np.sin(math.pi*y/2)
    I = lambda f: float(np.trapezoid(f, y)); hh, aa, ha = I(fh*fh), I(fa*fa), I(fh*fa); wh = be**2 * math.sqrt(EI / (m * l**4)); wa = math.pi / 2 * math.sqrt(GJ / (m * b*b * r2 * l*l)); found = []
    for k in np.linspace(lo, hi, 800):
        H1, H0 = hankel2(1, k), hankel2(0, k); C = H1 / (H1 + 1j * H0)
        lh = 1 - 2j*C/k; la = -e - 1j/k - 2j*C*(.5 - e)/k - 2*C/k**2; lm = -e + 2j*C*(.5 + e)/k; ma = .125 + e*e - 1j*(.5 - e)/k + 2j*C*(.25 - e*e)/k + 2*C*(.5 + e)/k**2
        M = np.array([[(mu + lh)*hh, (mu*x + la)*ha], [(mu*x + lm)*ha, (mu*r2 + ma)*aa]]); K = np.diag([mu*wh**2*hh, mu*r2*wa**2*aa])
        for z in np.linalg.eigvals(np.linalg.solve(K, M)):              # z = (1 + ig)/w^2
            if z.real > 0: found.append((b / k / math.sqrt(z.real), z.imag / z.real))
    v = [q[0] for q in found if q[1] > 0]; return (min(v) if v else None), wh / 2 / math.pi, wa / 2 / math.pi


def wing_aeroelastic(c, g_tube, g_skin, skin, GJ=None):
    s, w = c["structure"], c["geometry"]["wing"]; ch, l, rho = w["chord"], w["span"] / 2, c["environment"]["rho"]; A, per = section(c)
    GJt, GJs = g_tube * math.pi / 32 * (s["spar_od"]**4 - s["spar_id"]**4), skin * 4 * A*A * g_skin * .0006 / per; ea = (.30 * GJt + .36 * GJs) / (GJt + GJs); GJ = GJ or GJt + GJs
    EI = s["spar_modulus"] * math.pi / 64 * (s["spar_od"]**4 - s["spar_id"]**4); ar = w["span"] / ch; a = 2 * math.pi * ar / (ar + 2)
    div = math.sqrt(2 / rho * (math.pi / 2)**2 * GJ / (max(ea - .25, .01) * ch * ch * a * l * l)); it = {i[0]: i[1] for i in mass_items(c)}; mt = it["wing_shell"] + it["spar"]
    v, fh, ft = flutter(mt / w["span"], .27 * ch, (.42 * it["wing_shell"] + .30 * it["spar"]) / mt, ea, EI, GJ, l, ch, rho); return dict(GJ=float(GJ), elastic_axis=float(ea), divergence_ms=div, flutter_ms=v, bending_hz=fh, twist_hz=ft)


def required_GJ(c, target):
    """Smallest measured half-wing twist stiffness that puts flutter above the target speed, using the pessimistic elastic axis."""
    for GJ in np.arange(2, 40, .25):
        r = wing_aeroelastic(c, **CASES["pessimistic"], GJ=GJ)
        if (r["flutter_ms"] is None or r["flutter_ms"] >= target) and r["divergence_ms"] >= target: return float(GJ)


def launch(c, v0, pitch=15, throttle=.9, delay=0.0, height=1.8, headwind=0.0, mass=None):
    """Released at v0 with the wings level, autopilot or pilot holding pitch. Returns height lost and time to reach a safe speed."""
    from sitl import thrust
    m = mass or float(total_mass(c)); p = json.loads((ROOT / "results/summary.json").read_text())["polar"]; rho, S = c["environment"]["rho"], wing_area(c); g = 9.81; th = math.radians(pitch); a0 = p["cl0"] / p["cla"]
    gam = math.radians(8); u, w, z, T, t, lo = (v0 + headwind) * math.cos(gam), v0 * math.sin(gam), height, 0.0, 0.0, height; vs = float(stall_speed(c, m)); ok = None; dt = .005
    while t < 6:
        V = math.hypot(u, w); al = th - math.atan2(w, u); stalled = al > math.radians(11); CL = min(p["cla"] * (al + a0), c["aero"]["cl_max"]) * (.8 if stalled else 1); D = .5*rho*V*V*S*(cd(p, CL) + (.15 if stalled else 0)); L = .5*rho*V*V*S*CL
        T += ((thrust(c, throttle, V, rho)[0] if t > delay else 0) - T) * dt / .25; cg_, sg = u / V, w / V
        u += (T*math.cos(th) - D*cg_ - L*sg) / m * dt; w += ((T*math.sin(th) - D*sg + L*cg_) / m - g) * dt; z += w * dt; t += dt; lo = min(lo, z)
        if ok is None and math.hypot(u, w) > 1.2 * vs: ok = t
        if z < 0: return dict(ok=False, lowest_m=0.0, seconds_to_safe_speed=ok)
    return dict(ok=lo > .8, lowest_m=round(lo, 2), seconds_to_safe_speed=ok and round(ok, 2))


def landing(c, sink=2.0, stop=0.010, foam=0.004, webs=True):
    """Belly landing without payload. stop = crush of grass and skids, foam = extra travel of the pack on its foam. Two webs under the deck at y = +-20 mm carry the pack to the floor."""
    n = lambda s: 1 + sink**2 / (2 * s) / 9.81; it = {i[0]: i[1] for i in mass_items(c)}; s = c["structure"]; Bx, By, _ = (v / 1000 for v in c["components"]["battery"]["size"]); W = c["geometry"]["fuselage"]["width"]
    F = c["battery"]["mass"] * n(stop + (foam if webs else 0)) * 9.81; M = F / By * .040**2 / 8 if webs else F * W / 8; deck = 6 * M / ((Bx + .02) * .0016**2)
    I = math.pi / 64 * (s["spar_od"]**4 - s["spar_id"]**4); mw = it["wing_shell"] + it["spar"] + it["servos_wing"]; Mw = mw / 2 * n(stop) * 9.81 * c["geometry"]["wing"]["span"] / 4
    b = c["mass"]["items"]["boom_tail"]; Mb = b["m"] * n(stop) * 9.81 * (b["x"] - .60)
    return dict(sink=sink, g=n(stop), battery_load_N=F, deck_stress_MPa=deck/1e6, spar_stress_MPa=Mw * s["spar_od"]/2 / I / 1e6, boom_stress_MPa=Mb * .006 / I / 1e6)


def motor_heat(c):
    """Winding heat in each phase. 72 g motor at about 500 J/kg K, cooling ignored in the worst case."""
    p = json.loads((ROOT / "results/summary.json").read_text())["polar"]; m = float(total_mass(c)); mo = c["propulsion"]["motor"]; o = {}; from sitl import thrust
    lp = lambda V, climb: prop_electrical(c, level_power(c, p, m, V)["D"] + m * 9.81 * climb / V, V)
    for n, i, th in (("loiter", *(lambda r: (float(r["I"]), float(r["throttle"])))(lp(10.3, 0))), ("climb_3ms", *(lambda r: (float(r["I"]), float(r["throttle"])))(lp(12, 3))), ("full_throttle_static", thrust(variant(c, battery__voltage=16.6), 1, 0, 1.19)[1], 1)):
        ph = i / max(th, .1); ph = i * c["propulsion"]["esc_efficiency"] / max(th, .1); q = ph*ph * mo["r_ohm"] + mo["i0"] * 14.4 * th; o[n] = dict(battery_A=i, winding_A=ph, heat_W=q, rise_K_per_min_uncooled=q / 36 * 60)
    return o


def main():
    c = load(); out = dict(wing={k: wing_aeroelastic(c, **v) for k, v in CASES.items()}, launch={}, required_GJ=required_GJ(c, 30.0), landing_before=[landing(c, v, webs=False) for v in (1.0, 2.0, 2.5)], landing=[landing(c, v) for v in (1.0, 2.0, 2.5)], motor=motor_heat(c))
    for n, kw in dict(still=dict(), late_throttle=dict(delay=.7), headwind_3=dict(headwind=3), tailwind_1=dict(headwind=-1)).items(): out["launch"][n] = {v: launch(c, v, **kw) for v in (4, 5, 6, 7, 8, 9)}
    (ROOT / "results/loads.json").write_text(json.dumps(out, indent=1, default=float)); return out


if __name__ == "__main__":
    o = main(); [print(k, {a: (round(b, 2) if isinstance(b, float) else b) for a, b in v.items()}) for k, v in o["wing"].items()]
    for k, v in o["launch"].items(): print(k, v)
    print("GJ needed for 30 m/s:", o["required_GJ"])
    for k in ("landing_before", "landing"): print(k, [{a: round(b, 1) for a, b in x.items()} for x in o[k]])
    print({k: {a: round(float(b), 1) for a, b in v.items()} for k, v in o["motor"].items()})
