"""Nonlinear 6-DOF flight simulation: trim, modes, gust, release transient and the full autonomous mission.
python sim/sixdof.py   -> results/sim_summary.json, docs/figures/sim_mission.png
The guidance here is a simple stand-in; the real aircraft flies ArduPilot."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "analysis"))
from model import *
from math import sin, cos, atan2, asin, hypot, pi, radians, degrees


def derivatives(c, x_cg, V=12.0):
    """Per-radian derivatives about the CG. Longitudinal: vortex lattice. Lateral and rates: AeroBuildup."""
    import aerosandbox as asb
    at = asb.Atmosphere(altitude=250); f = lambda r, k: float(np.ravel(r[k])[0]); D = pi / 180
    def vlm(a, tail=0.0):
        k = variant(c, geometry__htail__incidence_deg=c["geometry"]["htail"]["incidence_deg"] + tail)
        ap = airplane(k, x_ref=x_cg); ap.fuselages = []
        r = asb.VortexLatticeMethod(ap, asb.OperatingPoint(atmosphere=at, velocity=V, alpha=a), spanwise_resolution=6, chordwise_resolution=6).run()
        return f(r, "CL"), f(r, "Cm")
    (l0, m0), (l4, m4), (le, me) = vlm(0), vlm(4), vlm(2, 5); l2, m2 = (l0 + l4) / 2, (m0 + m4) / 2
    # AeroSandbox's VLM ignores control deflections, so elevator power = tail-incidence power x flap effectiveness.
    th = math.acos(1 - 2 * 0.65); tau = 0.8 * (1 - (th - sin(th)) / pi)      # 35% chord elevator, 0.8 viscous factor
    fus = neutral_point(c)["fuselage_shift_mac"]
    d = dict(CLa=(l4 - l0) / (4 * D), CL0=l0, Cma=(m4 - m0) / (4 * D) - fus * (l4 - l0) / (4 * D), Cm0=m0,
             CLde=tau * (le - l2) / (5 * D), Cmde=tau * (me - m2) / (5 * D))
    r = buildup(c, V, 3.0, x_ref=x_cg).run_with_stability_derivatives(alpha=False, beta=True, p=True, q=True, r=True)
    for k in ("CYb", "Clb", "Cnb", "CYp", "Clp", "Cnp", "CLq", "Cmq", "CYr", "Clr", "Cnr"): d[k] = f(r, k)
    b0 = buildup(c, V, 3.0, x_ref=x_cg).run()
    for n, kw in (("da", dict(da=5.0)), ("dr", dict(dr=5.0))):
        r = buildup(c, V, 3.0, x_ref=x_cg, **kw).run()
        for k in ("CY", "Cl", "Cn"): d[k + n] = (f(r, k) - f(b0, k)) / (5 * D)
    # sign convention: +aileron rolls right, +rudder yaws right, +elevator is trailing edge down
    for n, key in (("da", "Clda"), ("dr", "Cndr")):
        if d[key] < 0:
            for k in ("CY", "Cl", "Cn"): d[k + n] = -d[k + n]
    return d


class Aircraft:
    def __init__(s, c, d, p, bal):
        s.c, s.d, s.p = c, d, p
        s.rho, s.g = c["environment"]["rho"], c["environment"]["g"]
        s.S, s.b, s.ch = wing_area(c), c["geometry"]["wing"]["span"], c["geometry"]["wing"]["chord"]
        s.m = float(total_mass(c)); s.I = inertia(c, bal["x_batt"]); s.clmax = c["aero"]["cl_max"]

    def elec(s, T, V):
        """Scalar copy of model.prop_electrical (checked against it in the tests)."""
        pr = s.c["propulsion"]; D = pr["prop_diameter"]; a, b, d = pr["ct"]; e, f, g = pr["cp"]; mo = pr["motor"]
        B = b * V / D; C = d * (V / D)**2 - max(T, 0) / (s.rho * D**4)
        n = (-B + math.sqrt(B * B - 4 * a * C)) / (2 * a); J = V / (n * D)
        Ps = s.rho * n**3 * D**5 * (e + f * J + g * J * J); kv = mo["kv"] * pi / 30; w = 2 * pi * n
        i = Ps / w * kv + mo["i0"]
        return (w / kv + i * mo["r_ohm"]) * i / pr["esc_efficiency"]

    @staticmethod
    def ground_velocity(x):
        U, V, W, ph, th, ps = x[3:9]; a = cos(th)*U + sin(ph)*sin(th)*V + cos(ph)*sin(th)*W; b = cos(ph)*V - sin(ph)*W
        return a*cos(ps) - b*sin(ps), a*sin(ps) + b*cos(ps)

    def deriv(s, x, u, wind):
        """x = N,E,h,u,v,w,phi,theta,psi,p,q,r  u = thrust,de,da,dr  wind = (N,E,up)"""
        _, _, _, U, Vb, W, ph, th, ps, p, q, r = x; T, de, da, dr = u; d = s.d
        sp, cp, st, ct, ss, cs = sin(ph), cos(ph), sin(th), cos(th), sin(ps), cos(ps)
        R = ((ct*cs, sp*st*cs - cp*ss, cp*st*cs + sp*ss), (ct*ss, sp*st*ss + cp*cs, cp*st*ss - sp*cs), (-st, sp*ct, cp*ct))
        wn, we, wd = wind[0], wind[1], -wind[2]
        ua = U - (R[0][0]*wn + R[1][0]*we + R[2][0]*wd); va = Vb - (R[0][1]*wn + R[1][1]*we + R[2][1]*wd)
        wa = W - (R[0][2]*wn + R[1][2]*we + R[2][2]*wd)
        Va = math.sqrt(ua*ua + va*va + wa*wa); al = atan2(wa, ua); be = asin(max(-1, min(1, va / Va)))
        qS = .5 * s.rho * Va * Va * s.S; bh, chh = s.b / (2 * Va), s.ch / (2 * Va)
        CL = d["CL0"] + d["CLa"]*al + d["CLq"]*q*chh + d["CLde"]*de
        CL = max(-0.8, min(s.clmax, CL))
        CD = s.p["cd0"] + s.p["k1"]*CL + s.p["k2"]*CL*CL + 0.3 * be * be
        CY = d["CYb"]*be + (d["CYp"]*p + d["CYr"]*r)*bh + d["CYda"]*da + d["CYdr"]*dr
        Cl = d["Clb"]*be + (d["Clp"]*p + d["Clr"]*r)*bh + d["Clda"]*da + d["Cldr"]*dr
        Cm = d["Cm0"] + d["Cma"]*al + d["Cmq"]*q*chh + d["Cmde"]*de
        Cn = d["Cnb"]*be + (d["Cnp"]*p + d["Cnr"]*r)*bh + d["Cnda"]*da + d["Cndr"]*dr
        ca, sa = cos(al), sin(al); g, m = s.g, s.m; Ix, Iy, Iz = s.I
        return (R[0][0]*U + R[0][1]*Vb + R[0][2]*W, R[1][0]*U + R[1][1]*Vb + R[1][2]*W, -(R[2][0]*U + R[2][1]*Vb + R[2][2]*W),
                (qS*(CL*sa - CD*ca) + T)/m - g*st + r*Vb - q*W, qS*CY/m + g*ct*sp - r*U + p*W,
                -qS*(CL*ca + CD*sa)/m + g*ct*cp + q*U - p*Vb,
                p + (q*sp + r*cp)*st/ct, q*cp - r*sp, (q*sp + r*cp)/ct,
                (qS*s.b*Cl + (Iy - Iz)*q*r)/Ix, (qS*s.ch*Cm + (Iz - Ix)*p*r)/Iy, (qS*s.b*Cn + (Ix - Iy)*p*q)/Iz), Va, al

    def step(s, x, u, w, dt):
        k1, Va, al = s.deriv(x, u, w); f = lambda k, a: [i + a * j for i, j in zip(x, k)]
        k2 = s.deriv(f(k1, dt/2), u, w)[0]; k3 = s.deriv(f(k2, dt/2), u, w)[0]; k4 = s.deriv(f(k3, dt), u, w)[0]
        return [i + dt/6*(a + 2*b + 2*c + d) for i, a, b, c, d in zip(x, k1, k2, k3, k4)], Va, al


def trim(ac, V):
    from scipy.optimize import fsolve
    def f(z):
        a, T, de = z; k = ac.deriv([0, 0, 0, V*cos(a), 0, V*sin(a), 0, a, 0, 0, 0, 0], (T, de, 0, 0), (0, 0, 0))[0]
        return k[3], k[5], k[10]
    a, T, de = fsolve(f, (0.03, 1.5, 0.0))
    return float(a), float(T), float(de)


def modes(ac, V):
    a, T, de = trim(ac, V); x0 = np.array([0, 0, 0, V*cos(a), 0, V*sin(a), 0, a, 0, 0, 0, 0.]); J = np.zeros((12, 12))
    for i in range(12):
        h = np.zeros(12); h[i] = 1e-5
        J[:, i] = (np.array(ac.deriv(x0 + h, (T, de, 0, 0), (0, 0, 0))[0]) - np.array(ac.deriv(x0 - h, (T, de, 0, 0), (0, 0, 0))[0])) / 2e-5
    def ev(ix, names):
        o = {}; e = np.linalg.eigvals(J[np.ix_(ix, ix)]); osc = sorted([z for z in e if z.imag > 1e-6], key=lambda z: -abs(z)); re = sorted([z.real for z in e if abs(z.imag) <= 1e-6])
        for n, z in zip(names["osc"], osc): o[n] = dict(freq_hz=abs(z)/2/pi, damping=-z.real/abs(z))
        for n, z in zip(names["real"], re): o[n] = dict(time_constant_s=-1/z)
        return o
    out = ev([3, 5, 7, 10], dict(osc=["short_period", "phugoid"], real=["sp_real_1", "sp_real_2"]))
    out.update(ev([4, 6, 9, 11], dict(osc=["dutch_roll"], real=["roll", "spiral"])))
    return out


class Guidance:
    def __init__(s, ac, V0):
        s.ac = ac; s.a0, s.T0, s.de0 = trim(ac, V0); s.ih = s.iv = 0.0; s.T = s.T0

    def __call__(s, x, Va, h_cmd, V_cmd, phi_cmd, dt):
        N, E, h, U, Vb, W, ph, th, ps, p, q, r = x
        eh = max(-15, min(15, h_cmd - h)); hdot = U*sin(th) - W*cos(th)*cos(ph) - Vb*sin(ph)*cos(th)
        ed = max(-2.5, min(2.5, 0.35 * eh)) - hdot; s.ih = max(-.25, min(.25, s.ih + .02 * ed * dt))
        th_c = max(-.30, min(.40, s.a0 + ed * 0.05 + s.ih + 0.12 * (1 / max(.5, cos(ph)) - 1)))
        ev = V_cmd - Va; s.iv = max(-4, min(8, s.iv + .5 * ev * dt))
        Tc = max(0.0, min(11.0, s.T0 + 1.6 * ev + s.iv + s.ac.m * 9.81 * max(-.2, min(.25, hdot / max(Va, 6)))))
        s.T += (Tc - s.T) * dt / 0.25; L = .42
        de = max(-L, min(L, s.de0 - 1.0 * (th_c - th) + 0.12 * q))
        da = max(-L, min(L, 0.7 * (phi_cmd - ph) - 0.10 * p))
        r_c = 9.81 / max(Va, 6) * math.tan(ph) * cos(ph)
        return s.T, de, da, max(-L, min(L, 0.25 * (r_c - r)))


def wrap(a): return (a + pi) % (2 * pi) - pi


def follow(x, a, b, look=28.0):
    """Bank command to follow the ground track a->b (L1-style). Returns bank, cross-track error, distance to go."""
    dx, dy = b[0]-a[0], b[1]-a[1]; L = hypot(dx, dy); ux, uy = dx/L, dy/L; rx, ry = x[0]-a[0], x[1]-a[1]
    s = rx*ux + ry*uy; ct = -rx*uy + ry*ux
    return s, ct, L - s, (a[0] + ux*(s + look), a[1] + uy*(s + look))


def l1_bank(x, vg, tgt, look=28.0):
    eta = wrap(atan2(tgt[1]-x[1], tgt[0]-x[0]) - atan2(vg[1], vg[0])); eta = max(-1.4, min(1.4, eta))
    d = max(look, hypot(tgt[1]-x[1], tgt[0]-x[0]))
    return max(-.70, min(.70, math.atan(2 * (vg[0]**2 + vg[1]**2) / d * sin(eta) / 9.81)))


def turbulence(rng, sigma, V, dt, n, L=50.0):
    a = math.exp(-V * dt / L); w = rng.normal(0, sigma * math.sqrt(1 - a * a), (n, 3)); o = np.zeros((n, 3))
    for i in range(1, n): o[i] = a * o[i-1] + w[i]
    return o


def mission(c, ac, wind=(3.0, 2.0), sigma=0.8, seed=3, dt=0.01):
    """Climb, survey, descend, wind-corrected drop at 30 m, climb out, return home."""
    sv, dp = survey(c), c["mission"]["drop"]; h_s, V_s = c["mission"]["survey"]["altitude"], c["mission"]["survey"]["speed"]
    lanes = [(i * sv["line_spacing"], ) for i in range(sv["lines"])]
    # fly lanes in an interleaved order so every turn is wide enough for the turn radius
    order = lane_order(sv["lines"])
    legs = []; up = True
    for k in order:
        E = lanes[k][0]; a, b = ((0, E), (245, E)) if up else ((200, E), (-45, E)); legs.append(("survey", a, b, h_s, V_s)); up = not up
    tgt = (100.0, -120.0)
    legs += [("goto", (200, 100), (-60, 60), h_s, 14), ("transit", (-60, 60), (-170, -120), 30, 13), ("drop", (-170, -120), (260, -120), 30, dp["speed"]),
             ("home", (260, -120), (0, 0), 60, 12)]
    a0, T0, _ = trim(ac, 13); psi = 0.0
    x = [-120., 0., 20., 13*cos(a0), 0., 13*sin(a0), 0., a0, psi, 0., 0., 0.]
    gd = Guidance(ac, 13.0); rng = np.random.default_rng(seed); turb = turbulence(rng, sigma, 14, dt, 90000)
    t = e = 0.0; li = 0; Va = 13.0; log = []; xt = []; herr = []; miss = None; released = False; tr = 0; m0 = ac.m; covered = np.zeros((40, 40), bool); photo = 0.
    legs[:0] = [("climb", (-120, 0), (-34, 0), h_s, 13), ("goto", (-160, 0), (-110, 0), h_s, 14)]; al = a0; nz_max = 1
    h_rel = None
    for i in range(89000):
        kind, A, B, hc, vc = legs[li]; w = (wind[0] + turb[i, 0], wind[1] + turb[i, 1], .6 * turb[i, 2])
        s, ct, togo, aim = follow(x, A, B); ps = x[8]
        vg = ac.ground_velocity(x)
        if kind == "climb" and x[2] < h_s - 3:                       # hold a climbing orbit until at height
            ph_c = -0.45
        elif s < -5 and hypot(x[0]-A[0], x[1]-A[1]) > 30 and kind not in ("climb", "survey", "goto"):
            ph_c = l1_bank(x, vg, (A[0], A[1]))
        elif kind == "goto": ph_c = l1_bank(x, vg, B)
        else: ph_c = l1_bank(x, vg, aim)
        u = gd(x, Va, hc, vc, ph_c, dt)
        x, Va, al = ac.step(x, u, w, dt); t += dt; P = ac.elec(u[0], Va) + 5; e += P * dt / 3600
        if kind == "survey" and 0 <= x[0] <= 200:
            xt.append(ct); herr.append(x[2] - hc); photo += dt
            if photo >= c["mission"]["survey"]["camera_interval"] and abs(x[6]) < .35 :
                photo = 0; f = lambda a: x[2] * math.tan(radians(a / 2)); cx, cy = x[0], x[1] - x[2]*math.tan(x[6])
                g = np.arange(2.5, 200, 5); covered |= (abs(g[:, None] - cx) < f(c["mission"]["survey"]["vfov_deg"])) & (abs(g[None, :] - cy) < f(c["mission"]["survey"]["hfov_deg"]))
        if kind == "drop" and not released:
            lead, _ = drop_trajectory(c, wind[0], Va, x[2], 0.02)
            if s + lead >= tgt[0] - A[0] and abs(ct) < 15 and togo > 100:      # never release off the line or past the target
                released = True; tr = t; ac.m = m0 - c["mass"]["payload"]
                miss = payload_miss(c, x, ps, Va, w, wind, tgt); h_rel = x[2]
        if i % 5 == 0: log.append((t, x[0], x[1], x[2], Va, degrees(x[6]), P, e, li))
        if (kind == "climb" and x[2] >= h_s - 3) or (kind == "goto" and hypot(x[0]-B[0], x[1]-B[1]) < 30) or (kind not in ("climb", "goto") and togo < 6 and s > 0):
            li += 1
            if li == len(legs): break
        if x[2] < 0 or not math.isfinite(Va): return dict(success=False, t=t), np.array(log)
    ac.m = m0; L = np.array(log); hr = L[(L[:, 0] > tr) & (L[:, 0] < tr + 5), 3]
    return dict(success=bool(li == len(legs)), time_min=t/60, energy_wh=e, crosstrack_rms_m=float(np.std(xt) if xt else 0), crosstrack_max_m=float(np.max(np.abs(xt))),
                crosstrack_p95_m=float(np.percentile(np.abs(xt), 95)), altitude_rms_m=float(np.sqrt(np.mean(np.square(herr)))), coverage=float(covered.mean()), drop_miss_m=miss, release_height_m=h_rel,
                release_height_change_m=float(np.ptp(hr)), min_airspeed=float(L[:, 4].min()), max_bank_deg=float(np.abs(L[:, 5]).max())), L


def payload_miss(c, x, psi, Va, w, mean_wind, tgt, dt=.005):
    k = .5 * c["environment"]["rho"] * c["mission"]["drop"]["cda"] / c["mass"]["payload"]
    v = [Va*cos(psi) + w[0], Va*sin(psi) + w[1], 0.0]; p = [x[0], x[1], x[2]]
    while p[2] > 0:
        r = (v[0]-mean_wind[0], v[1]-mean_wind[1], v[2]); s = math.sqrt(sum(i*i for i in r))
        v = [v[0]-k*s*r[0]*dt, v[1]-k*s*r[1]*dt, v[2]-(9.81 + k*s*r[2])*dt]; p = [a + b*dt for a, b in zip(p, v)]
    return hypot(p[0]-tgt[0], p[1]-tgt[1])


def hold(ac, V, T=60, wind=None, dt=.01):
    a, T0, _ = trim(ac, V); x = [0, 0, 60, V*cos(a), 0, V*sin(a), 0, a, 0, 0, 0, 0]; g = Guidance(ac, V); Va = V; P = []; H = []
    for i in range(int(T / dt)):
        u = g(x, Va, 60, V, 0.0, dt); x, Va, al = ac.step(x, u, wind(i*dt) if wind else (0, 0, 0), dt); P.append(ac.elec(u[0], Va) + 5); H.append((x[2], degrees(x[6]), Va, degrees(al)))
    return np.array(P), np.array(H)


def build(c=None):
    c = c or load(); bal = balance(c, neutral_point(c)["x_np"]); p = polar(c)
    return c, Aircraft(c, derivatives(c, bal["x_cg"]), p, bal), p


def main():
    c, ac, p = build(); V = endurance(c, p, ac.m)["V"]; a, T, de = trim(ac, V)
    P, _ = hold(ac, V, 40); ref = float(level_power(c, p, ac.m, V)["P"]) + 5
    up = lambda t: (0, 0, 3 * (1 - cos(2*pi*(t-5)/2)) / 2 if 5 < t < 7 else 0)
    _, G = hold(ac, V, 30, up)
    out = dict(derivatives=ac.d, inertia=ac.I, trim=dict(V=V, alpha_deg=degrees(a), thrust=T, elevator_deg=degrees(de), elevator_survey_deg=degrees(trim(ac, 15)[2])),
               modes=modes(ac, V), power_check=dict(sim_w=float(P[-500:].mean()), sizing_w=ref),
               gust_3ms=dict(height_change=float(np.ptp(G[:, 0])), alpha_max=float(G[:, 3].max()), min_speed=float(G[:, 2].min()), settled_error=float(abs(G[-1, 0] - 60))))
    out["mission"], L = mission(c, ac)
    print(json.dumps(out, indent=1, default=float)); (ROOT / "results/sim_summary.json").write_text(json.dumps(out, indent=1, default=float))
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": .25})
    f, ax = plt.subplots(1, 2, figsize=(9.5, 4), width_ratios=[1, 1.2])
    ax[0].plot(L[:, 2], L[:, 1], color="#2a78d6", lw=1); ax[0].add_patch(plt.Rectangle((0, 0), 200, 200, fill=False, ec="#6b7280", ls="--")); ax[0].plot(-120, 100, "x", color="#c2571a", ms=9, mew=2)
    ax[0].text(-120, 118, "drop target", color="#c2571a", ha="center", fontsize=9); ax[0].set(aspect="equal", xlabel="East (m)", ylabel="North (m)", title="Simulated ground track")
    ax[1].plot(L[:, 0]/60, L[:, 3], color="#2a78d6"); ax[1].set(xlabel="Time (min)", ylabel="Height (m)", title="Height during the mission", ylim=0)
    f.tight_layout(); f.savefig(ROOT / "docs/figures/sim_mission.png", dpi=140)


if __name__ == "__main__":
    main()
