"""Aircraft physics models, all driven by config/aircraft.yaml."""
from __future__ import annotations
import copy, functools, json, math
from pathlib import Path
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]


def load():
    return yaml.safe_load((ROOT / "config/aircraft.yaml").read_text())


# ---------- geometry and mass ----------
def wing_area(c):
    return c["geometry"]["wing"]["span"] * c["geometry"]["wing"]["chord"]


def mass_items(c, payload=True, x_batt=None):
    """List of (name, mass, x). Battery x defaults to mid-bay."""
    w, m, s = c["geometry"]["wing"], c["mass"], c["structure"]
    items = [(k, v["m"], v["x"]) for k, v in m["items"].items()]
    spar = m["spar_density"] * math.pi / 4 * (s["spar_od"]**2 - s["spar_id"]**2) * w["span"]
    items.append(("wing_shell", m["wing_areal"] * wing_area(c), w["x_le"] + 0.42 * w["chord"]))
    items.append(("spar", spar, w["x_le"] + 0.30 * w["chord"]))
    items.append(("joiners", 2 * 2700 * math.pi / 4 * (s["joiner_od"]**2 - s["joiner_id"]**2) * s["joiner_length"], w["x_le"] + 0.30 * w["chord"]))
    items.append(("battery", c["battery"]["mass"], x_batt if x_batt is not None else np.mean(m["battery_x_range"])))
    if payload:
        items.append(("payload", m["payload"], None))   # on the CG by design
    return items


def total_mass(c, payload=True):
    return sum(i[1] for i in mass_items(c, payload))


def airframe_mass(c):
    return sum(i[1] for i in mass_items(c) if i[0] in ("wing_shell", "spar", "joiners", "fuselage", "boom_tail"))


def cg(c, x_batt):
    it = [i for i in mass_items(c, True, x_batt) if i[2] is not None]
    return sum(m * x for _, m, x in it) / sum(m for _, m, _ in it)


def balance(c, x_np):
    """Battery position that gives the target static margin."""
    ch = c["geometry"]["wing"]["chord"]
    want = x_np - c["mass"]["target_static_margin"] * ch
    lo, hi = c["mass"]["battery_x_range"]
    m0 = sum(m for _, m, x in mass_items(c, True, 0.0) if x is not None)
    xb = (want - cg(c, 0.0)) * m0 / c["battery"]["mass"]
    xb_c = min(max(xb, lo), hi)
    x = cg(c, xb_c)
    return dict(x_np=x_np, x_batt=xb_c, x_batt_ideal=xb, x_cg=x,
                static_margin=(x_np - x) / ch, in_range=bool(lo <= xb <= hi))


def inertia(c, x_batt):
    """Ixx, Iyy, Izz about the CG: point masses plus wing as a rod."""
    x0, w = cg(c, x_batt), c["geometry"]["wing"]
    it = {n: (m, x0 if x is None else x) for n, m, x in mass_items(c, True, x_batt)}
    iyy = sum(m * ((x - x0)**2 + 0.03**2) for m, x in it.values())
    mw = it["wing_shell"][0] + it["spar"][0] + it["servos_wing"][0]
    ixx = mw * w["span"]**2 / 12 + sum(m for m, _ in it.values()) * 0.03**2
    return ixx, iyy, ixx + iyy


# ---------- aerodynamics (AeroSandbox) ----------
def airplane(c, x_ref=0.36, de=0.0, da=0.0, dr=0.0):
    import aerosandbox as asb
    g = c["geometry"]; w, h, v, f = g["wing"], g["htail"], g["vtail"], g["fuselage"]
    af = asb.Airfoil(w["airfoil"]); y0, y1 = w["flat_span"] / 2, w["span"] / 2
    z1 = w["z"] + (y1 - y0) * math.tan(math.radians(w["dihedral_deg"]))
    ail = [asb.ControlSurface("ail", symmetric=False, deflection=da, hinge_point=1 - w["aileron_chord_frac"])]
    sec = lambda y, z, cs=None: asb.WingXSec([w["x_le"], y, z], chord=w["chord"], twist=w["incidence_deg"], airfoil=af, control_surfaces=cs)
    ha, va = asb.Airfoil(h["airfoil"]), asb.Airfoil(v["airfoil"])
    ele = [asb.ControlSurface("ele", symmetric=True, deflection=de, hinge_point=0.65)]
    rud = [asb.ControlSurface("rud", symmetric=True, deflection=dr, hinge_point=0.60)]
    L, W, H = f["length"], f["width"], f["height"]
    prof = [(0, .35), (.12, .93), (.3, 1), (.65, 1), (.85, .6), (1, .15)]
    return asb.Airplane("orn", xyz_ref=[x_ref, 0, 0], s_ref=wing_area(c), c_ref=w["chord"], b_ref=w["span"], wings=[
        asb.Wing("wing", symmetric=True, xsecs=[sec(0, w["z"]), sec(y0, w["z"], ail), sec(y1, z1)]),
        asb.Wing("htail", symmetric=True, xsecs=[
            asb.WingXSec([h["x_le"], y, 0], chord=h["chord"], twist=h["incidence_deg"], airfoil=ha, control_surfaces=ele) for y in (0, h["span"] / 2)]),
        asb.Wing("vtail", xsecs=[
            asb.WingXSec([v["x_le"], 0, z], chord=v["chord"], airfoil=va, control_surfaces=rud) for z in (0, v["height"])]),
    ], fuselages=[asb.Fuselage("fus", xsecs=[
        asb.FuselageXSec([L * a, 0, 0], width=W * k, height=H * k, shape=3) for a, k in prof])])


def buildup(c, V, alpha, **kw):
    import aerosandbox as asb
    op = {k: kw.pop(k) for k in ("beta", "p", "q", "r") if k in kw}
    return asb.AeroBuildup(airplane(c, **kw), asb.OperatingPoint(
        atmosphere=asb.Atmosphere(altitude=250), velocity=V, alpha=alpha, **op))


def polar(c, V=12.0):
    """Drag polar CD = cd0 + k1 CL + k2 CL^2 (corrected), lift curve and neutral point."""
    a = np.linspace(-3, 7, 11)
    r = buildup(c, V, a, x_ref=0.36).run()
    CL, Cm = np.asarray(r["CL"]).ravel(), np.asarray(r["Cm"]).ravel()
    CD = np.asarray(r["CD"]).ravel() * c["aero"]["drag_multiplier"] + c["aero"]["extra_cda"] / wing_area(c)
    k2, k1, cd0 = np.polyfit(CL, CD, 2)
    cla, cl0 = np.polyfit(np.radians(a), CL, 1)
    dcm = np.polyfit(CL, Cm, 1)[0]
    return dict(cd0=float(cd0), k1=float(k1), k2=float(k2), cl0=float(cl0), cla=float(cla),
                x_np=float(0.36 - dcm * c["geometry"]["wing"]["chord"]),
                alpha=a.tolist(), CL=CL.tolist(), CD=CD.tolist())


def neutral_point(c, V=12.0):
    """Neutral point from a vortex lattice (captures downwash on the tail), minus the
    destabilising fuselage shift from AeroBuildup, which itself ignores downwash."""
    import aerosandbox as asb
    ch, xr = c["geometry"]["wing"]["chord"], 0.36
    full = airplane(c, x_ref=xr); bare = airplane(c, x_ref=xr); bare.fuselages = []
    def slope(ap, vlm):
        out = []
        for a in (0.0, 4.0):
            op = asb.OperatingPoint(atmosphere=asb.Atmosphere(altitude=250), velocity=V, alpha=a)
            r = (asb.VortexLatticeMethod(ap, op, spanwise_resolution=6, chordwise_resolution=6) if vlm
                 else asb.AeroBuildup(ap, op)).run()
            out.append((float(np.ravel(r["CL"])[0]), float(np.ravel(r["Cm"])[0])))
        (l0, m0), (l1, m1) = out
        return -(m1 - m0) / (l1 - l0)
    vlm = slope(bare, True)
    fus = slope(full, False) - slope(bare, False)
    return dict(x_np=xr + (vlm + fus) * ch, x_np_vlm=xr + vlm * ch, fuselage_shift_mac=fus,
                x_np_no_downwash=xr + slope(full, False) * ch)


def cd(p, CL):
    return p["cd0"] + p["k1"] * CL + p["k2"] * CL**2


def stall_speed(c, m):
    e = c["environment"]
    return np.sqrt(2 * m * e["g"] / (e["rho"] * wing_area(c) * c["aero"]["cl_max"]))


# ---------- propulsion ----------
def prop_electrical(c, T, V, eta_scale=1.0):
    """Electrical power (W), current, throttle and efficiency to make thrust T at airspeed V."""
    pr, rho = c["propulsion"], c["environment"]["rho"]
    D, (a, b, d), (e, f, g) = pr["prop_diameter"], pr["ct"], pr["cp"]
    T, V = np.asarray(T, float), np.asarray(V, float)
    # rho D^4 (a n^2 + b n V/D + d V^2/D^2) = T is quadratic in n
    A, B, C = a, b * V / D, d * (V / D)**2 - T / (rho * D**4)
    n = (-B + np.sqrt(B * B - 4 * A * C)) / (2 * A)
    J = V / (n * D)
    Ps = rho * n**3 * D**5 * (e + f * J + g * J * J) / eta_scale
    m = pr["motor"]; kv = m["kv"] * 2 * np.pi / 60
    w = 2 * np.pi * n
    i = Ps / w * kv + m["i0"]
    vm = w / kv + i * m["r_ohm"]
    P = vm * i / pr["esc_efficiency"]
    return dict(P=P, I=P / c["battery"]["voltage"], throttle=vm / c["battery"]["voltage"], eta=T * V / P, rpm=n * 60, J=J)


def level_power(c, p, m, V, drag=1.0, eta=1.0):
    e = c["environment"]; S = wing_area(c); q = 0.5 * e["rho"] * V**2
    CL = m * e["g"] / (q * S)
    D = q * S * cd(p, CL) * drag
    r = prop_electrical(c, D, V, eta)
    r.update(CL=CL, D=D, LD=m * e["g"] / D)
    return r


def endurance(c, p, m, drag=1.0, eta=1.0, energy=1.0, av=1.0):
    """Best-endurance speed subject to stall margin, and time in minutes."""
    vs = stall_speed(c, m)
    V = np.linspace(vs * c["mission"]["loiter_stall_margin"], vs * 2.2, 40)
    r = level_power(c, p, m, V, drag, eta)
    Pt = r["P"] + c["propulsion"]["avionics_power"] * av
    i = int(np.argmin(Pt))
    b = c["battery"]
    # one 60 m climb plus a climb-equivalent reserve is charged to the usable energy
    climb_wh = 2 * m * c["environment"]["g"] * 60 / 0.45 / 3600
    t = (b["energy_wh"] * b["usable_fraction"] * energy - climb_wh) / Pt[i] * 60
    return dict(V=float(V[i]), P=float(Pt[i]), t_min=float(t), LD=float(r["LD"][i]), eta=float(r["eta"][i]), rpm=float(r["rpm"][i]))


# ---------- structure ----------
def structure(c, m):
    """Spar alone carries bending (printed skin ignored); elliptic lift with wing inertia relief."""
    s, w, g = c["structure"], c["geometry"]["wing"], c["environment"]["g"]
    n, h = s["limit_load_factor"], w["span"] / 2
    y = np.linspace(0, h, 400)
    mw = sum(i[1] for i in mass_items(c) if i[0] in ("wing_shell", "spar", "servos_wing"))
    lift = 4 * n * m * g / (math.pi * w["span"]) * np.sqrt(1 - (y / h)**2)
    net = lift - n * mw * g / w["span"]
    tail = lambda f: np.concatenate([np.cumsum(((f[1:] + f[:-1]) / 2 * np.diff(y))[::-1])[::-1], [0]])
    M = tail(tail(net))
    I = math.pi / 64 * (s["spar_od"]**4 - s["spar_id"]**4)
    sig_ult = M[0] * s["ultimate_factor"] * s["spar_od"] / 2 / I
    th = np.concatenate([[0], np.cumsum((M[1:] + M[:-1]) / 2 * np.diff(y))]) / (s["spar_modulus"] * I)
    defl = float(np.sum((th[1:] + th[:-1]) / 2 * np.diff(y)))
    return dict(root_moment_limit=float(M[0]), stress_ult_mpa=float(sig_ult / 1e6),
                margin=float(s["spar_strength"] / sig_ult - 1), tip_deflection=defl,
                tip_deflection_frac=defl / h, y=y, M=M, **joiner(s, float(np.interp(w["flat_span"] / 2, y, M))))


def joiner(s, M):
    """Aluminium tube inside the spar at the dihedral break: bending, and side load on the carbon tube ends."""
    Mu, L = M * s["ultimate_factor"], s["joiner_length"] / 2
    sig = Mu * 32 * s["joiner_od"] / (math.pi * (s["joiner_od"]**4 - s["joiner_id"]**4))
    return dict(joiner_moment_ult=Mu, joiner_stress_ult_mpa=sig / 1e6, joiner_margin=s["joiner_strength"] / sig - 1,
                joiner_side_load=1.5 * Mu / L)


# ---------- mission ----------
def survey(c):
    s = c["mission"]["survey"]; f = lambda a: 2 * s["altitude"] * math.tan(math.radians(a / 2))
    w, l = f(s["hfov_deg"]), f(s["vfov_deg"])
    gap = w * (1 - s["side_overlap"]); n = math.ceil(s["field"][0] / gap) + 1
    d = n * s["field"][1] + (n - 1) * math.pi * s["turn_radius"]
    gsd = w / s["px_across"]
    return dict(gsd_cm=gsd * 100, line_spacing=s["field"][0] / (n - 1), lines=n, distance=d, time_min=d / s["speed"] / 60,
                photo_interval=l * (1 - s["front_overlap"]) / s["speed"], max_shutter_s=gsd / s["speed"])


def lane_order(n):
    """Interleaved lanes, so every turn is several lanes wide. Works for odd and even counts."""
    h = (n + 1) // 2; return [k for i in range(h) for k in (i, i + h) if k < n]


def drop_trajectory(c, wind=0.0, V=None, h=None, dt=0.005, cda=None):
    """Forward distance (ground frame) and time for the payload, with quadratic drag."""
    d, e = c["mission"]["drop"], c["environment"]
    V = d["speed"] if V is None else V; h = d["altitude"] if h is None else h
    k = 0.5 * e["rho"] * (d["cda"] if cda is None else cda) / c["mass"]["payload"]
    x, z, u, w, t = 0.0, h, V + wind, 0.0, 0.0
    while z > 0:
        ra = u - wind; s = math.hypot(ra, w)
        u -= k * s * ra * dt; w += (e["g"] - k * s * w) * dt
        x += u * dt; z -= w * dt; t += dt
    return x, t


def cost(c):
    return sum(c["cost"].values())


def variant(c, **kw):
    """Copy of config with dotted-key overrides."""
    n = copy.deepcopy(c)
    for k, v in kw.items():
        d = n; *path, last = k.split("__")
        for p in path: d = d[p]
        d[last] = v
    return n
