"""Regenerate every design number and figure: python analysis/run_all.py"""
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from model import *
import trade

C = {"blue": "#2a78d6", "orange": "#c2571a", "grey": "#6b7280", "light": "#c9d3df"}
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": .25})


def monte_carlo(c, p, m, n=4000, seed=1):
    u, r = c["uncertainty"], np.random.default_rng(seed)
    f = {k: np.clip(r.normal(1, s, n), 0.5, 1.5) for k, s in u.items()}
    t = np.array([endurance(c, p, m * a, b, e, w, v)["t_min"] for a, b, e, w, v in
                  zip(f["mass"], f["drag"], f["propulsive"], f["battery_energy"], f["avionics_power"])])
    sens = {k: float(np.corrcoef(f[k], t)[0, 1]) for k in u}
    worst = endurance(c, p, m * 1.1, 1.3, 0.8, 0.9, 1.4)["t_min"]
    return t, dict(p5=float(np.percentile(t, 5)), p50=float(np.median(t)), p95=float(np.percentile(t, 95)),
                   prob_threshold=float((t >= c["requirements"]["endurance_min"]).mean()),
                   prob_goal=float((t >= c["requirements"]["endurance_goal_min"]).mean()),
                   stacked_pessimistic=float(worst), correlation=sens)


def drop_mc(c, n=1500, seed=2):
    """Miss distance when release is corrected for the measured wind; errors are 1-sigma."""
    r = np.random.default_rng(seed); V = c["mission"]["drop"]["speed"]
    x, y = np.zeros(n), np.zeros(n)
    nominal, tf = drop_trajectory(c, dt=0.01)
    for i in range(n):
        we, he, ve = r.normal(0, 1.5), r.normal(0, 2.0), r.normal(0, 0.8)
        cda = c["mission"]["drop"]["cda"] * r.uniform(0.6, 1.5)
        x[i] = drop_trajectory(c, we, V + ve, c["mission"]["drop"]["altitude"] + he, 0.01, cda)[0] - nominal \
            + V * r.normal(0, 0.15) + r.normal(0, 2.0)       # latency and GPS
        y[i] = r.normal(0, 1.5) * tf * 0.35 + r.normal(0, 2.0) + r.normal(0, 1.5)  # crosswind drift, GPS, track
    d = np.hypot(x, y)
    p1 = float((d <= c["requirements"]["drop_radius"]).mean())
    return x, y, dict(release_lead_m=nominal, fall_time_s=tf, cep50=float(np.median(d)), r90=float(np.percentile(d, 90)),
                      p_single=p1, p_3_of_4=4 * p1**3 * (1 - p1) + p1**4)


def main():
    c = load(); fig = ROOT / "docs/figures"; m = float(total_mass(c))
    p = polar(c); npt = neutral_point(c); bal = balance(c, npt["x_np"])
    e = endurance(c, p, m); st = structure(c, m); t, mc = monte_carlo(c, p, m); dx, dy, dr = drop_mc(c)
    s15 = level_power(c, p, m, c["mission"]["survey"]["speed"])
    rows = trade.run(c)
    scal = lambda d: {k: (float(v) if not isinstance(v, (bool, dict, list)) else v) for k, v in d.items() if np.ndim(v) == 0 or isinstance(v, dict)}
    out = dict(mass=dict(total=m, airframe=airframe_mass(c), items={i[0]: round(i[1], 4) for i in mass_items(c)}),
               geometry=dict(area=wing_area(c), wing_loading=m / wing_area(c)), polar={k: p[k] for k in ("cd0", "k1", "k2", "cl0", "cla")},
               neutral_point=npt, balance=bal, stall=dict(V=float(stall_speed(c, m))), loiter=e, survey_flight=scal(s15),
               structure=scal(st), survey=survey(c), drop=dr, monte_carlo=mc, cost=dict(total=cost(c)),
               max_power_for_threshold=c["battery"]["energy_wh"] * c["battery"]["usable_fraction"] / c["requirements"]["endurance_min"] * 60)
    (ROOT / "results/summary.json").write_text(json.dumps(out, indent=1, default=float))

    f, a = plt.subplots(1, 2, figsize=(9.5, 3.6))
    V = np.linspace(stall_speed(c, m) * 1.05, 20, 60); r = level_power(c, p, m, V)
    a[0].plot(V, r["P"] + 5, color=C["blue"], lw=2); a[0].axvline(e["V"], color=C["orange"], ls="--", lw=1.2)
    a[0].annotate(f"loiter {e['V']:.1f} m/s, {e['P']:.0f} W", (e["V"], e["P"]), (e["V"] + .4, e["P"] + 45), color=C["orange"])
    a[0].set(xlabel="Airspeed (m/s)", ylabel="Total electrical power (W)", title="Power required in level flight", ylim=0)
    a[1].hist(t, 45, color=C["light"], edgecolor="white")
    for v, l, ha in ((45, "need\n45", "left"), (60, "goal\n60", "left")): a[1].axvline(v, color=C["orange"], ls="--"); a[1].text(v + .6, a[1].get_ylim()[1] * .86, l, color=C["orange"], fontsize=9)
    a[1].set(xlabel="Endurance to 20% battery (min)", ylabel="Cases", title="Endurance with uncertain inputs")
    f.tight_layout(); f.savefig(fig / "power_endurance.png", dpi=140); plt.close(f)

    f, a = plt.subplots(1, 2, figsize=(9.5, 3.6))
    for sp, col in zip((1.6, 1.8, 2.0, 2.2), ("#9ec5f4", "#5598e7", "#2a78d6", "#104281")):
        q = [x for x in rows if x["span"] == sp and x["battery"] == "4S1P" and x["prop"] == "10in/880kv"]; q.sort(key=lambda x: x["chord"])
        a[0].plot([x["stall"] for x in q], [x["endurance_min"] for x in q], "o-", color=col); a[0].text(q[-1]["stall"] + .02, q[-1]["endurance_min"] + .7, f"{sp} m", ha="left", color=col)
    a[0].set(xlabel="Stall speed (m/s)", ylabel="Endurance (min)", title="Span and chord trade (chord 0.18-0.22 m)"); a[0].margins(y=.12)
    a[1].scatter(dy, dx, s=5, color=C["blue"], alpha=.35); a[1].add_patch(plt.Circle((0, 0), 10, fill=False, color=C["orange"], ls="--"))
    a[1].set(xlabel="Crosswise miss (m)", ylabel="Lengthwise miss (m)", title=f"Payload drop: {dr['p_single']*100:.0f}% within 10 m", aspect="equal", xlim=(-18, 18), ylim=(-18, 18))
    f.tight_layout(); f.savefig(fig / "trade_drop.png", dpi=140); plt.close(f)
    return out


if __name__ == "__main__":
    o = main()
    for k in ("mass", "geometry", "balance", "stall", "loiter", "survey_flight", "structure", "drop", "monte_carlo", "neutral_point"): print(k, {a: (round(b, 4) if isinstance(b, float) else b) for a, b in o[k].items()})
