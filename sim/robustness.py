"""Fly the full simulated mission in eight wind and turbulence conditions."""
from concurrent.futures import ProcessPoolExecutor
from sixdof import *
CASES = [((0, 0), .3), ((3, 0), .8), ((-3, 0), .8), ((0, 4), .8), ((0, -4), .8), ((4, 3), 1.2), ((-4, 3), 1.2), ((5, -4), 1.5)]


def fly(a):
    i, (w, s) = a; c, ac, _ = build(); o, _ = mission(c, ac, w, s, seed=10 + i)
    keep = ("success", "time_min", "energy_wh", "coverage", "crosstrack_rms_m", "crosstrack_p95_m", "crosstrack_max_m", "drop_miss_m", "min_airspeed")
    return dict(wind_ne=w, turbulence=s, **{k: o.get(k) for k in keep})


if __name__ == "__main__":
    with ProcessPoolExecutor(4) as ex: r = list(ex.map(fly, enumerate(CASES)))
    (ROOT / "results/robustness.json").write_text(json.dumps(r, indent=1, default=float))
    for x in r: print({k: round(v, 2) if isinstance(v, float) else v for k, v in x.items()})
