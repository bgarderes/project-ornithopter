"""Lowest airspeed over several random gust patterns at the wind limits -> results/gust_margin.json"""
from concurrent.futures import ProcessPoolExecutor
from sixdof import *
CASES = [(w, s, 100 + k) for w, s in (((4, 0), .8), ((0, 4), .8), ((4, 3), 1.2)) for k in range(4)]


def fly(a):
    w, s, k = a; c, ac, _ = build(); o, L = mission(c, ac, w, s, seed=k); vs = float(stall_speed(c, ac.m))
    return dict(wind_ne=w, wind=hypot(*w), turbulence=s, seed=k, success=o["success"], min_airspeed=o.get("min_airspeed"), seconds_below_stall=float((L[:, 4] < vs).sum() * .05), drop_miss_m=o.get("drop_miss_m"))


if __name__ == "__main__":
    with ProcessPoolExecutor(3) as ex: r = list(ex.map(fly, CASES))
    (ROOT / "results/gust_margin.json").write_text(json.dumps(r, indent=1))
    for x in r: print(x)
