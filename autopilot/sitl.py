"""Fly the real ArduPlane code against our own 6-DOF aircraft model.

python autopilot/sitl.py mission|rc_fbwa|rc_auto|battery|fence_radius|fence_height|override|gps_loss|release_lock
Each run writes results/sitl/<name>.json. Uses the official simulator build in ~/.local/ardupilot-sitl.
Physics link: ArduPilot JSON interface (UDP). Pilot sticks: simulated RC receiver (UDP)."""
import os
for _k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"): os.environ[_k] = "1"      # many small processes; keep memory low
import multiprocessing as mp, socket, struct, subprocess, sys, tempfile, time
from pathlib import Path
R = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(R / "sim"), str(R / "analysis"), str(R / "autopilot")]
from sixdof import *
import generate

SITL = Path.home() / ".local/ardupilot-sitl"
HOME = (-35.363262, 149.165237, 584.0)          # ArduPilot's standard test site; not our field
NAMES = ["mission", "mission_w2", "mission_w3", "mission_w4", "rc_fbwa", "rc_auto", "battery", "fence_radius", "fence_height", "override", "gps_loss", "release_lock", "mission_noas", "mission_noas_w4"]
DEFL = dict(ail=radians(17), ele=radians(20), rud=radians(20))
TARGET = (40.0, -145.0)
WINDS = {"mission": (0, -3), "mission_w2": (4, 0), "mission_w3": (-3, 3), "mission_w4": (0, 5), "mission_noas": (0, -3), "mission_noas_w4": (0, 5)}      # noas: no airspeed sensor      # m/s toward north, east


def thrust(c, thr, V, rho, volt=None):
    """Static balance of battery, motor and propeller: thrust (N) and battery current (A). volt: present battery voltage."""
    volt = volt or c["battery"]["voltage"]
    if thr < .03: return 0.0, 0.0
    pr = c["propulsion"]; D, (a, b, d), (e, f, g), m = pr["prop_diameter"], pr["ct"], pr["cp"], pr["motor"]
    kv = m["kv"] * pi / 30; vm = thr * volt; lo, hi = 1.0, vm * kv / 2 / pi
    for _ in range(22):
        n = (lo + hi) / 2; J = V / (n * D); i = (vm - 2*pi*n/kv) / m["r_ohm"]
        if (i - m["i0"]) / kv * 2*pi*n > rho * n**3 * D**5 * (e + f*J + g*J*J): lo = n
        else: hi = n
    return max(0.0, rho * n*n * D**4 * (a + b*J + d*J*J)), max(0.0, vm * i / pr["esc_efficiency"] / volt)


def aircraft():
    """Aircraft from saved results, which avoids loading the aerodynamics library in every process."""
    c = load(); a, b = (json.loads((ROOT / f"results/{f}.json").read_text()) for f in ("sim_summary", "summary"))
    return c, Aircraft(c, a["derivatives"], b["polar"], b["balance"])


def physics(port, sh, wind, sigma, out):
    c, ac = aircraft(); s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(("127.0.0.1", port)); s.settimeout(1.0)
    x = [0.0] * 12; t = T = 0.0; flying = False; tl = 0; rng = np.random.default_rng(5); gust = np.zeros(3); log = []; drop = None; last = -1; volt = 16.4; m0 = ac.m; V = 0; used = 0.0
    while not sh["stop"].value:
        try: data, addr = s.recvfrom(256)
        except (socket.timeout, ConnectionResetError): continue
        magic, rate, frame = struct.unpack("<HHI", data[:8]); pwm = struct.unpack("<16H", data[8:40])
        if magic != 18458 or frame == last: continue
        last = frame; dt = 1 / max(rate, 50); t += dt
        u = lambda ch: max(-1, min(1, (pwm[ch-1] - 1500) / 500)) if pwm[ch-1] else 0
        thr = max(0, min(1, (pwm[0] - 1000) / 1000)) if pwm[0] else 0; T_, amp = thrust(c, thr, V, ac.rho, volt); T += (T_ - T) * min(1, dt / .1); used += (amp + .35) * dt / 3.6
        w = (0, 0, 0); acc = (0, 0, -9.81)
        if not flying and sh["launch"].value and thr > .5: flying = True; tl = t; x = [0, 0, 1.8] + [0.5, 0, 0, 0, radians(12), 0, 0, 0, 0]
        if flying:
            k = math.exp(-14 * dt / 50); gust = k * gust + rng.normal(0, sigma * math.sqrt(1 - k*k), 3); w = (wind[0] + gust[0], wind[1] + gust[1], .5 * gust[2])
            if t - tl < .65:                                           # hand launch at 7 m/s: 10 m/s2 along the nose, attitude held by the thrower
                x[3] += 10 * dt; x[0] += x[3]*cos(x[7])*dt; x[2] += x[3]*sin(x[7])*dt; acc = (10 + 9.81*sin(x[7]), 0, -9.81*cos(x[7])); V = x[3]
            else:
                uu = (T, -u(5)*DEFL["ele"], (u(3)+u(4))/2*DEFL["ail"], u(7)*DEFL["rud"]); d = ac.deriv(x, uu, w)[0]; U, Vb, W, ph, th = x[3:8]; p, q, r = x[9:12]
                acc = (d[3] + 9.81*sin(th) - r*Vb + q*W, d[4] - 9.81*cos(th)*sin(ph) + r*U - p*W, d[5] - 9.81*cos(th)*cos(ph) - q*U + p*Vb)
                x, V, _ = ac.step(x, uu, w, dt); x[8] = wrap(x[8])
                if x[2] < 0: flying = False; sh["crash"].value = 1; x[2] = 0; x[3:8] = [0]*5; x[9:12] = [0]*3
        if sh["armed"].value and pwm[5] > 1500 and drop is None and flying:
            drop = dict(t=t, north=x[0], east=x[1], height=x[2], airspeed=V, miss=payload_miss(c, x, x[8], V, w, wind, TARGET)); ac.m = m0 - c["mass"]["payload"]
        ph, th, ps = x[6:9]; ve = ac.ground_velocity(x); vd = -(x[3]*sin(th) - x[4]*sin(ph)*cos(th) - x[5]*cos(ph)*cos(th))
        volt = 16.4 - 3.4 * used / (1000 * c["battery"]["capacity_ah"]) - .05 * amp
        msg = dict(timestamp=t, imu=dict(gyro=[float(v) for v in x[9:12]], accel_body=[float(v) for v in acc]), position=[float(x[0]), float(x[1]), float(-x[2])],
                   attitude=[float(ph), float(th), float(ps)], velocity=[float(ve[0]), float(ve[1]), float(vd)], airspeed=float(V), battery=dict(voltage=float(volt), current=float(amp + .35)))
        s.sendto(("\n" + json.dumps(msg) + "\n").encode(), addr); sh["t"].value = t
        if frame % 20 == 0: log.append((t, x[0], x[1], x[2], V, degrees(ph), degrees(th), pwm[5], used, thr))
    np.savez(out, log=np.array(log), drop=json.dumps(drop, default=float))


class Run:
    def __init__(s, name, wind=(0.0, 0.0), sigma=.6, extra=None):
        from pymavlink import mavutil
        s.mu, s.name, s.wind = mavutil, name, wind; i = NAMES.index(name) + 1; s.dir = Path(tempfile.mkdtemp(prefix=f"sitl_{name}_")); s.events = []
        c = load(); par = "\n".join(f"{k} {v:g}" for _, ps in generate.params(c) for k, v in ps)
        par += ("" if "noas" in name else "\nARSPD_TYPE 100\nARSPD_USE 1") + "\nBATT_MONITOR 4\nSIM_RATE_HZ 300\nSCHED_LOOP_RATE 50\nLOG_DISARMED 0\n" + "\n".join(f"{k} {v:g}" for k, v in (extra or {}).items()) + "\n"
        (s.dir / "p.parm").write_text(par)
        s.sh = {k: mp.Value("d", 0) for k in ("stop", "launch", "armed", "crash", "t")}; s.npz = s.dir / "truth.npz"
        s.phys = mp.Process(target=physics, args=(9002 + 10*i, s.sh, wind, sigma, str(s.npz)), daemon=True); s.phys.start()
        s.m = mavutil.mavlink_connection(f"udpin:127.0.0.1:{14600+i}", source_system=255); s.log = open(s.dir / "sitl.log", "w")
        s.proc = subprocess.Popen([str(SITL / "ArduPlane.exe"), "--model", "JSON:127.0.0.1", "-I", str(i), "--home", ",".join(map(str, HOME)) + ",0", "--defaults", "p.parm", "--wipe", "--speedup", "6",
                                   "--serial0", f"udpclient:127.0.0.1:{14600+i}"], cwd=s.dir, stdout=s.log, stderr=subprocess.STDOUT)
        s.rcs = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.rcp = ("127.0.0.1", 5501 + 10*i); s.rc = [1500, 1500, 1000, 1500, 1500, 1000, 1000, 1000]; s.mode = None; s.armed = False; s.pos = None; s.wp = -1; s.pwm = None; s.fix = None

    def pump(s, until=None, sim=60, wall=100):
        """Process messages until the condition holds; returns True if it did. Limits in simulated and real seconds."""
        t0, w0, hb = s.sh["t"].value, time.time(), 0
        while s.sh["t"].value - t0 < sim and time.time() - w0 < wall and s.proc.poll() is None:
            now = time.time()
            if now - hb > .02: hb = now; s.rcs.sendto(struct.pack("<8H", *s.rc), s.rcp)
            m = s.m.recv_match(blocking=True, timeout=.02)
            while m:
                ty = m.get_type()
                if ty == "HEARTBEAT" and m.get_srcComponent() == 1:
                    md = s.mu.mode_string_v10(m); s.armed = bool(m.base_mode & 128); s.sh["armed"].value = s.armed
                    if md != s.mode: s.mode = md; s.events.append((round(s.sh["t"].value, 1), "MODE " + md))
                elif ty == "STATUSTEXT": s.events.append((round(s.sh["t"].value, 1), m.text))
                elif ty == "GLOBAL_POSITION_INT": s.pos = (radians(m.lat/1e7 - HOME[0])*6378137, radians(m.lon/1e7 - HOME[1])*6378137*cos(radians(HOME[0])), m.relative_alt/1000)
                elif ty == "GPS_RAW_INT": s.fix = m.fix_type
                elif ty == "MISSION_CURRENT": s.wp = m.seq
                elif ty == "SERVO_OUTPUT_RAW": s.pwm = m
                s.last = m
                if until and until(): return True
                m = s.m.recv_match(blocking=False)
            if until and until(): return True
        return False

    def set(s, k, v):
        """Set a parameter and require the autopilot to confirm it."""
        for _ in range(5):
            s.m.mav.param_set_send(1, 1, k.encode(), float(v), 9)
            if s.pump(lambda: s.last.get_type() == "PARAM_VALUE" and s.last.param_id == k and abs(s.last.param_value - v) < 1e-3, sim=2): return
        raise AssertionError(f"parameter {k} not accepted")

    def said(s, *words): return any(w.lower() in e[1].lower() for e in s.events for w in words)

    def start(s):
        assert s.m.wait_heartbeat(timeout=40), "no heartbeat"; s.m.target_system, s.m.target_component = 1, 1
        for i, hz in ((0, 4),): s.m.mav.request_data_stream_send(1, 1, i, hz, 1)
        wind_from = degrees(atan2(-s.wind[1], -s.wind[0])) % 360; items, _ = generate.mission(load(), wind_from, hypot(*s.wind), TARGET); n = len(items) + 1
        s.m.mav.mission_count_send(1, 1, n); done = 0
        while done < n:
            r = s.m.recv_match(type=["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"], blocking=True, timeout=15); assert r, "mission upload stalled"
            if r.get_type() == "MISSION_ACK": assert r.type == 0, r; break
            q = r.seq
            if q == 0: a = (0, 16, 0, 0, 0, 0, HOME[0], HOME[1], 0)
            else:
                _, cmd, p1, p2, p3, p4, N, E, h = items[q-1]; la, lo = generate.offset(HOME[0], HOME[1], N, E) if N is not None else (0, 0); a = (3, cmd, p1, p2, p3, p4, la, lo, h)
            s.m.mav.mission_item_int_send(1, 1, q, a[0], a[1], 0, 1, *a[2:6], int(a[6]*1e7), int(a[7]*1e7), a[8]); done = max(done, q + (r.get_type() == "never"))
        s.items = items; s.rc[4] = 1500; ok = False
        for _ in range(25):                                          # arm as the pilot would: only when every pre-arm check passes
            s.pump(sim=5); s.m.mav.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)
            if s.pump(lambda: s.armed, sim=2): ok = True; break
        assert ok, f"did not arm: {s.events[-6:]}"

    def launch(s, height=40):
        s.rc[1] = 1620; s.rc[2] = 1850; s.pump(sim=1); s.sh["launch"].value = 1
        assert s.pump(lambda: s.pos and s.pos[2] > height, sim=60), f"climb failed {s.pos} {s.events[-5:]}"
        s.rc[1] = 1500; s.rc[2] = 1500

    def auto(s): s.rc[4] = 1900; assert s.pump(lambda: s.mode == "AUTO", sim=5), "AUTO refused"
    def time(s): return s.sh["t"].value

    def finish(s, **res):
        s.pump(sim=.3); s.sh["stop"].value = 1; s.phys.join(10); s.proc.terminate(); s.log.close(); z = np.load(s.npz, allow_pickle=False); L = z["log"]
        fl = L[L[:, 3] > 5]; res.update(name=s.name, crashed=bool(s.sh["crash"].value), drop=json.loads(str(z["drop"])), max_radius=float(np.hypot(L[:, 1], L[:, 2]).max()), max_height=float(L[:, 3].max()),
                                        min_airspeed=float(fl[15:, 4].min()) if len(fl) > 20 else None, events=s.events, log_dir=s.dir.name if hasattr(s.dir, "name") else Path(s.dir).name)
        (R / "results/sitl").mkdir(exist_ok=True); np.savez_compressed(R / f"results/sitl/{s.name}.npz", log=L); return res


def quality(name):
    """Lane error, photo coverage and energy measured from the true track."""
    L = np.load(R / f"results/sitl/{name}.npz")["log"]; c = load(); sv = survey(c); sv_ = c["mission"]["survey"]; g = np.arange(2.5, 200, 5); cov = np.zeros((40, 40), bool); err = []; last = -9
    lanes = np.array([-100 + k * sv["line_spacing"] for k in range(sv["lines"])]); hd = np.gradient(L[:, 1], L[:, 0])
    for (t, n, e, h, V, roll, pit, *_), vn in zip(L, hd):
        if 0 <= n <= 200 and abs(h - sv_["altitude"]) < 6 and abs(vn) > 7 and abs(roll) < 20:
            err.append(np.min(abs(lanes - e)))
            if t - last >= sv_["camera_interval"]:
                last = t; y = e - h * math.tan(radians(roll)); cov |= (abs(g[:, None] - n) < h * math.tan(radians(sv_["vfov_deg"]/2))) & (abs(g[None, :] - 100 - y) < h * math.tan(radians(sv_["hfov_deg"]/2)))
    fl = L[L[:, 3] > 5]; return dict(coverage=float(cov.mean()), lane_error_p95=float(np.percentile(err, 95)), energy_mah=float(L[-1, 8]), flight_min=float((fl[-1, 0] - fl[0, 0]) / 60))


def scenario(name):
    wind = WINDS.get(name, (0.0, 0.0)); s = Run(name, wind, sigma=1.0 if name.endswith("w4") else .6); ok = False; info = {}
    try:
        s.start()
        if name == "release_lock":
            bad = []                                                # every parameter must exist in this firmware and hold our value
            for k, v in ((k, v) for _, ps in generate.params(load()) for k, v in ps if not k.startswith("ARSPD_")):
                got = False
                for _ in range(4):
                    s.m.mav.param_request_read_send(1, 1, k.encode(), -1)
                    if s.pump(lambda: s.last.get_type() == "PARAM_VALUE" and s.last.param_id == k, sim=3): got = abs(s.last.param_value - v) < 1e-3; break
                if not got: bad.append(k)
            before = s.pwm.servo6_raw if s.pwm else None; s.m.mav.command_long_send(1, 1, 400, 0, 0, 0, 0, 0, 0, 0, 0); s.pump(lambda: not s.armed, sim=5); s.m.mav.command_long_send(1, 1, 183, 0, 6, 1900, 0, 0, 0, 0, 0); s.pump(sim=3)
            info = dict(parameters_not_accepted=bad, pwm_before=before, pwm_after_disarmed_command=s.pwm.servo6_raw); ok = s.pwm.servo6_raw < 1500; return s.finish(passed=ok, **info)
        s.launch()
        if name in WINDS:
            s.auto(); n = len(s.items); ok = s.pump(lambda: s.mode == "RTL" or s.wp >= n, sim=900, wall=400); s.pump(sim=40)
        elif name in ("rc_fbwa", "rc_auto"):
            if name == "rc_auto": s.auto(); s.pump(sim=25)
            t = s.time(); s.set("SIM_RC_FAIL", 1); ok = s.pump(lambda: s.mode == "RTL", sim=20); info = dict(seconds_to_rtl=s.time() - t); s.pump(sim=60); info["distance_after_60s"] = hypot(*s.pos[:2]); ok = ok and info["distance_after_60s"] < 120
        elif name == "battery":
            s.auto(); s.pump(sim=25); t = s.time(); s.set("BATT_LOW_VOLT", 17.5); ok = s.pump(lambda: s.mode == "RTL", sim=30); info = dict(seconds_to_rtl=s.time() - t)
        elif name == "fence_radius":
            s.rc[2] = 1600; t = s.time(); ok = s.pump(lambda: s.mode == "RTL", sim=90); info = dict(radius_at_rtl=hypot(*s.pos[:2])); s.pump(sim=50); info["radius_after"] = hypot(*s.pos[:2]); ok = ok and s.said("circle fence")
        elif name == "fence_height":
            s.rc[1] = 1900; s.rc[2] = 1900; s.rc[0] = 1900; ok = s.pump(lambda: s.mode == "RTL", sim=90); info = dict(height_at_rtl=s.pos[2]); s.rc[1] = 1500; s.rc[0] = 1500; s.pump(sim=30); info["height_after"] = s.pos[2]; ok = ok and s.said("alt fence")
        elif name == "override":
            s.auto(); s.pump(sim=20); t = s.time(); s.rc[7] = 1900; a = s.pump(lambda: s.mode == "MANUAL", sim=5); dt1 = s.time() - t; s.rc[7] = 1000; s.rc[4] = 1500; s.pump(sim=4); s.auto(); s.pump(sim=5); s.rc[4] = 1100; t = s.time(); b = s.pump(lambda: s.mode == "MANUAL", sim=5)
            info = dict(override_switch_s=dt1, mode_switch_s=s.time() - t); ok = a and b
        elif name == "gps_loss":
            s.auto(); s.pump(sim=30); s.set("SIM_GPS1_ENABLE", 0); s.pump(sim=30); info = dict(mode_after_30s=s.mode, estimated_height=s.pos[2], gps_fix=s.fix); ok = not s.sh["crash"].value and s.fix < 2; s.rc[4] = 1100; ok = s.pump(lambda: s.mode == "MANUAL", sim=5) and ok
    except AssertionError as e: info["error"] = str(e)[:900]; ok = False
    if name in WINDS: info["wind"] = wind
    res = s.finish(passed=bool(ok), **info)
    if name in WINDS and "error" not in info: res.update(quality(name)); res["passed"] = bool(res["passed"] and res["drop"] and res["drop"]["miss"] <= 10 and res["coverage"] >= .95)
    res["passed"] = res["passed"] and (not res["crashed"] or name == "gps_loss" and ok); return res


if __name__ == "__main__":
    n = sys.argv[1]; r = scenario(n); (R / f"results/sitl/{n}.json").write_text(json.dumps(r, indent=1, default=float))
    print(json.dumps({k: v for k, v in r.items() if k != "events"}, default=float)); [print(*e) for e in r["events"][-25:]]
