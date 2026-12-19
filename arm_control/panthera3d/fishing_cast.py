"""Fast, fluid, Pinocchio-verified fishing-rod cast choreography via live_dashboard.py.
Automatically holds the fishing rod continuously without releasing when rod_grip_calibration.json exists
(or --hold-rod is specified)."""
import argparse, json, math, pathlib, time, urllib.request

BASE = 'http://127.0.0.1:8765'
OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))
CAL_PATH = pathlib.Path(r'E:\Panthera3D\rod_grip_calibration.json')


def api(method, path, body=None):
    data = json.dumps(body).encode('utf-8') if body is not None else None
    headers = {'Content-Type': 'application/json'} if data is not None else {}
    req = urllib.request.Request(BASE + path, data=data, headers=headers, method=method)
    with OPENER.open(req, timeout=8) as r:
        return json.loads(r.read().decode('utf-8'))


def load_rod_cal():
    if CAL_PATH.exists():
        return json.loads(CAL_PATH.read_text(encoding='utf-8'))
    return None


def wait_idle(label, timeout=35.0, track_tip_speed=False, rod_cal=None):
    t0 = time.monotonic()
    prev_tip, prev_t = None, None
    peak_tip_ms = 0.0
    peak_j_vel = 0.0
    peak_tqe = 0.0
    while time.monotonic() - t0 < timeout:
        s = api('GET', '/api/state')
        if not s.get('connected'):
            raise RuntimeError(f'Robot disconnected during {label}')
        for m in s['motors']:
            if m['fault'] != 0:
                raise RuntimeError(f'Motor ID {m["id"]} fault={m["fault"]} during {label}')
            peak_j_vel = max(peak_j_vel, abs(float(m['vel'])))
            peak_tqe = max(peak_tqe, abs(float(m['torque'])))
        if rod_cal is not None:
            g_pos = float(s['motors'][6]['pos_rad'])
            if abs(g_pos - float(rod_cal['settled_pos_rad'])) > float(rod_cal.get('slip_warn_delta_rad', 0.15)):
                print(f'  [WARN] Gripper pos shifted during {label}: {g_pos:.3f} vs calibrated {rod_cal["settled_pos_rad"]:.3f} rad', flush=True)
        if track_tip_speed:
            tip = s['gripper_xyz_mm']
            now = float(s['ts'])
            if prev_tip is not None and now > prev_t:
                dist_m = math.sqrt(sum((a - b) ** 2 for a, b in zip(tip, prev_tip))) / 1000.0
                spd = dist_m / (now - prev_t)
                if spd < 5.0:
                    peak_tip_ms = max(peak_tip_ms, spd)
            prev_tip, prev_t = tip, now
        if not s['control']['busy']:
            return s, peak_tip_ms, peak_j_vel, peak_tqe
        time.sleep(0.06)
    raise RuntimeError(f'Timeout waiting for {label}')


def goto(q_rad, vel, label, track=False, rod_cal=None):
    api('POST', '/api/cmd', {'action': 'set_vel', 'vel': vel})
    res = api('POST', '/api/cmd', {'action': 'goto', 'q_rad': q_rad})
    if not res.get('ok'):
        raise RuntimeError(f'{label} rejected: {res}')
    return wait_idle(label, track_tip_speed=track, rod_cal=rod_cal)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--release-line', action='store_true', help='Open gripper mid-cast (ONLY when NOT holding a real rod!)')
    p.add_argument('--cast-vel', type=float, default=0.48, help='Forward cast velocity rad/s (default 0.48 for real-rod test)')
    p.add_argument('--hook-vel', type=float, default=0.52, help='Hook-set velocity rad/s (default 0.52)')
    args = p.parse_args()

    rod_cal = None if args.release_line else load_rod_cal()
    hold_rod = not args.release_line
    hold_cmd = float(rod_cal['hold_cmd_rad']) if rod_cal else 0.04
    hold_tqe = float(rod_cal['hold_torque_nm']) if rod_cal else 0.25

    s0 = api('GET', '/api/state')
    if not s0.get('connected'):
        raise RuntimeError('Dashboard is not connected to Panthera-HT')
    j1 = float(s0['motors'][0]['pos_rad'])
    print(f'[FAST-CAST] Start J1={j1:+.3f} rad | hold_rod={hold_rod} (cmd={hold_cmd:.3f} rad, max_tqu={hold_tqe:.2f} Nm)', flush=True)

    try:
        api('POST', '/api/cmd', {'action': 'arm', 'enabled': True})
        api('POST', '/api/cmd', {'action': 'set_vel', 'vel': 0.28})
        api('POST', '/api/cmd', {'action': 'gripper', 'pos': hold_cmd, 'vel': 0.20, 'max_tqu': hold_tqe})

        print('[1/6] 举竿起势：夹爪持续紧握鱼竿，安全展开到中心持竿位 (0.25 rad/s)...', flush=True)
        api('POST', '/api/cmd', {'action': 'set_vel', 'vel': 0.25})
        api('POST', '/api/cmd', {'action': 'unfold'})
        wait_idle('unfold', timeout=40.0, rod_cal=rod_cal)

        print('[2/6] 蓄力后拉：紧凑过顶后拉 (0.26 rad/s)...', flush=True)
        s, _, _, _ = goto([j1, 0.90, 1.90, 0.65, 0.0, 0.0], 0.26, 'cast_back', rod_cal=rod_cal)
        print(f'  后拉到位 tip={s["gripper_xyz_mm"]} mm, gripper={s["motors"][6]["pos_rad"]:.3f} rad, g_tqe={s["motors"][6]["torque"]:+.3f} Nm', flush=True)
        snap_b = api('POST', '/api/snapshot')
        print(f'  [SNAP:rod_backswing] {snap_b["snapshot_dir"]}', flush=True)
        time.sleep(0.45)

        print(f'[3/6] 连续甩竿抛钩 ({args.cast_vel:.2f} rad/s 一次过顶弧线) — 夹爪全程紧握鱼竿不放！', flush=True)
        api('POST', '/api/cmd', {'action': 'set_vel', 'vel': args.cast_vel})
        res = api('POST', '/api/cmd', {'action': 'goto', 'q_rad': [j1, 1.62, 1.72, -0.45, 0.0, 0.0]})
        if not res.get('ok'):
            raise RuntimeError(f'cast_fwd rejected: {res}')
        t_cast = time.monotonic()
        released = False
        prev_tip, prev_t = None, None
        peak_tip_ms = peak_j_vel = peak_tqe = 0.0
        while time.monotonic() - t_cast < 20.0:
            s = api('GET', '/api/state')
            for m in s['motors']:
                if m['fault'] != 0:
                    raise RuntimeError(f'Motor ID {m["id"]} fault={m["fault"]} during cast_fwd')
                peak_j_vel = max(peak_j_vel, abs(float(m['vel'])))
                peak_tqe = max(peak_tqe, abs(float(m['torque'])))
            tip = s['gripper_xyz_mm']
            now = float(s['ts'])
            if prev_tip is not None and now > prev_t:
                spd = math.sqrt(sum((a - b) ** 2 for a, b in zip(tip, prev_tip))) / 1000.0 / (now - prev_t)
                if spd < 5.0:
                    peak_tip_ms = max(peak_tip_ms, spd)
            prev_tip, prev_t = tip, now
            if (not hold_rod) and (not released) and (time.monotonic() - t_cast) >= 0.85:
                api('POST', '/api/cmd', {'action': 'gripper', 'pos': 0.80})
                released = True
            if not s['control']['busy']:
                break
            time.sleep(0.05)
        cast_dt = time.monotonic() - t_cast
        print(f'  甩竿完成! dt={cast_dt:.2f}s, 末端峰值线速度={peak_tip_ms:.2f} m/s, 关节峰值={peak_j_vel:.2f} rad/s, 峰值力矩={peak_tqe:.2f} Nm', flush=True)
        print(f'  落竿姿态 tip={s["gripper_xyz_mm"]} mm, gripper={s["motors"][6]["pos_rad"]:.3f} rad, g_tqe={s["motors"][6]["torque"]:+.3f} Nm', flush=True)
        snap = api('POST', '/api/snapshot')
        print(f'  [SNAP:fast_cast_end] {snap["snapshot_dir"]}', flush=True)
        time.sleep(0.9)

        print(f'[4/6] 中鱼扬竿提拉 ({args.hook_vel:.2f} rad/s) — 夹爪持续紧握鱼竿！', flush=True)
        s, h_spd, h_jvel, h_tqe = goto([j1, 1.38, 1.95, 0.35, 0.0, 0.0], args.hook_vel, 'hook_set', track=True, rod_cal=rod_cal)
        print(f'  扬竿完成! 末端峰值={h_spd:.2f} m/s, 关节峰值={h_jvel:.2f} rad/s, 力矩峰值={h_tqe:.2f} Nm, g_pos={s["motors"][6]["pos_rad"]:.3f} rad', flush=True)
        goto([j1, 1.54, 1.80, -0.20, 0.0, 0.0], 0.45, 'tug_down', rod_cal=rod_cal)
        goto([j1, 1.40, 1.94, 0.30, 0.0, 0.0], args.hook_vel, 'tug_up', rod_cal=rod_cal)
        time.sleep(0.5)

        print('[5/6] 回中心位 (0.28 rad/s)...', flush=True)
        api('POST', '/api/cmd', {'action': 'set_vel', 'vel': 0.28})
        api('POST', '/api/cmd', {'action': 'center'})
        wait_idle('center', timeout=30.0, rod_cal=rod_cal)

        print('[6/6] 平稳两阶段收竿折回初始位 (0.24 rad/s)，夹爪继续保持夹持...', flush=True)
        api('POST', '/api/cmd', {'action': 'set_vel', 'vel': 0.24})
        api('POST', '/api/cmd', {'action': 'fold'})
        t0 = time.monotonic()
        while time.monotonic() - t0 < 45.0:
            s = api('GET', '/api/state')
            if not s['control']['control_active']:
                break
            time.sleep(0.25)
        print(f'  收竿完成! status={s["control"]["status"]}, gripper={s["motors"][6]["pos_rad"]:.3f} rad, g_tqe={s["motors"][6]["torque"]:+.3f} Nm', flush=True)
    except Exception as e:
        print(f'[ERR] {e} -> 尝试安全折回...', flush=True)
        try:
            api('POST', '/api/cmd', {'action': 'set_vel', 'vel': 0.20})
            api('POST', '/api/cmd', {'action': 'fold'})
        except Exception:
            pass
        raise
    finally:
        try:
            api('POST', '/api/cmd', {'action': 'set_vel', 'vel': 0.15})
            api('POST', '/api/cmd', {'action': 'arm', 'enabled': False})
            print('[DONE] 速度已恢复默认 0.15 rad/s 并重新上锁（夹爪保持当前夹持状态）。', flush=True)
        except Exception:
            pass


if __name__ == '__main__':
    main()
