"""Interactive rod-clamp gripper calibration & telemetry recorder via live_dashboard.py."""
import argparse, datetime, json, math, pathlib, time, urllib.request

BASE = 'http://127.0.0.1:8765'
OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))
CAL_PATH = pathlib.Path(r'E:\Panthera3D\rod_grip_calibration.json')
TRACE_DIR = pathlib.Path(r'E:\Panthera3D\fishing_dataset\rod_grip_tests')


def api(method, path, body=None):
    data = json.dumps(body).encode('utf-8') if body is not None else None
    headers = {'Content-Type': 'application/json'} if data is not None else {}
    req = urllib.request.Request(BASE + path, data=data, headers=headers, method=method)
    with OPENER.open(req, timeout=8) as r:
        return json.loads(r.read().decode('utf-8'))


def get_g7():
    s = api('GET', '/api/state')
    if not s.get('connected'):
        raise RuntimeError('Dashboard is not connected to Panthera-HT')
    m7 = s['motors'][6]
    if m7['fault'] != 0:
        raise RuntimeError(f'Gripper ID 7 fault=0x{m7["fault"]:02X}')
    return s, m7


def do_open(pos_rad, vel, max_tqu):
    api('POST', '/api/cmd', {'action': 'arm', 'enabled': True})
    res = api('POST', '/api/cmd', {'action': 'gripper', 'pos': pos_rad, 'vel': vel, 'max_tqu': max_tqu})
    if not res.get('ok'):
        raise RuntimeError(f'Open gripper failed: {res}')
    t0 = time.monotonic()
    while time.monotonic() - t0 < 6.0:
        _, m7 = get_g7()
        if abs(m7['pos_rad'] - pos_rad) < 0.04 and abs(m7['vel']) < 0.02:
            break
        time.sleep(0.08)
    _, m7 = get_g7()
    print(f'[OPEN] Gripper settled at {m7["pos_rad"]:.4f} rad ({m7["pos_deg"]:.2f} deg), torque={m7["torque"]:+.4f} Nm, mode={m7["mode"]}, fault={m7["fault"]}', flush=True)


def do_clamp(target_pos, vel, max_tqu, settle_s):
    TRACE_DIR.mkdir(parents=True, exist_ok=True)
    ts_str = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    trace_path = TRACE_DIR / f'rod_grip_trace_{ts_str}.jsonl'

    api('POST', '/api/cmd', {'action': 'arm', 'enabled': True})
    _, m7_start = get_g7()
    start_pos = float(m7_start['pos_rad'])
    print(f'[CLAMP] Start={start_pos:.4f} rad ({m7_start["pos_deg"]:.2f} deg) -> target={target_pos:.4f} rad, vel={vel:.2f} rad/s, max_tqu={max_tqu:.2f} Nm', flush=True)

    res = api('POST', '/api/cmd', {'action': 'gripper', 'pos': target_pos, 'vel': vel, 'max_tqu': max_tqu})
    if not res.get('ok'):
        raise RuntimeError(f'Clamp gripper failed: {res}')

    t0 = time.monotonic()
    samples = []
    contact_sample = None
    quiet_since = None

    with trace_path.open('w', encoding='utf-8') as f:
        while time.monotonic() - t0 < 8.0:
            elapsed = time.monotonic() - t0
            s, m7 = get_g7()
            rec = {
                'elapsed_s': round(elapsed, 4),
                'pos_rad': float(m7['pos_rad']),
                'pos_deg': float(m7['pos_deg']),
                'vel_rad_s': float(m7['vel']),
                'torque_nm': float(m7['torque']),
                'mode': int(m7['mode']),
                'fault': int(m7['fault']),
                'stamp': float(m7['stamp']),
            }
            samples.append(rec)
            f.write(json.dumps(rec, ensure_ascii=False) + '\n')

            if contact_sample is None and elapsed > 0.15 and abs(rec['torque_nm']) >= 0.05:
                contact_sample = rec

            if elapsed > 0.5 and abs(rec['vel_rad_s']) <= 0.025:
                if quiet_since is None:
                    quiet_since = elapsed
                elif elapsed - quiet_since >= settle_s:
                    break
            else:
                quiet_since = None
            time.sleep(0.04)

    tail = samples[-max(1, min(15, len(samples))):]
    settled_pos = sum(x['pos_rad'] for x in tail) / len(tail)
    settled_tqe = sum(x['torque_nm'] for x in tail) / len(tail)
    peak_tqe = max(abs(x['torque_nm']) for x in samples)
    hold_cmd = round(max(0.0, settled_pos - 0.04), 4)

    snap = api('POST', '/api/snapshot')
    cal = {
        'timestamp': ts_str,
        'mode': 'hold_rod_continuously',
        'open_pos_rad': round(start_pos, 4),
        'clamp_target_rad': round(target_pos, 4),
        'clamp_vel_rad_s': round(vel, 3),
        'hold_torque_nm': round(max_tqu, 3),
        'contact_pos_rad': round(contact_sample['pos_rad'], 4) if contact_sample else None,
        'contact_pos_deg': round(contact_sample['pos_deg'], 2) if contact_sample else None,
        'contact_elapsed_s': contact_sample['elapsed_s'] if contact_sample else None,
        'settled_pos_rad': round(settled_pos, 4),
        'settled_pos_deg': round(math.degrees(settled_pos), 2),
        'settled_torque_nm': round(settled_tqe, 4),
        'peak_torque_nm': round(peak_tqe, 4),
        'hold_cmd_rad': hold_cmd,
        'slip_warn_delta_rad': 0.12,
        'sample_count': len(samples),
        'trace_file': str(trace_path),
        'snapshot_dir': snap.get('snapshot_dir'),
    }
    CAL_PATH.write_text(json.dumps(cal, indent=2, ensure_ascii=False), encoding='utf-8')
    print('\n=== ROD GRIP CALIBRATION RECORDED ===', flush=True)
    print(json.dumps(cal, indent=2, ensure_ascii=False), flush=True)
    print(f'[SAVED] {CAL_PATH}', flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--action', choices=['open', 'clamp', 'release'], required=True)
    p.add_argument('--pos', type=float, default=None)
    p.add_argument('--vel', type=float, default=None)
    p.add_argument('--torque', type=float, default=0.25)
    p.add_argument('--settle-s', type=float, default=1.0)
    args = p.parse_args()

    if args.action in ('open', 'release'):
        do_open(args.pos if args.pos is not None else 1.20, args.vel or 0.25, 0.20)
    elif args.action == 'clamp':
        do_clamp(args.pos if args.pos is not None else 0.04, args.vel or 0.15, args.torque, args.settle_s)


if __name__ == '__main__':
    main()
