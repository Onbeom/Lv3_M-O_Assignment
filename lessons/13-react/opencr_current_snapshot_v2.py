#!/usr/bin/env python3
"""READ-ONLY OpenCR snapshot with arm present current and battery voltage. v2 (2026-12-07 arm-drop follow-up)
= opencr_current_snapshot.py 3621f7d9 + address 42 + separate addendum/budget files; nothing else changed.

Reads, 5 samples >= 0.5 s apart, each with host time and firmware millis:
  10 millis(4) 16 connect_manipulator(1) 148 connect_wheels(1) 149 torque_wheels(1) 199 torque_joints(1)
  224/228/232/236 present position j1..j4 (4, signed) 240 gripper (4)
  42 battery voltage (4, unsigned integer x100: fw turtlebot3.cpp bat_voltage_x100, driver opencr.cpp 0.01 * int32)
  264/266/268/270 present current j1..j4 (int16, x 2.69 mA)
No hardware-error item exists in the OpenCR control table (opencr_control_table.hpp lists only device_status 18 for the
board), so none is read. NO write of any kind: the packet wrapper raises on every write API.
Budget: 1 per boot in reports/current_snapshot_v2_budget.json (separate from r6_pose_operator's operation_budget.json and
from capture_move_state.json, which are not touched). Requires operation_addendum_current_snapshot_v2.json bound to the
release manifest and this file's SHA.

    python3 -B opencr_current_snapshot_v2.py --read      # on the Pi, inside the release folder, nothing else on /dev/opencr
"""
import argparse
import fcntl
import hashlib
import json
import time
from datetime import datetime, timezone
from pathlib import Path

ALLOW = {10: 4, 16: 1, 42: 4, 148: 1, 149: 1, 199: 1, 224: 4, 228: 4, 232: 4, 236: 4, 240: 4, 264: 2, 266: 2, 268: 2, 270: 2}
CURRENT = (264, 266, 268, 270)
MA_PER_UNIT = 2.69
SAMPLES, INTERVAL_S = 5, .6
ADDENDUM = 'operation_addendum_current_snapshot_v2.json'
BUDGET = 'current_snapshot_v2_budget.json'


class ReadOnlyPacket:
    """Only readTxRx on ID 200 with allowlisted (address, length). Any write API raises before touching the bus."""
    def __init__(self, packet):
        self._p = packet
        self.read_calls = 0

    def readTxRx(self, port, ident, address, length):
        if ident != 200 or ALLOW.get(address) != length:
            raise ValueError('READ not allowlisted %r/%r' % (address, length))
        self.read_calls += 1
        return self._p.readTxRx(port, ident, address, length)

    def __getattr__(self, name):
        if name.startswith('write') or name.startswith('reg') or name in ('action', 'factoryReset', 'reboot', 'syncWriteTxOnly', 'bulkWriteTxOnly'):
            raise PermissionError('write API forbidden in read-only snapshot: ' + name)
        raise AttributeError(name)


def read(packet, port, address):
    n = ALLOW[address]
    data, comm, err = packet.readTxRx(port, 200, address, n)
    if comm != 0 or err != 0:
        raise RuntimeError('READ error %r' % ((address, comm, err),))
    if not isinstance(data, (list, tuple)) or len(data) != n or any(type(v) is not int or not 0 <= v <= 255 for v in data):
        raise ValueError('truncated READ %d' % address)
    return int.from_bytes(bytes(data), 'little', signed=address >= 224)


def sample(packet, port, clock=time.time):
    t0 = clock()
    v = {a: read(packet, port, a) for a in ALLOW}
    return dict(host_time=t0, firmware_millis=v[10], connect_manipulator=v[16], battery_v=round(v[42] / 100., 2), connect_wheels=v[148],
                torque_wheels=v[149], torque_joints=v[199], present_ticks=[v[a] for a in (224, 228, 232, 236)],
                gripper_tick=v[240], current_units=[v[a] for a in CURRENT],
                current_ma=[round(v[a] * MA_PER_UNIT, 1) for a in CURRENT])


def judge(rows):
    """Lv3 rule: ticks wobble (+-1..2) and current non-zero and changing -> mailbox alive; bit-identical -> stale suspect."""
    ms = [r['firmware_millis'] for r in rows]
    fw_advancing = all(0 < (b - a) % 2 ** 32 < 5000 for a, b in zip(ms, ms[1:]))
    same_pos = all(r['present_ticks'] == rows[0]['present_ticks'] for r in rows)
    same_cur = all(r['current_units'] == rows[0]['current_units'] for r in rows)
    cur_nonzero = any(any(c != 0 for c in r['current_units']) for r in rows)
    verdict = 'stale_suspect' if (same_pos and same_cur) else ('mailbox_alive' if cur_nonzero and not same_cur else 'inconclusive')
    peak = [max(abs(r['current_ma'][j]) for r in rows) for j in range(4)]
    return dict(verdict=verdict, firmware_advancing=fw_advancing, positions_identical=same_pos, currents_identical=same_cur,
                current_nonzero=cur_nonzero, peak_abs_current_ma=peak, j2_j3_over_400ma=peak[1] > 400 or peak[2] > 400)


def check_addendum(folder):
    folder = Path(folder)
    a = json.loads((folder / ADDENDUM).read_text())
    if a.get('manifest_sha256') != hashlib.sha256((folder / 'manifest.json').read_bytes()).hexdigest():
        raise ValueError('addendum not bound to this release manifest')
    if a.get('tool_sha256') != hashlib.sha256(Path(__file__).read_bytes()).hexdigest():
        raise ValueError('addendum not bound to this tool file')
    if a.get('action') != 'read-only-current-snapshot-v2' or a.get('budget_per_boot') != 1 or not a.get('review_turn'):
        raise ValueError('addendum action/budget/review missing')
    return a


def take_budget(folder, boot_id):
    d = Path(folder) / 'reports'; d.mkdir(exist_ok=True)
    with open(d / '.current_snapshot_v2.lock', 'a+') as lk:
        fcntl.flock(lk, fcntl.LOCK_EX)
        p = d / BUDGET
        data = json.loads(p.read_text()) if p.exists() else {}
        if data.get(boot_id, 0) >= 1:
            raise RuntimeError('current snapshot budget for this boot already used')
        data[boot_id] = data.get(boot_id, 0) + 1
        tmp = d / (BUDGET + '.tmp'); tmp.write_text(json.dumps(data, indent=1)); tmp.replace(p)


def probe(sdk, device, users, lock, sleep=time.sleep, clock=time.time):
    if users(device):
        raise RuntimeError('serial device already in use')
    port = sdk.PortHandler(device); rows = []; errors = []; locked = False; pk = None
    try:
        if not port.setBaudRate(1000000):
            raise RuntimeError('serial open/baud failed')
        lock(port, True); locked = True
        if users(device):
            raise RuntimeError('competing serial user after open')
        pk = ReadOnlyPacket(sdk.PacketHandler(2.0))
        for i in range(SAMPLES):
            rows.append(sample(pk, port, clock))
            if i + 1 < SAMPLES:
                sleep(INTERVAL_S)
    finally:
        if locked:
            try: lock(port, False)
            except Exception as e: errors.append(repr(e))
        try: port.closePort()
        except Exception as e: errors.append(repr(e))
    return dict(samples=rows, read_calls=pk.read_calls if pk else 0, write_calls=0, cleanup_errors=errors)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--read', action='store_true'); ap.add_argument('--device', default='/dev/opencr')
    a = ap.parse_args(argv)
    folder = Path(__file__).resolve().parent
    from r6_pose_operator import verify_release, idle_robot, verify_sdk
    from opencr_readonly import serial_users, exclusive
    verify_release(folder); addendum = check_addendum(folder)
    if not a.read:
        print(json.dumps(dict(mode='inspect', addendum_review=addendum['review_turn'], samples=SAMPLES, interval_s=INTERVAL_S, port_opened=False)))
        return 0
    idle_robot(); verify_sdk(folder / 'reviewed_sdk_sources.json')
    boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    take_budget(folder, boot)
    import dynamixel_sdk
    res = probe(dynamixel_sdk, a.device, serial_users, exclusive)
    res.update(judge(res['samples']), battery_v=[r['battery_v'] for r in res['samples']],
               present_ticks=res['samples'][-1]['present_ticks'], torque_joints=[r['torque_joints'] for r in res['samples']], boot_id=boot, limitation='5 x 0.6 s window; identical values over 2.4 s only SUGGEST stale')
    out = folder / 'reports' / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-current-snapshot-v2.json')
    with open(out, 'x') as f:
        json.dump(res, f, indent=1)
    print(json.dumps({k: res[k] for k in ('battery_v', 'present_ticks', 'torque_joints', 'verdict', 'firmware_advancing', 'positions_identical', 'currents_identical', 'peak_abs_current_ma', 'j2_j3_over_400ma')}))
    print('report: ' + str(out))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
