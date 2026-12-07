"""Claude 2026-12-04 independent audit of the candidate OpenCR firmware sources.

File-only: reads artifacts/camera_pose_nominal_v1/pi_firmware_git_sources.json (recovered Git
objects, HEAD 68ec75d8...), the PC hardware driver source in this repo and the existing v12
snapshot receipts. No SDK, serial, ROS, network or device access.
The candidate source is NOT proven to be the installed image; every finding is "candidate".

Run:  python3 lessons/13-react/fw_goal_sync_audit.py [out.json]
"""
import hashlib, json, re, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / 'artifacts/camera_pose_nominal_v1/pi_firmware_git_sources.json'
PC_SYS = ROOT / 'turtlebot3_manipulation_hardware/src/turtlebot3_manipulation_system.cpp'
PC_OCR = ROOT / 'turtlebot3_manipulation_hardware/src/opencr.cpp'
SNAP = ROOT / 'artifacts/pi_readonly_v1'
HEAD = '68ec75d8a400949580ecf263e0105ea9743b878e'


def load_sources(path=SRC):
    d = json.loads(Path(path).read_text())
    if d.get('head') != HEAD:
        raise ValueError('unexpected HEAD')
    out = {}
    for r in d['rows']:
        if hashlib.sha256(r['text'].encode()).hexdigest() != r['sha256']:
            raise ValueError('sha mismatch ' + r['git_path'])
        out[r['git_path'].rsplit('/', 1)[-1]] = r['text'].splitlines()
    return out


def find(lines, pattern, start=0):
    rx = re.compile(pattern)
    for i in range(start, len(lines)):
        if rx.search(lines[i]):
            return i + 1  # 1-based
    raise LookupError(pattern)


def block(lines, first, n):
    return [l.rstrip() for l in lines[first - 1:first - 1 + n]]


def audit(srcs=None, pc_sys=PC_SYS, pc_ocr=PC_OCR, snap_dir=SNAP):
    s = srcs or load_sources()
    tb, drv = s['turtlebot3.cpp'], s['open_manipulator_driver.cpp']
    f = {}

    # F1 boot-time torque ON: driver init() is refused (is_init_ false) but begin() later calls
    # is_connected() (sets is_connected_) then set_torque(true) -> is_ready() true.
    init_call = find(tb, r'manipulator_driver\.init\(\)')
    drv_init_torque = find(drv, r'^\s*set_torque\(true\);')
    drv_is_init = find(drv, r'is_init_ = true;')
    boot_conn = find(tb, r'manipulator_driver\.is_connected\(\) == true')
    boot_on = find(tb, r'manipulator_driver\.set_torque\(true\)', boot_conn - 1)
    wheel_on = find(tb, r'motor_driver\.set_torque\(true\)')
    f['F1_boot_arm_torque_on'] = dict(
        claim='Candidate begin() enables all 5 arm servos (and wheels) at every OpenCR boot when all servos ping.',
        evidence={'turtlebot3.cpp init call': init_call, 'driver init set_torque (refused, before is_init_)': [drv_init_torque, drv_is_init],
                  'turtlebot3.cpp boot is_connected/set_torque(true)': [boot_conn, boot_on], 'turtlebot3.cpp wheel set_torque(true)': wheel_on},
        code=block(tb, boot_conn, 2),
        corrects='Earlier Lv3 note only considered the refused init() call and did not assert boot ON; line %d is a second, effective call.' % boot_on)

    # F2 heartbeat gate makes the on_activate goal commit a no-op in the candidate firmware.
    hb_to = find(tb, r'HEARTBEAT_TIMEOUT_MS = ')
    upd = find(tb, r'^void update_connection_state_with_ros2_node\(\)')
    wr = find(tb, r'case ADDR_GOAL_POSITION_WR_JOINT:')
    pc = Path(pc_sys).read_text().splitlines()
    hb0 = find(pc, r'heartbeat_ = 0;')
    act = find(pc, r'::on_activate\(')
    hb1 = find(pc, r'send_heartbeat\(heartbeat_\+\+\)', act)
    slp = find(pc, r'sleep_for\(std::chrono::seconds\(3\)\)', act)
    setj = find(pc, r'set_joint_positions\(dxl_joint_commands_\)', act)
    on = find(pc, r'joints_torque\(opencr::ON\)', act)
    hb2 = find(pc, r'send_heartbeat\(heartbeat_\+\+\)', on)
    f['F2_on_activate_goal_dropped'] = dict(
        claim=('Only one heartbeat precedes the 3 s IMU wait; connection is true at most ~500 ms after a heartbeat CHANGE '
               '(value 0 on a fresh OpenCR is no change). At the 220/221 commit (>3 s later) connection is false, so the '
               'candidate firmware drops the goal, clears the trigger and the PC still sees a write ACK. Torque ON (199, not '
               'gated) then holds each servo\'s OWN Goal Position register until the first later committed write().'),
        evidence={'turtlebot3.cpp timeout/update/commit gate': [hb_to, upd, wr], 'PC heartbeat_=0': hb0,
                  'PC on_activate heartbeat/sleep3s/set_joint_positions/torque ON/2nd heartbeat': [hb1, slp, setj, on, hb2]},
        code=block(tb, wr, 5),
        consequence='Launch/on_activate is not an exact-current hold; window between ON and first committed goal holds an unverified servo goal.',
        unless='debug_mode (addr14) true, or the installed image differs from this source.')

    # F3 torque readback is an AND over 5 servos.
    gt = find(drv, r'bool OpenManipulatorDriver::get_torque\(\)')
    f['F3_arm_torque_flag_is_AND'] = dict(
        claim='Addr199 readback = 1 only if all 5 report torque 1. Value 0 means "not all ON" (or driver not ready), not per-servo OFF.',
        evidence={'open_manipulator_driver.cpp get_torque': gt}, code=block(drv, gt, 16),
        consequence='Past "both OFF" receipts prove release request ACK + not-all-ON; per-servo OFF was not register-proven (user hand repositioning is separate physical evidence).')

    # F4 silent staleness of mailboxes.
    rg = find(drv, r'bool OpenManipulatorDriver::read_goal_position')
    rd = find(tb, r'case ADDR_GOAL_POSITION_RD:')
    js = find(tb, r'^void update_joint_status')
    f['F4_silent_stale_mailbox'] = dict(
        claim='syncRead failures (goal 222 trigger or periodic present-position update) leave old mailbox values and set no error code; the PC cannot tell fresh from stale by ACK.',
        evidence={'driver read_goal_position': rg, 'turtlebot3.cpp 222 case': rd, 'update_joint_status': js},
        code=block(tb, rd, 5))

    # F5 no operating mode handling; F6 no arm action on heartbeat loss; F7 minor flag bug.
    has_mode = any(re.search(r'OPERATING|operating_mode|\b11\b.*mode', l, re.I) for l in tb + drv)
    loss = find(tb, r'memset\(goal_velocity_from_cmd, 0')
    accg = find(tb, r'case ADDR_PROFILE_ACC_WR_GRIPPER:')
    f['F5_no_operating_mode_code'] = dict(claim='Neither file reads/writes servo Operating Mode (addr 11, EEPROM); it is whatever the servos store.', found=has_mode)
    f['F6_heartbeat_loss_arm'] = dict(claim='Heartbeat loss zeroes wheel cmd only; arm keeps torque and last goal (holds, does not release).', evidence={'turtlebot3.cpp': loss})
    f['F7_minor_flag_bug'] = dict(claim='ADDR_PROFILE_ACC_WR_GRIPPER case clears joint_profile_acc_wr_joint instead of the gripper flag.', evidence={'turtlebot3.cpp': accg}, code=block(tb, accg, 6))

    # Physical consistency: v12 read1 at OpenCR uptime ~94 s shows both torque flags 1.
    obs = []
    for p in sorted(Path(snap_dir).glob('user_v12_snapshot_*.json')):
        d = json.loads(p.read_text())
        sm = d['read']['samples']
        obs.append(dict(file=p.name, boot=d.get('boot_id'), millis=[x['firmware_millis'] for x in sm],
                        arm=[x['arm_torque'] for x in sm], wheel=[x['wheel_torque'] for x in sm]))
    mono = all(a['millis'][-1] < b['millis'][0] for a, b in zip(obs, obs[1:]))
    f['physical_consistency'] = dict(
        observations=obs, opencr_no_reboot_between_reads=mono,
        note=('read1 firmware_millis~94 s with arm/wheel flag 1 and no recorded launch is CONSISTENT with F1; it does not prove '
              'the installed image equals this source, and a launch in those 94 s is unrecorded rather than proven absent.'))
    ocr = Path(pc_ocr).read_bytes()
    return dict(status='candidate_source_audit_only', hardware_execution_allowed=False, head=HEAD,
                pc_sources={'turtlebot3_manipulation_system.cpp': hashlib.sha256(Path(pc_sys).read_bytes()).hexdigest(),
                            'opencr.cpp': hashlib.sha256(ocr).hexdigest()},
                findings=f,
                unknown=['installed OpenCR image == HEAD source', 'servo Goal Position value at servo power-up (e-manual gives no Present-copy rule)',
                         'servo Operating Mode values', 'debug_mode value'])


if __name__ == '__main__':
    r = audit()
    out = json.dumps(r, ensure_ascii=False, indent=1)
    if len(sys.argv) > 1:
        Path(sys.argv[1]).write_text(out + '\n')
    print(out)
