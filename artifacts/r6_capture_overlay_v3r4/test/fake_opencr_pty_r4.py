"""PC-only fake OpenCR (Dynamixel protocol 2.0, ID 200) on a pty, for the capture plugin test.
Logs every WRITE (addr, bytes) as JSON lines. Models: heartbeat connection gate (500 ms) on 220/221 commit,
199 arm torque, 149 wheel torque, present = committed goal (ideal servo). No real device is touched.
overlay v3 additions (firmware 1.5.3 semantics, FW_GOAL_SYNC_AUDIT / ARM_SMOOTH_DESIGN):
- a WRITE spanning several items is applied item by item in registration order (goals 200..216 before 220), so a
  single 200..220 packet commits the NEW goals; 216 alone moves nothing (only 221 sends the gripper goal)
- servo RAM: goal[5], profile acc/vel[4]; 304/328 (connection-gated) copy the mailbox to the servo, 306/330/222 (no
  gate) copy the servo values back into the mailbox. P3_INIT_PROFILE="acc,vel" (default 3,8 = left by r6_capture_move),
  P3_DROP_PROFILE=1 drops 304/328 (F2-like), P3_SILENT_RD=1 ignores 306/330 (read-back unsupported).
- Codex B-R1/B-R2 (12-07): P3_PING_FAIL=1 never answers PING; P3_PING_LATE_MS=N answers PING N ms late (after the
  SDK's ~34 ms timeout, so the reply lands in the next transaction); P3_RB_MISMATCH=N|all makes the first N (or every)
  222 goal read-back return joint1 goal + 7 ticks (servo goal unchanged).
- Lv3 0-EN R2 (12-07): P3_WX_DROP_AFTER=N applies the (N+1)-th WRITE but sends no status (other-write RX failure).
  P3_IMU_CAL_MS=N blocks N ms on the IMU re-calibration write (addr 59 = 1) before the
  status packet, like the real firmware (calibrationGyro <= 5000 ms inside the write callback).
- Lv3 0-EM R2 (12-07): P3_RX_DROP_AFTER=N leaves the (N+1)-th READ unanswered (timeout -> the plugin bus locks);
  fw F6: when the heartbeat connection lapses (> 500 ms without a heartbeat change) the wheel velocity command
  (150..173) is set to 0 once and logged as 'wheels_zero_heartbeat' (the arm keeps torque and its goal).
- reads are counted per second (rates) and written at the end.
ARM-SMOOTH R4 (v3r4, Lv3 12-08) — this file is a COPY of overlay v3 fake_opencr_pty.py (32981feb) plus:
- loop model (candidate fw turtlebot3.cpp 50ecafe1): every 20 ms while the loop runs: millis (10) update (:650-658),
  connection state (heartbeat value must CHANGE, 500 ms timeout, :943-967) -> 15, motor step (:612-620): if
  disconnected the WHEEL GOAL is zeroed (the 150..173 table bytes are NOT cleared). CMD_VEL write (150..173) sets the
  wheel goal from the table whatever the connection state (:815-821). Wheel velocity first order (tau .15 s) -> 128/132
  in 0.229 rpm units. While the IMU write blocks, nothing of this runs (millis frozen, wheels keep their goal).
  Events: wheel_goal (on change, reason), loop_blocked/loop_resumed.
- P3_HB_RECENT_MS=N: an old process sent its last heartbeat N ms before start (connected, hb value P3_HB_LAST, default 0).
- P3_HB_KEEPALIVE=1: the old process keeps changing 19 every 100 ms (and keeps its wheel goal) until the NEW plugin's first
  packet arrives, then stops (old process died at the restart; worst case for R4: last heartbeat < 100 ms before).
- P3_WHEEL_INIT_CM=v: wheel goal/velocity v cm/s at start (table 150 = v).
- P3_STALE_READ_N=k: before answering the k-th READ, send one stale reply of the SAME length from a snapshot taken at
  start with millis - 3000 (late reply to a dead process).
- P3_BLOCK_AT_START_MS=N: the loop is blocked for N ms at start (old process wrote 59 just before dying).
- P3_GOAL_OFFSET=j,ticks: servo goal of joint j (0-based) = present + ticks (unfinished goal).
usage: fake_opencr_pty_r4.py <link_path> <log.jsonl> <pose_raw_j1,j2,j3,j4> <seconds> [torque_on=1]"""
import json, math, os, select, struct, sys, time, tty

CRC_TABLE = []
for i in range(256):
    c = i << 8
    for _ in range(8):
        c = ((c << 1) ^ 0x8005) if c & 0x8000 else (c << 1)
    CRC_TABLE.append(c & 0xFFFF)


def crc(data):
    c = 0
    for b in data:
        c = ((c << 8) ^ CRC_TABLE[((c >> 8) ^ b) & 0xFF]) & 0xFFFF
    return c


def stuff(body):
    out, i = bytearray(), 0
    while i < len(body):
        out.append(body[i])
        if out[-3:] == b'\xff\xff\xfd':
            out.append(0xFD)
        i += 1
    return bytes(out)


def unstuff(body):
    out, i = bytearray(), 0
    while i < len(body):
        out.append(body[i]); i += 1
        if out[-3:] == b'\xff\xff\xfd' and i < len(body) and body[i] == 0xFD:
            i += 1
    return bytes(out)


def tick(rad):
    return int(round(2048 + rad * 2048 / math.pi))


def main():
    link, logp, secs = sys.argv[1], sys.argv[2], float(sys.argv[4])
    if sys.argv[3].startswith('t:'):  # exact ticks (e.g. unfold plan target)
        ticks = [int(v) for v in sys.argv[3][2:].split(',')]; pose = [(t - 2048) * math.pi / 2048 for t in ticks]
    else:
        pose = [float(v) for v in sys.argv[3].split(',')]; ticks = [tick(r) for r in pose]
    torque0 = int(sys.argv[5]) if len(sys.argv) > 5 else 1
    m, s = os.openpty(); tty.setraw(m); tty.setraw(s)
    if os.path.lexists(link):
        os.unlink(link)
    os.symlink(os.ttyname(s), link)
    os.close(s)  # do not hold the slave: the bringup port-free check must see only the plugin
    T = bytearray(344)
    T[0:2] = struct.pack("<H", 0x0190); T[240:244] = struct.pack("<i", int(os.environ.get("P3_GRIPPER_TICK", 2048))); T[16] = 1; T[148] = 1; T[199] = torque0; T[149] = 0  # gripper tick 2048 = 0 m
    T[264:272] = struct.pack('<4h', 37, 152, 170, -40)  # overlay v2: arm present current units (x2.69 mA = 99.5, 408.9, 457.3, -107.6)
    for k, r in enumerate(pose):
        T[224 + 4 * k:228 + 4 * k] = struct.pack('<i', ticks[k]); T[200 + 4 * k:204 + 4 * k] = T[224 + 4 * k:228 + 4 * k]
    drift = os.environ.get('P3_DRIFT')  # 'joint,ticks,after_s': present jumps outside (no goal change), test only
    drift = [float(v) for v in drift.split(',')] if drift else None; t_start = time.time()
    log = open(logp, 'w'); hb_t = -1.; buf = bytearray(); end = time.time() + secs
    a0, v0 = [int(x) for x in os.environ.get('P3_INIT_PROFILE', '3,8').split(',')]
    servo = dict(goal=[struct.unpack('<i', T[200 + 4 * k:204 + 4 * k])[0] for k in range(4)] + [struct.unpack('<i', T[240:244])[0]],
                 acc=[a0] * 4, vel=[v0] * 4)
    drop_prof = os.environ.get('P3_DROP_PROFILE') == '1'; silent_rd = os.environ.get('P3_SILENT_RD') == '1'
    reads = {}
    # ---- R4 loop model ----
    t0 = time.time(); st = dict(last_step=t0 - 1, connected=False, pre_hb=T[19], hb_t=-1., goal=[0., 0.], v=[0., 0.])
    T[19] = st['pre_hb'] = int(os.environ.get('P3_HB_LAST', '0')) & 0xFF   # old process's last heartbeat value
    if os.environ.get('P3_HB_RECENT_MS'):
        st['connected'] = True; st['hb_t'] = t0 - float(os.environ['P3_HB_RECENT_MS']) / 1000.; hb_t = st['hb_t']
    vcm = os.environ.get('P3_WHEEL_INIT_CM')
    if vcm:
        st['goal'] = [float(vcm) / 100., 0.]; st['v'] = [float(vcm) / 100., float(vcm) / 100.]
        T[150:154] = struct.pack('<i', int(float(vcm)))
    go = os.environ.get('P3_GOAL_OFFSET')
    if go:
        j, off = [int(x) for x in go.split(',')]
        servo['goal'][j] += off; T[200 + 4 * j:204 + 4 * j] = struct.pack('<i', servo['goal'][j])
    V_UNIT = 0.229 * 2 * math.pi * 0.033 / 60.   # m/s per 0.229 rpm unit (XL430, r 33 mm)
    SEP = 0.287
    T[10:14] = struct.pack('<I', 100000)   # millis offset (fw has been up a while)
    millis0 = 100000

    def set_goal(lin, ang, reason, now):
        new = [lin - ang * SEP / 2, lin + ang * SEP / 2]
        if new != st['goal']:
            st['goal'] = new
            log.write(json.dumps(dict(event='wheel_goal', t=round(now, 3), goal=[round(x, 4) for x in new], reason=reason)) + '\n'); log.flush()

    st['ka'] = os.environ.get('P3_HB_KEEPALIVE') == '1'; st['ka_t'] = 0.
    if st['ka']:
        st['connected'] = True; st['hb_t'] = t0

    def old_process(now):
        if st['ka'] and now - st['ka_t'] >= .1:
            st['ka_t'] = now; T[19] = (T[19] + 1) & 0xFF

    def fw_step(now):
        old_process(now)
        dt = now - st['last_step']
        if dt < .02:
            return
        st['last_step'] = now
        T[10:14] = struct.pack('<I', (millis0 + int((now - t0) * 1000)) & 0xFFFFFFFF)
        if T[19] != st['pre_hb']:
            if not st['connected']:
                log.write(json.dumps(dict(event='connected', t=round(now, 3), hb=T[19])) + '\n'); log.flush()
            st['pre_hb'] = T[19]; st['hb_t'] = now; st['connected'] = True
        elif st['connected'] and now - st['hb_t'] >= .5:
            st['connected'] = False
            log.write(json.dumps(dict(event='disconnected', t=round(now, 3))) + '\n'); log.flush()
        T[15] = int(st['connected'])
        if not st['connected'] and st['goal'] != [0., 0.]:
            set_goal(0., 0., 'disconnected_motor_step', now)
            log.write(json.dumps(dict(event='wheels_zero_heartbeat', t=round(now, 3))) + '\n'); log.flush()
        a = 1 - math.exp(-min(dt, .2) / .15)
        for k in range(2):
            st['v'][k] += (st['goal'][k] - st['v'][k]) * a
            if abs(st['v'][k]) < 1e-4 and st['goal'][k] == 0:
                st['v'][k] = 0.
        T[128:132] = struct.pack('<i', int(round(st['v'][0] / V_UNIT)))
        T[132:136] = struct.pack('<i', int(round(st['v'][1] / V_UNIT)))

    stale_n = int(os.environ.get('P3_STALE_READ_N', '0')); old_T = bytearray(T)
    old_T[10:14] = struct.pack('<I', millis0 - 3000)
    blk = float(os.environ.get('P3_BLOCK_AT_START_MS', '0')) / 1000.
    if blk:
        log.write(json.dumps(dict(event='loop_blocked', t=round(time.time(), 3), s=blk, why='start')) + '\n'); log.flush()
        time.sleep(blk)
        log.write(json.dumps(dict(event='loop_resumed', t=round(time.time(), 3))) + '\n'); log.flush()
    log.write(json.dumps(dict(event='start', pose_raw=pose, ticks=ticks, torque=torque0)) + '\n'); log.flush()

    lat = float(os.environ.get('P3_LAT_MS', '0')) / 1000.   # real firmware: about one loop (~26 ms) per packet
    rb_mismatch_n = [0]; rx_drop = [0]; wx_drop = [0]

    def reply(params=b'', err=0):
        if lat:
            time.sleep(lat)
        body = bytes([200]) + struct.pack('<H', len(params) + 4) + bytes([0x55, err]) + params
        pkt = b'\xff\xff\xfd\x00' + stuff(body)
        os.write(m, pkt + struct.pack('<H', crc(pkt)))

    while time.time() < end:
        r, _, _ = select.select([m], [], [], .005)
        fw_step(time.time())
        if not r:
            continue
        try:
            buf += os.read(m, 4096)
        except OSError:  # EIO while no slave is open
            time.sleep(.02); continue
        while True:
            i = buf.find(b'\xff\xff\xfd\x00')
            if i < 0 or len(buf) < i + 7:
                break
            ln = struct.unpack('<H', buf[i + 5:i + 7])[0]
            if len(buf) < i + 7 + ln:
                break
            raw = bytes(buf[i:i + 7 + ln]); del buf[:i + 7 + ln]
            if crc(raw[:-2]) != struct.unpack('<H', raw[-2:])[0]:
                log.write(json.dumps(dict(event='crc_error')) + '\n'); continue
            dev, inst = raw[4], raw[7]
            if st['ka']:
                st['ka'] = False
                log.write(json.dumps(dict(event='old_process_stopped', t=round(time.time(), 3), last_hb=T[19],
                                          last_hb_age_s=round(time.time() - st['ka_t'], 3))) + '\n'); log.flush()
            p = unstuff(raw[8:-2])
            if dev != 200:
                continue
            now = time.time()
            if drift and now - t_start >= drift[2]:
                k = int(drift[0]); v = struct.unpack('<i', T[224 + 4 * k:228 + 4 * k])[0] + int(drift[1])
                T[224 + 4 * k:228 + 4 * k] = struct.pack('<i', v); drift = None
                log.write(json.dumps(dict(event='drift', joint=k, tick=v)) + '\n')
            if inst == 0x01:
                log.write(json.dumps(dict(event='ping', t=round(now, 3))) + '\n'); log.flush()
                if os.environ.get('P3_PING_FAIL') == '1':
                    continue
                late = float(os.environ.get('P3_PING_LATE_MS', '0')) / 1000.
                if late:
                    time.sleep(late)
                reply(struct.pack('<HB', 0x0190, 1))
            fw_step(now)
            if inst == 0x02:
                rx_drop[0] += 1
                if os.environ.get('P3_RX_DROP_AFTER') and rx_drop[0] == int(os.environ['P3_RX_DROP_AFTER']) + 1:
                    log.write(json.dumps(dict(event='read_dropped', n=rx_drop[0], t=round(now, 3))) + '\n'); log.flush()
                    continue
                sec = int(now); reads[sec] = reads.get(sec, 0) + 1
                a, n = struct.unpack('<HH', p[:4])
                if stale_n and rx_drop[0] == stale_n:
                    log.write(json.dumps(dict(event='stale_reply_injected', n=rx_drop[0], addr=a, len=n, t=round(now, 3))) + '\n'); log.flush()
                    reply(bytes(old_T[a:a + n]))
                reply(bytes(T[a:a + n]))
            elif inst == 0x03:
                a = struct.unpack('<H', p[:2])[0]; d = p[2:]
                wx_drop[0] += 1
                wdrop = os.environ.get('P3_WX_DROP_AFTER') and wx_drop[0] == int(os.environ['P3_WX_DROP_AFTER']) + 1
                log.write(json.dumps(dict(t=round(now, 3), addr=a, data=list(d))) + '\n'); log.flush()
                T[a:a + len(d)] = d          # registration order = address order here; triggers handled below
                rng = range(a, a + len(d))
                if 19 in rng:
                    st['last_step'] = 0; fw_step(now)   # the loop sees the new heartbeat value on its next pass
                connected = st['connected']
                if 150 in rng or 170 in rng:     # :815-821: goal from the table, whatever the connection state
                    lin = struct.unpack('<i', bytes(T[150:154]))[0] * .01; ang = struct.unpack('<i', bytes(T[170:174]))[0] * .01
                    set_goal(lin, ang, 'cmd_vel_write(connected=%d)' % connected, now)
                i32 = lambda x: struct.unpack('<i', bytes(T[x:x + 4]))[0]
                if 220 in rng and T[220] == 1:
                    ok = connected and T[199] == 1
                    log.write(json.dumps(dict(event='commit_joints', accepted=ok, single_packet=a == 200 and len(d) == 21,
                                              goals=[i32(200 + 4 * k) for k in range(4)])) + '\n')
                    if ok:
                        servo['goal'][:4] = [i32(200 + 4 * k) for k in range(4)]; T[224:240] = T[200:216]
                    T[220] = 0
                if 221 in rng and T[221] == 1:
                    if connected:
                        servo['goal'][4] = i32(216); T[240:244] = T[216:220]
                    log.write(json.dumps(dict(event='commit_gripper', accepted=connected, goal=i32(216))) + '\n'); T[221] = 0
                if a == 59 and d and d[0] == 1:   # real fw: callback calibrationGyro blocks (<=5000 ms), THEN status (slave.cpp:608-626)
                    cal = float(os.environ.get('P3_IMU_CAL_MS', '0')) / 1000.
                    log.write(json.dumps(dict(event='imu_recal', t=round(now, 3), block_s=cal)) + '\n'); log.flush()
                    log.write(json.dumps(dict(event='loop_blocked', t=round(now, 3), s=cal, why='imu', wheel_goal=st['goal'])) + '\n'); log.flush()
                    time.sleep(cal); T[59] = 0
                    log.write(json.dumps(dict(event='loop_resumed', t=round(time.time(), 3))) + '\n'); log.flush()
                if 222 in rng and T[222] == 1:
                    for k in range(5):
                        T[200 + 4 * k:204 + 4 * k] = struct.pack('<i', servo['goal'][k])
                    mm = os.environ.get('P3_RB_MISMATCH')
                    if mm and (mm == 'all' or rb_mismatch_n[0] < int(mm)):
                        rb_mismatch_n[0] += 1
                        T[200:204] = struct.pack('<i', servo['goal'][0] + 7)
                        log.write(json.dumps(dict(event='readback_mismatch_injected', n=rb_mismatch_n[0])) + '\n')
                    T[222] = 0
                if 304 in rng and T[304] == 1:
                    if connected and not drop_prof:
                        servo['acc'] = [i32(284 + 4 * k) for k in range(4)]
                    log.write(json.dumps(dict(event='profile_acc', accepted=connected and not drop_prof, value=[i32(284 + 4 * k) for k in range(4)])) + '\n'); T[304] = 0
                if 328 in rng and T[328] == 1:
                    if connected and not drop_prof:
                        servo['vel'] = [i32(308 + 4 * k) for k in range(4)]
                    log.write(json.dumps(dict(event='profile_vel', accepted=connected and not drop_prof, value=[i32(308 + 4 * k) for k in range(4)])) + '\n'); T[328] = 0
                if 306 in rng and T[306] == 1:
                    if not silent_rd:
                        for k in range(4): T[284 + 4 * k:288 + 4 * k] = struct.pack('<i', servo['acc'][k])
                    T[306] = 0
                if 330 in rng and T[330] == 1:
                    if not silent_rd:
                        for k in range(4): T[308 + 4 * k:312 + 4 * k] = struct.pack('<i', servo['vel'][k])
                    T[330] = 0
                if wdrop:
                    log.write(json.dumps(dict(event='write_reply_dropped', n=wx_drop[0], addr=a, t=round(now, 3))) + '\n'); log.flush()
                    continue
                reply()
    log.write(json.dumps(dict(event='end', wheel_goal=st['goal'], connected=st['connected'], torque_joints=T[199], torque_wheels=T[149], servo=servo, reads_per_s=reads, table=list(T))) + '\n'); log.close()
    os.unlink(link)


if __name__ == '__main__':
    main()
