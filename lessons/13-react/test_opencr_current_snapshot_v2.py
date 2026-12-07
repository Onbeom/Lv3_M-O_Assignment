"""Read-only current snapshot (v13f): zero writes, write APIs raise, READ allowlist, 5 x >=0.5 s, budget 1/boot."""
import json, tempfile, unittest
from pathlib import Path
import opencr_current_snapshot_v2 as S


class FakePacket:
    def __init__(self, table):
        self.t = table; self.writes = 0

    def readTxRx(self, port, ident, address, length):
        return list(self.t[address:address + length]), 0, 0

    def write1ByteTxRx(self, *a): self.writes += 1; return 0, 0
    def write2ByteTxRx(self, *a): self.writes += 1; return 0, 0
    def write4ByteTxRx(self, *a): self.writes += 1; return 0, 0
    def writeTxRx(self, *a): self.writes += 1; return 0, 0


def table(ticks=(2558, 693, 3519, 2510), cur=(10, 120, 160, -20), millis=1000):
    t = bytearray(344)
    t[10:14] = millis.to_bytes(4, 'little'); t[42:46] = (1187).to_bytes(4, 'little'); t[16] = 1; t[148] = 1; t[199] = 1
    for k, v in enumerate(ticks): t[224 + 4 * k:228 + 4 * k] = v.to_bytes(4, 'little', signed=True)
    for k, v in enumerate(cur): t[264 + 2 * k:266 + 2 * k] = v.to_bytes(2, 'little', signed=True)
    return t


class FakeSdk:
    def __init__(self, tables): self.tables = tables; self.i = 0; self.pk = None
    def PortHandler(self, dev):
        sdk = self
        class P:
            def setBaudRate(self, b): return True
            def closePort(self): pass
        return P()
    def PacketHandler(self, v):
        sdk = self
        class PK(FakePacket):
            def readTxRx(self, port, ident, address, length):
                if address == 10: sdk.i += 1
                return list(sdk.tables[min(sdk.i, len(sdk.tables)) - 1][address:address + length]), 0, 0
        self.pk = PK(None); return self.pk


class T(unittest.TestCase):
    def test_write_apis_raise_and_never_reach_bus(self):
        fp = FakePacket(table()); ro = S.ReadOnlyPacket(fp)
        for name in ('write1ByteTxRx', 'write2ByteTxRx', 'write4ByteTxRx', 'writeTxRx', 'regWriteTxRx', 'syncWriteTxOnly'):
            with self.assertRaises(PermissionError): getattr(ro, name)
        for addr in (220, 221, 222, 199, 149, 19):
            with self.assertRaises(PermissionError): ro.write1ByteTxRx(None, 200, addr, 0)
        self.assertEqual(fp.writes, 0)

    def test_read_allowlist(self):
        ro = S.ReadOnlyPacket(FakePacket(table()))
        for a, n in ((222, 1), (220, 1), (272, 2), (264, 4), (15, 1)):
            with self.assertRaises(ValueError): ro.readTxRx(None, 200, a, n)
        with self.assertRaises(ValueError): ro.readTxRx(None, 1, 264, 2)
        self.assertEqual(set(S.ALLOW) - {10, 16, 148, 149, 199, 224, 228, 232, 236, 240}, {42, 264, 266, 268, 270})

    def test_probe_five_samples_spacing_and_zero_writes(self):
        tabs = [table(ticks=(2558, 693, 3519 + (i % 2), 2510), cur=(10, 120 + i, 160 - i, -20), millis=1000 + 600 * i) for i in range(5)]
        sdk = FakeSdk(tabs); sleeps = []; t = [0.]
        res = S.probe(sdk, '/dev/x', users=lambda d: [], lock=lambda p, e: None, sleep=lambda s: (sleeps.append(s), t.__setitem__(0, t[0] + s)), clock=lambda: t[0])
        self.assertEqual(len(res['samples']), 5); self.assertEqual(sleeps, [S.INTERVAL_S] * 4); self.assertGreaterEqual(S.INTERVAL_S, .5)
        self.assertEqual(sdk.pk.writes, 0); self.assertEqual(res['write_calls'], 0)
        self.assertEqual(res['samples'][0]['current_ma'], [26.9, 322.8, 430.4, -53.8])
        j = S.judge(res['samples']); self.assertEqual(j['verdict'], 'mailbox_alive'); self.assertTrue(j['firmware_advancing']); self.assertTrue(j['j2_j3_over_400ma'])

    def test_battery_is_integer_x100(self):
        ro = S.ReadOnlyPacket(FakePacket(table()))
        self.assertEqual(S.sample(ro, None)['battery_v'], 11.87)
        for a, n in ((42, 2), (46, 4), (43, 4)):        # 전압 4바이트 하나만 추가
            with self.assertRaises(ValueError): ro.readTxRx(None, 200, a, n)

    def test_judge_stale(self):
        rows = [S.sample(S.ReadOnlyPacket(FakePacket(table(millis=1000 + 600 * i))), None) for i in range(5)]
        self.assertEqual(S.judge(rows)['verdict'], 'stale_suspect')

    def test_budget_one_per_boot_and_separate_files(self):
        with tempfile.TemporaryDirectory() as d:
            S.take_budget(d, 'boot1')
            with self.assertRaises(RuntimeError): S.take_budget(d, 'boot1')
            S.take_budget(d, 'boot2')
            self.assertEqual(sorted(p.name for p in (Path(d) / 'reports').iterdir() if not p.name.startswith('.')), [S.BUDGET])

    def test_busy_port_refused(self):
        with self.assertRaises(RuntimeError): S.probe(FakeSdk([table()]), '/dev/x', users=lambda d: [123], lock=lambda p, e: None)

    def test_addendum_binding(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d); (d / 'manifest.json').write_text('{}')
            import hashlib
            ok = dict(manifest_sha256=hashlib.sha256(b'{}').hexdigest(), tool_sha256=hashlib.sha256(Path(S.__file__).read_bytes()).hexdigest(),
                      action='read-only-current-snapshot-v2', budget_per_boot=1, review_turn='L3')
            (d / S.ADDENDUM).write_text(json.dumps(ok)); S.check_addendum(d)
            for k, v in (('tool_sha256', '0' * 64), ('budget_per_boot', 2), ('review_turn', '')):
                (d / S.ADDENDUM).write_text(json.dumps(dict(ok, **{k: v})))
                with self.assertRaises(ValueError): S.check_addendum(d)


if __name__ == '__main__':
    unittest.main()
