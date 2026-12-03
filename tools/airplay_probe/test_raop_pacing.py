import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import make_test_pcap as mk  # noqa: E402
import raop_pacing as rp  # noqa: E402


class PacingTests(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)

    def run_case(self, pkts, name="t.pcap", **kw):
        path = os.path.join(self.dir.name, name)
        mk.write_capture(path, pkts, **kw)
        return rp.analyze(path)

    def test_paced_passes(self):
        r = self.run_case(mk.with_retransmissions(mk.paced(seconds=10)[0]))
        self.assertTrue(r["pass"])
        self.assertLess(r["max_lead_after"], 0.02)
        self.assertEqual(len(r["segments"]), 1)
        self.assertGreater(r["retrans"], 0)
        self.assertEqual(r["gaps"], 0)
        self.assertAlmostEqual(r["rate"], 125.28, delta=1.5)
        self.assertIsNotNone(r["segments"][0]["lead_at_3s"])

    def test_burst_fails(self):
        r = self.run_case(mk.burst())
        self.assertFalse(r["pass"])
        self.assertAlmostEqual(r["max_lead_after"], 1.8, delta=0.1)
        self.assertEqual(len(r["segments"]), 1)

    def test_pause_resume_segments(self):
        r = self.run_case(mk.pause_resume())
        self.assertEqual(len(r["segments"]), 2)
        self.assertEqual(r["segments"][1]["reason"], "marker")
        self.assertTrue(r["pass"])

    def test_marker_starts_segment(self):
        a, seq, ts, t_end = mk.paced(seconds=3)
        b, *_ = mk.paced(t_start=t_end + 0.2, seconds=3, seq=seq, ts=ts)
        r = self.run_case(a + b)
        self.assertEqual([s["reason"] for s in r["segments"]], ["start", "marker"])

    def test_timestamp_wrap_and_seq_wrap(self):
        pkts, *_ = mk.paced(seconds=5, seq=65500, ts=0xFFFFFFFF - 5000)
        r = self.run_case(pkts)
        self.assertEqual(len(r["segments"]), 1)
        self.assertEqual(r["gaps"], 0)
        self.assertTrue(r["pass"])
        self.assertLess(r["max_lead"], 0.03)

    def test_sequence_gap_counted(self):
        pkts, *_ = mk.paced(seconds=3)
        del pkts[100:103]
        r = self.run_case(pkts)
        self.assertEqual(r["gaps"], 3)

    def test_pcap_variants_agree(self):
        pkts = mk.burst()
        base = self.run_case(pkts)["max_lead_after"]
        for kw in ({"byteorder": ">"}, {"nano": True}, {"byteorder": ">", "nano": True},
                   {"fmt": "pcapng"}, {"linktype": 0}, {"vlan": True}, {"v6": True}):
            with self.subTest(**kw):
                r = self.run_case(pkts, **kw)
                self.assertAlmostEqual(r["max_lead_after"], base, delta=0.002)

    def test_flow_selection_and_override(self):
        pkts, *_ = mk.paced(seconds=3)
        other = [(t, p) for t, p in mk.burst(seconds=1)]
        path = os.path.join(self.dir.name, "two.pcap")
        mk.write_capture(path, pkts + other, audio_src=mk.SENDER)
        self.assertEqual(rp.analyze(path)["flow"][0], mk.SENDER)
        self.assertEqual(rp.analyze(path, src=mk.SENDER, port=mk.AUDIO_PORT)["flow"][3], mk.AUDIO_PORT)

    def test_exit_codes(self):
        def code(pkts):
            path = os.path.join(self.dir.name, "c.pcap")
            mk.write_capture(path, pkts)
            return rp.main([path])
        out = sys.stdout
        sys.stdout = open(os.devnull, "w")  # noqa: SIM115
        try:
            self.assertEqual(code(mk.paced(seconds=3)[0]), 0)
            self.assertEqual(code(mk.burst()), 1)
            bad = os.path.join(self.dir.name, "bad.pcap")
            with open(bad, "wb") as f:
                f.write(b"not a capture at all")
            err, sys.stderr = sys.stderr, sys.stdout
            self.assertEqual(rp.main([bad]), 2)
            self.assertEqual(rp.main([os.path.join(self.dir.name, "missing.pcap")]), 2)
            sys.stderr = err
        finally:
            sys.stdout.close()
            sys.stdout = out


if __name__ == "__main__":
    unittest.main()
