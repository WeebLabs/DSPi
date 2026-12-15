#!/usr/bin/env python3
"""raop_alac.py against ffmpeg: tone, silence (zero runs), loud noise and escape packets decode bit-exact.
Skips when ffmpeg is not installed.  python3 -I tools/airplay_probe/test_raop_alac.py"""
import os
import random
import shutil
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import raop_alac as ra  # noqa: E402


class AlacTest(unittest.TestCase):
    @unittest.skipUnless(shutil.which("ffmpeg"), "ffmpeg not installed")
    def test_ffmpeg_decodes_bit_exact(self):
        hz, pcm = ra.tone(1000, -20, cycle=8)
        self.assertAlmostEqual(hz, 1000, delta=3)
        rng = random.Random(7)
        silence = ([0] * ra.FRAMES, [0] * ra.FRAMES)
        clicks = ([rng.randrange(-30000, 30000) if i % 40 < 2 else 0 for i in range(ra.FRAMES)],) * 2
        noise = ([rng.randrange(-32768, 32768) for _ in range(ra.FRAMES)], [rng.randrange(-32768, 32768) for _ in range(ra.FRAMES)])
        cases = [(p, False) for p in pcm] + [(silence, False), (clicks, False), (noise, False), (pcm[3], True)]
        pk = [ra.encode(l, r, esc) for (l, r), esc in cases]
        self.assertEqual(len(pk[-2]), len(pk[-1]), "noise escapes, the same size as a forced escape")
        self.assertLess(len(pk[0]), len(pk[-1]), "the tone compresses")
        with tempfile.TemporaryDirectory() as tmp:
            caf = os.path.join(tmp, "t.caf")
            ra.write_caf(caf, pk)
            out = subprocess.run(["ffmpeg", "-v", "error", "-i", caf, "-f", "s16le", "-"], check=True,
                                 capture_output=True).stdout
        want = b"".join(b"".join(int(v).to_bytes(2, "little", signed=True) for i in range(ra.FRAMES) for v in (l[i], r[i]))
                        for (l, r), _ in cases)
        self.assertEqual(out, want)


if __name__ == "__main__":
    unittest.main()
