#!/usr/bin/env python3
"""Keep chosen columns of a six-channel float32 decode (DSPi order L R C LFE
Ls Rs), to compare with an ffmpeg decode of a narrower layout.

Usage: pick_channels.py in.f32 out.f32 0,1,4,5"""

import array
import sys

cols = [int(c) for c in sys.argv[3].split(",")]
src = array.array("f")
with open(sys.argv[1], "rb") as f:
    src.frombytes(f.read())
dst = array.array("f")
for i in range(0, len(src), 6):
    dst.extend(src[i + c] for c in cols)
with open(sys.argv[2], "wb") as f:
    f.write(dst.tobytes())
