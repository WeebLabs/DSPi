#!/usr/bin/env python3
"""Every device setting a control or automation can change must have a configured copy.

Without one, a button press would be stored as if a person had set the device up that way."""
import re, sys
from pathlib import Path

fw = Path(sys.argv[1])
rows = {}
for f in (fw / "vendor/pages").glob("*.def"):
    text = f.read_text()
    page = re.search(r"VC_PAGE\((\w+)", text)[1]
    for m in re.finditer(r"VC_CMD\(\s*0x\w+,\s*(\w+),(.*?)\"", text, re.S):
        rows[f"{page}_{m[1]}"] = re.search(r"\bREC_\w+", m[2])[0]

table = re.search(r"k_rows\[REC_COUNT\] = \{(.*?)\n\};", (fw / "settings_records.c").read_text(), re.S)[1]
fine = {"REC_SOUND", "REC_NONE", "REC_NO_SET", "REC_CS_AUTO"}   # CS_AUTO: cs_auto_arm_*() holds the switch's
for m in re.finditer(r"\[(REC_\w+)\]\s*=\s*\{(.*)\},", table):
    fields = [x.strip() for x in m[2].split(",")]
    ram, live = fields[-5], fields[-4]
    if "REMEMBERED" in m[2] or (ram != "NULL" and live != "NULL"):
        fine.add(m[1])

src = (fw / "control_surfaces_nouns.c").read_text() + (fw / "control_surfaces.c").read_text()
used = {u for u in re.findall(r"\bVC_([A-Z0-9_]+)\b", src) if u in rows}
bad = {u: rows[u] for u in used if rows[u] not in fine}
for u, r in sorted(bad.items()):
    print(f"FAIL: controls reach {u}, but {r} has no configured copy")
print(f"check_controls: {len(used)} commands of {len(rows)}: {'FAIL' if bad or not used else 'PASS'}")
sys.exit(bool(bad) or not used)
