#!/usr/bin/env python3
"""Extract the CYW43439 firmware, CLM, BT firmware and NVRAM from the cyw43-driver C headers
into raw binaries. Usage: extract_blob.py [fw_dir] [out_dir]; blob bytes never go in the repo.
The CLM comes from the 1YN header, not the firmware's own (current_architecture.md "Wi-Fi country").
"""
import hashlib
import os
import re
import sys

DEFAULT_FW_DIR = os.path.expanduser("~/.pico-sdk/sdk/2.2.0/lib/cyw43-driver/firmware")
COMBINED = "wb43439A0_7_95_49_00_combined.h"
CLM_COMBINED = "w43439_sdio_1yn_7_95_59_combined.h"
BTFW = "cyw43_btfw_43439.h"
NVRAM = "wifi_nvram_43439.h"
NVRAM_EXPECTED = 743
CLM_ALIGN = 512


def fail(msg):
    sys.exit(f"extract_blob: {msg}")


def read(path):
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            return f.read()
    except OSError as e:
        fail(f"cannot read {path}: {e}")


def macro(text, name, path):
    m = re.search(rf"#define\s+{name}\s*\(?\s*(\d+)\s*\)?", text)
    if not m:
        fail(f"macro {name} missing in {path}")
    return int(m.group(1))


def byte_array(text, decl_re, path):
    """Bytes of the first brace-initialised array whose declaration matches decl_re."""
    m = re.search(decl_re + r"[^{;]*=\s*\{(.*?)\};", text, re.S)
    if not m:
        fail(f"array matching {decl_re!r} not found in {path}")
    body = re.sub(r"/\*.*?\*/|//[^\n]*", "", m.group(1), flags=re.S)
    toks = re.findall(r"0[xX][0-9a-fA-F]+|\d+", body)
    return bytes(int(t, 0) & 0xFF if int(t, 0) < 256 else fail(f"byte out of range in {path}") for t in toks)


def c_string_bytes(lit):
    """Decode the body of one C string literal (no quotes) with the escapes the NVRAM file uses."""
    out = bytearray()
    i = 0
    simple = {"n": 10, "r": 13, "t": 9, "0": 0, "\\": 92, '"': 34, "'": 39}
    while i < len(lit):
        c = lit[i]
        if c != "\\":
            out += c.encode("latin-1")
            i += 1
            continue
        i += 1
        e = lit[i]
        if e == "x":
            j = i + 1
            while j < len(lit) and lit[j] in "0123456789abcdefABCDEF":
                j += 1
            out.append(int(lit[i + 1:j], 16) & 0xFF)
            i = j
        elif e in simple:
            out.append(simple[e])
            i += 1
        else:
            fail(f"unsupported escape \\{e} in NVRAM literal")
    return bytes(out)


def extract_nvram(path):
    text = read(path)
    m = re.search(r"wifi_nvram_4343\s*\[\s*\]\s*[^=]*=(.*?);", text, re.S)
    if not m:
        fail(f"wifi_nvram_4343[] not found in {path}")
    body = re.sub(r"/\*.*?\*/|//[^\n]*", "", m.group(1), flags=re.S)
    lits = re.findall(r'"((?:[^"\\]|\\.)*)"', body)
    if not lits:
        fail(f"no string literals in {path}")
    return b"".join(c_string_bytes(s) for s in lits) + b"\x00"


def combined(fw_dir, name):
    """(firmware, CLM) of one combined header: the CLM follows the firmware padded to CLM_ALIGN."""
    path = os.path.join(fw_dir, name)
    text = read(path)
    fw_len = macro(text, "CYW43_WIFI_FW_LEN", path)
    clm_len = macro(text, "CYW43_CLM_LEN", path)
    clm_off = (fw_len + CLM_ALIGN - 1) // CLM_ALIGN * CLM_ALIGN
    arr = byte_array(text, r"unsigned\s+char\s+" + re.escape(name[:-2]) + r"\s*\[\s*\]", path)
    if len(arr) != clm_off + clm_len:
        fail(f"combined array is {len(arr)} bytes, expected {clm_off + clm_len} (CLM at {clm_off}) in {path}")
    return arr[:fw_len], arr[clm_off:clm_off + clm_len]


def write_if_changed(path, data):
    try:
        with open(path, "rb") as f:
            if f.read() == data:
                return
    except OSError:
        pass
    with open(path, "wb") as f:
        f.write(data)


def main(argv):
    args = argv[1:]
    if len(args) == 1:
        fw_dir, out_dir = DEFAULT_FW_DIR, args[0]
    elif len(args) == 2:
        fw_dir, out_dir = args
    else:
        fail("usage: extract_blob.py <fw_dir> <out_dir>")

    fw = combined(fw_dir, COMBINED)[0]
    clm = combined(fw_dir, CLM_COMBINED)[1]

    bt_path = os.path.join(fw_dir, BTFW)
    bt_text = read(bt_path)
    m = re.search(r"cyw43_btfw_43439_len\s*=\s*(\d+)", bt_text)
    if not m:
        fail(f"cyw43_btfw_43439_len missing in {bt_path}")
    bt_len = int(m.group(1))
    bt = byte_array(bt_text, r"cyw43_btfw_43439\s*\[\s*\]", bt_path)
    if len(bt) != bt_len:
        fail(f"BT firmware array is {len(bt)} bytes, cyw43_btfw_43439_len says {bt_len}")

    nv = extract_nvram(os.path.join(fw_dir, NVRAM))
    if len(nv) != NVRAM_EXPECTED:
        fail(f"NVRAM decoded to {len(nv)} bytes, expected {NVRAM_EXPECTED}")

    os.makedirs(out_dir, exist_ok=True)
    for name, data in (("fw.bin", fw), ("clm.bin", clm),
                       ("btfw.bin", bt), ("nvram.bin", nv)):
        write_if_changed(os.path.join(out_dir, name), data)
        print(f"{name:10s} {len(data):7d} bytes  sha256 {hashlib.sha256(data).hexdigest()}")


if __name__ == "__main__":
    main(sys.argv)
