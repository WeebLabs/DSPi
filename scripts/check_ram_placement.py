#!/usr/bin/env python3
"""Verify hot audio/USB code is RAM-resident after the copy_to_ram -> XIP switch.

Runs four checks against one or more linked ELFs and exits non-zero on any FAIL:
  A  hot symbols must live in RAM (nm --print-size)
  B  no hot function may branch/call into flash (objdump BFS from RAM roots)
  B2 core-1 function bodies must hold no flash-range literals (.word scan)
  C  RAM/flash size accounting vs scripts/ram_baseline.json and .data budgets

Usage: python3 scripts/check_ram_placement.py <elf> [<elf> ...]
Platform (rp2040 / rp2350) and the loopback and radio variants are auto-detected
from the ELF path (radio also from its symbols); both skip the baseline comparison but keep the .data budget. Requires arm-none-eabi-nm / -objdump / -size on PATH (stdlib only).
"""

import bisect
import json
import os
import re
import subprocess
import sys

# ---------------------------------------------------------------------------
# Address map and per-platform budgets
# ---------------------------------------------------------------------------
RAM_LO, RAM_HI = 0x20000000, 0x20090000     # valid RAM window (brackets both parts)
FLASH_LO, FLASH_HI = 0x10000000, 0x20000000  # XIP flash window
ROM_HI = 0x00008000                          # bootrom below here is always fine

RAM_LEN = {"rp2040": 262144, "rp2350": 524288}
# RAM-resident code+data budgets, set 1.5 to 2.5 KB above the measured image.
# Raise deliberately and record the measured numbers in current_architecture.md
# "Memory Layout" (history of every raise is there).
DATA_BUDGET = {"rp2040": 82128, "rp2350": 118448}
# Radio builds only: the SBC decoder's RAM set plus the radio hot path ("Radio hot path in RAM"),
# exactly their measured .data cost in the largest radio variant. RP2350 adds 3,256 B for the SBC M33
# kernels, 5,508 B for the AAC decoder's RAM set (current_architecture.md "AAC M33 kernels (RP2350)") and
# 1,120 B for its output path and steps (current_architecture.md "AAC output path in RAM").
RADIO_DATA_EXTRA = {"rp2040": 12640, "rp2350": 8632 + 3256 + 5508 + 1120}
# AirPlay builds only (they link ap_recv_step): the AES-CBC loop and its two tables, 1,896 B measured, and
# the M33 order-4 ALAC predictor, 408 B measured; both approved by the owner 2026-12-16
# (current_architecture.md "AirPlay job speed-up").
AIRPLAY_DATA_EXTRA = {"rp2040": 0, "rp2350": 1896 + 408}

# Flash callees that are cold-path-only and safe for a hot caller to reference.
WHITELIST = {
    "panic", "panic_unsupported", "__assert_func", "hard_assert",
    "assert_failed", "isr_hardfault", "__wrap_printf", "weak_raw_printf",
    "stdio_flush", "hard_assertion_failure",
}

# ---------------------------------------------------------------------------
# Hot-symbol table. Each entry is (name, static_ok). static_ok => a "not found"
# result is a WARN (compiler may have inlined it) rather than a FAIL.
# One-line additions keep this table the single source of truth.
# ---------------------------------------------------------------------------
COMMON = [
    ("process_input_block", False),
    # Stereo spatializer: dispatcher and both kernels, on both cores.
    ("spatial_process_pairs", False),
    ("sp_width", True),
    ("sp_xtc", True),
    ("sp_xtc_tap", True),
    ("sp_begin", True),
    ("uac1_driver_xfer_cb", True),
    ("uac1_driver_sof", True),
    ("process_audio_packet", True),
    ("fb_ctrl_sof_update", False),
    ("fb_ctrl_get_10_14", False),
    ("usb_audio_drain_ring", False),
    ("usb_audio_flush_ring", False),
    ("spdif_input_poll", False),
    ("i2s_input_poll", False),
    ("core1_worker_entry", False),
    ("eq_worker_loop", True),
    ("spdif_rx_dma_irq_handler", True),
    ("_check_block", True),
    ("_dma_done_and_restart", True),
    ("spdif_rx_callback_func", False),
    # Output rings: block writers, group admission and the silence pumps.
    ("audio_spdif_ring_write_s32", False),
    ("audio_spdif_ring_write_silence", False),
    ("audio_spdif_ring_consumed_words", False),
    ("audio_spdif_ring_silence_pump", False),
    ("audio_spdif_ring_skip", False),
    ("audio_i2s_ring_write_s32", False),
    ("audio_i2s_ring_write_silence", False),
    ("audio_i2s_ring_consumed_words", False),
    ("audio_i2s_ring_silence_pump", False),
    ("audio_i2s_ring_skip", False),
    ("output_rings_pre_give", True),
    ("output_rings_write_block", True),
    ("output_rings_idle_pump", False),
    ("output_rings_stamp_silence_ahead", False),
    ("output_rings_stall_nvic_mask", False),
    ("output_rings_stall_irq", False),
    # Words a DMA reads while XIP is down; a flash-resident one stalls the DMA.
    ("slot_ring_store", False),
    ("fbdivs", False),
    ("fbdivs_addr", False),
    ("usbd_edpt_xfer", False),
    ("dcd_int_handler", True),
    ("dcd_event_handler", False),
    ("tud_task_ext", False),
    # TinyUSB OSAL event queue is tu_fifo based (pico_util queue is not linked).
    ("tu_fifo_read", False),
    ("tu_fifo_write", False),
    ("tu_edpt_claim", False),
    ("tu_edpt_release", False),
    # Alarm pool + timer: cancelled and re-armed per block by the SPDIF RX ISR
    # (alarm_pool_add_alarm_in_us is a header inline over _add_alarm_at).
    ("alarm_pool_cancel_alarm", False),
    ("alarm_pool_add_alarm_at", False),
    ("time_us_64", False),
    ("hardware_alarm_set_target", True),
    # ADAT-input poll path (RP2350). The input clock servo runs from flash.
    ("clock_get_hz", False),
    # Live-tail variants; the plain read_fifo/get_fifo_count are internal-only
    # since the input path went word-granular and may be inlined/gc'd away.
    ("spdif_rx_read_fifo_live", False),
    ("spdif_rx_get_fifo_count_live", False),
    ("multicore_lockout_handler", True),
    ("dspi_flash_range_erase", False),
    ("dspi_flash_range_program", False),
    ("__wrap_log10f", False),
    ("dsp_process_channel_block", False),
    ("xover_process_channel_block", False),
    ("crossfeed_process_pair_block", False),
    ("crossfeed_process_pairs", False),
    ("tube_process_output_block", False),
    ("tone_output_block", False),
    ("limiter_packet_begin", False),
    ("limiter_process_outputs", False),
    ("limiter_packet_end", False),
    ("limiter_reset_all", False),
    ("leveller_process_block", False),
    ("update_buffer_watermarks", True),
    ("get_slot_consumer_fill", False),
    # Signal generator: siggen_render runs in the block pipeline; the synth
    # helpers below are file-static and may be inlined (static_ok).
    ("siggen_render", False),
    # Spectrum analyser: the taps run inside the meter loops on both cores;
    ("rta_packet_begin", False),
    ("rta_packet_end", False),
    ("rta_tap", False),
    ("rta_bass_push", False),
    ("osc_sin", True),
    ("blep", True),
    ("synth_sine", True),
    ("synth_square", True),
    ("synth_white", True),
    ("synth_pink", True),
    ("synth_sweep", True),
    ("synth_click", True),
    ("synth_polarity", True),
    ("synth_burst", True),
    ("synth_tone_pair", True),
    ("synth_multitone", True),
    ("synth_isp", True),
    ("synth_channel_id", True),
    ("mark_stopped", True),
    ("segment_finished", True),
    ("synth_reset_cycle", True),
    ("current_cycle_samples", True),
    ("window_gain_at", True),
    ("fade_gain_of", True),
    ("next_boundary", True),
    ("plan_block", True),
    ("synth_segment", True),
]

RP2350_EXTRA = [
    ("__wrap_expf", True),
    ("__wrap_logf", True),
    # RP2350-only: QMI clkdiv helper.
    ("dspi_set_clkdiv", False),
    # Upmixer: claim before the matrix, render and injection after it.
    ("upmix_claim", False),
    ("upmix_run", False),
    ("um_inject", True),
    ("upmix_begin", False),
    ("upmix_render", False),
    ("upmix_reset_state", False),
    # Shared cascade walker behind the PEQ and crossover block kernels.
    ("dsp_cascade_block", False),
    # Compiler/newlib mem ops; kept in RAM by the linker script exclusions.
    ("memset", False),
    ("memcpy", False),
    ("memmove", False),
    ("adat_ring_base_holder", False),
    # ADAT keep-alive and skip mirror run from ring admission and the stall alarm.
    ("adat_output_keepalive", False),
    ("adat_output_on_slot_skip", False),
    ("output_ring_fill_signed", False),
    # Matrix kernel (PASS 4), its own TU.
    ("matrix_mix_output", False),
    # Loudness and psybass kernels, one out-of-line copy for both cores.
    ("loudness_process_output_block", False),
    ("psybass_process_output_block", False),
]

# RP2040 float / integer-divider shims. Their linker names vary by build; the
# names below were confirmed as DEFINED symbols in build-rp2040/DSPi/DSPi.elf
# (all resolved to RAM: fadd/fdiv/fmul/f2iz/i2f at 0x20004xxx, idiv==idivmod at
# 0x20003d78, uidiv==uidivmod at 0x20003dc8). The plain __aeabi_* variants are
# not defined here (only the __wrap_ interposers are), so those are used.
RP2040_EXTRA = [
    ("dsp_process_band_cascade_block", True),
    # ROM-backed mem_ops shims (PICO_MEM_IN_RAM=1); newlib copies are unlinked.
    ("__wrap_memset", False),
    ("__wrap_memcpy", False),
    ("__wrap___aeabi_fadd", False),
    ("__wrap___aeabi_fmul", False),
    ("__wrap___aeabi_fdiv", False),
    ("__wrap___aeabi_f2iz", False),
    ("__wrap___aeabi_i2f", False),
    ("__wrap___aeabi_idiv", False),
    ("__wrap___aeabi_idivmod", False),
    ("__wrap___aeabi_uidiv", False),
    ("__wrap___aeabi_uidivmod", False),
    # In-place S24 finalize + delay of one output pair, called by both cores.
    ("output_pair_finalize_q28", False),
    # Reload-channel source words (RP2040 has no ENDLESS DMA mode).
    ("spdif_ring_words_const", False),
    ("i2s_ring_words_const", False),
]

LOOPBACK_EXTRA = [
    ("loopback_push_slot0", False),
    ("fill_audio_packet", True),
    ("lb_arm_in", True),
    ("lb_driver_xfer_cb", True),
]

# Radio builds only: the poll gate, the Bluetooth link step and the decode slice ("Radio hot path in RAM").
RADIO_EXTRA = [
    ("wireless_poll", False),
    ("radio_boot_up_pass", False),
    ("radio_boot_wifi_due", False),
    ("net_mdns_due", False),
    ("bt_audio_poll_due", False),
    ("ctrl_radio_due", False),
    ("ctrl_radio_ble_step", False),
    ("bt_ctl_poll", False),
    ("link_unit", True),
    ("bt_ring_rx_avail", False),
    ("bt_ring_rx_part_start", False),
    ("bt_ctl_collect", False),
    ("radio_bus_lease_read", False),
    ("radio_bus_lease_collect", False),
    ("start_core", True),
    ("radio_bus_poll", False),
    ("bt_audio_deliver", False),
    ("decode_ahead", True),
    ("bt_play_decode_step", False),
    ("slot_fill_at_target", False),
    ("bt_play_take", False),
    ("radio_svc_due", False),
    ("radio_boot_poll_due", False),
    ("bt_play_pullable", False),
    ("k_win8", False),
]
# RP2040 radio builds only: the Thumb-1 decoder's 8-subband stereo block (C builds keep it in flash).
RADIO_RP2040_EXTRA = [
    ("sbc_dec_block16", False),
    ("sbc_unpack8_m0", False),
    ("sbc_synth8_m0", False),
    ("k_rows8", False),
]
# RP2350 radio builds only: the Thumb-2 unpack and synthesis kernels (radio/sbc_dec_m33.S).
RADIO_RP2350_EXTRA = [
    ("sbc_unpack8_m33", False),
    ("sbc_synth8_m33", False),
]

# PWM output library: checked only once the image links it (any audio_pwm_* symbol), so an
# image without PWM output reports one INFO line instead of a FAIL per entry.
PWM_EXTRA = [
    ("audio_pwm_pump_irq", False),
    ("pump_run", True),
    ("pump_instance", True),
    ("pump_ramp", True),
    ("pwm_mod_run", False),
    ("run_low", False),
    ("run_med", False),
    ("run_high", False),
    ("audio_pwm_pump_busy_us", False),
    ("audio_pwm_flash_silence", False),
    ("audio_pwm_ring_write_s32", False),
    # Dead-stripped where a build never routes silent blocks to it (RP2040 today).
    ("audio_pwm_ring_write_silence", True),
    ("audio_pwm_ring_consumed_frames", False),
    ("audio_pwm_ring_consumed_words", False),
    ("audio_pwm_ring_reader_frames", False),
    ("audio_pwm_ring_fill_frames", False),
    ("audio_pwm_ring_skip", False),
    ("audio_pwm_ring_silence_pump", False),
    ("pwm_ring_write", True),
    # Pulse FIFOs, read by DMA while XIP is down.
    ("pwm_fifo_store", False),
]
PWM_RP2040_EXTRA = [("pwm_fifo_words_const", False)]
PWM_MARKER = "audio_pwm_"

# Core-1 roots for the literal-pool scan (Check B2). The PWM pump runs in a Core 1 interrupt.
CORE1_ROOTS = ["core1_worker_entry", "eq_worker_loop", "audio_pwm_pump_irq"]

# Flash-window roots for the literal-pool scan (Check B2): the output-ring stall
# alarm is the only interrupt left unmasked across a flash erase/program, and
# runs with XIP down.  A missing or flash-resident root is a hard failure.
FLASH_WINDOW_ROOTS = ["output_rings_stall_irq"]

BRANCH_MNEMONICS = {"bl", "blx", "b", "b.w", "b.n"}

# Check B2: flash literals in core-1 code that are provably init-time only.
# Core 1 dereferences these once at launch, never during a flash write window.
B2_LITERAL_WHITELIST = {
    "multicore_lockout_victim_init",
    "audio_pwm_pump_start",
    "__VECTOR_TABLE",
    "__vectors",
}

# Check B2: numeric constants that only happen to fall in the flash window, keyed
# by (function, value).  A ring geometry change moves the value and fails safe.
B2_CONSTANT_WHITELIST = {
    ("audio_i2s_ring_consumed_frames", 0x1E847FFF): "I2S half-ring lap threshold, RING_WORDS/2 * 1e6 - 1",
    ("audio_spdif_ring_consumed_frames", 0x1E847FFF): "S/PDIF half-ring lap threshold, RING_WORDS/2 * 1e6 - 1",
}

# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def in_ram(a):
    return RAM_LO <= a < RAM_HI

def in_flash(a):
    return FLASH_LO <= a < FLASH_HI

def detect_platform(path):
    p = path.lower()
    if "rp2350" in p:
        return "rp2350"
    return "rp2040"  # default; build-rp2040 and build-rp2040-loopback both land here

def is_loopback(path):
    return "loopback" in path.lower()

# Radio images link wireless_poll; the shipping build-rp2040 and build-rp2350 are radio builds by default.
def is_radio(path, syms):
    return "-radio" in path.lower() or any(s["name"] == "wireless_poll" for s in syms)

def hot_list(platform, loopback, radio):
    entries = list(COMMON)
    entries += RP2350_EXTRA if platform == "rp2350" else RP2040_EXTRA
    if loopback:
        entries += LOOPBACK_EXTRA
    if radio:
        entries += RADIO_EXTRA + (RADIO_RP2040_EXTRA if platform == "rp2040" else RADIO_RP2350_EXTRA)
    return entries

def run(cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, check=True).stdout
    except FileNotFoundError:
        sys.exit("error: %s not found; arm-none-eabi binutils must be on PATH" % cmd[0])

# ---------------------------------------------------------------------------
# Symbol table (nm --print-size --defined-only)
# ---------------------------------------------------------------------------

def load_symbols(elf):
    """Return list of dicts {name, addr, size} for all defined symbols."""
    out = run(["arm-none-eabi-nm", "--print-size", "--defined-only", elf])
    syms = []
    for line in out.splitlines():
        t = line.split()
        if len(t) >= 4 and re.fullmatch(r"[0-9a-fA-F]+", t[1] or ""):
            addr, size, name = int(t[0], 16), int(t[1], 16), " ".join(t[3:])
        elif len(t) == 3:
            addr, size, name = int(t[0], 16), 0, t[2]
        else:
            continue
        syms.append({"name": name, "addr": addr, "size": size})
    return syms

def match_symbols(syms, name):
    """Symbols whose name equals `name` or begins with `name.` (compiler suffixes)."""
    return [s for s in syms if s["name"] == name or s["name"].startswith(name + ".")]

def nearest_symbol(sorted_addrs, addr):
    """Name of the defined symbol at or just below addr (thumb bit stripped)."""
    a = addr & ~1
    i = bisect.bisect_right(sorted_addrs, (a, "￿")) - 1
    return sorted_addrs[i][1] if i >= 0 else ""

# ---------------------------------------------------------------------------
# Disassembly parsing (objdump -d --no-show-raw-insn)
# ---------------------------------------------------------------------------

LABEL_RE = re.compile(r"^([0-9a-fA-F]+) <(.+)>:$")
SECTION_RE = re.compile(r"^Disassembly of section (\S+):$")
# Code overlays (.ovl_*) share one VMA range, so each gets its own key space: key = (index << 32) | address.
OVL_SHIFT = 32
INSN_RE = re.compile(r"^([0-9a-fA-F]+):\t(\S+)\t?(.*)$")
TARGET_RE = re.compile(r"^([0-9a-fA-F]+)\s+<([^>]+)>")

def parse_disasm(elf):
    """Parse objdump into per-function bodies.

    Returns (funcs, starts) where funcs[start] = {name, end, insns, words} and
    starts is the sorted list of function start addresses. insns is a list of
    (addr, mnemonic, operand); words is a list of (addr, value) from .word lines.
    """
    out = run(["arm-none-eabi-objdump", "-d", "--no-show-raw-insn", elf])
    funcs = {}
    cur = None
    space, overlays, section = 0, [], None
    for line in out.splitlines():
        m = SECTION_RE.match(line)
        if m:
            section = m.group(1)
            if section.startswith(".ovl_"):
                overlays.append(m.group(1))
                space = len(overlays) << OVL_SHIFT
            else:
                space = 0
            continue
        m = LABEL_RE.match(line)
        if m:
            start = int(m.group(1), 16)
            cur = {"name": m.group(2), "start": start, "end": start, "space": space,
                   "section": section, "insns": [], "words": []}
            funcs[space | start] = cur
            continue
        m = INSN_RE.match(line)
        if not m or cur is None:
            continue
        addr, mnem, operand = int(m.group(1), 16), m.group(2), m.group(3).strip()
        cur["end"] = addr + 2  # provisional; refined from sorted starts below
        if mnem == ".word":
            wm = re.match(r"0x([0-9a-fA-F]+)", operand)
            if wm:
                cur["words"].append((addr, int(wm.group(1), 16)))
        elif mnem in BRANCH_MNEMONICS:
            cur["insns"].append((addr, mnem, operand))
    starts = sorted(funcs)
    # Refine each function's end to the next function start in its own section (exclusive range).
    for i, k in enumerate(starts):
        nxt = starts[i + 1] if i + 1 < len(starts) else None
        if nxt is not None and funcs[nxt]["section"] == funcs[k]["section"]:
            funcs[k]["end"] = nxt & 0xFFFFFFFF
    return funcs, starts

def enclosing_func(starts, funcs, addr, space=0):
    """Key of the function whose [start, end) range holds addr in key space `space`, or None."""
    i = bisect.bisect_right(starts, space | addr) - 1
    if i >= 0 and starts[i] >> OVL_SHIFT == space >> OVL_SHIFT and \
            funcs[starts[i]]["start"] <= addr < funcs[starts[i]]["end"]:
        return starts[i]
    return None

def resolve_funcs(starts, funcs, addr, space=0):
    """Keys that addr may run in: the caller's own overlay first, then the base space, then every
    overlay holding addr (objdump cannot tell overlays apart, so all of them are followed)."""
    for sp in ((space,) if space else ()) + (0,):
        k = enclosing_func(starts, funcs, addr, sp)
        if k is not None:
            return [k]
    return [k for k in starts if k >> OVL_SHIFT and funcs[k]["start"] <= addr < funcs[k]["end"]]

def parse_target(operand):
    """Return (kind, addr, name). kind is 'addr' | 'indirect' | 'none'."""
    m = TARGET_RE.match(operand)
    if m:
        base = m.group(2).split("+")[0]
        return ("addr", int(m.group(1), 16), base)
    if re.match(r"^(r\d+|sl|fp|ip|lr|pc|sb)\b", operand):
        return ("indirect", None, None)
    return ("none", None, None)

# ---------------------------------------------------------------------------
# Size accounting (size -A)
# ---------------------------------------------------------------------------

def load_sections(elf):
    out = run(["arm-none-eabi-size", "-A", elf])
    sec = {}
    for line in out.splitlines():
        t = line.split()
        if len(t) >= 2 and t[0].startswith(".") and re.fullmatch(r"\d+", t[1]):
            sec[t[0]] = int(t[1])
    return sec

# ---------------------------------------------------------------------------
# Per-ELF driver
# ---------------------------------------------------------------------------

def check_elf(elf, baseline):
    platform = detect_platform(elf)
    loopback = is_loopback(elf)
    syms = load_symbols(elf)
    radio = is_radio(elf, syms)
    lines = []
    fails = warns = 0

    lines.append("=" * 78)
    lines.append("ELF: %s" % elf)
    variant = "+".join(v for v, on in (("radio", radio), ("loopback", loopback)) if on) or "standard"
    lines.append("platform=%s  variant=%s" % (platform, variant))
    lines.append("=" * 78)

    funcs, starts = parse_disasm(elf)
    entries = hot_list(platform, loopback, radio)
    if any(s["name"].startswith(PWM_MARKER) for s in syms):
        entries += PWM_EXTRA + (PWM_RP2040_EXTRA if platform == "rp2040" else [])
        pwm_note = "PWM library linked: %d PWM entries checked" % len(PWM_EXTRA)
    else:
        pwm_note = "PWM library not linked: PWM entries skipped"

    # --- Check A: hot symbols in RAM ---------------------------------------
    lines.append("[Check A] hot symbols must be RAM-resident")
    lines.append("  INFO  %s" % pwm_note)
    ram_roots = []  # symbol addresses confirmed in RAM -> Check B roots
    a_fail = a_warn = 0
    for name, static_ok in entries:
        matches = match_symbols(syms, name)
        ram_hits = [s for s in matches if in_ram(s["addr"])]
        flash_hits = [s for s in matches if in_flash(s["addr"])]
        if flash_hits:
            for s in flash_hits:
                lines.append("  FAIL  %s -> FLASH @0x%08x (%s)" % (name, s["addr"], s["name"]))
                a_fail += 1
            ram_roots += ram_hits  # any RAM aliases still seed Check B
        elif ram_hits:
            ram_roots += ram_hits
        elif static_ok:
            lines.append("  WARN  %s not found (static_ok; likely inlined)" % name)
            a_warn += 1
        else:
            lines.append("  FAIL  %s not found (expected a definition)" % name)
            a_fail += 1
    lines.append("  A summary: %d FAIL, %d WARN, %d RAM roots" % (a_fail, a_warn, len(ram_roots)))
    fails += a_fail
    warns += a_warn

    # --- Check B: no hot function may reach flash --------------------------
    lines.append("[Check B] hot RAM functions must not branch/call into flash")
    b_fail = 0
    indirect_total = 0
    info_whitelist = []
    sorted_addrs = sorted((s["addr"], s["name"]) for s in syms)
    root_starts = []
    for s in ram_roots:
        root_starts += resolve_funcs(starts, funcs, s["addr"])

    def bfs(seed_starts):
        """BFS over RAM function closure; returns (visited, violations,
        indirect count, veneer-to-flash edges)."""
        visited = set()
        violations = []
        veneer_edges = []
        indirect = 0
        queue = list(dict.fromkeys(seed_starts))
        for q in queue:
            visited.add(q)
        head = 0
        while head < len(queue):
            fs = queue[head]
            head += 1
            f = funcs[fs]
            for (addr, mnem, operand) in f["insns"]:
                kind, tgt, tname = parse_target(operand)
                if kind == "indirect":
                    indirect += 1
                    continue
                if kind != "addr":
                    continue
                if f["start"] <= tgt < f["end"]:
                    continue  # internal jump
                if tgt < ROM_HI:
                    continue  # bootrom
                if in_flash(tgt):
                    if tname in WHITELIST:
                        info_whitelist.append((f["name"], addr, tname, tgt))
                    else:
                        violations.append((f["name"], addr, tname, tgt))
                elif in_ram(tgt):
                    for ts in resolve_funcs(starts, funcs, tgt, f["space"]):
                        if ts not in visited:
                            visited.add(ts)
                            queue.append(ts)
                # peripheral / other ranges: ignore
            # Linker long-call veneers jump via a literal-pool word, which the
            # branch scan cannot see; resolve the literal to find the real
            # target (WARN on flash so a regression is visible, not fatal).
            if f["name"].endswith("_veneer"):
                for (waddr, val) in f["words"]:
                    if in_flash(val):
                        wname = nearest_symbol(sorted_addrs, val)
                        if wname in WHITELIST:
                            info_whitelist.append((f["name"], waddr, wname, val))
                        else:
                            veneer_edges.append((f["name"], waddr, wname, val))
        return visited, violations, indirect, veneer_edges

    _, violations, indirect_total, veneer_edges = bfs(root_starts)
    for (cn, ca, tn, ta) in violations:
        lines.append("  FAIL  %s @0x%08x -> %s @0x%08x (FLASH)" % (cn, ca, tn, ta))
    for (cn, ca, tn, ta) in veneer_edges:
        lines.append("  WARN  %s @0x%08x -> %s @0x%08x (flash via veneer; verify cold-path only)" % (cn, ca, tn, ta))
    for (cn, ca, tn, ta) in info_whitelist:
        lines.append("  INFO  %s @0x%08x -> %s @0x%08x (whitelisted cold path)" % (cn, ca, tn, ta))
    lines.append("  INFO  %d register-indirect branch(es) in the RAM closure (unresolvable)" % indirect_total)
    b_fail = len(violations)
    lines.append("  B summary: %d FAIL, %d veneer WARN" % (b_fail, len(veneer_edges)))
    fails += b_fail
    warns += len(veneer_edges)

    # --- Check B2: core-1 + flash-window literal-pool flash scan -----------
    lines.append("[Check B2] core-1 and flash-window function bodies must hold no flash-range literals")
    c1_seed = []
    for name in CORE1_ROOTS:
        for s in match_symbols(syms, name):
            if in_ram(s["addr"]):
                c1_seed += resolve_funcs(starts, funcs, s["addr"])
    b2_fail = 0
    # Flash-window roots: same scan, but a root that is missing or not in RAM
    # is itself a failure — the handler must run with XIP unavailable.
    for name in FLASH_WINDOW_ROOTS:
        matches = match_symbols(syms, name)
        ram_matches = [s for s in matches if in_ram(s["addr"])]
        if not ram_matches:
            where = "not found" if not matches else "not in RAM"
            lines.append("  FAIL  flash-window root %s %s (must be RAM-resident: "
                         "it runs while flash is unavailable)" % (name, where))
            b2_fail += 1
            continue
        for s in ram_matches:
            c1_seed += resolve_funcs(starts, funcs, s["addr"])
    c1_visited, _, _, _ = bfs(c1_seed)
    for fs in sorted(c1_visited):
        f = funcs[fs]
        for (waddr, val) in f["words"]:
            if in_flash(val):
                wname = nearest_symbol(sorted_addrs, val)
                if (f["name"], val) in B2_CONSTANT_WHITELIST:
                    lines.append("  INFO  %s @0x%08x -> .word 0x%08x (constant: %s)" % (f["name"], waddr, val, B2_CONSTANT_WHITELIST[(f["name"], val)]))
                elif wname in B2_LITERAL_WHITELIST:
                    lines.append("  INFO  %s @0x%08x -> .word 0x%08x (%s; init-time only, whitelisted)" % (f["name"], waddr, val, wname))
                else:
                    lines.append("  FAIL  %s @0x%08x -> .word 0x%08x (FLASH pointer, near %s)" % (f["name"], waddr, val, wname))
                    b2_fail += 1
    lines.append("  B2 summary: %d core-1 / flash-window function(s) scanned, %d FAIL"
                 % (len(c1_visited), b2_fail))
    fails += b2_fail

    # --- Check C: size accounting ------------------------------------------
    lines.append("[Check C] size accounting")
    sec = load_sections(elf)
    data = sec.get(".data", 0)
    bss = sec.get(".bss", 0) + sec.get(".bss_aligned", 0)
    vtab = sec.get(".ram_vector_table", 0)
    heap = sec.get(".heap", 0)
    rings = sec.get(".slot_rings", 0)
    ram_used = vtab + data + bss + heap + rings
    free_ram = RAM_LEN[platform] - ram_used
    # Heap left for runtime allocation (nothing allocates today): __HeapLimit
    # minus end, which also counts the alignment gaps the sum above ignores.
    sym_addr = {s["name"]: s["addr"] for s in syms}
    heap_free = sym_addr.get("__HeapLimit", 0) - sym_addr.get("end", 0)
    flash_code = sec.get(".text", 0) + sec.get(".rodata", 0) + sec.get(".boot2", 0)
    lines.append("  .data=%d  .bss=%d  vtab=%d  heap=%d  slot_rings=%d  ram_used=%d  free_ram=%d" %
                 (data, bss, vtab, heap, rings, ram_used, free_ram))
    lines.append("  heap_free (__HeapLimit - end, before runtime allocation)=%d" % heap_free)
    lines.append("  flash_code (.text+.rodata%s)=%d" %
                 ("+.boot2" if ".boot2" in sec else "", flash_code))
    ovl = sorted((k, v) for k, v in sec.items() if k.startswith(".ovl_"))
    if ovl:
        lines.append("  code overlays (borrowed RAM, not in ram_used): %s" %
                     "  ".join("%s=%d" % kv for kv in ovl))

    if loopback or radio:
        lines.append("  baseline comparison skipped (%s variant)" % variant)
    elif baseline and platform in baseline:
        b = baseline[platform]
        b_img = b.get("ram_image_bytes", 0)
        b_free = b.get("free_ram_bytes", 0)
        lines.append("  %-22s %12s %12s %12s" % ("metric", "baseline", "current", "delta"))
        lines.append("  %-22s %12d %12d %+12d" % ("ram_image -> .data", b_img, data, data - b_img))
        lines.append("  %-22s %12d %12d %+12d" % ("free_ram", b_free, free_ram, free_ram - b_free))
    else:
        lines.append("  baseline unavailable for platform %s" % platform)

    airplay = any(s["name"] == "ap_recv_step" for s in syms)
    budget = DATA_BUDGET[platform] + (RADIO_DATA_EXTRA[platform] if radio else 0) + \
        (AIRPLAY_DATA_EXTRA[platform] if airplay else 0)
    if data > budget:
        lines.append("  FAIL  .data %d exceeds budget %d" % (data, budget))
        fails += 1
    else:
        lines.append("  .data %d within budget %d" % (data, budget))

    verdict = "FAIL" if fails else ("PASS (with warnings)" if warns else "PASS")
    lines.append("VERDICT: %s  (%d FAIL, %d WARN)" % (verdict, fails, warns))

    return {"elf": elf, "platform": platform, "loopback": loopback,
            "fails": fails, "warns": warns, "data": data, "free_ram": free_ram,
            "text": "\n".join(lines)}

def main(argv):
    if len(argv) < 2:
        sys.stderr.write(__doc__)
        return 2

    here = os.path.dirname(os.path.abspath(__file__))
    baseline = None
    bpath = os.path.join(here, "ram_baseline.json")
    try:
        with open(bpath) as fh:
            baseline = json.load(fh)
    except OSError:
        sys.stderr.write("warning: could not load %s\n" % bpath)

    results = [check_elf(elf, baseline) for elf in argv[1:]]
    for r in results:
        print(r["text"])
        print()

    print("=" * 78)
    print("OVERALL SUMMARY")
    print("%-40s %-8s %5s %5s %10s %10s" % ("elf", "plat", "FAIL", "WARN", ".data", "freeRAM"))
    any_fail = False
    for r in results:
        any_fail = any_fail or r["fails"] > 0
        print("%-40s %-8s %5d %5d %10d %10d" % (
            os.path.basename(os.path.dirname(os.path.dirname(r["elf"]))) or r["elf"],
            r["platform"], r["fails"], r["warns"], r["data"], r["free_ram"]))
    print("=" * 78)
    return 1 if any_fail else 0

if __name__ == "__main__":
    sys.exit(main(sys.argv))
