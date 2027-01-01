#!/bin/bash
# Host tests of the SDK-free radio driver (firmware/DSPi/radio) against fake_radio.c.
#
# Builds each test under ASan and UBSan, runs them, and compile-checks the firmware files
# with -pedantic-errors. Real blobs are used when a radio build has extracted them.
#
#   tools/radio_test/run.sh [workdir]

set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$HERE/../.."
RADIO="$ROOT/firmware/DSPi/radio"
WORK="${1:-$HERE/build}"
mkdir -p "$WORK"

SRCS=("$RADIO/radio_bus.c" "$RADIO/radio_sdpcm.c" "$RADIO/radio_svc.c" "$RADIO/radio_boot.c" "$RADIO/../crc32.c"
      "$RADIO/bt_ring.c" "$RADIO/bt_hci.c" "$RADIO/bt_ctl.c" "$RADIO/bt_snoop.c"
      "$RADIO/bt_host.c" "$RADIO/bt_l2cap.c" "$RADIO/bt_sdp.c" "$RADIO/bt_avdtp.c" "$RADIO/bt_avrcp.c" "$RADIO/sbc_dec.c" "$RADIO/bt_play.c"
      "$RADIO/wifi_join.c" "$RADIO/wifi_scan.c" "$RADIO/radio_store.c" "$RADIO/net_ip.c" "$RADIO/net_tcp.c" "$RADIO/net_dhcp.c" "$RADIO/net_mdns.c" "$RADIO/ctrl_wire.c" "$RADIO/radio_id.c"
      "$RADIO/bt_le.c" "$RADIO/bt_gatt.c")
# The tests reach bench-only fields (pause, verify, Bluetooth timing): build them as a bench build.
CFLAGS=(-std=c11 -Wall -Wextra -Werror -g -O1 -fsanitize=address,undefined -fno-sanitize-recover=all
        -DDSPI_RADIO_BENCH -DDSPI_MDNS_RAOP -I"$RADIO" -I"$HERE")

# AirPlay crypto (stage 3): vectors from the openssl command line, the key header as the build makes it.
CRYPTO=("$RADIO/ap_rsa.c" "$RADIO/ap_sha1.c" "$RADIO/ap_aes.c")
KEY="${DSPI_AIRPLAY_KEY:-$RADIO/airplay_key.pem}"

echo "== compile check: firmware sources, -std=c11 -pedantic-errors, bench and non-bench"
for f in "${SRCS[@]}" "${CRYPTO[@]}" "$RADIO/ap_recv.c" "$RADIO/ap_door.c" "$RADIO/ap_play.c" "$RADIO/alac_dec.c" "$RADIO/vban_recv.c"; do
    cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -O2 -DDSPI_MDNS_RAOP -c "$f" -o "$WORK/$(basename "$f" .c).o"
    cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -O2 -DDSPI_MDNS_RAOP -DDSPI_RADIO_BENCH -c "$f" -o "$WORK/$(basename "$f" .c).b.o"
done
for d in "" -DDSPI_RADIO_BENCH; do   # the DSPI_AIRPLAY=OFF build: no _raop._tcp record
    cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -O2 $d -c "$RADIO/net_mdns.c" -o "$WORK/net_mdns.noraop.o"
done
for d in "" -DDSPI_RADIO_BENCH; do   # the AirPlay build: the Wi-Fi stream hold in the host (wl_share.h)
    cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -O2 $d -DDSPI_RADIO_AIRPLAY -c "$RADIO/bt_host.c" -o "$WORK/bt_host.airplay.o"
done
for d in "" -DDSPI_RADIO_BENCH; do   # the AAC sink build (DSPI_BT_AAC, RP2350), and with aptX HD (DSPI_BT_APTX)
    for f in bt_avdtp.c bt_host.c bt_l2cap.c bt_play.c bt_le.c; do
        cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -O2 $d -DDSPI_BT_AAC -c "$RADIO/$f" -o "$WORK/${f%.c}.btaac.o"
        cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -O2 $d -DDSPI_BT_AAC -DDSPI_BT_APTX -c "$RADIO/$f" -o "$WORK/${f%.c}.btaptx.o"
    done
done
printf '#include "bt_auto.h"\n' | cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -I"$RADIO" -fsyntax-only -x c -
printf '#include "wl_share.h"\n' | cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -I"$RADIO" -fsyntax-only -x c -
echo "ok"

status=0
build() {  # name
    cc "${CFLAGS[@]}" -o "$WORK/$1" "$HERE/$1.c" "$HERE/fake_radio.c" "${SRCS[@]}"
}
for t in radio_sdpcm_test radio_bus_test bt_hci_test bt_ring_test radio_boot_test wifi_join_test wifi_scan_test radio_store_test net_ip_test net_tcp_test net_dhcp_test net_mdns_test ctrl_wire_test radio_big_test radio_id_test; do
    build "$t"
done

echo "== radio_sdpcm_test"; "$WORK/radio_sdpcm_test" || status=1
echo "== radio_bus_test";   "$WORK/radio_bus_test" || status=1
echo "== bt_hci_test";      "$WORK/bt_hci_test" || status=1
echo "== bt_ring_test";     "$WORK/bt_ring_test" || status=1
echo "== radio_store_test"; "$WORK/radio_store_test" || status=1
echo "== wifi_join_test";   "$WORK/wifi_join_test" || status=1
echo "== wifi_scan_test";   "$WORK/wifi_scan_test" || status=1
echo "== net_ip_test (fuzz: one million frames)"; "$WORK/net_ip_test" 1000000 || status=1
echo "== net_tcp_test (fuzz: 300000 segments)"; "$WORK/net_tcp_test" 300000 || status=1
echo "== radio_watch_test (when a dead radio chip is restarted)"
cc "${CFLAGS[@]}" -o "$WORK/radio_watch_test" "$HERE/radio_watch_test.c"
"$WORK/radio_watch_test" || status=1
echo "== net_dhcp_test";    "$WORK/net_dhcp_test" || status=1
echo "== net_mdns_test (fuzz: 200000 packets)"; "$WORK/net_mdns_test" 200000 || status=1
echo "== ctrl_wire_test (fuzz: 200000 datagrams)"; "$WORK/ctrl_wire_test" 200000 || status=1
echo "== radio_big_test";   "$WORK/radio_big_test" || status=1
echo "== radio_id_test (boot ID check, bit-banged, against a pin-level model)"; "$WORK/radio_id_test" || status=1
# The same join and lease runs with the poll gate's pass: the Wi-Fi share only when radio_boot_wifi_due().
for t in wifi_join_test net_dhcp_test; do
    cc "${CFLAGS[@]}" -DRADIO_TEST_GATED -o "$WORK/${t}_gated" "$HERE/$t.c" "$HERE/fake_radio.c" "${SRCS[@]}"
    echo "== ${t} (gated)"; "$WORK/${t}_gated" || status=1
done

echo "== bt_host_test (Bluetooth host over scripted HCI traces; fuzz: 20000 rounds)"
cc "${CFLAGS[@]}" -o "$WORK/bt_host_test" "$HERE/bt_host_test.c" "${SRCS[@]}" "$HERE/fake_radio.c"
"$WORK/bt_host_test" 20000 || status=1

echo "== bt_host_test, AirPlay build (DSPI_RADIO_AIRPLAY: the whole suite plus the Wi-Fi stream scan hold)"
cc "${CFLAGS[@]}" -DDSPI_RADIO_AIRPLAY -o "$WORK/bt_host_test_airplay" "$HERE/bt_host_test.c" "${SRCS[@]}" "$HERE/fake_radio.c"
"$WORK/bt_host_test_airplay" 20000 || status=1

echo "== bt_host_test, AAC sink build (DSPI_BT_AAC: the whole suite, then negotiation and LATM element assembly)"
cc "${CFLAGS[@]}" -ffp-contract=off -DDSPI_BT_AAC -o "$WORK/bt_host_test_btaac" "$HERE/bt_host_test.c" "${SRCS[@]}" "$RADIO/aac_latm.c" \
    "$RADIO/aac_dec.c" "$HERE/fake_radio.c"
"$WORK/bt_host_test_btaac" 20000 || status=1

echo "== bt_host_test, aptX HD build (DSPI_BT_APTX: the whole suite, AAC with aptX off, then the aptX HD endpoint and packets)"
cc "${CFLAGS[@]}" -ffp-contract=off -DDSPI_BT_AAC -DDSPI_BT_APTX -o "$WORK/bt_host_test_btaptx" "$HERE/bt_host_test.c" "${SRCS[@]}" \
    "$RADIO/aac_latm.c" "$RADIO/aac_dec.c" "$RADIO/aptx_dec.c" "$HERE/fake_radio.c"
"$WORK/bt_host_test_btaptx" 20000 || status=1

# The source role (DSPI_BT_SOURCE): Bluedroid's SBC encoder from the SDK, its wrapping arithmetic as in the firmware build.
SBC_ENC="${PICO_SDK_PATH:-$ROOT/firmware/pico-sdk}/lib/btstack/3rd-party/bluedroid/encoder"
if [ -d "$SBC_ENC/srce" ]; then
    SRC_SRCS=("$RADIO/bt_src.c" "$RADIO/bt_tap.c" "$RADIO/sbc_enc.c")
    SRC_OBJS=()
    for f in sbc_analysis sbc_dct sbc_dct_coeffs sbc_enc_bit_alloc_mono sbc_enc_bit_alloc_ste sbc_enc_coeffs sbc_encoder sbc_packing; do
        cc -std=c11 -g -O1 -w -fwrapv -fsanitize=address,undefined -fno-sanitize=shift -fno-sanitize-recover=all -I"$SBC_ENC/include" \
            -c "$SBC_ENC/srce/$f.c" -o "$WORK/enc_$f.o"
        SRC_OBJS+=("$WORK/enc_$f.o")
    done
    SRC=(-DDSPI_BT_SOURCE -I"$SBC_ENC/include")
    for f in "${SRCS[@]}" "${SRC_SRCS[@]}"; do
        cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -O2 "${SRC[@]}" -c "$f" -o "$WORK/$(basename "$f" .c).btsrc.o"
    done
    echo "== bt_src_test (source role and output tap against simulated headphones; fuzz: 20000 rounds)"
    cc "${CFLAGS[@]}" "${SRC[@]}" -D_GNU_SOURCE -o "$WORK/bt_src_test" "$HERE/bt_src_test.c" "${SRCS[@]}" "${SRC_SRCS[@]}" "${SRC_OBJS[@]}" "$HERE/fake_radio.c" -lm
    "$WORK/bt_src_test" 20000 || status=1
    echo "== bt_host_test, source build in the sink role (the whole suite, with AAC and aptX HD)"
    cc "${CFLAGS[@]}" -Wno-missing-field-initializers -ffp-contract=off "${SRC[@]}" -DDSPI_BT_AAC -DDSPI_BT_APTX -o "$WORK/bt_host_test_btsrc" "$HERE/bt_host_test.c" "${SRCS[@]}" \
        "$RADIO/aac_latm.c" "$RADIO/aac_dec.c" "$RADIO/aptx_dec.c" "${SRC_SRCS[@]}" "${SRC_OBJS[@]}" "$HERE/fake_radio.c" -lm
    "$WORK/bt_host_test_btsrc" 20000 || status=1
    echo "== radio_store_test, source build (direction, pair and headphones in the record)"
    cc "${CFLAGS[@]}" "${SRC[@]}" -o "$WORK/radio_store_test_btsrc" "$HERE/radio_store_test.c" "${SRCS[@]}" "${SRC_SRCS[@]}" "${SRC_OBJS[@]}" \
        "$HERE/fake_radio.c" -lm
    "$WORK/radio_store_test_btsrc" || status=1
    # -- splitter
    # Two hosts on one controller (DSPI_BT_DUO, radio/bt_duo.h), as every DSPI_BT_SOURCE firmware has them.
    DUO=(-DDSPI_BT_DUO)
    DUO_SRCS=("${SRCS[@]}" "${SRC_SRCS[@]}" "$RADIO/bt_duo.c" "$RADIO/bt_rsv.c")
    echo "== splitter compile check: the source build with DSPI_BT_DUO, -pedantic-errors, bench and non-bench, with and without AirPlay"
    for d in "" -DDSPI_RADIO_BENCH; do
        for f in "${DUO_SRCS[@]}"; do
            cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -O2 $d "${SRC[@]}" "${DUO[@]}" -c "$f" -o "$WORK/$(basename "$f" .c).duo.o"
        done
        # The Wi-Fi stream hold (wl_share.h) is part of what the splitter writes.
        cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -O2 $d "${SRC[@]}" "${DUO[@]}" -DDSPI_RADIO_AIRPLAY -c "$RADIO/bt_duo.c" -o "$WORK/bt_duo.duo.airplay.o"
    done
    echo "ok"
    echo "== bt_rsv_test (the send reserve: finished packets in lent memory; fuzz: 200000 steps)"
    cc "${CFLAGS[@]}" -o "$WORK/bt_rsv_test" "$HERE/bt_rsv_test.c" "$RADIO/bt_rsv.c"
    "$WORK/bt_rsv_test" 200000 || status=1
    echo "== bt_both_test (input and output switched apart: who runs, who is found, called and taken; fuzz: 20000 stores)"
    cc "${CFLAGS[@]}" "${SRC[@]}" "${DUO[@]}" -o "$WORK/bt_both_test" "$HERE/bt_both_test.c"
    "$WORK/bt_both_test" 20000 || status=1
    echo "== bt_host_test through the splitter, one host (the whole suite of the source build in the sink role)"
    cc "${CFLAGS[@]}" -Wno-missing-field-initializers -ffp-contract=off "${SRC[@]}" "${DUO[@]}" -DTEST_VIA_DUO -DDSPI_BT_AAC -DDSPI_BT_APTX -o "$WORK/bt_host_test_duo1" "$HERE/bt_host_test.c" \
        "${DUO_SRCS[@]}" "$RADIO/aac_latm.c" "$RADIO/aac_dec.c" "$RADIO/aptx_dec.c" "${SRC_OBJS[@]}" "$HERE/fake_radio.c" -lm
    "$WORK/bt_host_test_duo1" 20000 || status=1
    echo "== bt_src_test through the splitter, one host"
    cc "${CFLAGS[@]}" "${SRC[@]}" "${DUO[@]}" -DTEST_VIA_DUO -D_GNU_SOURCE -o "$WORK/bt_src_test_duo1" "$HERE/bt_src_test.c" "${DUO_SRCS[@]}" "${SRC_OBJS[@]}" "$HERE/fake_radio.c" -lm
    "$WORK/bt_src_test_duo1" 20000 || status=1
    echo "== bt_duo_test (two hosts on one simulated controller: a phone playing to the DSPi, headphones it plays to; fuzz: 20000 rounds)"
    cc "${CFLAGS[@]}" "${SRC[@]}" "${DUO[@]}" -D_GNU_SOURCE -o "$WORK/bt_duo_test" "$HERE/bt_duo_test.c" "${DUO_SRCS[@]}" "${SRC_OBJS[@]}" "$HERE/fake_radio.c" -lm
    "$WORK/bt_duo_test" 20000 || status=1
    echo "== bt_duo_test, AirPlay build (DSPI_RADIO_AIRPLAY: the whole of it plus the Wi-Fi stream scan hold)"
    cc "${CFLAGS[@]}" "${SRC[@]}" "${DUO[@]}" -DDSPI_RADIO_AIRPLAY -D_GNU_SOURCE -o "$WORK/bt_duo_test_airplay" "$HERE/bt_duo_test.c" "${DUO_SRCS[@]}" "${SRC_OBJS[@]}" \
        "$HERE/fake_radio.c" -lm
    "$WORK/bt_duo_test_airplay" 20000 || status=1
    echo "== bt_src_test through the splitter, two hosts (the test's host is the headphone host, beside an idle phone host)"
    cc "${CFLAGS[@]}" "${SRC[@]}" "${DUO[@]}" -DTEST_VIA_DUO -DTEST_DUO_HP -D_GNU_SOURCE -o "$WORK/bt_src_test_duo2" "$HERE/bt_src_test.c" "${DUO_SRCS[@]}" "${SRC_OBJS[@]}" \
        "$HERE/fake_radio.c" -lm
    "$WORK/bt_src_test_duo2" 20000 || status=1
    echo "== radio_boot_test, the link through the splitter: one host, then two"
    cc "${CFLAGS[@]}" "${SRC[@]}" "${DUO[@]}" -o "$WORK/radio_boot_test_duo1" "$HERE/radio_boot_test.c" "${DUO_SRCS[@]}" "${SRC_OBJS[@]}" "$HERE/fake_radio.c" -lm
    "$WORK/radio_boot_test_duo1" || status=1
    # -- splitter end
else
    echo "== source role tests skipped: no Bluedroid encoder at $SBC_ENC (set PICO_SDK_PATH)"
fi

echo "== wl_share_test (AirPlay and Bluetooth side by side: both polls in either order; fuzz: 200000 passes)"
cc "${CFLAGS[@]}" -o "$WORK/wl_share_test" "$HERE/wl_share_test.c"
"$WORK/wl_share_test" 200000 || status=1
echo "== wl_auto_test (wireless sources' auto switch: AirPlay's take or refuse, both returns, the doorman's bytes; fuzz: 200000 steps)"
cc "${CFLAGS[@]}" -o "$WORK/wl_auto_test" "$HERE/wl_auto_test.c" "$RADIO/ap_door.c"
"$WORK/wl_auto_test" 200000 || status=1

echo "== bt_gatt_test (fixed GATT database and ATT server: iOS and Android discovery, errors; fuzz: 200000 PDUs)"
cc "${CFLAGS[@]}" -o "$WORK/bt_gatt_test" "$HERE/bt_gatt_test.c" "$RADIO/bt_gatt.c"
"$WORK/bt_gatt_test" 200000 || status=1
echo "== bt_le_test (BLE control link through the host: advertising, ATT, message fragments, credits; fuzz: 100000 rounds)"
cc "${CFLAGS[@]}" -o "$WORK/bt_le_test" "$HERE/bt_le_test.c" "${SRCS[@]}" "$HERE/fake_radio.c"
"$WORK/bt_le_test" 100000 || status=1

echo "== bt_notify_test (Bluetooth notify events through notify.c)"
cc "${CFLAGS[@]}" -DDSPI_RADIO=1 -I"$HERE/stubs" -I"$ROOT/firmware/DSPi" -o "$WORK/bt_notify_test" "$HERE/bt_notify_test.c" "$ROOT/firmware/DSPi/notify.c"
"$WORK/bt_notify_test" || status=1
echo "== bt_notify_test, AAC sink build (the AAC setting event as well)"
cc "${CFLAGS[@]}" -DDSPI_RADIO=1 -DDSPI_BT_AAC -I"$HERE/stubs" -I"$ROOT/firmware/DSPi" -o "$WORK/bt_notify_test_btaac" "$HERE/bt_notify_test.c" "$ROOT/firmware/DSPi/notify.c"
"$WORK/bt_notify_test_btaac" || status=1

echo "== cs_text_test (display text fold, track lines and scroll; fold and join fuzz: 200000 each)"
cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -O2 -c "$ROOT/firmware/DSPi/control_surfaces_text.c" -o "$WORK/control_surfaces_text.o"
cc "${CFLAGS[@]}" -I"$ROOT/firmware/DSPi" -o "$WORK/cs_text_test" "$HERE/cs_text_test.c" "$ROOT/firmware/DSPi/control_surfaces_text.c"
"$WORK/cs_text_test" 200000 || status=1

echo "== cs_display_harness (the display driver against an emulated panel: now playing, Wi-Fi and stream pages, in-phase scroll, pop)"
awk '/^ *\[CS_NOUN_(BT_[A-Z_]*|WIFI_[A-Z_]*|AIRPLAY_[A-Z_]*|CLIP|DAC_MUTE_TEST|PRESET_RELOAD|PRESET_SAVE)\]/{on=1} on{print} on && /},$/{on=0}' \
    "$ROOT/firmware/DSPi/control_surfaces_nouns.c" > "$WORK/cs_noun_rows.inc"
cc "${CFLAGS[@]}" -Wno-unused-function -DDSPI_RADIO=1 -I"$HERE/disp_stubs" -I"$HERE/../settings_log_test/stubs" -I"$WORK" \
    -I"$ROOT/firmware/DSPi" -o "$WORK/cs_display_harness" "$HERE/cs_display_harness.c" "$ROOT/firmware/DSPi/control_surfaces_text.c"
"$WORK/cs_display_harness" --check || status=1

echo "== bt_play_test (playout against simulated phones; ring fuzz: 200000 operations)"
cc "${CFLAGS[@]}" -o "$WORK/bt_play_test" "$HERE/bt_play_test.c" "$RADIO/sbc_dec.c" -lm
"$WORK/bt_play_test" 200000 | tee "$WORK/bt_play_test.log" || status=1
[ "${PIPESTATUS[0]}" -eq 0 ] || status=1
echo "== bt_play_test, AAC sink build: SBC playout must print exactly the same, line for line"
size=$(sed -n 's/^BtPlay \([0-9]*\) bytes.*/\1/p' "$WORK/bt_play_test.log")
cc "${CFLAGS[@]}" -ffp-contract=off -DDSPI_BT_AAC -DBTP_SIZE="$size" -o "$WORK/bt_play_test_btaac" "$HERE/bt_play_test.c" \
    "$RADIO/sbc_dec.c" "$RADIO/aac_dec.c" "$RADIO/aac_latm.c" -lm
"$WORK/bt_play_test_btaac" 200000 > "$WORK/bt_play_test_btaac.log" || status=1
if cmp -s "$WORK/bt_play_test.log" "$WORK/bt_play_test_btaac.log"; then echo "identical ($(wc -l < "$WORK/bt_play_test.log") lines)"
else echo "FAIL: SBC playout differs in the AAC build"; diff "$WORK/bt_play_test.log" "$WORK/bt_play_test_btaac.log" | head; status=1; fi

echo "== bt_play_test, aptX HD build: SBC playout must print exactly the same, line for line"
cc "${CFLAGS[@]}" -ffp-contract=off -DDSPI_BT_AAC -DDSPI_BT_APTX -DBTP_SIZE="$size" -o "$WORK/bt_play_test_btaptx" \
    "$HERE/bt_play_test.c" "$RADIO/sbc_dec.c" "$RADIO/aac_dec.c" "$RADIO/aac_latm.c" "$RADIO/aptx_dec.c" -lm
"$WORK/bt_play_test_btaptx" 200000 > "$WORK/bt_play_test_btaptx.log" || status=1
if cmp -s "$WORK/bt_play_test.log" "$WORK/bt_play_test_btaptx.log"; then echo "identical ($(wc -l < "$WORK/bt_play_test.log") lines)"
else echo "FAIL: SBC playout differs in the aptX HD build"; diff "$WORK/bt_play_test.log" "$WORK/bt_play_test_btaptx.log" | head; status=1; fi

echo "== bt_play_aac_test (AAC playout with the decoder on Apple's vectors, checked against their .sum)"
cc "${CFLAGS[@]}" -ffp-contract=off -DDSPI_BT_AAC -o "$WORK/bt_play_aac_test" "$HERE/bt_play_aac_test.c" "$RADIO/sbc_dec.c" \
    "$RADIO/aac_dec.c" "$RADIO/aac_latm.c" -lm
"$WORK/bt_play_aac_test" "$ROOT/tools/aac_test/vectors" > "$WORK/bt_play_aac_test.log" || status=1
cat "$WORK/bt_play_aac_test.log"
# The code overlay build (DSPI_CODEC_OVL): a load takes 1 or 5 calls. SBC playout must print the same; AAC
# the same but one decode step per load call more at the first stream start (the fake loader keeps the code).
for n in 1 5; do
    echo "== bt_play_test and bt_play_aac_test, code overlay build, a load in $n call(s): line for line"
    cc "${CFLAGS[@]}" -ffp-contract=off -DDSPI_BT_AAC -DDSPI_BT_APTX -DDSPI_CODEC_OVL=1 -DCODEC_OVL_FAKE_CHUNKS=$n \
        -DBTP_SIZE="$size" -o "$WORK/bt_play_test_ovl$n" "$HERE/bt_play_test.c" "$HERE/codec_ovl_fake.c" "$RADIO/sbc_dec.c" \
        "$RADIO/aac_dec.c" "$RADIO/aac_latm.c" "$RADIO/aptx_dec.c" -lm
    "$WORK/bt_play_test_ovl$n" 200000 > "$WORK/bt_play_test_ovl$n.log" || status=1
    cc "${CFLAGS[@]}" -ffp-contract=off -DDSPI_BT_AAC -DDSPI_CODEC_OVL=1 -DCODEC_OVL_FAKE_CHUNKS=$n \
        -o "$WORK/bt_play_aac_test_ovl$n" "$HERE/bt_play_aac_test.c" "$HERE/codec_ovl_fake.c" "$RADIO/sbc_dec.c" \
        "$RADIO/aac_dec.c" "$RADIO/aac_latm.c" -lm
    "$WORK/bt_play_aac_test_ovl$n" "$ROOT/tools/aac_test/vectors" > "$WORK/bt_play_aac_test_ovl$n.log" || status=1
    if cmp -s "$WORK/bt_play_test.log" "$WORK/bt_play_test_ovl$n.log"; then echo "bt_play_test identical ($(wc -l < "$WORK/bt_play_test.log") lines)"
    else echo "FAIL: bt_play_test differs with the code overlay"; diff "$WORK/bt_play_test.log" "$WORK/bt_play_test_ovl$n.log" | head || true; status=1; fi
    awk -v n=$n '{ if (!d && match($0, /[0-9]+ steps,/)) { d = 1; k = substr($0, RSTART, RLENGTH - 7); sub(/[0-9]+ steps,/, (k - n) " steps,") } print }' \
        "$WORK/bt_play_aac_test_ovl$n.log" > "$WORK/bt_play_aac_test_ovl$n.norm"
    if cmp -s "$WORK/bt_play_aac_test.log" "$WORK/bt_play_aac_test_ovl$n.norm"; then
        echo "bt_play_aac_test identical with $n step(s) fewer at the first stream ($(wc -l < "$WORK/bt_play_aac_test.log") lines)"
    else echo "FAIL: bt_play_aac_test differs with the code overlay"; diff "$WORK/bt_play_aac_test.log" "$WORK/bt_play_aac_test_ovl$n.norm" | head || true; status=1; fi
done
echo "== bt_play_aac_test, aptX HD build (the AAC playout with the aptX HD path compiled in)"
cc "${CFLAGS[@]}" -ffp-contract=off -DDSPI_BT_AAC -DDSPI_BT_APTX -o "$WORK/bt_play_aac_test_btaptx" "$HERE/bt_play_aac_test.c" \
    "$RADIO/sbc_dec.c" "$RADIO/aac_dec.c" "$RADIO/aac_latm.c" "$RADIO/aptx_dec.c" -lm
"$WORK/bt_play_aac_test_btaptx" "$ROOT/tools/aac_test/vectors" || status=1
echo "== bt_aac_loss_test (lost AAC packets through AVDTP into the playout: media time held, stall recovery)"
cc "${CFLAGS[@]}" -O2 -ffp-contract=off -DDSPI_BT_AAC -o "$WORK/bt_aac_loss_test" "$HERE/bt_aac_loss_test.c" "${SRCS[@]}" \
    "$RADIO/aac_latm.c" "$RADIO/aac_dec.c" "$HERE/fake_radio.c" -lm
"$WORK/bt_aac_loss_test" "$ROOT/tools/aac_test/vectors" || status=1

echo "== bt_aac_loss_test, aptX HD build (the AAC playout with the aptX HD path compiled in)"
cc "${CFLAGS[@]}" -O2 -ffp-contract=off -DDSPI_BT_AAC -DDSPI_BT_APTX -o "$WORK/bt_aac_loss_test_btaptx" "$HERE/bt_aac_loss_test.c" \
    "${SRCS[@]}" "$RADIO/aac_latm.c" "$RADIO/aac_dec.c" "$RADIO/aptx_dec.c" "$HERE/fake_radio.c" -lm
"$WORK/bt_aac_loss_test_btaptx" "$ROOT/tools/aac_test/vectors" || status=1
echo "== bt_aptx_test (aptX HD through AVDTP into the playout: 24-bit pull bit-exact, loss, misalignment, restarts)"
cc "${CFLAGS[@]}" -O2 -ffp-contract=off -DDSPI_BT_AAC -DDSPI_BT_APTX -I"$ROOT/firmware/DSPi" -o "$WORK/bt_aptx_test" \
    "$HERE/bt_aptx_test.c" "${SRCS[@]}" "$RADIO/aac_latm.c" "$RADIO/aac_dec.c" "$RADIO/aptx_dec.c" "$HERE/fake_radio.c" -lm
"$WORK/bt_aptx_test" "$ROOT/tools/aptx_test/vectors/bench_music48.aptx_hd" || status=1
echo "== bt_aptx_test, plain aptX (no RTP header: bit-exact, parity restarts, the losses no sink can see)"
"$WORK/bt_aptx_test" "$ROOT/tools/aptx_test/vectors/bench_music48.aptx" || status=1
echo "== bt_aptx_test with no hold (BT_PLAY_APTX_HOLD=0): slipped blocks must reach the output, or the test is blind"
cc "${CFLAGS[@]}" -O2 -ffp-contract=off -DDSPI_BT_AAC -DDSPI_BT_APTX -DBT_PLAY_APTX_HOLD=0 -I"$ROOT/firmware/DSPi" \
    -o "$WORK/bt_aptx_test_nohold" "$HERE/bt_aptx_test.c" "${SRCS[@]}" "$RADIO/aac_latm.c" "$RADIO/aac_dec.c" "$RADIO/aptx_dec.c" \
    "$HERE/fake_radio.c" -lm
"$WORK/bt_aptx_test_nohold" "$ROOT/tools/aptx_test/vectors/bench_music48.aptx_hd" || status=1

echo "== bt_sbc_loss_test (lost SBC packets through AVDTP into the playout, 180 s runs: media time held, stall recovery)"
cc "${CFLAGS[@]}" -O2 -I"$ROOT/tools/sbc_test" -o "$WORK/bt_sbc_loss_test" "$HERE/bt_sbc_loss_test.c" "${SRCS[@]}" \
    "$ROOT/tools/sbc_test/sbc_ref.c" "$HERE/fake_radio.c" -lm
"$WORK/bt_sbc_loss_test" 180 || status=1
echo "== bt_sbc_loss_test, AAC sink build (the same SBC loss path with the AAC playout compiled in), 60 s runs"
cc "${CFLAGS[@]}" -O2 -ffp-contract=off -DDSPI_BT_AAC -I"$ROOT/tools/sbc_test" -o "$WORK/bt_sbc_loss_test_btaac" \
    "$HERE/bt_sbc_loss_test.c" "${SRCS[@]}" "$RADIO/aac_latm.c" "$RADIO/aac_dec.c" "$ROOT/tools/sbc_test/sbc_ref.c" \
    "$HERE/fake_radio.c" -lm
"$WORK/bt_sbc_loss_test_btaac" 60 || status=1

echo "== ap_crypto_test (vectors from $(command -v openssl), key $(basename "$KEY"))"
python3 -I "$ROOT/tools/airplay_key/gen_key_header.py" "$KEY" "$WORK/airplay_key.h"
python3 -I "$HERE/ap_vectors.py" "$KEY" "$WORK/ap_vectors.h" "$WORK"
for lb in 16 32; do
    cc "${CFLAGS[@]}" -DAP_LIMB_BITS=$lb -I"$WORK" -o "$WORK/ap_crypto_test$lb" "$HERE/ap_crypto_test.c" "${CRYPTO[@]}"
    "$WORK/ap_crypto_test$lb" || status=1
done

echo "== ap_recv_test (AirPlay RTSP, RTP and the jitter ring over net_tcp.c; fuzz: 300 streams, 3000 conversations)"
python3 -I "$HERE/ap_recv_vectors.py" "$KEY" "$WORK/ap_recv_vectors.h" "$WORK"
cc "${CFLAGS[@]}" -I"$WORK" -o "$WORK/ap_recv_test" "$HERE/ap_recv_test.c" "$HERE/fake_radio.c" "${SRCS[@]}" "${CRYPTO[@]}" "$RADIO/ap_recv.c" "$RADIO/ap_play.c" "$RADIO/alac_dec.c" "$RADIO/ap_door.c"
"$WORK/ap_recv_test" 3000 || status=1

echo "== vban_recv_test (VBAN receiver: headers, sender lock, reorder, loss fade, holdoff, two-span ring, resync, start-up depth, stream end, clock, read-out reference)"
cc "${CFLAGS[@]}" -o "$WORK/vban_recv_test" "$HERE/vban_recv_test.c" "$RADIO/vban_recv.c" -lm
"$WORK/vban_recv_test" || status=1

BLOBS=""
for d in "$ROOT/build-rp2040-radio/DSPi/radio_blobs" "$ROOT/build-rp2350-radio/DSPi/radio_blobs"; do
    if [ -f "$d/fw.bin" ] && [ -f "$d/clm.bin" ] && [ -f "$d/nvram.bin" ] && [ -f "$d/btfw.bin" ]; then
        BLOBS="$d"
        break
    fi
done
echo "== radio_boot_test${BLOBS:+ (plus real blobs from $BLOBS)}"
if [ -n "$BLOBS" ]; then
    "$WORK/radio_boot_test" "$BLOBS/fw.bin" "$BLOBS/clm.bin" "$BLOBS/nvram.bin" "$BLOBS/btfw.bin" || status=1
else
    "$WORK/radio_boot_test" || status=1
fi

echo "== DIAG.BT_HEADROOM page count agrees between firmware and radio_status.py"
fw=$(sed -n 's/^#define BT_HEADROOM_PAGES \([0-9]*\)u.*/\1/p' "$ROOT/firmware/DSPi/bt_audio.h")
py=$(sed -n 's/^BT_HEADROOM_PAGES = \([0-9]*\).*/\1/p' "$ROOT/tools/radio/radio_status.py")
if [ -n "$fw" ] && [ "$fw" = "$py" ]; then echo "pass ($fw pages)"; else echo "FAIL: firmware '$fw', tool '$py'"; status=1; fi

echo "== sbc_test (tools/sbc_test/run.sh)"
"$ROOT/tools/sbc_test/run.sh" "$WORK/sbc" || status=1

[ $status -eq 0 ] && echo "ALL PASS" || echo "SOME TESTS FAILED"
exit $status
