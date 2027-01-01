PROJECT(DSPi)

add_compile_options(-fcommon)
add_compile_options(-O2)

# Use -O3 for DSP-critical files
set_source_files_properties(
    usb_audio.c audio_pipeline.c crossfeed.c spatial.c loudness.c psybass.c leveller.c crossover.c spdif_input.c i2s_input.c input_servo.c lg_sound_sync.c dac_hw_mute.c siggen.c upmix.c adat_output.c adat_input.c
    PROPERTIES COMPILE_FLAGS "-O3"
)

# dsp_pipeline.c and dsp_pair_runs.c are the only TUs emitting the EQ kernels
# (dsp_cascade_block and its out-of-line pair runs). -ffp-contract=off is a measured 14-24% win there; M33
# VFMA occupies the FPU ~2-2.5 cycles vs 1 for VMUL/VADD. subharm.c gets the
# same flag on a static estimate (~9% fewer cycles, 25 -> 4 VMOVs); confirm on
# the CPU meter. tube.c gets it on the same static-estimate basis (its shaper
# is the same shape of short multiply-add chain); confirm on the CPU meter.
# See "FP contraction" in Documentation/current_architecture.md.
set_source_files_properties(
    dsp_pipeline.c dsp_pair_runs.c subharm.c tube.c
    PROPERTIES COMPILE_FLAGS "-O3 -ffp-contract=off"
)
# RP2350: cortex-m4 tuning gives the EQ loop scheduler FP latencies. Measured per kernel
# with DSPI_EQ_PROF; see "FP contraction" in current_architecture.md before changing it.
if (NOT PICO_PLATFORM STREQUAL "rp2040")
    set_source_files_properties(dsp_pipeline.c dsp_pair_runs.c
        PROPERTIES COMPILE_FLAGS "-O3 -ffp-contract=off -mtune=cortex-m4")
endif()

add_executable(DSPi
    adat_input.c
    adat_input.h
    adat_output.c
    adat_output.h
    audio_input.c
    audio_input.h
    audio_clock_div.h
    audio_pipeline.c
    audio_pipeline.h
    matrix_mix.c
    matrix_mix.h
    bg_job.c
    bg_job.h
    bulk_params.c
    bulk_params.h
    config.h
    control_surfaces.c
    control_surfaces.h
    control_surfaces_display.c
    control_surfaces_display.h
    control_surfaces_ir.c
    control_surfaces_ir.h
    control_surfaces_nouns.c
    cs_automation.c
    cs_automation.h
    clock_diag.c
    crossfeed.c
    crossfeed.h
    channel_links.c
    channel_links.h
    channel_links_apply.c
    spatial.c
    spatial.h
    crossover.c
    crossover.h
    dac_hw_mute.c
    dac_hw_mute.h
    dcp_inline.h
    dsp_biquad.h
    dsp_pipeline.c
    dsp_pair_runs.c
    dsp_pipeline.h
    dsp_svf.h
    flash_clkdiv.c
    flash_clkdiv.h
    crc32.c
    crc32.h
    flash_layout.h
    flash_records.c
    flash_records.h
    preset_import.c
    preset_import.h
    preset_store.c
    preset_store.h
    flash_write.c
    flash_write.h
    settings_import.c
    settings_import.h
    restart.c
    save_policy.c
    settings_log.c
    settings_log.h
    settings_records.c
    settings_records.h
    sound_records.c
    sound_records.h
    wiring_record.c
    wiring_record.h
    i2c_control.c
    i2c_control.h
    i2s_input.c
    i2s_input.h
    input_servo.c
    input_servo.h
    input_source_names.c
    status_led.c
    input_source_names.h
    leveller.c
    leveller.h
    lg_sound_sync.c
    lg_sound_sync.h
    core1_worker.c
    core1_worker.h
    loudness.c
    tone.c
    tone.h
    loudness.h
    main.c
    notify.c
    notify.h
    output_latency.c
    output_latency.h
    pwm_slot_check.c
    psybass.c
    psybass.h
    subharm.c
    subharm.h
    tube.c
    tube.h
    limiter.c
    limiter.h
    siggen.c
    siggen.h
    rta_bass.c
    rta_bass.h
    rta_bass_tables.h
    rta.c
    rta.h
    rta_fft.c
    rta_fft.h
    rta_tables.h
    soft_vcxo.c
    soft_vcxo.h
    spdif_input.c
    spdif_input.h
    iec61937.h
    ac3_config.c
    ac3_config.h
    uart_control.c
    uart_control.h
    upmix.c
    upmix.h
    usb_audio.c
    usb_audio.h
    vendor/vc_core.c
    vendor/vc_core.h
    vendor/vc_ids.h
    vendor/vc_internal.h
    vendor/vc_usb.c
    vendor/vc_bulk.c
    vendor/vc_pins.c
    vendor/vc_pins.h
    vendor/vc_page_sys.c
    vendor/vc_page_store.c
    vendor/vc_page_input.c
    vendor/vc_page_output.c
    vendor/vc_page_route.c
    vendor/vc_page_filter.c
    vendor/vc_page_dyn.c
    vendor/vc_page_fx.c
    vendor/vc_page_meas.c
    vendor/vc_page_cs.c
    vendor/vc_page_xport.c
    vendor/vc_page_clock.c
    vendor/vc_page_link.c
    vendor/vc_page_diag.c
    usb_descriptors.c
    usb_descriptors.h
    usb_feedback_controller.c
    usb_feedback_controller.h
    tusb_config.h
)

if (PICO_PLATFORM STREQUAL "rp2040")
    target_sources(DSPi PRIVATE dsp_process_rp2040.S)
endif()

# DSPI_LOOPBACK (debug/verification only): fold a USB audio CAPTURE function
# into DSPi that streams output slot 0 back to the host (replaces the external
# USBrx recorder).  Configure dedicated build dirs with -DDSPI_LOOPBACK=ON;
# normal build dirs leave it OFF so release artifacts are unaffected.
option(DSPI_LOOPBACK "Build the USB audio loopback capture (output slot 0 -> host)" OFF)
if (DSPI_LOOPBACK)
    target_sources(DSPi PRIVATE loopback.c loopback.h)
    set_source_files_properties(loopback.c PROPERTIES COMPILE_FLAGS "-O3")
    target_compile_definitions(DSPi PRIVATE DSPI_LOOPBACK)
endif()

# DSPI_CLOCK_DIAG (bench instrumentation): clock/servo/ring diagnostics and
# the DIAG.CLOCK_DIAG snapshot read by tools/clkdiag_poll.py.
# Release builds leave it OFF; DIAG.CLOCK_DIAG then does not exist.
option(DSPI_CLOCK_DIAG "Build the clock/audio-path diagnostics (DIAG.CLOCK_DIAG)" OFF)
if (DSPI_CLOCK_DIAG)
    target_compile_definitions(DSPi PRIVATE DSPI_CLOCK_DIAG=1)
endif()

# DSPI_LOOP_PROF (bench instrumentation): worst time per main-loop section,
# background job and paged command, read through DIAG.LOOP_PROF_* (loop_prof.h).
# Release builds leave it OFF.
option(DSPI_LOOP_PROF "Build the main-loop profiler (DIAG.LOOP_PROF_*)" OFF)
if (DSPI_LOOP_PROF)
    target_sources(DSPi PRIVATE loop_prof.c loop_prof.h)
    target_compile_definitions(DSPi PRIVATE DSPI_LOOP_PROF=1)
endif()

# DSPI_WIRECAP (bench instrumentation): PIO pin sampler and I2S clock generator
# for wire-level output tests, DIAG.WIRECAP_* (Documentation/Features/wirecap_test_rig.md).
option(DSPI_WIRECAP "Build the wire-capture test rig (DIAG.WIRECAP_*)" OFF)
if (DSPI_WIRECAP)
    target_sources(DSPi PRIVATE wirecap.c wirecap.h)
    target_compile_definitions(DSPi PRIVATE DSPI_WIRECAP=1)
    # The rig keeps GPIO 24/25 muxed to its generator while slave mode runs (wirecap.c).
    target_link_options(DSPi PRIVATE "LINKER:--wrap=gpio_set_function" "LINKER:--wrap=gpio_init")
endif()

# DSPI_RADIO: Pico W / Pico 2 W variant with the from-scratch CYW43439 driver (radio/).
# The blobs are extracted from DSPI_RADIO_FW_DIR into the build dir and checked against
# pinned hashes; nothing blob-derived is in the repo. The CLM is the 1YN one ("Wi-Fi country").
option(DSPI_RADIO "Build the radio image (RADIO page); runs on boards without a radio too" ON)
option(DSPI_RADIO_BENCH "Add the radio bench commands (DIAG.RADIO_*); needs DSPI_RADIO" OFF)
# DSPI_AIRPLAY: the AirPlay receiver and the VBAN input (needs DSPI_AIRPLAY_KEY). Default ON for RP2350
# radio builds; RP2040 has no memory for either input. Ignored without DSPI_RADIO.
if (DSPI_RADIO AND NOT PICO_PLATFORM STREQUAL "rp2040")
    set(DSPI_AIRPLAY_DEFAULT ON)
else()
    set(DSPI_AIRPLAY_DEFAULT OFF)
endif()
option(DSPI_AIRPLAY "Build the AirPlay receiver (RADIO.AIRPLAY_*) and the VBAN input; radio builds only" ${DSPI_AIRPLAY_DEFAULT})
# DSPI_WEB: the web console served over Wi-Fi ("Web console server"). Page and headphone list are gzip files
# made by its npm run pack; about 440 KB of flash.
option(DSPI_WEB "Serve the web console from the DSPi; radio builds only" OFF)
set(DSPI_WEB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/web" CACHE PATH "Directory with page.gz, headphones.gz and welcome.gz")
set(DSPI_RADIO_FW_DIR "$ENV{HOME}/.pico-sdk/sdk/2.2.0/lib/cyw43-driver/firmware" CACHE PATH
    "cyw43-driver firmware directory the radio blobs are extracted from")
if (DSPI_RADIO_BENCH AND NOT DSPI_RADIO)
    message(FATAL_ERROR "DSPI_RADIO_BENCH needs DSPI_RADIO")
endif()
if (DSPI_RADIO)
    if (NOT (PICO_BOARD STREQUAL "pico_w" OR PICO_BOARD STREQUAL "pico2_w"))
        message(FATAL_ERROR "DSPI_RADIO needs PICO_BOARD pico_w or pico2_w, not ${PICO_BOARD}")
    endif()
    if (DSPI_WIRECAP)
        message(FATAL_ERROR "DSPI_RADIO and DSPI_WIRECAP both use GPIO 24 and 25")
    endif()
    set(RADIO_BLOB_DIR ${CMAKE_CURRENT_BINARY_DIR}/radio_blobs)
    set(RADIO_BLOBS ${RADIO_BLOB_DIR}/fw.bin ${RADIO_BLOB_DIR}/clm.bin
                    ${RADIO_BLOB_DIR}/btfw.bin ${RADIO_BLOB_DIR}/nvram.bin)
    set(RADIO_EXTRACT ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/radio_blob/extract_blob.py)
    add_custom_command(
        OUTPUT ${RADIO_BLOBS}
        COMMAND python3 -I ${RADIO_EXTRACT} ${DSPI_RADIO_FW_DIR} ${RADIO_BLOB_DIR}
        COMMAND ${CMAKE_COMMAND} -DDIR=${RADIO_BLOB_DIR}
                -DSHA_fw=5555e0261da2610a500d68c18d895cace0152bbefbf76f4aa683ebce77e3d7eb
                -DSHA_clm=4f8441948b47d62eb7b5df952615651c7834fce2fb2257b917bc117f0ceed9ac
                -DSHA_btfw=d974384d0aa8124d30084f30d13519a3ed3b9f759f7ddd6a34ef3dcf1441bcf7
                -DSHA_nvram=36fa0ddfac5a899e2ec1fbe2f618cf319b58952bed24a26abe4f89f06c9a7664
                -P ${CMAKE_CURRENT_SOURCE_DIR}/radio/radio_blobs_check.cmake
        DEPENDS ${RADIO_EXTRACT} ${CMAKE_CURRENT_SOURCE_DIR}/radio/radio_blobs_check.cmake
                ${DSPI_RADIO_FW_DIR}/wb43439A0_7_95_49_00_combined.h
                ${DSPI_RADIO_FW_DIR}/w43439_sdio_1yn_7_95_59_combined.h
                ${DSPI_RADIO_FW_DIR}/cyw43_btfw_43439.h ${DSPI_RADIO_FW_DIR}/wifi_nvram_43439.h
        COMMENT "Extracting and checking the CYW43439 blobs"
        VERBATIM)
    set(RADIO_SOURCES radio/radio_bus.c radio/radio_sdpcm.c radio/radio_svc.c radio/radio_boot.c
                      radio/bt_ring.c radio/bt_hci.c radio/bt_ctl.c radio/wifi_join.c radio/wifi_scan.c radio/radio_store.c
                      radio/net_ip.c radio/net_tcp.c radio/net_dhcp.c radio/net_mdns.c radio/ctrl_wire.c radio/ctrl_radio.c
                      radio/radio_pio_bus.c radio/radio_port.c radio/radio_id.c radio/sbc_dec.c radio/bt_host.c radio/bt_l2cap.c
                      radio/bt_sdp.c radio/bt_avdtp.c radio/bt_avrcp.c radio/bt_play.c wireless.c bt_audio.c vendor/vc_page_radio.c
                      control_surfaces_text.c radio/bt_le.c radio/bt_gatt.c)
    # The M33 kernels link right after sbc_dec.c: the measured RAM layout, and the order the 3,256 B .data
    # budget was set on (other orders pad the 16-byte-aligned kernels differently).
    if (NOT PICO_PLATFORM STREQUAL "rp2040")
        list(FIND RADIO_SOURCES radio/sbc_dec.c SBC_AT)
        math(EXPR SBC_AT "${SBC_AT} + 1")
        list(INSERT RADIO_SOURCES ${SBC_AT} radio/sbc_dec_m33.S)
    endif()
    # TCP serves only AirPlay's RTSP, the web console and the bench port 7 echo. Removed in place: the list order is the link order.
    if (DSPI_AIRPLAY OR DSPI_WEB OR DSPI_RADIO_BENCH)
        target_compile_definitions(DSPi PRIVATE DSPI_RADIO_TCP=1)
    else()
        list(REMOVE_ITEM RADIO_SOURCES radio/net_tcp.c)
    endif()
    target_sources(DSPi PRIVATE ${RADIO_SOURCES} radio/radio_blob.S ${RADIO_BLOBS})
    if (PICO_PLATFORM STREQUAL "rp2040")
        target_sources(DSPi PRIVATE radio/sbc_dec_m0.S)
    endif()
    set_source_files_properties(radio/radio_blob.S PROPERTIES
        COMPILE_OPTIONS "-Wa,-I${RADIO_BLOB_DIR}" OBJECT_DEPENDS "${RADIO_BLOBS}")
    pico_generate_pio_header(DSPi ${CMAKE_CURRENT_SOURCE_DIR}/radio/radio_gspi.pio)
    target_compile_definitions(DSPi PRIVATE DSPI_RADIO=1)
    # AirPlay key: converted into a header in the build dir. A missing key is a configure error.
    set(DSPI_AIRPLAY_KEY "${CMAKE_CURRENT_SOURCE_DIR}/radio/airplay_key.pem" CACHE FILEPATH
        "RSA-2048 PEM the AirPlay receiver signs with (airplay_plan.md)")
    set(AIRPLAY_KEY_H "")
    if (DSPI_AIRPLAY AND NOT EXISTS "${DSPI_AIRPLAY_KEY}")
        message(FATAL_ERROR "DSPI_AIRPLAY is ON but the AirPlay key ${DSPI_AIRPLAY_KEY} (DSPI_AIRPLAY_KEY) "
                            "does not exist; supply it or configure with -DDSPI_AIRPLAY=OFF")
    endif()
    if (DSPI_AIRPLAY)
        set(AIRPLAY_GEN_DIR ${CMAKE_CURRENT_BINARY_DIR}/radio_gen)
        set(AIRPLAY_KEY_H ${AIRPLAY_GEN_DIR}/airplay_key.h)
        set(AIRPLAY_KEY_TOOL ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/airplay_key/gen_key_header.py)
        add_custom_command(
            OUTPUT ${AIRPLAY_KEY_H}
            COMMAND ${CMAKE_COMMAND} -E make_directory ${AIRPLAY_GEN_DIR}
            COMMAND python3 -I ${AIRPLAY_KEY_TOOL} ${DSPI_AIRPLAY_KEY} ${AIRPLAY_KEY_H}
            DEPENDS ${AIRPLAY_KEY_TOOL} ${DSPI_AIRPLAY_KEY}
            COMMENT "Generating the AirPlay key header"
            VERBATIM)
        target_sources(DSPi PRIVATE radio/ap_rsa.c radio/ap_sha1.c radio/ap_aes.c radio/ap_recv.c radio/ap_door.c radio/ap_play.c radio/alac_dec.c airplay.c ${AIRPLAY_KEY_H})
        # The M33 order-4 ALAC predictor, in RAM (tools/alac_test/m33_check.sh); RP2040 keeps the C pred4().
        if (NOT PICO_PLATFORM STREQUAL "rp2040")
            target_sources(DSPi PRIVATE radio/alac_dec_m33.S)
            # VBAN input rides on AirPlay: it takes over AirPlay's memory while it is the input
            # (current_architecture.md "VBAN as an input"). RP2350 only, as the AirPlay input is.
            target_sources(DSPi PRIVATE radio/vban_recv.c vban.c)
            target_compile_definitions(DSPi PRIVATE DSPI_RADIO_VBAN=1)
        endif()
        target_include_directories(DSPi PRIVATE ${AIRPLAY_GEN_DIR})
        target_compile_definitions(DSPi PRIVATE DSPI_RADIO_AIRPLAY=1 DSPI_MDNS_RAOP=1)
    else()
        message(STATUS "DSPI_AIRPLAY is OFF: no AirPlay code, key or bench in this image")
    endif()
    if (DSPI_WEB)
        set(WEB_FILES ${DSPI_WEB_DIR}/page.gz ${DSPI_WEB_DIR}/headphones.gz ${DSPI_WEB_DIR}/welcome.gz)
        foreach(f ${WEB_FILES})
            if (NOT EXISTS "${f}")
                message(FATAL_ERROR "DSPI_WEB is ON but ${f} does not exist; make it with \"npm run pack\" in "
                                    "the web console's source or configure with -DDSPI_WEB=OFF")
            endif()
        endforeach()
        target_sources(DSPi PRIVATE radio/web_srv.c radio/web_blob.S)
        # The DSPi's own network (current_architecture.md) is there to reach that page without another one.
        target_sources(DSPi PRIVATE radio/wifi_ap.c radio/net_dhcps.c)
        target_link_libraries(DSPi pico_rand)
        if (NOT DSPI_AIRPLAY)
            target_sources(DSPi PRIVATE radio/ap_sha1.c)
        endif()
        set_source_files_properties(radio/web_blob.S PROPERTIES
            COMPILE_OPTIONS "-Wa,-I${DSPI_WEB_DIR}" OBJECT_DEPENDS "${WEB_FILES}")
        target_compile_definitions(DSPi PRIVATE DSPI_RADIO_WEB=1 DSPI_RADIO_AP=1)
    endif()
    if (DSPI_RADIO_BENCH)
        target_compile_definitions(DSPi PRIVATE DSPI_RADIO_BENCH=1)
        target_sources(DSPi PRIVATE radio/bt_snoop.c radio/cc_probe.c usb_health.c sbc_bench.c)
        if (DSPI_AIRPLAY)
            target_sources(DSPi PRIVATE airplay_bench.c)
        endif()
        target_link_options(DSPi PRIVATE "LINKER:--wrap=usbd_control_xfer_cb"
                                            "LINKER:--wrap=usbd_control_set_complete_callback"
                                            "LINKER:--wrap=dcd_event_handler" "LINKER:--wrap=dcd_edpt_stall")
    endif()
else()
    message(STATUS "DSPI_RADIO is OFF: no AirPlay in this image, whatever DSPI_AIRPLAY says")
endif()

# DSPI_VBAN_PROBE (bench measurement): VBAN arrival statistics on UDP 6980, read through DIAG.VBAN_PROBE.
# Discards the audio; nothing reaches the audio path. Builds without it are byte-identical.
option(DSPI_VBAN_PROBE "Build the VBAN arrival probe (DIAG.VBAN_PROBE); needs DSPI_RADIO_BENCH" OFF)
if (DSPI_VBAN_PROBE)
    if (NOT DSPI_RADIO_BENCH)
        message(FATAL_ERROR "DSPI_VBAN_PROBE needs DSPI_RADIO_BENCH")
    endif()
    if (DSPI_AIRPLAY AND NOT PICO_PLATFORM STREQUAL "rp2040")
        message(FATAL_ERROR "DSPI_VBAN_PROBE and the VBAN input (DSPI_AIRPLAY on RP2350) both listen on UDP 6980")
    endif()
    target_sources(DSPi PRIVATE vban_probe.c)
    target_compile_definitions(DSPi PRIVATE DSPI_VBAN_PROBE=1)
    # Probe-only: never start the Bluetooth controller, to measure Wi-Fi with no coexistence partner.
    option(DSPI_VBAN_PROBE_NO_BT "VBAN probe build with the Bluetooth controller never started" OFF)
    if (DSPI_VBAN_PROBE_NO_BT)
        target_compile_definitions(DSPi PRIVATE DSPI_VBAN_PROBE_NO_BT=1)
    endif()
endif()

# DSPI_BT_PROF (bench instrumentation): core 0 time split of Bluetooth playback (radio/bt_prof.h),
# read through DIAG.BT_PROF. Builds without it are byte-identical.
option(DSPI_BT_PROF "Build the Bluetooth core 0 time profiler (DIAG.BT_PROF); needs DSPI_RADIO" OFF)
if (DSPI_BT_PROF)
    if (NOT DSPI_RADIO)
        message(FATAL_ERROR "DSPI_BT_PROF needs DSPI_RADIO")
    endif()
    target_compile_definitions(DSPi PRIVATE DSPI_BT_PROF=1)
endif()

# DSPI_SBC_PROF (bench instrumentation, RP2350): DWT cycle laps of the SBC decoder stages
# (radio/sbc_prof.h), read through DIAG.RADIO_SBC_PROF. Separate from DSPI_RADIO_BENCH so the plain
# bench keeps its timing; builds without it are byte-identical.
option(DSPI_SBC_PROF "Build the SBC decoder stage profiler (DIAG.RADIO_SBC_PROF); needs DSPI_RADIO_BENCH, RP2350" OFF)
if (DSPI_SBC_PROF)
    if (NOT DSPI_RADIO_BENCH OR PICO_PLATFORM STREQUAL "rp2040")
        message(FATAL_ERROR "DSPI_SBC_PROF needs DSPI_RADIO_BENCH on RP2350")
    endif()
    target_compile_definitions(DSPi PRIVATE DSPI_SBC_PROF=1)
endif()

# DSPI_AP_PROF (bench instrumentation, RP2350): DWT cycle laps of the AirPlay job (radio/ap_prof.h),
# read through DIAG.AP_PROF. Builds without it are byte-identical.
option(DSPI_AP_PROF "Build the AirPlay job profiler (DIAG.AP_PROF); needs DSPI_AIRPLAY, RP2350" OFF)
if (DSPI_AP_PROF)
    if (NOT DSPI_AIRPLAY OR NOT DSPI_RADIO OR PICO_PLATFORM STREQUAL "rp2040")
        message(FATAL_ERROR "DSPI_AP_PROF needs DSPI_AIRPLAY in an RP2350 radio build")
    endif()
    target_compile_definitions(DSPi PRIVATE DSPI_AP_PROF=1)
endif()

# DSPI_EQ_PROF (bench instrumentation, RP2350): DWT cycle totals around every
# dsp_cascade_block() call, read through DIAG.EQ_PROF (eq_prof.h). Release builds leave it OFF.
option(DSPI_EQ_PROF "Build the EQ cascade cycle profiler (DIAG.EQ_PROF)" OFF)
if (DSPI_EQ_PROF)
    target_compile_definitions(DSPi PRIVATE DSPI_EQ_PROF=1)
endif()

# AC-3 decoding on the S/PDIF input (RP2350 only): the ported liba52 decoder
# (ac3/) and the stream layer shared with DTS (codec_stream.c).  -ffp-contract=off
# keeps the device decode bit-exact with the host harness (tools/ac3_test).
# DSPI_AC3_RAM_HOT: 0 flash only, 1 kernels in RAM (measured choice, see the
# architecture doc), 2 kernels plus the block parser.
# DSPI_AC3_BENCH adds ac3_bench.c and DIAG.AC3_BENCH_RUN / _RESULT, timing
# both codecs; release builds leave it OFF.
set(DSPI_AC3_RAM_HOT "1" CACHE STRING "AC-3 RAM placement: 0 none, 1 kernels, 2 kernels + block parser")
# A build dir configured while this was a boolean still holds ON/OFF, which
# the preprocessor would read as 0; map those to the levels they meant.
if (DSPI_AC3_RAM_HOT STREQUAL "ON")
    set(DSPI_AC3_RAM_HOT 1)
elseif (DSPI_AC3_RAM_HOT STREQUAL "OFF")
    set(DSPI_AC3_RAM_HOT 0)
endif()
set(DSPI_AC3_OPT "-O2" CACHE STRING "Optimisation level for the AC-3 decoder sources")
option(DSPI_AC3_BENCH "Build the AC-3 and DTS decode bench (DIAG.AC3_BENCH_*)" OFF)
if (NOT PICO_PLATFORM STREQUAL "rp2040")
    set(AC3_SOURCES ac3/parse.c ac3/bitstream.c ac3/bit_allocate.c ac3/downmix.c
                    ac3/imdct.c ac3/crc.c ac3/ac3_decoder.c codec_stream.c)
    target_sources(DSPi PRIVATE ${AC3_SOURCES} codec_stream.h ac3/ac3_decoder.h)
    set_source_files_properties(${AC3_SOURCES} PROPERTIES
        COMPILE_FLAGS "${DSPI_AC3_OPT} -ffp-contract=off")
    target_compile_definitions(DSPi PRIVATE DSPI_AC3_RAM_HOT=${DSPI_AC3_RAM_HOT})
    if (DSPI_AC3_BENCH)
        target_sources(DSPi PRIVATE ac3_bench.c ac3_bench.h dts_prof.c dts_prof.h)
        set_source_files_properties(ac3_bench.c PROPERTIES COMPILE_FLAGS "${DSPI_AC3_OPT} -ffp-contract=off")
        target_compile_definitions(DSPi PRIVATE DSPI_AC3_BENCH=1)
        # The embedded frames come from the committed vector and its checksum.
        set(AC3_BENCH_VECTOR ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/ac3_test/vectors/bench_51_640k.ac3)
        set(AC3_BENCH_HEADER ${CMAKE_CURRENT_BINARY_DIR}/ac3_bench_frames.h)
        add_custom_command(
            OUTPUT ${AC3_BENCH_HEADER}
            COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/ac3_test/gen_bench_frames.py
                    ${AC3_BENCH_VECTOR} ${AC3_BENCH_HEADER}
            DEPENDS ${AC3_BENCH_VECTOR} ${AC3_BENCH_VECTOR}.sum
                    ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/ac3_test/gen_bench_frames.py
            COMMENT "Embedding AC-3 bench frames"
            VERBATIM)
        set(DTS_BENCH_VECTOR ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/dts_test/vectors/bench_51_1509k.dts)
        set(DTS_BENCH_HEADER ${CMAKE_CURRENT_BINARY_DIR}/dts_bench_frames.h)
        add_custom_command(
            OUTPUT ${DTS_BENCH_HEADER}
            COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/dts_test/gen_bench_frames.py
                    ${DTS_BENCH_VECTOR} ${DTS_BENCH_HEADER}
            DEPENDS ${DTS_BENCH_VECTOR} ${DTS_BENCH_VECTOR}.sum
                    ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/dts_test/gen_bench_frames.py
            COMMENT "Embedding DTS bench frames"
            VERBATIM)
        target_sources(DSPi PRIVATE ${AC3_BENCH_HEADER} ${DTS_BENCH_HEADER})
        target_include_directories(DSPi PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
    endif()
endif()

# DSPI_AAC_BENCH (bench instrumentation, RP2350): the AAC-LC decoder (radio/aac_dec.c) timed per stage
# on embedded Apple frames with its tables in codec_dec (bluetooth_aac_plan.md Phase 2), read through
# DIAG.AAC_BENCH*. Needs no radio. Builds without it are byte-identical.
option(DSPI_AAC_BENCH "Build the AAC decode bench (DIAG.AAC_BENCH*); RP2350" OFF)
if (DSPI_AAC_BENCH)
    if (PICO_PLATFORM STREQUAL "rp2040")
        message(FATAL_ERROR "DSPI_AAC_BENCH is RP2350 only")
    endif()
    # -Os: the decoder C runs mostly from XIP, where smaller code misses less; the hot loops are asm.
    set(DSPI_AAC_OPT "-Os" CACHE STRING "Optimisation level for the AAC decoder sources")
    set(AAC_SOURCES radio/aac_dec.c radio/aac_latm.c)
    # aac_dec_m33.S: the M33 Huffman, TNS, transform and windowing kernels (tools/aac_test/m33_check.sh).
    target_sources(DSPi PRIVATE ${AAC_SOURCES} radio/aac_dec_m33.S aac_bench.c aac_bench.h)
    set_source_files_properties(${AAC_SOURCES} aac_bench.c PROPERTIES COMPILE_FLAGS "${DSPI_AAC_OPT} -ffp-contract=off")
    target_compile_definitions(DSPi PRIVATE DSPI_AAC_BENCH=1)
endif()

# DSPI_APTX_BENCH (bench instrumentation, RP2350): radio/aptx_dec.c timed through aptx_dec_stream() in every build
# APTX_BENCH_VARS lists (aptx_bench_var.c) on embedded aptX HD and aptX vectors, plus the aptx_micro.S timing
# probes, read through DIAG.APTX_BENCH* and DIAG.APTX_MICRO. Needs no radio. Builds without it are byte-identical.
option(DSPI_APTX_BENCH "Build the aptX decode bench (DIAG.APTX_BENCH*); RP2350" OFF)
if (DSPI_APTX_BENCH)
    if (PICO_PLATFORM STREQUAL "rp2040")
        message(FATAL_ERROR "DSPI_APTX_BENCH is RP2350 only")
    endif()
    set(APTX_BENCH_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/aptx_test)
    set(APTX_BENCH_VECTORS ${APTX_BENCH_DIR}/vectors/bench_music48.aptx_hd ${APTX_BENCH_DIR}/vectors/bench_music48.aptx)
    set(APTX_BENCH_HEADER ${CMAKE_CURRENT_BINARY_DIR}/aptx_bench_frames.h)
    add_custom_command(
        OUTPUT ${APTX_BENCH_HEADER}
        COMMAND python3 -I ${APTX_BENCH_DIR}/gen_bench_frames.py ${APTX_BENCH_HEADER} ${APTX_BENCH_VECTORS}
        DEPENDS ${APTX_BENCH_VECTORS} ${APTX_BENCH_DIR}/vectors/bench_music48.aptx_hd.sum
                ${APTX_BENCH_DIR}/vectors/bench_music48.aptx.sum ${APTX_BENCH_DIR}/gen_bench_frames.py
        COMMENT "Embedding aptX bench vectors"
        VERBATIM)
    # name|kind|C flags|kernel defines: kind 0 C flash, 1 C RAM, 2 assembly from flash, 3 assembly copied to RAM, 4 assembly
    # from flash with its tables copied to RAM.
    # Kernel defines are space-separated NAME=VALUE pairs for aptx_dec_m33.S. At most 16 variants.
    if (NOT DEFINED APTX_BENCH_VARS)
        set(APTX_BENCH_VARS "cflash|0|-O2|" "cram|1|-O2|" "aflash|2|-O2|" "base|3|-O2|")
    endif()
    set(APTX_VAR_SOURCES "")
    set(APTX_ASM_SOURCES "")
    set(APTX_VAR_LIST "")
    set(v 0)
    set(alt_data 1)
    foreach(spec ${APTX_BENCH_VARS})
        string(REPLACE "|" ";" f "${spec}")
        list(GET f 0 name)
        list(GET f 1 kind)
        list(GET f 2 cflags)
        list(GET f 3 defs)
        if (kind EQUAL 1)
            set(alt_data 0)   # C RAM copies need the room the second table and state buffers would take
        endif()
        set(src ${CMAKE_CURRENT_BINARY_DIR}/aptx_bench_v${v}.c)
        file(GENERATE OUTPUT ${src} CONTENT
             "#define APTX_VAR ${v}\n#define APTX_VAR_KIND ${kind}\n#define APTX_VAR_NAME \"${name}\"\n#include \"aptx_bench_var.c\"\n")
        separate_arguments(cflags_l UNIX_COMMAND "${cflags}")
        set_source_files_properties(${src} PROPERTIES GENERATED TRUE COMPILE_OPTIONS "${cflags_l}")
        list(APPEND APTX_VAR_SOURCES ${src})
        if (kind GREATER 1)
            set(pre "")
            separate_arguments(defs_l UNIX_COMMAND "${defs}")
            foreach(d ${defs_l})
                string(REPLACE "=" " " d "${d}")
                string(APPEND pre "#define ${d}\n")
            endforeach()
            set(asm ${CMAKE_CURRENT_BINARY_DIR}/aptx_bench_m33_v${v}.S)
            file(GENERATE OUTPUT ${asm} CONTENT
                 "${pre}#define APTX_M33_NAME aptx_dec_block_m33_v${v}\n#define APTX_M33_SECTION .text.aptx_m33_v${v}\n#include \"radio/aptx_dec_m33.S\"\n")
            set_source_files_properties(${asm} PROPERTIES GENERATED TRUE)
            list(APPEND APTX_ASM_SOURCES ${asm})
        endif()
        string(APPEND APTX_VAR_LIST " X(${v})")
        math(EXPR v "${v} + 1")
    endforeach()
    file(GENERATE OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/aptx_bench_vars.h CONTENT
         "#define APTX_BENCH_VARIANTS ${v}\n#define APTX_BENCH_VAR_LIST(X)${APTX_VAR_LIST}\n#define APTX_BENCH_ALT_DATA ${alt_data}\n")
    target_sources(DSPi PRIVATE aptx_bench.c aptx_bench.h aptx_micro.S ${APTX_VAR_SOURCES} ${APTX_ASM_SOURCES}
                   ${APTX_BENCH_HEADER})
    target_compile_definitions(DSPi PRIVATE DSPI_APTX_BENCH=1)
    target_include_directories(DSPi PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
endif()

# DSPI_BT_AAC: AAC-LC as a second Bluetooth codec (current_architecture.md "Bluetooth AAC stream").
# Default ON for RP2350 radio builds since 2026-12-15, OFF elsewhere; OFF gives an SBC-only image.
if (DSPI_RADIO AND NOT PICO_PLATFORM STREQUAL "rp2040")
    set(DSPI_BT_AAC_DEFAULT ON)
else()
    set(DSPI_BT_AAC_DEFAULT OFF)
endif()
option(DSPI_BT_AAC "Build the Bluetooth AAC sink endpoint and playout; RP2350 radio builds" ${DSPI_BT_AAC_DEFAULT})
if (DSPI_BT_AAC)
    if (PICO_PLATFORM STREQUAL "rp2040" OR NOT DSPI_RADIO)
        message(FATAL_ERROR "DSPI_BT_AAC needs DSPI_RADIO on RP2350")
    endif()
    if (NOT DSPI_AAC_BENCH)
        set(DSPI_AAC_OPT "-Os" CACHE STRING "Optimisation level for the AAC decoder sources")
        target_sources(DSPi PRIVATE radio/aac_dec.c radio/aac_latm.c radio/aac_dec_m33.S)
        set_source_files_properties(radio/aac_dec.c radio/aac_latm.c PROPERTIES COMPILE_FLAGS "${DSPI_AAC_OPT} -ffp-contract=off")
    endif()
    # The SBC and AAC RAM code as overlays on the arena's tail (current_architecture.md "Codec code overlays").
    target_sources(DSPi PRIVATE radio/codec_ovl.c)
    target_compile_definitions(DSPi PRIVATE DSPI_BT_AAC=1 DSPI_CODEC_OVL=1)
endif()
# DSPI_BT_APTX: aptX HD as a third Bluetooth codec (current_architecture.md "Bluetooth aptX HD stream"). Default
# ON wherever DSPI_BT_AAC is, whose span layout and codec_dec owner it shares; OFF gives the AAC-only image.
option(DSPI_BT_APTX "Build the Bluetooth aptX HD sink endpoint and playout; RP2350 radio builds" ${DSPI_BT_AAC})
if (DSPI_BT_APTX)
    if (NOT DSPI_BT_AAC)
        message(FATAL_ERROR "DSPI_BT_APTX needs DSPI_BT_AAC")
    endif()
    # The kernel and the hot pull and step link in flash: each stream copies them to the arena's tail.
    target_sources(DSPi PRIVATE radio/aptx_dec.c radio/aptx_dec_m33.S radio/bt_aptx_m33.S)
    set_source_files_properties(radio/aptx_dec.c PROPERTIES COMPILE_OPTIONS "-O2")
    set_source_files_properties(radio/aptx_dec_m33.S PROPERTIES COMPILE_DEFINITIONS "APTX_M33_SECTION=.text.aptx_m33")
    target_compile_definitions(DSPi PRIVATE DSPI_BT_APTX=1)
    if (DSPI_RADIO_BENCH)   # DIAG.BT_APTX_INJECT's vectors: aptX HD, then plain aptX
        set(APTX_INJ_VECTOR ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/aptx_test/vectors/bench_music48.aptx_hd
                            ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/aptx_test/vectors/bench_music48.aptx)
        set(APTX_INJ_HEADER ${CMAKE_CURRENT_BINARY_DIR}/aptx_inj_frames.h)
        add_custom_command(
            OUTPUT ${APTX_INJ_HEADER}
            COMMAND python3 -I ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/aptx_test/gen_bench_frames.py ${APTX_INJ_HEADER} ${APTX_INJ_VECTOR}
            DEPENDS ${APTX_INJ_VECTOR} ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/aptx_test/vectors/bench_music48.aptx_hd.sum
                    ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/aptx_test/vectors/bench_music48.aptx.sum
                    ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/aptx_test/gen_bench_frames.py
            COMMENT "Embedding the aptX injector vectors"
            VERBATIM)
        target_sources(DSPi PRIVATE ${APTX_INJ_HEADER})
        target_include_directories(DSPi PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
    endif()
endif()
# codec_dec's owner tag (codec_owner.h): any build where AAC or the AirPlay ring may borrow the AC-3 and DTS state.
if (DSPI_AAC_BENCH OR DSPI_BT_AAC OR (DSPI_AIRPLAY AND DSPI_RADIO AND NOT PICO_PLATFORM STREQUAL "rp2040"))
    target_compile_definitions(DSPi PRIVATE DSPI_CODEC_OWNER=1)
endif()
# Embedded Apple frames in the iPhone's LATM form: the decode bench, and the AAC mode of the Bluetooth
# injector (DIAG.BT_AAC_INJECT). The 256 kbit/s VBR vector is vector 0; each .sum is aac_test --bench-sum.
if (DSPI_AAC_BENCH OR (DSPI_BT_AAC AND DSPI_RADIO_BENCH))
    set(AAC_BENCH_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/aac_test)
    set(AAC_BENCH_VECTORS ${AAC_BENCH_DIR}/vectors/bench_a44_st_256cvbr.aac ${AAC_BENCH_DIR}/vectors/bench_a44_st_256cbr.aac)
    set(AAC_BENCH_HEADER ${CMAKE_CURRENT_BINARY_DIR}/aac_bench_frames.h)
    add_custom_command(
        OUTPUT ${AAC_BENCH_HEADER}
        COMMAND python3 -I ${AAC_BENCH_DIR}/gen_bench_frames.py ${AAC_BENCH_HEADER} ${AAC_BENCH_VECTORS}
        DEPENDS ${AAC_BENCH_VECTORS} ${AAC_BENCH_DIR}/vectors/bench_a44_st_256cvbr.aac.sum
                ${AAC_BENCH_DIR}/vectors/bench_a44_st_256cbr.aac.sum ${AAC_BENCH_DIR}/gen_bench_frames.py
        COMMENT "Embedding AAC bench frames"
        VERBATIM)
    target_sources(DSPi PRIVATE ${AAC_BENCH_HEADER})
    target_include_directories(DSPi PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
endif()

# DTS core decoding (RP2350 only): the ported libdca decoder (dts/), same
# flags as the AC-3 decoder so the device matches tools/dts_test bit for bit.
# DSPI_DTS_RAM_HOT: 0 flash only, 1 kernels in RAM (bit reader, Huffman,
# subband unpack, QMF and LFE synthesis), 2 also the header parsers.
set(DSPI_DTS_RAM_HOT "1" CACHE STRING "DTS RAM placement: 0 none, 1 kernels, 2 kernels + header parsers")
if (NOT PICO_PLATFORM STREQUAL "rp2040")
    set(DTS_SOURCES dts/parse.c dts/bitstream.c dts/qmf.c dts/dts_decoder.c)
    target_sources(DSPi PRIVATE ${DTS_SOURCES} dts/dts_decoder.h)
    set_source_files_properties(${DTS_SOURCES} PROPERTIES
        COMPILE_FLAGS "${DSPI_AC3_OPT} -ffp-contract=off")
    target_compile_definitions(DSPi PRIVATE DSPI_DTS_RAM_HOT=${DSPI_DTS_RAM_HOT})
endif()

if (PICO_PLATFORM STREQUAL "rp2040")
    # RP2040: SPDIF RX on PIO1 SM2 (SM0 and SM1 free; MCK runs on
    # CLK_GPOUT). I2S RX reuses the same SM when SPDIF RX is inactive.
    target_compile_definitions(DSPi PRIVATE PICO_SPDIF_RX_PIO=1)
    # Hardware divider aeabi shims used by the fixed-point audio path; RP2350 uses native SDIV/UDIV.
    target_compile_definitions(DSPi PRIVATE PICO_DIVIDER_IN_RAM=1)
    # 64-bit mul and clz shims (feedback math, float internals); native on RP2350.
    target_compile_definitions(DSPi PRIVATE PICO_INT64_OPS_IN_RAM=1 PICO_BITS_IN_RAM=1)
else()
    # RP2350: SPDIF RX on PIO2 (dedicated block, proven working).
    # I2S RX reuses the same SM when SPDIF RX is inactive.
    target_compile_definitions(DSPi PRIVATE PICO_SPDIF_RX_PIO=2)
    # Float bass kernel: same FP-contraction rule as dsp_pipeline.c (8 VFMAs -> 0,
    # unmeasured). RP2040's fixed-point build keeps -O2; -O3 only added 1.6 KB of RAM code.
    set_source_files_properties(rta_bass.c PROPERTIES COMPILE_FLAGS "-O3 -ffp-contract=off")
    # Float FFT kernel: same rule (butterflies and window are short multiply-add chains).
    set_source_files_properties(rta_fft.c PROPERTIES COMPILE_FLAGS "-O3 -ffp-contract=off")
    # Matrix kernel: own TU so editing it cannot reschedule process_input_block().
    set_source_files_properties(matrix_mix.c PROPERTIES COMPILE_FLAGS "-O3 -ffp-contract=off")
    # Loudness and psybass hold the out-of-line SVF kernels both cores call; same FP-contraction rule.
    set_source_files_properties(loudness.c psybass.c PROPERTIES COMPILE_FLAGS "-O3 -ffp-contract=off")
endif()
# PICO_FLASH_SPI_CLKDIV=6 is set at the top-level CMakeLists so it reaches
# the boot2 build (target-level defines don't propagate to it).

# XIP execution: cold code runs from flash through the XIP cache; hot
# audio/USB code stays in RAM via .time_critical / __not_in_flash_func
# attributes and the RAM code pull list in the custom scripts below.
# scripts/check_ram_placement.py enforces the hot-symbol placement.
pico_set_binary_type(DSPi default)

if (PICO_PLATFORM STREQUAL "rp2040")
    pico_set_linker_script(DSPi ${CMAKE_CURRENT_SOURCE_DIR}/memmap_dspi_rp2040_xip.ld)
else()
    pico_set_linker_script(DSPi ${CMAKE_CURRENT_SOURCE_DIR}/memmap_dspi_rp2350_xip.ld)
endif()

pico_generate_pio_header(DSPi ${CMAKE_CURRENT_SOURCE_DIR}/i2s_input.pio)
pico_generate_pio_header(DSPi ${CMAKE_CURRENT_SOURCE_DIR}/adat_input.pio)

target_include_directories(DSPi PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/vendor
    ${CMAKE_CURRENT_BINARY_DIR}/generated
)

# Git build stamp, regenerated on EVERY build so the header tracks the
# checkout rather than the last configure. The script writes only on change,
# so dependents recompile only when the hash, dirty state, or date moved.
set(BUILD_INFO_HEADER ${CMAKE_CURRENT_BINARY_DIR}/generated/build_info.h)
add_custom_target(dspi_build_info
    COMMAND ${CMAKE_COMMAND}
        -DREPO_DIR=${CMAKE_CURRENT_SOURCE_DIR}
        -DOUT_FILE=${BUILD_INFO_HEADER}
        -P ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/gen_build_info.cmake
    BYPRODUCTS ${BUILD_INFO_HEADER}
    COMMENT "Stamping git build info"
    VERBATIM)
add_dependencies(DSPi dspi_build_info)

target_compile_definitions(DSPi PRIVATE
    AUDIO_FREQ_MAX=48000

    # S/PDIF output configuration (pins defined in config.h).  The output
    # rings use no DMA IRQ.
    PICO_AUDIO_SPDIF_PIO=0

    # S/PDIF RX: the only DMA IRQ user (spdif_input_init sets its priority).
    PICO_SPDIF_RX_DMA_IRQ=1

    # RAM-places the TinyUSB rp2040-port IRQ path; both platforms use this USB port.
    PICO_RP2040_USB_FAST_IRQ=1
    # SDK float shims go to .time_critical; used per block by the feedback servo and leveller.
    PICO_FLOAT_IN_RAM=1
    # Double shims stay in flash: no RAM code may call a double routine or powf
    # (powf computes in double). Per-block code uses expf with precomputed logs.
    PICO_DOUBLE_IN_RAM=0
    # RP2040 mem_ops ROM shims (memset/memcpy wraps) go to RAM; called from core 1
    # and per-block paths. No effect on RP2350 (compiler mem ops; see linker script).
    PICO_MEM_IN_RAM=1
    # No allocator is linked (no malloc or _sbrk in the image), so crt0 reserves no
    # .heap. Anything that starts calling malloc must restore a reservation here.
    PICO_HEAP_SIZE=0
)

target_link_libraries(DSPi
    pico_stdlib
    pico_multicore
    pico_unique_id
    hardware_pwm
    hardware_flash
    hardware_adc
    hardware_i2c
    pico_i2c_slave
    pico_audio_spdif_multi
    pico_audio_i2s_multi
    pico_audio_pwm_multi
    pico_spdif_rx
    tinyusb_device
)

# Debug UART removed; GPIO 16/17 are freed for the UART control interface.
pico_enable_stdio_uart(DSPi 0)

pico_add_extra_outputs(DSPi)

# DSPI_DEBUG_PRINTF: no stdio driver is linked, so printf/puts are compiled out
# (dspi_no_printf.h) and panic() halts on a breakpoint without formatting.
# snprintf() users take no float conversions, so pico_printf drops that code.
option(DSPI_DEBUG_PRINTF "Keep printf/puts diagnostics (only useful with a stdio driver)" OFF)
if (NOT DSPI_DEBUG_PRINTF)
    get_target_property(_dspi_c_sources DSPi SOURCES)
    list(FILTER _dspi_c_sources INCLUDE REGEX "\\.c$")
    file(GLOB _dspi_extras_c_sources
        ${CMAKE_CURRENT_SOURCE_DIR}/../pico-extras/src/rp2_common/pico_audio_i2s_multi/*.c
        ${CMAKE_CURRENT_SOURCE_DIR}/../pico-extras/src/rp2_common/pico_audio_spdif_multi/*.c
        ${CMAKE_CURRENT_SOURCE_DIR}/../pico-extras/src/rp2_common/pico_spdif_rx/*.c)
    set_property(SOURCE ${_dspi_c_sources} ${_dspi_extras_c_sources} APPEND PROPERTY
        COMPILE_OPTIONS -include ${CMAKE_CURRENT_SOURCE_DIR}/dspi_no_printf.h)
    target_compile_definitions(DSPi PRIVATE
        PICO_PANIC_FUNCTION=
        PICO_PRINTF_SUPPORT_FLOAT=0
        PICO_PRINTF_SUPPORT_EXPONENTIAL=0)
endif()
