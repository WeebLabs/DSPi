/* DSPi RP2350 XIP linker script.
   Derived from pico-sdk 2.2.0 src/rp2_common/pico_crt0/rp2350/memmap_default.ld
   (binary type "default": code executes from flash via the XIP cache).
   Local edits, kept minimal for future SDK-upgrade diffs:
     1. Flash .text EXCLUDE_FILE extended with the hot objects listed below.
     2. Flash .rodata EXCLUDE_FILE extended the same way.
     3. .data gains an explicit RAM code pull list for those objects, bracketed
        by __ram_code_pull_start__/__end__ with a size ASSERT (rename guard).
   Hot RAM residency is otherwise driven by source attributes:
   .time_critical (DSP_TIME_CRITICAL, __time_critical_func) and
   __not_in_flash_func sections land in .data below, exactly as in the SDK
   script.  See scripts/check_ram_placement.py for the enforced symbol list.

   Based on GCC ARM embedded samples.
   Defines the following symbols for use by code:
    __exidx_start
    __exidx_end
    __etext
    __data_start__
    __preinit_array_start
    __preinit_array_end
    __init_array_start
    __init_array_end
    __fini_array_start
    __fini_array_end
    __data_end__
    __bss_start__
    __bss_end__
    __end__
    end
    __HeapLimit
    __StackLimit
    __StackTop
    __stack (== StackTop)
*/

MEMORY
{
    INCLUDE "pico_flash_region.ld"
    RAM(rwx) : ORIGIN =  0x20000000, LENGTH = 512k
    SCRATCH_X(rwx) : ORIGIN = 0x20080000, LENGTH = 4k
    SCRATCH_Y(rwx) : ORIGIN = 0x20081000, LENGTH = 4k
}

ENTRY(_entry_point)

SECTIONS
{
    .flash_begin : {
        __flash_binary_start = .;
    } > FLASH

    /* The bootrom will enter the image at the point indicated in your
       IMAGE_DEF, which is usually the reset handler of your vector table.

       The debugger will use the ELF entry point, which is the _entry_point
       symbol, and in our case is *different from the bootrom's entry point.*
       This is used to go back through the bootrom on debugger launches only,
       to perform the same initial flash setup that would be performed on a
       cold boot.
    */

    .text : {
        __logical_binary_start = .;
        KEEP (*(.vectors))
        KEEP (*(.binary_info_header))
        __binary_info_header_end = .;
        KEEP (*(.embedded_block))
        __embedded_block_end = .;
        KEEP (*(.reset))
        /* TODO revisit this now memset/memcpy/float in ROM */
        /* bit of a hack right now to exclude all floating point and time critical (e.g. memset, memcpy) code from
         * FLASH ... we will include any thing excluded here in .data below by default */
        *(.init)
        *libgcc.a:cmse_nonsecure_call.o
        /* DSPi: cold carve-out from the RAM pull list (first matching rule wins).
           Only flash callers may reach these: calling one from RAM code (ISR,
           audio path, flash window) needs it removed here. An unmatched name
           after an SDK update stays in RAM. See "Memory Layout". */
        *tinyusb/src/device/usbd.c.o(.text.tud_rhport_init .text.usbd_edpt_open
            .text.usbd_edpt_iso_alloc .text.usbd_edpt_iso_activate
            .text.usbd_sof_enable .text.usbd_edpt_stall .text.usbd_edpt_clear_stall
            .text.usbd_edpt_busy .text.usbd_edpt_close)
        *tinyusb/src/portable/raspberrypi/rp2040/dcd_rp2040.c.o(.text.dcd_init
            .text.hw_endpoint_init .text.dcd_edpt_open .text.dcd_edpt_iso_alloc
            .text.dcd_edpt_iso_activate .text.dcd_int_enable)
        *tinyusb/src/portable/raspberrypi/rp2040/rp2040_usb.c.o(.text.rp2040_usb_init)
        *tinyusb/src/tusb.c.o(.text.tu_edpt_validate)
        *pico_time/time.c.o(.text.runtime_init_default_alarm_pool)
        *hardware_timer/timer.c.o(.text.busy_wait_ms .text.busy_wait_us
            .text.timer_hardware_alarm_claim .text.hardware_alarm_claim_unused)
        *hardware_clocks/clocks.c.o(.text.clock_configure_internal
            .text.clock_configure_undivided .text.clock_configure_int_divider
            .text.check_sys_clock_hz .text.set_sys_clock_pll
            .text.clock_gpio_init_int_frac16)
        *pico_spdif_rx/spdif_rx.c.o(.text.spdif_rx_*_program_get_default_config
            .text.spdif_rx_start .text.spdif_rx_end
            .text.spdif_rx_set_callback_on_stable
            .text.spdif_rx_set_callback_on_lost_stable
            .text.spdif_rx_get_c_bits .text.spdif_rx_get_parity_err_count)
        /* Math helpers with no RAM caller (setup and coefficient math only).
           RP2040 ROM-table shims are reached through tables a call scan cannot
           see, so they are deliberately not listed. */
        *pico_double/double_conv_m33.S.o(.time_critical.__wrap_conv_tod
            .time_critical.__wrap_conv_dtoui64)
        *pico_float/float_sci_m33_vfp.S.o(.time_critical.__wrap_tanf)
        *pico_float/float_math.c.o(.text.__wrap_exp2f .text.__wrap_log2f
            .text.__wrap_expm1f .text.__wrap_ceilf)
        /* powf computes in double; nothing in RAM may call it. */
        *pico_float/float_math.c.o(.text.__wrap_powf .text.fpow_0 .text.fpow_int2)
        *libgcc.a:_arm_addsubdf3.o(.text)
        *libm.a:*sf_lrint.o(.text.lrintf)
        *libm.a:*sf_lround.o(.text.lroundf)
        *libgcc.a:_popcountsi2.o(.text.__popcountsi2)
        /* DSPi: also exclude the hot USB/audio-support objects (RAM code pull
           list in .data below): TinyUSB device core + tusb.c helpers run per
           ISO transfer and inside the USB ISR, tusb_fifo backs the OSAL event
           queue, float_math hosts the leveller's per-block log10f
           wrapper, and the alarm pool (pico_time/pheap/hardware_timer) is
           cancelled and re-armed from the SPDIF RX DMA ISR on every block.
           spdif_rx FIFO accessors and clocks (clock_get_hz, read by the
           ADAT poll) are steady-state hot as well.
           Paths are anchored so unrelated same-named objects cannot match.
           The extra newlib patterns cover Arm GNU toolchains that link
           libg.a with libc_a-*.o member names; the SDK pattern misses them
           and mem* would silently land in flash. */
        /* DSPi: AirPlay hot flash run (AP_HOT_FLASH in radio/radio_ram.h), contiguous and in key
           order. Matches nothing in images without AirPlay. See "AirPlay hot flash run". */
        *(SORT_BY_NAME(.text.ap_hot.*))
        *(EXCLUDE_FILE(*libgcc.a: *libc.a:*lib_a-mem*.o *libm.a:
            *libg.a:*lib_a-mem*.o *libc.a:*libc_a-mem*.o *libg.a:*libc_a-mem*.o
            *tinyusb/src/device/usbd.c.o *tinyusb/src/device/usbd_control.c.o
            *tinyusb/src/portable/raspberrypi/rp2040/dcd_rp2040.c.o
            *tinyusb/src/portable/raspberrypi/rp2040/rp2040_usb.c.o
            *tinyusb/src/common/tusb_fifo.c.o *tinyusb/src/tusb.c.o
            *pico_float/float_math.c.o *pico_time/time.c.o
            *pico_util/pheap.c.o *hardware_timer/timer.c.o
            *hardware_clocks/clocks.c.o
            *pico_spdif_rx/spdif_rx.c.o) .text*)
        *(.fini)
        /* Pull all c'tors into .text */
        *crtbegin.o(.ctors)
        *crtbegin?.o(.ctors)
        *(EXCLUDE_FILE(*crtend?.o *crtend.o) .ctors)
        *(SORT(.ctors.*))
        *(.ctors)
        /* Followed by destructors */
        *crtbegin.o(.dtors)
        *crtbegin?.o(.dtors)
        *(EXCLUDE_FILE(*crtend?.o *crtend.o) .dtors)
        *(SORT(.dtors.*))
        *(.dtors)

        . = ALIGN(4);
        /* preinit data */
        PROVIDE_HIDDEN (__preinit_array_start = .);
        KEEP(*(SORT(.preinit_array.*)))
        KEEP(*(.preinit_array))
        PROVIDE_HIDDEN (__preinit_array_end = .);

        . = ALIGN(4);
        /* init data */
        PROVIDE_HIDDEN (__init_array_start = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array))
        PROVIDE_HIDDEN (__init_array_end = .);

        . = ALIGN(4);
        /* finit data */
        PROVIDE_HIDDEN (__fini_array_start = .);
        *(SORT(.fini_array.*))
        *(.fini_array)
        PROVIDE_HIDDEN (__fini_array_end = .);

        *(.eh_frame*)
        . = ALIGN(4);
    } > FLASH

    /* Note the boot2 section is optional, and should be discarded if there is
       no reference to it *inside* the binary, as it is not called by the
       bootrom. (The bootrom performs a simple best-effort XIP setup and
       leaves it to the binary to do anything more sophisticated.) However
       there is still a size limit of 256 bytes, to ensure the boot2 can be
       stored in boot RAM.

       Really this is a "XIP setup function" -- the name boot2 is historic and
       refers to its dual-purpose on RP2040, where it also handled vectoring
       from the bootrom into the user image.
    */

    .boot2 : {
        __boot2_start__ = .;
        *(.boot2)
        __boot2_end__ = .;
    } > FLASH

    ASSERT(__boot2_end__ - __boot2_start__ <= 256,
        "ERROR: Pico second stage bootloader must be no more than 256 bytes in size")

    .rodata : {
        /* DSPi: rodata of the cold carve-out above. The spdif_rx PIO programs
           are read only by pio_add_program, which is in flash. */
        *hardware_timer/timer.c.o(.rodata.timer_hardware_alarm_claim*
            .rodata.hardware_alarm_claim_unused* .rodata.timer_hardware_alarm_claim_unused*)
        *pico_spdif_rx/spdif_rx.c.o(.rodata.spdif_rx_*_program_instructions
            .rodata.spdif_rx_*_program)
        *libm.a:*sf_lrint.o(.rodata.TWO23)
        /* DSPi: same exclusions as .text above, plus spdif_rx rodata (the
           sample-rate tables are read per block inside the RX DMA ISR). */
        *(EXCLUDE_FILE(*libgcc.a: *libc.a:*lib_a-mem*.o *libm.a:
            *libg.a:*lib_a-mem*.o *libc.a:*libc_a-mem*.o *libg.a:*libc_a-mem*.o
            *tinyusb/src/device/usbd.c.o *tinyusb/src/device/usbd_control.c.o
            *tinyusb/src/portable/raspberrypi/rp2040/dcd_rp2040.c.o
            *tinyusb/src/portable/raspberrypi/rp2040/rp2040_usb.c.o
            *tinyusb/src/common/tusb_fifo.c.o *tinyusb/src/tusb.c.o
            *pico_float/float_math.c.o *pico_time/time.c.o
            *pico_util/pheap.c.o *hardware_timer/timer.c.o
            *hardware_clocks/clocks.c.o
            *pico_spdif_rx/spdif_rx.c.o) .rodata*)
        *(.srodata*)
        . = ALIGN(4);
        *(SORT_BY_ALIGNMENT(SORT_BY_NAME(.flashdata*)))
        . = ALIGN(4);
    } > FLASH

    .ARM.extab :
    {
        *(.ARM.extab* .gnu.linkonce.armextab.*)
    } > FLASH

    __exidx_start = .;
    .ARM.exidx :
    {
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
    } > FLASH
    __exidx_end = .;

    /* Machine inspectable binary information */
    . = ALIGN(4);
    __binary_info_start = .;
    .binary_info :
    {
        KEEP(*(.binary_info.keep.*))
        *(.binary_info.*)
    } > FLASH
    __binary_info_end = .;
    . = ALIGN(4);

    /* DSPi: DMA rings that need size alignment (.bss.aligned.*) go first in RAM,
       where they cost no padding; in .bss they aligned the whole section and
       wasted 0..8 KB after .data. NOLOAD and outside crt0's .bss clear:
       audio_input.c zeroes it from a constructor. */
    .bss_aligned (NOLOAD) : {
        __bss_aligned_start__ = .;
        /* DSPi: the capture arena, then codec_dec just behind it where the codec code overlays (end of
           SECTIONS) run on from the arena's tail into it, at 0x30 mod 256 as its decoders were measured. */
        KEEP(*(.bss.aligned.input_capture_arena))
        __codec_ovl_tail_end__ = .;
        . = DEFINED(codec_ovl_fetch) ? ALIGN(256) + 0x30 : .;
        __codec_ovl_host__ = .;
        KEEP(*(.bss.codec_ovl_host))
        __codec_ovl_host_end__ = .;
        KEEP(*(.bss.codec_ovl_state))   /* in the padding before the next aligned buffer */
        KEEP(*(SORT_BY_ALIGNMENT(.bss.aligned.*)))
        . = ALIGN(4);
        __bss_aligned_end__ = .;
    } > RAM

    .ram_vector_table (NOLOAD): {
        *(.ram_vector_table)
    } > RAM

    .uninitialized_data (NOLOAD): {
        . = ALIGN(4);
        *(.uninitialized_data*)
    } > RAM

    .data : {
        __data_start__ = .;
        *(vtable)

        *(.time_critical*)

        /* DSPi: RAM code pull list, mirrors the flash EXCLUDE_FILE entries.
           These objects run in the USB ISR / per audio block and must not
           take XIP cache misses.  The bracket symbols exist so the rename
           guard ASSERT below can measure the region. */
        __ram_code_pull_start__ = .;
        *tinyusb/src/device/usbd.c.o(.text* .rodata*)
        *tinyusb/src/device/usbd_control.c.o(.text* .rodata*)
        *tinyusb/src/portable/raspberrypi/rp2040/dcd_rp2040.c.o(.text* .rodata*)
        *tinyusb/src/portable/raspberrypi/rp2040/rp2040_usb.c.o(.text* .rodata*)
        *tinyusb/src/common/tusb_fifo.c.o(.text* .rodata*)
        *tinyusb/src/tusb.c.o(.text* .rodata*)
        *pico_float/float_math.c.o(.text* .rodata*)
        *pico_time/time.c.o(.text* .rodata*)
        *pico_util/pheap.c.o(.text* .rodata*)
        *hardware_timer/timer.c.o(.text* .rodata*)
        *hardware_clocks/clocks.c.o(.text* .rodata*)
        *pico_spdif_rx/spdif_rx.c.o(.text* .rodata*)
        __ram_code_pull_end__ = .;

        /* remaining .text and .rodata; i.e. stuff we exclude above because we want it in RAM */
        *(.text*)
        . = ALIGN(4);
        *(.rodata*)
        . = ALIGN(4);

        *(.data*)
        *(.sdata*)

        . = ALIGN(4);
        *(.after_data.*)
        . = ALIGN(4);
        /* preinit data */
        PROVIDE_HIDDEN (__mutex_array_start = .);
        KEEP(*(SORT(.mutex_array.*)))
        KEEP(*(.mutex_array))
        PROVIDE_HIDDEN (__mutex_array_end = .);

        *(.jcr)
        . = ALIGN(4);
    } > RAM AT> FLASH

    /* An unmatched object wildcard is silent; if a listed file is renamed on
       an SDK or TinyUSB update, its code moves to flash and the USB ISR path
       starts taking XIP misses unnoticed.  Coarse tripwire only (the region
       holds ~5 KB; the hottest parts of these objects land in .time_critical
       above); per-symbol enforcement is scripts/check_ram_placement.py. */
    ASSERT(__ram_code_pull_end__ - __ram_code_pull_start__ > 3K,
        "DSPi: RAM code pull list lost objects (renamed file after SDK/TinyUSB update?); update memmap_dspi_rp2350_xip.ld")

    .tdata : {
        . = ALIGN(4);
		*(.tdata .tdata.* .gnu.linkonce.td.*)
        /* All data end */
        __tdata_end = .;
    } > RAM AT> FLASH
    PROVIDE(__data_end__ = .);

    /* __etext is (for backwards compatibility) the name of the .data init source pointer (...) */
    __etext = LOADADDR(.data);

    .tbss (NOLOAD) : {
        . = ALIGN(4);
        __bss_start__ = .;
        __tls_base = .;
        *(.tbss .tbss.* .gnu.linkonce.tb.*)
        *(.tcommon)

        __tls_end = .;
    } > RAM

    .bss (NOLOAD) : {
        . = ALIGN(4);
        __tbss_end = .;

        *(SORT_BY_ALIGNMENT(SORT_BY_NAME(.bss*)))
        *(COMMON)
        PROVIDE(__global_pointer$ = . + 2K);
        *(.sbss*)
        . = ALIGN(4);
        __bss_end__ = .;
    } > RAM

    .heap (NOLOAD):
    {
        __end__ = .;
        end = __end__;
        KEEP(*(.heap*))
    } > RAM
    /* Output slot rings (usb_audio.c slot_ring_store) at the top of RAM: DMA ring
       wrap needs ring-size alignment, which costs no padding here. NOLOAD and not
       zeroed by crt0; every slot setup stamps its whole ring. */
    SLOT_RINGS_BYTES = 0x4000;
    .slot_rings (ORIGIN(RAM) + LENGTH(RAM) - SLOT_RINGS_BYTES) (NOLOAD) :
    {
        KEEP(*(.slot_rings))
    } > RAM
    ASSERT(SIZEOF(.slot_rings) == SLOT_RINGS_BYTES, "slot_ring_store size must match SLOT_RINGS_BYTES")

    /* historically on GCC sbrk was growing past __HeapLimit to __StackLimit, however
       to be more compatible, we now set __HeapLimit explicitly to where the end of the heap is */
    __HeapLimit = ADDR(.slot_rings);

    /* Start and end symbols must be word-aligned */
    .scratch_x : {
        __scratch_x_start__ = .;
        *(.scratch_x.*)
        . = ALIGN(4);
        __scratch_x_end__ = .;
    } > SCRATCH_X AT > FLASH
    __scratch_x_source__ = LOADADDR(.scratch_x);

    .scratch_y : {
        __scratch_y_start__ = .;
        *(.scratch_y.*)
        . = ALIGN(4);
        __scratch_y_end__ = .;
    } > SCRATCH_Y AT > FLASH
    __scratch_y_source__ = LOADADDR(.scratch_y);

    /* DSPi: codec code overlays (DSPI_CODEC_OVL, radio/codec_ovl.c). Both link at the capture arena's
       last 4960 B (codec_ovl.h CODEC_OVL_TAIL), AAC running on into codec_dec up to its tables at
       2080 (CODEC_OVL_AAC_TAB), and load from flash while their stream plays. Empty in other builds.
       See current_architecture.md "Codec code overlays". */
    .ovl_sbc (__codec_ovl_tail_end__ - 4960) : {
        __ovl_sbc_start__ = .;
        *(.ovl_sbc.*)
        . = ALIGN(4);
        __ovl_sbc_end__ = .;
    } AT> FLASH
    __ovl_sbc_lma__ = LOADADDR(.ovl_sbc);
    .ovl_aac (__codec_ovl_tail_end__ - 4960) : {
        __ovl_aac_start__ = .;
        *(.ovl_aac.*)
        . = ALIGN(4);
        __ovl_aac_end__ = .;
    } AT> FLASH
    __ovl_aac_lma__ = LOADADDR(.ovl_aac);
    ASSERT(__ovl_sbc_end__ - __ovl_sbc_start__ <= 4960, "DSPi: SBC code overlay outgrew the arena's tail")
    ASSERT(__ovl_aac_end__ - __ovl_aac_start__ <= 4960 ||
           __ovl_aac_end__ <= __codec_ovl_host__ + 2080 && __codec_ovl_host_end__ >= __codec_ovl_host__ + 2080,
        "DSPi: AAC code overlay outgrew the arena's tail and codec_dec's head")
    /* Two sections at one VMA turn off ld's VMA overlap check for the whole image, so guard the rings here. */
    ASSERT(__end__ <= ADDR(.slot_rings), "DSPi: .bss runs into the slot rings")

    /* .stack*_dummy section doesn't contains any symbols. It is only
     * used for linker to calculate size of stack sections, and assign
     * values to stack symbols later
     *
     * stack1 section may be empty/missing if platform_launch_core1 is not used */

    /* by default we put core 0 stack at the end of scratch Y, so that if core 1
     * stack is not used then all of SCRATCH_X is free.
     */
    .stack1_dummy (NOLOAD):
    {
        *(.stack1*)
    } > SCRATCH_X
    .stack_dummy (NOLOAD):
    {
        KEEP(*(.stack*))
    } > SCRATCH_Y

    .flash_end : {
        KEEP(*(.embedded_end_block*))
        PROVIDE(__flash_binary_end = .);
    } > FLASH =0xaa

    /* stack limit is poorly named, but historically is maximum heap ptr: the SDK's
       _sbrk and pico_malloc bound the heap by THIS symbol, not __HeapLimit, so it
       must stop below the slot rings or malloc could grow into live DMA rings. */
    __StackLimit = ADDR(.slot_rings);
    __StackOneTop = ORIGIN(SCRATCH_X) + LENGTH(SCRATCH_X);
    __StackTop = ORIGIN(SCRATCH_Y) + LENGTH(SCRATCH_Y);
    __StackOneBottom = __StackOneTop - SIZEOF(.stack1_dummy);
    __StackBottom = __StackTop - SIZEOF(.stack_dummy);
    PROVIDE(__stack = __StackTop);

    /* picolibc and LLVM */
    PROVIDE (__heap_start = __end__);
    PROVIDE (__heap_end = __HeapLimit);
    PROVIDE( __tls_align = MAX(ALIGNOF(.tdata), ALIGNOF(.tbss)) );
    PROVIDE( __tls_size_align = (__tls_size + __tls_align - 1) & ~(__tls_align - 1));
    PROVIDE( __arm32_tls_tcb_offset = MAX(8, __tls_align) );

    /* llvm-libc */
    PROVIDE (_end = __end__);
    PROVIDE (__llvm_libc_heap_limit = __HeapLimit);

    /* Check if data + heap + stack exceeds RAM limit */
    ASSERT(__StackLimit >= __HeapLimit, "region RAM overflowed")
    /* dspi_image_limit: flash_write.c, from flash_layout.h */
    ASSERT(__flash_binary_end <= dspi_image_limit, "DSPi: the image runs into the stored settings")

    ASSERT( __binary_info_header_end - __logical_binary_start <= 1024, "Binary info must be in first 1024 bytes of the binary")
    ASSERT( __embedded_block_end - __logical_binary_start <= 4096, "Embedded block must be in first 4096 bytes of the binary")

    /* todo assert on extra code */
}

/* DSPi: the codec code overlays share their addresses, so neither may reference the other. */
NOCROSSREFS(.ovl_sbc .ovl_aac)
