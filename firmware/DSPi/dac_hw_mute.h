/*
 * dac_hw_mute.h — Hardware mute pin support for I²S DACs.
 *
 * Drives a configurable GPIO line that connects to a DAC chip's
 * dedicated MUTE input (e.g. PCM5102A XSMT, WM8741 MUTEB, AK4493
 * SMUTE).  The pin is asserted before pipeline reset stops the I²S
 * bit clock and LR clock, giving the DAC time to ramp its analog
 * output to silence under its own internal control.  Without this,
 * the DAC sees BCK/LRCLK abruptly cease mid-cycle and its analog
 * output DC-steps, producing an audible thump on input-source
 * switches, preset loads, and other lifecycle events that disable
 * the I²S state machine.
 *
 * SCOPE: hardware pin only.  DACs without a dedicated mute pin (ES9038
 * family, CS43198, modern AKM with register-only mute) are explicitly
 * out of scope — those chips ship with internal soft-mute and
 * Popguard-style protection that mitigates the same problem from the
 * chip side.  Supporting register-based mute would require an I²C/SPI
 * bus driver, per-chip register tables, and chip detection, which is
 * disproportionate to the benefit.
 *
 * INTEGRATION SEAMS (main.c):
 *   - core0_init() → dac_hw_mute_init() with the stored config once
 *     after preset_boot_load() so the loaded config applies at boot.
 *   - prepare_pipeline_reset() → dac_hw_mute_assert() AFTER the
 *     software fade has actually reached silence on the wire (and
 *     likewise in the pipeline_reset_ready() gate, which fades first
 *     and asserts second).  Asserting at full level would truncate the
 *     fade this mute exists to cover and re-expose the step on release.
 *     assert() is non-blocking; it drives the pin and arms a hold
 *     deadline only.
 *   - The hold is enforced by the caller, non-blockingly: the main loop
 *     defers the clock-stopping work (complete_pipeline_reset() teardown,
 *     process_type_switches(), or drain_and_disable_outputs()) until
 *     dac_hw_mute_hold_elapsed() returns true, so audio keeps draining
 *     during the hold instead of busy-waiting.
 *   - complete_pipeline_reset() → dac_hw_mute_release() AFTER the
 *     synchronized PIO SM start so the DAC sees clocks restarted
 *     before the mute pin is deasserted.  If release_ms is non-zero,
 *     the pin remains asserted until dac_hw_mute_tick() reaches the
 *     release deadline.
 *
 * ZERO-COST WHEN DISABLED: every public entry point early-exits if
 * cfg.enabled == 0.  The audio-path inner loops never call this
 * module — all work happens in the deferred pipeline-reset block
 * which only fires on lifecycle events.  Steady-state audio
 * performance is byte-for-byte identical to a build with this module
 * removed.
 *
 * THREAD MODEL: all entry points are main-thread.  No ISR access, no
 * cross-core access.  GPIO state writes are non-atomic relative to
 * the audio path but the audio path never reads them.  Configuration
 * struct is a plain global, not volatile.
 *
 * See Documentation/Features/dac_hardware_mute_spec.md for the full
 * design rationale, verified DAC mute timings, and persistence model.
 */

#ifndef DAC_HW_MUTE_H
#define DAC_HW_MUTE_H

#include <stdint.h>
#include <stdbool.h>

/* Sentinel for "no mute pin assigned".  0xFF cannot collide with any
 * real RP2040/RP2350 GPIO number (max 29 / 47 respectively).  Stored
 * in DacHwMuteConfig.pin to mean "feature configured but no GPIO" —
 * functionally equivalent to enabled=0 and treated the same way in
 * all hot paths. */
#define DAC_HW_MUTE_PIN_NONE     0xFFu

/* Default GPIO assigned to a new device.  GPIO 11
 * sits inside the contiguous output-pin neighborhood (SPDIF outs on
 * 6-9, I²S BCK/LRCLK on 14-15, MCK on 13) but is itself
 * unused by any output, so users who route DAC mute through a header
 * pin near the output bus get a sensible default.  The pin only takes
 * effect when the user explicitly sets `enabled=1` via vendor command;
 * at-boot behavior is unchanged for users who never enable the feature.
 * If GPIO 11 is in use by the time the user enables the feature
 * (e.g., a custom preset reassigned an output to 11 or moved
 * spdif_rx_pin to 11), the runtime pin-conflict check in
 * dac_hw_mute_set_config() rejects with PIN_CONFIG_PIN_IN_USE and the
 * user picks another. */
#ifdef DSPI_PLATFORM_PINS
#include "platform_pins.h"      // supplies DAC_HW_MUTE_DEFAULT_PIN
#else
#define DAC_HW_MUTE_DEFAULT_PIN  11u
#endif

/* Reasonable defaults for the most common DAC chip (PCM5102A on
 * AliExpress / Adafruit breakouts) — active-low XSMT with a soft
 * ramp of ~2 ms.  5 ms covers the ramp at 44.1 kHz with margin.
 * Users with other DACs override these via the vendor command. */
#define DAC_HW_MUTE_DEFAULT_ACTIVE_LOW  1u
#define DAC_HW_MUTE_DEFAULT_HOLD_MS     5u
#define DAC_HW_MUTE_DEFAULT_RELEASE_MS  0u

/* Range clamps for the hold and release dwell times.  hold_ms must be
 * at least 1 when the feature is enabled — a 0-ms hold would defeat
 * the whole purpose (we'd stop clocks before the DAC's analog ramp
 * completed).  500 ms is well above any datasheet-published ramp.
 * release_ms 0 means "release as soon as clocks are running again";
 * non-zero keeps the pin asserted after clock restart without
 * blocking the main loop. */
#define DAC_HW_MUTE_HOLD_MS_MIN      1u
#define DAC_HW_MUTE_HOLD_MS_MAX      500u
#define DAC_HW_MUTE_RELEASE_MS_MIN   0u
#define DAC_HW_MUTE_RELEASE_MS_MAX   500u

/*
 * Per-installation configuration.  Wire/flash-stable 16-byte layout.
 * Stored device-wide (NOT per-preset) because mute
 * pin assignment is a board-level attribute that does not change
 * between listening profiles.
 *
 * Single shared GPIO drives the DAC's MUTE input.  This is the only
 * topology the firmware needs to support: the pipeline-reset path is
 * a global event that disables and re-enables ALL output slots
 * together — there is never a moment when one slot's I²S clocks are
 * stopping while another's are running.  So a per-slot mute array
 * would be over-engineering with no behavioural benefit.
 * Installations with multiple separate DACs (one per slot) wire all
 * their MUTE pins together to a single RP2 GPIO externally — every
 * DAC mutes simultaneously, same as if they shared one chip.
 *
 * The `reserved` bytes are zero-fill and pad the struct to a clean
 * 16-byte size; they are NOT earmarked for future register-mute
 * support — that feature is explicitly out of scope (see header
 * comment).
 */
typedef struct __attribute__((packed)) {
    uint8_t  enabled;                  /* 0 = feature off, 1 = on */
    uint8_t  active_low;               /* 1 = assert pin LOW to mute, 0 = HIGH */
    uint8_t  pin;                      /* GPIO; DAC_HW_MUTE_PIN_NONE = no pin */
    uint8_t  reserved0;                /* alignment for hold_ms */
    uint16_t hold_ms;                  /* mute-attack hold before clock-stop */
    uint16_t release_ms;               /* post-clock-restart hold before unmute */
    uint8_t  reserved[8];              /* zero-fill */
} DacHwMuteConfig;

/* Compile-time sanity check — the wire format depends on this being
 * exactly 16 bytes.  Caught at build time if anyone changes the struct
 * without updating the wire format. */
_Static_assert(sizeof(DacHwMuteConfig) == 16,
               "DacHwMuteConfig must be 16 bytes for wire/flash stability");

/* Boot claim, from core0_init() once the settings are loaded.  The pin comes
 * up MUTED and stays so until the boot reset, or the stored input, has the
 * outputs running.  If neither asks for the mute it lets go as a dropped gate. */
void dac_hw_mute_boot(const DacHwMuteConfig *cfg);

/* Re-applies a config on a live change; NULL frees the pin.  The pin comes up
 * un-muted, unless a mute is held, which carries over. */
void dac_hw_mute_init(const DacHwMuteConfig *cfg);

/* Validate + apply + persist.  Called by the OUTPUT.DAC_MUTE_CONFIG SET
 * and by bulk_params_apply().  Validates:
 *   - enabled ∈ {0,1}
 *   - active_low ∈ {0,1}
 *   - each non-NONE pin is in the platform's valid GPIO range
 *   - no non-NONE pin collides with output_pins[], i2s_bck_pin (or
 *     its +1 LRCLK partner), i2s_mck_pin (if MCK enabled),
 *     spdif_rx_pin, or an enabled ADAT output/input pin (RP2350)
 *   - no duplicate pins within the config itself
 *   - hold_ms ∈ [DAC_HW_MUTE_HOLD_MS_MIN, _MAX]
 *   - release_ms ∈ [DAC_HW_MUTE_RELEASE_MS_MIN, _MAX]
 *
 * Returns one of the PIN_CONFIG_* status codes from config.h.
 * PIN_CONFIG_SUCCESS means the config has been applied live AND
 * persisted to flash.  Any other return code means the
 * live state is unchanged (config was rejected before any pin was
 * touched).
 *
 * SAFETY: when this is called mid-playback (e.g. via vendor command
 * during active audio), there is a brief window during which the
 * previously-claimed pins are released and the new pins are claimed.
 * If a pipeline reset happens during this window, the
 * assert/release path will see whichever config was active at the
 * moment — never a torn state, because the apply path serializes
 * with the main loop (vendor commands deferred from USB ISR are
 * processed between audio packets, and pipeline reset is also
 * deferred to the main loop).  No need for explicit interlock. */
uint8_t dac_hw_mute_set_config(const DacHwMuteConfig *cfg);

/* A config OUTPUT.DAC_MUTE_CONFIG queued for the main loop. */
extern bool dac_hw_mute_set_pending;
extern DacHwMuteConfig dac_hw_mute_set_val;

/* Timing and polarity ranges of an enabled config (a disabled one has none). */
bool dac_hw_mute_scalars_valid(const DacHwMuteConfig *cfg);

/* Validation alone, against the live pin state (vendor/vc_pins.c): scalar
 * ranges for an enabled config, pin validity always, ownership only while
 * enabled.  Returns PIN_CONFIG_*. */
uint8_t dac_hw_mute_validate(const DacHwMuteConfig *cfg);

/* Apply, mark for saving and notify, with no validation.  For the restore paths, whose
 * unit validator (pin_config_validate) has already judged the config. */
void dac_hw_mute_commit(const DacHwMuteConfig *cfg);

/* Snapshot the current live config into *out.  Used by
 * OUTPUT.DAC_MUTE_CONFIG GET and bulk_params_collect().  Always
 * succeeds; out is fully populated even when the feature is
 * disabled. */
void dac_hw_mute_get_config(DacHwMuteConfig *out);

/* ----- Pipeline-reset lifecycle hooks ----- */

/* Drive the configured mute pin to "muted" per polarity and arm the
 * pre-clock-stop hold deadline.  NON-BLOCKING: returns immediately; the
 * caller must poll dac_hw_mute_hold_elapsed() and defer the clock-stop
 * until it returns true.  Safe to call when feature disabled (no-op).
 * Idempotent — calling assert while already asserted is a harmless
 * re-drive of the same pin level and does NOT re-arm (extend) the hold,
 * so the main-loop reset gate can call it every iteration while it waits
 * without the deadline ever slipping out of reach. */
void dac_hw_mute_assert(void);

/* The assert for a change that still waits: returns dac_hw_mute_hold_elapsed(). Call it every
 * main-loop pass until the reset runs, whose dac_hw_mute_assert() takes the mute over. */
bool dac_hw_mute_gate(void);

/* In place of dac_hw_mute_release() when another reset is already queued: the mute stays up for
 * that change's dac_hw_mute_gate(), and lets go as a dropped gate if the change comes to nothing. */
void dac_hw_mute_yield(void);

/* Once per main-loop pass. True when a mute that dac_hw_mute_gate() opened is no longer asked for
 * since the last pass and no reset took it over: the caller must then release it. */
bool dac_hw_mute_gate_dropped(void);

/* Returns true once the hold armed by dac_hw_mute_assert() has elapsed —
 * i.e. it is safe to stop the output clocks.  Also returns true when the
 * feature is disabled, no pin is claimed, or no hold is armed (hold_ms ==
 * 0), keeping callers zero-latency in the common (feature-off) case.
 * Cheap: one byte load + (when armed) one 64-bit compare. */
bool dac_hw_mute_hold_elapsed(void);

/* Configured pre-clock-stop hold dwell in ms; 0 when the feature is
 * disabled or no pin is claimed (the same conditions under which
 * dac_hw_mute_hold_elapsed() reports no hold to honor).  Lets callers
 * size time-based work — e.g. the soft-mute sample counter — to outlast
 * a pending hold. */
uint16_t dac_hw_mute_hold_ms(void);

/* Configured post-clock-restart release dwell in ms; 0 when the feature
 * is disabled or no pin is claimed.  complete_pipeline_reset() adds this
 * to the mute dwell it holds after the synchronized restart, so the
 * digital fade back up begins once the pin has actually deasserted
 * rather than into a still-muted analog stage. */
uint16_t dac_hw_mute_release_ms(void);

/* Begin release of the pipeline-reset hardware mute.  Called from
 * complete_pipeline_reset() AFTER the synchronized PIO SM start, so
 * the DAC sees valid clocks before its mute pin deasserts.  If
 * release_ms == 0, deasserts immediately.  If release_ms > 0, leaves
 * the pin asserted, records a deadline, and returns; dac_hw_mute_tick()
 * deasserts the pin later so the main loop can keep draining SPDIF/USB
 * audio while the external DAC remains muted.  Safe to call when
 * feature disabled (no-op). */
void dac_hw_mute_release(void);

/* ----- Diagnostics / vendor test ----- */

/* Returns true iff hardware mute is currently asserted (pins driven
 * to the muted level).  Used by the OUTPUT.DAC_MUTE_CONFIG reply
 * shaping if a future UI wants to display the live state, and by the
 * test helper below.  Cheap (one byte load). */
bool dac_hw_mute_is_asserted(void);

/* Begin an asynchronous ~1 second test mute pulse.  Asserts the
 * mute pin immediately and records a test deadline; returns
 * without blocking.  The release fires from dac_hw_mute_tick()
 * called by the main loop on its normal cadence — so the audio
 * pipeline keeps draining the USB ring and feeding the SPDIF/I²S
 * DMA throughout the pulse, and only the DAC's analog output
 * actually mutes.  A synchronous busy-wait here would starve the
 * output rings (8 ms of fill at 48 kHz) and the unmuted outputs
 * would underrun audibly even though the firmware never asked them
 * to silence.
 *
 * Returns PIN_CONFIG_INVALID_OUTPUT if the feature is disabled or
 * no pin is configured, PIN_CONFIG_SUCCESS if the pulse has been
 * started.  If a previous test is still in flight, the call is a
 * no-op (returns PIN_CONFIG_SUCCESS) — the deadline is not
 * extended. */
uint8_t dac_hw_mute_test_start(void);

/* Main-loop tick.  Cheap when no deadline is active (two loads +
 * branches).  Clears expired diagnostic-test and pipeline-release
 * holds.  Call once per main-loop iteration alongside usb_notify_tick()
 * / lg_sound_sync_tick().  Same threading model: single-producer
 * (main thread only). */
void dac_hw_mute_tick(void);

/* Returns true iff `pin` is currently claimed by this module, which makes
 * it an active claim in the pin state (vendor/vc_pins.c). */
bool dac_hw_mute_owns_pin(uint8_t pin);

#endif /* DAC_HW_MUTE_H */
