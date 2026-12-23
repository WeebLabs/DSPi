"""
WireBulkParams V42 layout (firmware/DSPi/bulk_params.h): section offsets and sizes in one table.
The selftest checks it against the firmware's static asserts and wiring_record.h, so edit them together.
"""

FORMAT_VERSION = 42

# (section, size) in wire order; arrays are sized for RP2350 on both platforms.
_SECTIONS = (
    ("header", 16), ("bypass", 4), ("loudness", 12), ("crossfeed", 16), ("crosspoints", 512), ("outputs", 96),
    ("delays", 64), ("preamp", 32), ("eq", 3072), ("crossovers", 512), ("channel_names", 512), ("leveller", 20),
    ("psybass", 24), ("subharm", 36), ("tube", 48), ("spatial", 32), ("upmix", 160), ("links", 288), ("tone", 16),
    # The rest applies only with FLAG_DEVICE.
    ("preset", 4), ("wiring", 44), ("input", 4), ("master_volume", 16), ("user_volume", 16), ("lg_sound_sync", 16),
    ("dac_hw_mute", 16), ("limiter", 96), ("ac3", 8),
)

SECTIONS = {}
_o = 0
for _name, _size in _SECTIONS:
    SECTIONS[_name] = (_o, _size)
    _o += _size
BULK_LEN = _o
assert BULK_LEN == 5692, BULK_LEN


def off(section) -> int:
    return SECTIONS[section][0]


def span(section) -> tuple:
    """(start, end) byte range of one section."""
    o, n = SECTIONS[section]
    return o, o + n


# WiringRecord (firmware/DSPi/wiring_record.h): (field, bytes) in order.
_WIRING = (
    ("output_pins", 8), ("output_types", 4), ("i2s_bck_pin", 1), ("i2s_mck_pin", 1), ("i2s_mck_enabled", 1),
    ("i2s_mck_multiplier", 1), ("spdif_rx_pin", 1), ("i2s_rx_pin", 1), ("i2s_input_rate_p1", 1),
    ("i2s_input_channels", 1), ("i2s_rx_pin_ext", 3), ("adat_enabled", 1), ("adat_pin", 1), ("input_blocks", 1),
    ("spdif_rx_pin_ext", 2), ("i2s_clock_mode", 1), ("i2s_clock_pin_mode", 1), ("i2s_bck_pin_slave", 1),
    ("adat_input_pin", 1), ("adat_input_enabled", 1), ("adat_input_clock_mode", 1), ("spdif_rx_pin4", 1),
    ("output_pins_r", 4), ("output_pwm_levels", 4), ("output_block", 1),
)
WIRING = {}                         # field -> offset in the blob
_o = off("wiring")
for _name, _size in _WIRING:
    WIRING[_name] = _o
    _o += _size
assert _o == span("wiring")[1], _o

# WiringRecord.input_blocks: bits 1:0 S/PDIF input count - 1, then the block switches.
BLOCK_SPDIF, BLOCK_I2S = 0x04, 0x08

# WiringRecord.output_block: bits 2:0 output slots in use, then the main output switch, set while off.
OUTPUT_BLOCK_COUNT, OUTPUT_BLOCK_OFF = 0x07, 0x80

# Physical IO sections, applied only by a bulk SET that carries FLAG_DEVICE.
IO_SECTIONS = [span(s) for s in ("wiring", "input", "dac_hw_mute")]

HEADER_FLAGS_OFF = 12               # WireHeader.flags, u32; a GET always sends 0
FLAG_DEVICE = 0x01                  # a SET applies the device sections too, not only the sound


def device_blob(blob, device=True) -> bytes:
    """`blob` with FLAG_DEVICE set (or cleared), ready for a STORE.ALL_PARAMS SET."""
    b = bytearray(blob)
    b[HEADER_FLAGS_OFF] = (b[HEADER_FLAGS_OFF] & ~FLAG_DEVICE) | (FLAG_DEVICE if device else 0)
    return bytes(b)
