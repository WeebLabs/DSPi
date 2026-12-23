"""
WireBulkParams V40 layout (firmware/DSPi/bulk_params.h): section offsets and sizes in one table.
The selftest checks it against the firmware's static asserts, so edit both together.
"""

FORMAT_VERSION = 40

# (section, size) in wire order; arrays are sized for RP2350 on both platforms.
_SECTIONS = (
    ("header", 16), ("global", 16), ("crossfeed", 16), ("legacy", 16),
    ("delays", 64), ("crosspoints", 512), ("outputs", 96), ("pins", 16),
    ("eq", 3072), ("channel_names", 512), ("i2s_config", 16), ("leveller", 20),
    ("preamp", 32), ("master_volume", 16), ("input_config", 16), ("lg_sound_sync", 16),
    ("user_volume", 16), ("dac_hw_mute", 16), ("crossovers", 1024), ("adat_config", 8),
    ("psybass", 24), ("upmix", 44), ("subharm", 36), ("tube", 48),
    ("limiter", 96), ("upmix2", 116), ("spatial", 32), ("ac3", 8), ("links", 288), ("tone", 16),
)

SECTIONS = {}
_o = 0
for _name, _size in _SECTIONS:
    SECTIONS[_name] = (_o, _size)
    _o += _size
BULK_LEN = _o
assert BULK_LEN == 6224, BULK_LEN


def off(section) -> int:
    return SECTIONS[section][0]


def span(section) -> tuple:
    """(start, end) byte range of one section."""
    o, n = SECTIONS[section]
    return o, o + n


# WirePinConfig: num_pin_outputs, pins[4], pins_r[4], pwm_levels[4], reserved[3].
MAX_PIN_OUTPUTS = 4
PINS_OFF = off("pins") + 1
PINS_R_OFF = PINS_OFF + MAX_PIN_OUTPUTS
PWM_LEVELS_OFF = PINS_R_OFF + MAX_PIN_OUTPUTS

# Physical IO sections, applied only by a bulk SET that carries FLAG_DEVICE.
IO_SECTIONS = [span(s) for s in ("pins", "i2s_config", "input_config", "dac_hw_mute", "adat_config")]

HEADER_FLAGS_OFF = 12               # WireHeader.flags, u32; a GET always sends 0
FLAG_DEVICE = 0x01                  # a SET applies the device sections too, not only the sound


def device_blob(blob, device=True) -> bytes:
    """`blob` with FLAG_DEVICE set (or cleared), ready for a STORE.ALL_PARAMS SET."""
    b = bytearray(blob)
    b[HEADER_FLAGS_OFF] = (b[HEADER_FLAGS_OFF] & ~FLAG_DEVICE) | (FLAG_DEVICE if device else 0)
    return bytes(b)
