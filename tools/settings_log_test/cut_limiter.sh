# Sourced by the run.sh of tests that include sim_device.h: cuts the settings half of limiter.c,
# which has no audio code, into $WORK/limiter.inc.
cut_limiter() {   # firmware dir, output
    awk '/^static inline float lm_clampf\(/ {on = 1} /^bool limiter_get_param\(/ {on = 0}
         /^void limiter_config_defaults\(/ {on = 1; ends = 1} /^\/\/ -----/ {if (ends) exit} on' \
        "$1/limiter.c" > "$2"
    grep -q '^void limiter_config_check' "$2"
}

# The same for the settings half of upmix.c that old presets need.
cut_upmix_v1() {
    awk '/^static int8_t um_clamp_trim\(/ {on = 1} /^void upmix_routes_from_v1\(/ {on = 1} on {print} /^}/ {on = 0}' \
        "$1/upmix.c" > "$2"
    grep -q '^void upmix_routes_from_v1' "$2"
}
