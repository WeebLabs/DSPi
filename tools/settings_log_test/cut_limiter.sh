# Sourced by the run.sh of tests that include sim_device.h: cuts the settings half of limiter.c,
# which has no audio code, into $WORK/limiter.inc.
cut_limiter() {   # firmware dir, output
    awk '/^static inline float lm_clampf\(/ {on = 1} /^bool limiter_get_param\(/ {on = 0}
         /^void limiter_config_defaults\(/ {on = 1; ends = 1} /^\/\/ -----/ {if (ends) exit} on' \
        "$1/limiter.c" > "$2"
    grep -q '^void limiter_config_check' "$2"
}
