// The parts of dir_load_cache() that are not about Control Surfaces, as no-ops.
static int dir_flush(void) { g_flushes++; return 0; }
static void ctrl_iface_defaults(UartCtrlConfig *u, I2cCtrlConfig *i) { (void)u, (void)i; }
static void io_config_defaults(FlashOutputConfig *c) { (void)c; }
static void dir_apply_dac_hw_mute_defaults(void) {}
static void dir_sanitize_ctrl_iface(void) {}
static void dir_sanitize_limiter(void) {}
static void dir_sanitize_output_latency(void) {}
static void dir_sanitize_ac3(void) {}
static void dir_sanitize_input_source_names(void) {}
static void dir_sanitize_status_led(void) {}
static void dir_sanitize_pwm_output(void) {}
