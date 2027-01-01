// Which SETs each control source may send. Built by run.sh, which cuts the real gate out of vc_core.c.
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "gate.inc"

typedef struct { const char *name; uint32_t flags; bool set; } Cmd;
static const Cmd k_cmds[] = {
#include "commands.inc"
};

static int s_fail;
#define CHECK(c, ...) do { if (!(c)) { s_fail++; printf("FAIL %d: ", __LINE__); printf(__VA_ARGS__); puts(""); } } while (0)

#ifdef DSPI_RADIO
static bool in(const char *name, const char *const *list) {
    for (; *list; list++) if (!strcmp(name, *list)) return true;
    return false;
}
#endif

int main(void) {
#ifdef DSPI_RADIO
    // Everything about the audio paths over the air: changing one leaves the Wi-Fi link alone.
    static const char *const wifi_too[] = {"RADIO.WL_SOURCES", "RADIO.VBAN_NAME", NULL};
    // These can cut the connection or lock the owner out.
    static const char *const never[] = {"RADIO.WIFI_SSID", "RADIO.WIFI_PASSPHRASE", "RADIO.WIFI_COMMIT", "RADIO.WIFI_FORGET",
                                        "RADIO.CTRL_CONFIG", "RADIO.CTRL_TOKEN", "RADIO.RESTART", "XPORT.UART_CONFIG",
                                        "XPORT.I2C_CONFIG", "STORE.ERASE", NULL};
    int seen = 0, blocked = 0;
#endif
    for (unsigned i = 0; i < sizeof k_cmds / sizeof *k_cmds; i++) {
        const Cmd *c = &k_cmds[i];
        if (!c->set) continue;
        const uint16_t f = (uint16_t)c->flags;
        const bool usb_set = (f & VC_F_SET_USB_ONLY) != 0;
        CHECK(usb_set || !(f & VC_F_SET_UDP), "%s has SET_UDP without SET_USB_ONLY", c->name);
        CHECK(vc_source_allowed(CTRL_SOURCE_USB, false, f), "%s refused over USB", c->name);
        CHECK(!usb_set || vc_source_allowed(CTRL_SOURCE_GPIO, false, f), "%s refused from the panel", c->name);
        CHECK(!usb_set || !vc_source_allowed(CTRL_SOURCE_UART, false, f), "%s allowed over UART", c->name);
        CHECK(!usb_set || !vc_source_allowed(CTRL_SOURCE_I2C, false, f), "%s allowed over I2C", c->name);
        CHECK(!usb_set || vc_source_allowed(CTRL_SOURCE_UART, true, f), "%s: the GET is refused over UART", c->name);
#ifdef DSPI_RADIO
        CHECK(!usb_set || !vc_source_allowed(CTRL_SOURCE_BLE, false, f), "%s allowed over Bluetooth", c->name);
        CHECK(!usb_set || vc_source_allowed(CTRL_SOURCE_UDP, true, f), "%s: the GET is refused over Wi-Fi", c->name);
        const bool udp = vc_source_allowed(CTRL_SOURCE_UDP, false, f);
        if (in(c->name, wifi_too)) { seen++; CHECK(udp, "%s refused over Wi-Fi", c->name); }
        else CHECK(!usb_set || !udp, "%s allowed over Wi-Fi", c->name);
        if (in(c->name, never)) { blocked++; CHECK(!udp, "%s allowed over Wi-Fi", c->name); }
#endif
    }
#ifdef DSPI_RADIO
    CHECK(seen == 2 && blocked == 10, "the registry lacks a command: %d of 2, %d of 10", seen, blocked);
    CHECK(!vc_source_allowed(CTRL_SOURCE_BLE, false, VC_F_WIRED_ONLY), "wired-only over Bluetooth");
    CHECK(vc_source_allowed(CTRL_SOURCE_UDP, false, VC_F_USB_ONLY | VC_F_BULK), "the bulk chunks over Wi-Fi");
#endif
    printf("%s: %s\n",
#ifdef DSPI_RADIO
           "radio build",
#else
           "plain build",
#endif
           s_fail ? "FAILED" : "ok");
    return s_fail != 0;
}
