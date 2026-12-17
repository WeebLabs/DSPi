/*
 * cc_probe.h: bench readout of the Wi-Fi regulatory domain in use (DSPI_RADIO_BENCH only, SDK-free).
 * Reply layout: pages/diag.def DIAG.RADIO_COUNTRY; method: current_architecture.md "Wi-Fi country".
 */
#ifndef CC_PROBE_H
#define CC_PROBE_H

#include <stdbool.h>
#include <stdint.h>
#include "radio_boot.h"

#define CC_PROBE_REPLY    256u
#define CC_PROBE_CHANS    6u      // per_chan_info for 1, 6, 11, 12, 13, 14
#define CC_PROBE_LIST     32u     // valid channels kept
#define CC_PROBE_EXTRA    64u     // bytes kept of the free-form iovar's answer

typedef struct {
    uint8_t  state;               // 0 idle, 1 waiting for the radio, 2 running, 3 done
    uint8_t  step;                // next readout step; bit 7 set while its ioctl is out
    char     extra_name[24];      // free-form iovar GET, empty for none
    uint8_t  country[12];         // country iovar answer: abbreviation, i32 revision, code
    uint8_t  nvalid;
    uint8_t  valid[CC_PROBE_LIST];
    uint32_t chan[CC_PROBE_CHANS];
    uint32_t qtxpower;
    uint16_t extra_len;
    uint8_t  extra[CC_PROBE_EXTRA];
    int32_t  st[10];              // per step: 0, the radio's status, or RADIO_ERR_* - 1000
} CcProbe;

// Readout once the radio is UP; extra names an optional iovar GET (NUL padded, may be empty).
void cc_probe_arm(CcProbe *p, const char extra[24]);
bool cc_probe_due(const CcProbe *p);
// Starts or collects one ioctl; starts only on an idle engine, collects only its own.
void cc_probe_poll(CcProbe *p, RadioSvc *s);
void cc_probe_reply(const CcProbe *p, const RadioBoot *rb, uint8_t *o);

#endif // CC_PROBE_H
