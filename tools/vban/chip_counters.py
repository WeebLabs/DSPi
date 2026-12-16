#!/usr/bin/env python3
"""CYW43439 `counters` iovar (wl_cnt_t version 10, 211 u32 after a u16 version and length) read through
DIAG.RADIO_KNOB op 5. Field order is bcmdhd's wl_cnt_ver_ten_t, checked by the 211-field count.
Usage: chip_counters.py snap OUT.json | diff A.json B.json. Run with /Users/weeblabs/venv/bin/python."""
from __future__ import annotations

import json
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

NAMES = """txframe txbyte txretrans txerror txctl txprshort txserr txnobuf txnoassoc txrunt txchit txcmiss
txuflo txphyerr txphycrs
rxframe rxbyte rxerror rxctl rxnobuf rxnondata rxbadds rxbadcm rxfragerr rxrunt rxgiant rxnoscb rxbadproto
rxbadsrcmac rxbadda rxfilter rxoflo rxuflo0 rxuflo1 rxuflo2 rxuflo3 rxuflo4 rxuflo5
d11cnt_txrts_off d11cnt_rxcrc_off d11cnt_txnocts_off dmade dmada dmape reset tbtt txdmawar pkt_callback_reg_fail
txallfrm txrtsfrm txctsfrm txackfrm txdnlfrm txbcnfrm txfunfl0 txfunfl1 txfunfl2 txfunfl3 txfunfl4 txfunfl5
rxtoolate txfbw txtplunfl txphyerror rxfrmtoolong rxfrmtooshrt rxinvmachdr rxbadfcs rxbadplcp rxcrsglitch rxstrt
rxdfrmucastmbss rxmfrmucastmbss rxcfrmucast rxrtsucast rxctsucast rxackucast rxdfrmocast rxmfrmocast rxcfrmocast
rxrtsocast rxctsocast rxdfrmmcast rxmfrmmcast rxcfrmmcast rxbeaconmbss rxdfrmucastobss rxbeaconobss rxrsptmout
bcntxcancl rxf0ovfl rxf1ovfl rxf2ovfl txsfovfl pmqovfl rxcgprqfrm rxcgprsqovfl txcgprsfail txcgprssuc prs_timeout
rxnack frmscons txnack rxback txback
txfrag txmulti txfail txretry txretrie rxdup txrts txnocts txnoack rxfrag rxmulti rxcrc txfrmsnt rxundec
tkipmicfaill tkipcntrmsr tkipreplay ccmpfmterr ccmpreplay ccmpundec fourwayfail wepundec wepicverr decsuccess
tkipicverr wepexcluded txchanrej psmwds phywatchdog
prq_entries_handled prq_undirected_entries prq_bad_entries atim_suppress_count bcn_template_not_ready
bcn_template_not_ready_done late_tbtt_dpc
rx1mbps rx2mbps rx5mbps5 rx6mbps rx9mbps rx11mbps rx12mbps rx18mbps rx24mbps rx36mbps rx48mbps rx54mbps rx108mbps
rx162mbps rx216mbps rx270mbps rx324mbps rx378mbps rx432mbps rx486mbps rx540mbps
pktengrxducast pktengrxdmcast rfdisable bphy_rxcrsglitch bphy_badplcp txexptime txmpdu_sgi rxmpdu_sgi
txmpdu_stbc rxmpdu_stbc rxundec_mcst tkipmicfaill_mcst tkipcntrmsr_mcst tkipreplay_mcst ccmpfmterr_mcst
ccmpreplay_mcst ccmpundec_mcst fourwayfail_mcst wepundec_mcst wepicverr_mcst decsuccess_mcst tkipicverr_mcst
wepexcluded_mcst dma_hang reinit pstatxucast pstatxnoassoc pstarxucast pstarxbcmc pstatxbcmc cso_passthrough
cso_normal chained chainedsz1 unchained maxchainsz currchainsz rxdrop20s pciereset cfgrestore reinitreason0
reinitreason1 reinitreason2 reinitreason3 reinitreason4 reinitreason5 reinitreason6 reinitreason7 rxrtry""".split()
assert len(NAMES) == 211, len(NAMES)


def read(dev) -> dict:
    from tools.vban.radio_witness import iovar_get_big
    r, st, d = iovar_get_big(dev, "counters", 1024)
    if r != 0:
        raise RuntimeError(f"counters: result {r} status {st}")
    ver, ln = struct.unpack_from("<HH", d, 0)
    if ver != 10 or ln != 848:
        raise RuntimeError(f"counters version {ver} length {ln}: not the layout this tool knows")
    out = dict(zip(NAMES, struct.unpack_from("<211I", d, 4)))
    out["_host_t"] = time.time()
    return out


def diff(a: dict, b: dict) -> dict:
    return {k: (b[k] - a[k]) & 0xFFFFFFFF for k in NAMES if b[k] != a[k]}


def main() -> int:
    if sys.argv[1] == "snap":
        from tools.dspi_test.device import DspiDevice
        c = read(DspiDevice())
        Path(sys.argv[2]).write_text(json.dumps(c, indent=1))
        print(f"rxframe {c['rxframe']} rxdfrmucastmbss {c['rxdfrmucastmbss']} rxbeaconmbss {c['rxbeaconmbss']}")
    else:
        a, b = (json.loads(Path(p).read_text()) for p in sys.argv[2:4])
        print(f"over {b['_host_t'] - a['_host_t']:.1f} s")
        for k, v in diff(a, b).items():
            print(f"  {k:24s} {v}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
