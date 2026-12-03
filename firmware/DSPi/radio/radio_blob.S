/*
 * radio_blob.S: the CYW43439 blobs, extracted at build time by tools/radio_blob/extract_blob.py.
 * Flash only (.rodata). Never add this object to the RAM pull list.
 */
#include "hardware/regs/addressmap.h"

// The table hands out the alias that never allocates XIP cache lines, so a boot's 230 KB
// upload streams past the cache instead of evicting the main loop's code (RP2040 keeps hits).
#ifdef XIP_NOALLOC_BASE
#define BLOB_ALIAS (XIP_NOALLOC_BASE - XIP_BASE)
#else
#define BLOB_ALIAS (XIP_NOCACHE_NOALLOC_BASE - XIP_BASE)
#endif
    .section .rodata.radio_blob, "a"

    .balign 4
    .global radio_blob_fw, radio_blob_fw_end
radio_blob_fw:
    .incbin "fw.bin"
radio_blob_fw_end:

    .balign 4
    .global radio_blob_clm, radio_blob_clm_end
radio_blob_clm:
    .incbin "clm.bin"
radio_blob_clm_end:

    .balign 4
    .global radio_blob_nvram, radio_blob_nvram_end
radio_blob_nvram:
    .incbin "nvram.bin"
radio_blob_nvram_end:

    .balign 4
    .global radio_blob_btfw, radio_blob_btfw_end
radio_blob_btfw:
    .incbin "btfw.bin"
radio_blob_btfw_end:

    // RadioBlobs (radio_boot.h): pointer and length of each blob, as constants in flash.
    .balign 4
    .global radio_blobs_table
radio_blobs_table:
    .word radio_blob_fw + BLOB_ALIAS,    radio_blob_fw_end - radio_blob_fw
    .word radio_blob_clm + BLOB_ALIAS,   radio_blob_clm_end - radio_blob_clm
    .word radio_blob_nvram + BLOB_ALIAS, radio_blob_nvram_end - radio_blob_nvram
    .word radio_blob_btfw + BLOB_ALIAS,  radio_blob_btfw_end - radio_blob_btfw
