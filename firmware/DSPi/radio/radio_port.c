/*
 * radio_port.c: blob symbol lookup for the radio boot.
 */
#include "radio_port.h"

extern const RadioBlobs radio_blobs_table;   // radio_blob.S

const RadioBlobs *radio_port_blobs(void) { return &radio_blobs_table; }
