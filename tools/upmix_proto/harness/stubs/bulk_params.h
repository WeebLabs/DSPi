/* Host stand-in: upmix.c only takes offsets into WireBulkParams for notify. */
#pragma once
#include <stddef.h>
#include <stdint.h>
typedef UpmixConfigPacket WireUpmixProfile;
typedef struct { WireUpmixProfile upmix[2]; } WireBulkParams;
