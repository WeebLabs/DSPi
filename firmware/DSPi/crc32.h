#ifndef CRC32_H
#define CRC32_H

#include <stdint.h>
#include <stddef.h>

// CRC-32 (polynomial 0xEDB88320), the one checksum of everything kept in flash.
// Start with crc 0; pass the result back in to continue over more data.
uint32_t crc32_update(uint32_t crc, const void *data, size_t len);

#endif // CRC32_H
