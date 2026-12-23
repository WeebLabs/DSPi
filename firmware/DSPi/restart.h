/*
 * restart.h: a restart on purpose. The main loop first stores what waits to be saved.
 */
#ifndef RESTART_H
#define RESTART_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { RESTART_NONE, RESTART_BOOTLOADER, RESTART_REBOOT } RestartKind;

// Once the reply to the command that asked has gone out. Repeating it changes nothing.
void restart_request(RestartKind kind);
// Erases what RESTART_ERASE_* says, then restarts without saving.
#define RESTART_ERASE_PRESETS   0x01u
#define RESTART_ERASE_DEVICE    0x02u
#define RESTART_ERASE_WIRELESS  0x04u
void restart_erase(uint8_t what);
uint8_t restart_erase_due(void);           // what the main loop has to erase now, 0 = nothing
void restart_erased(void) __attribute__((noreturn));
// Main loop, after the save service.
void restart_service(void);

#endif // RESTART_H
