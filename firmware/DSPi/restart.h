/*
 * restart.h: a restart on purpose. The main loop first stores what waits to be saved.
 */
#ifndef RESTART_H
#define RESTART_H

#include <stdbool.h>

typedef enum { RESTART_NONE, RESTART_BOOTLOADER, RESTART_REBOOT } RestartKind;

// Once the reply to the command that asked has gone out. Repeating it changes nothing.
void restart_request(RestartKind kind);
// Main loop, after the save service.
void restart_service(void);

#endif // RESTART_H
