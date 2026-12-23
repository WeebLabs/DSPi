/*
 * sim_flash.h: NOR flash over the whole chip, behind flash_write.h. Programming only clears
 * bits, an erase works on sectors, and power can be cut part way through either.
 */
#pragma once
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "flash_write.h"

static uint8_t g_flash[4 * 1024 * 1024] __attribute__((aligned(4096)));
static jmp_buf g_power;
static long g_cut = -1;              // operations until power fails, -1 = never
static uint32_t g_cut_bytes;         // how much of the failing operation lands
static int g_bad_programs;           // the next programs that store nothing
static uint32_t g_bad_at;            // the next program at this offset stores nothing, 0 = none
static long g_ops, g_erases, g_window_erases, g_worst_window;
static bool g_window;
static long g_sector_erases[4 * 1024 * 1024 / FLASH_LAYOUT_SECTOR];

static void sim_check(bool ok, const char *what) {
    if (!ok) { printf("flash misuse: %s\n", what); abort(); }
}
const void *flash_read_ptr(uint32_t offset) {
    sim_check(offset < (uint32_t)PICO_FLASH_SIZE_BYTES, "read past the end");
    return g_flash + offset;
}
void flash_write_begin(void) { sim_check(!g_window, "nested window"); g_window = true; g_window_erases = 0; }
void flash_write_end(void) {
    sim_check(g_window, "end without begin");
    g_window = false;
    if (g_window_erases > g_worst_window) g_worst_window = g_window_erases;
}
static size_t sim_len(size_t len) {
    g_ops++;
    if (g_cut < 0 || g_cut-- > 0) return len;
    return g_cut_bytes < len ? g_cut_bytes : len;
}
void flash_write_erase(uint32_t offset, size_t len) {
    sim_check(g_window && offset % FLASH_LAYOUT_SECTOR == 0 && len % FLASH_LAYOUT_SECTOR == 0, "erase");
    bool cut = g_cut == 0;
    size_t n = sim_len(len);
    memset(g_flash + offset, 0xFF, n);
    for (size_t s = 0; s < len; s += FLASH_LAYOUT_SECTOR) {
        g_erases++;
        g_window_erases++;
        g_sector_erases[(offset + s) / FLASH_LAYOUT_SECTOR]++;
    }
    if (cut) longjmp(g_power, 1);
}
void flash_write_program(uint32_t offset, const uint8_t *data, size_t len) {
    sim_check(g_window && offset % FLASH_LAYOUT_PAGE == 0 && len % FLASH_LAYOUT_PAGE == 0, "program");
    sim_check(data < g_flash || data >= g_flash + sizeof g_flash, "program from flash");
    bool cut = g_cut == 0;
    size_t n = sim_len(len);
    if (g_bad_programs > 0) { g_bad_programs--; n = 0; }
    if (g_bad_at && offset == g_bad_at) { g_bad_at = 0; n = 0; }
    for (size_t i = 0; i < n; i++) g_flash[offset + i] &= data[i];
    if (cut) longjmp(g_power, 1);
}
// Power is back: whatever was open is gone.
static void sim_reboot(void) { g_cut = -1; g_window = false; g_bad_programs = 0; g_bad_at = 0; }
