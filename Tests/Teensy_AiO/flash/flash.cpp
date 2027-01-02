// flash.cpp - the real flash_move() (FlashTxx.c), which copies an update over the running program, on a pretend Teensy 4.1
// flash at its real address: a write or an erase that does not take, and a flash as slow as its datasheet allows.
// README of Tests/Teensy_AiO, "The last copy of an update". Changes: its changelog and the git log.
// SPDX-License-Identifier: GPL-3.0-or-later
#include "Arduino.h"
#include <setjmp.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <set>
#include <vector>
extern "C" {
#include "FlashTxx.h"
}

static uint8_t* const flash = (uint8_t*)FLASH_BASE_ADDR;
static const uint32_t SRC = FLASH_BASE_ADDR + 0x400000, KEEP = FLASH_BASE_ADDR + 0x200000;  // the update's buffer, the program kept
static const uint32_t TOP = FLASH_SIZE - FLASH_RESERVE;                                     // the settings, above it

static std::set<int> lostWrites, lostErases;    // these do not take (counted from 1)
static int writes, erases;
static double ms, fedMs, longestMs;             // the flash's own time; the longest without a feed
static double writeMs, eraseMs;
static sigjmp_buf rebooted;

static void work(double t) { ms += t; if (ms - fedMs > longestMs) longestMs = ms - fedMs; }
extern "C" volatile uint16_t* fake_wsr(void) { static volatile uint16_t r; fedMs = ms; return &r; }
extern "C" void eepromemu_flash_write(void* addr, const void* data, uint32_t len)
{
    uint8_t* p = (uint8_t*)addr;
    if (((uintptr_t)p & 255) + len > 256) { printf("FAIL a write over the end of a page\n"); exit(1); }
    work(writeMs);
    if (lostWrites.count(++writes)) return;
    for (uint32_t i = 0; i < len; i++) p[i] &= ((const uint8_t*)data)[i];    // NOR flash: only 1 -> 0
}
extern "C" void eepromemu_flash_erase_sector(void* addr)
{
    work(eraseMs);
    if (lostErases.count(++erases)) return;
    memset((void*)((uintptr_t)addr & ~(uintptr_t)(FLASH_SECTOR_SIZE - 1)), 0xFF, FLASH_SECTOR_SIZE);
}
extern "C" void eepromemu_flash_erase_32K_block(void*) {}
extern "C" void eepromemu_flash_erase_64K_block(void*) {}
// REBOOT writes the chip's reset register (SCB_AIRCR), a page nobody may write here; a fault anywhere else is a bug
static void onReboot(int, siginfo_t* at, void*) { siglongjmp(rebooted, at->si_addr == (void*)0xE000ED0C ? 1 : 2); }

static int failures = 0;
static void move(const char* what, uint32_t size, std::set<int> noWrite, std::set<int> noErase, double wMs, double eMs)
{
    std::vector<uint8_t> fresh(size), kept(0x100000), settings(FLASH_RESERVE);
    srand(7);
    memset(flash, 0xFF, FLASH_SIZE);
    for (uint32_t i = 0; i < 0x0E8000; i++) flash[i] = rand();          // the program running
    for (auto& b : fresh) b = rand();
    for (uint32_t i = 0x9000; i < 0xA000 && i < size; i++) fresh[i] = 0xFF;    // (a part of it blank)
    for (auto& b : kept) b = rand();
    for (auto& b : settings) b = rand();
    memcpy((void*)SRC, fresh.data(), size);
    memcpy((void*)KEEP, kept.data(), kept.size());
    memcpy(flash + TOP, settings.data(), settings.size());
    flash_keep_start = KEEP; flash_keep_end = KEEP + 0x200000;
    lostWrites = noWrite; lostErases = noErase;
    writes = erases = 0;
    ms = fedMs = longestMs = 0; writeMs = wMs; eraseMs = eMs;
    const int ended = sigsetjmp(rebooted, 1);
    if (!ended) flash_move(FLASH_BASE_ADDR, SRC, size);
    bool blank = true;
    for (uint32_t a = 0x400000; a < TOP; a++) blank &= flash[a] == 0xFF;
    const char* bad = ended != 1 ? "it did not end in a restart"
                    : memcmp(flash, fresh.data(), size) ? "a damaged program is started"
                    : memcmp((void*)KEEP, kept.data(), kept.size()) ? "the previous program was not left alone"
                    : memcmp(flash + TOP, settings.data(), settings.size()) ? "the settings were not left alone"
                    : !blank ? "the update's buffer was not erased"
                    : longestMs > 128000 ? "the watchdog restarts the board in the middle" : nullptr;
    if (bad) failures++;
    printf("%s %s: %s (%d writes, %d erases, %.0f s, %.1f s at most between two feeds)\n", bad ? "FAIL" : "ok  ", what,
           bad ? bad : "the new program is whole", writes, erases, ms / 1000, longestMs / 1000);
}

int main()
{
    if (mmap(flash, FLASH_SIZE, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0) != flash ||
        mmap((void*)0xE000E000, 4096, PROT_READ, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0) != (void*)0xE000E000)
    { perror("the pretend flash"); return 1; }
    struct sigaction fault = {};
    fault.sa_sigaction = onReboot;
    fault.sa_flags = SA_SIGINFO;
    sigaction(SIGSEGV, &fault, nullptr);
    const uint32_t now = 950272;
    move("an update", now, {}, {}, 0.4, 45);
    move("its last sector only in part", now + 1000, {}, {}, 0.4, 45);
    move("one write does not take", now, { 1 }, {}, 0.4, 45);
    move("two in a row, later on", now, { 1000, 1001 }, {}, 0.4, 45);
    move("an erase does not take", now, {}, { 5 }, 0.4, 45);
    move("the same erase twice", now, {}, { 5, 6 }, 0.4, 45);
    move("the largest program on the slowest flash", 0x200000, {}, {}, 3, 400);
    printf(failures ? "%d of the copies FAILED\n" : "every copy is whole\n", failures);
    return failures != 0;
}
