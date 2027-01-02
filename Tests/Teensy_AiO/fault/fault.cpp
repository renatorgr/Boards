/* fault.cpp - the firmware's crash hook (faultHook, zSafety.ino) run on a pretend Cortex-M7 (QEMU, mps2-an500).
   Part of the Teensy harness (README, "The crash hook"). The harness itself builds the firmware for the PC, where the
   hook's assembly does not exist; here it is taken out of zSafety.ino as it is (run.sh) and run on real faults:
   plenty of stack, little stack left, and a stack overflow into the 32 bytes the Teensy core lets nobody touch.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#include <stdint.h>

#define DMAMEM __attribute__((section(".dmabuffers")))
extern "C" {
extern uint32_t _ebss, _estack, _sbss;
void unused_interrupt_vector();
void faultHookC(const uint32_t* frame);
}

static void put(const char* s)                       // semihosting: SYS_WRITE0
{
    register uint32_t r0 asm("r0") = 4;
    register const char* r1 asm("r1") = s;
    asm volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
}
static void num(uint32_t v)
{
    char t[11] = "0x";
    for (int i = 0; i < 8; i++) t[2 + i] = "0123456789ABCDEF"[(v >> (28 - 4 * i)) & 15];
    t[10] = 0;
    put(t);
}
static void quit(bool ok)
{
    register uint32_t r0 asm("r0") = 0x18;           // SYS_EXIT
    register uint32_t r1 asm("r1") = ok ? 0x20026 : 0x20023;
    asm volatile("bkpt 0xAB" : : "r"(r0), "r"(r1));
    for (;;) {}
}

#include "hook.inc"                                  // faultStack and faultHook(), from zSafety.ino

static volatile int      test = 0, bad = 0;
static volatile uint32_t runs = 0, pcSeen = 0, spInC = 0, spThen = 0, spAfter = 0, retSeen = 0;
extern "C" void faultPoint();

// what the firmware does here: pins off and a CAN write; some 300 bytes of stack, all written to
extern "C" __attribute__((used, noinline)) void faultHookC(const uint32_t* frame)
{
    volatile uint32_t use[75];
    for (int i = 0; i < 75; i++) use[i] = 0xA5A5A5A5;
    spInC = (uint32_t)use;
    runs++;
    pcSeen = frame ? frame[6] : 0;
}

static void say(const char* what, bool ok)
{
    put(ok ? "  OK   " : "  BAD  "); put(what);
    put(" (runs "); num(runs); put(", pc "); num(pcSeen); put(", stack used at "); num(spInC); put(", handler sp "); num(spAfter); put(")\n");
    if (!ok) bad++;
}

static void next();
extern "C" __attribute__((used)) void afterCore()    // in place of the core's handler: looks, and starts the next test
{
    const uint32_t low = (uint32_t)&_ebss + 512;
    if (test == 1) say("plenty of stack: the hook runs, with the address of the fault, and the stack goes on as it was",
                       runs == 1 && (pcSeen | 1) == ((uint32_t)faultPoint | 1) && spInC > low && spAfter == spThen - 32);
    if (test == 2) say("200 bytes left: it runs on its own stack, with the address of the fault",
                       runs == 1 && (pcSeen | 1) == ((uint32_t)faultPoint | 1) && (spInC < (uint32_t)&_sbss || spInC > (uint32_t)&_estack) && spAfter == spThen - 32);
    if (test == 3) say("a stack overflow: it runs on its own stack", runs == 1 && (spInC < (uint32_t)&_sbss || spInC > (uint32_t)&_estack));
    next();
}

// the place of the core's handler: its stack pointer noted, then back to thread mode's job with a fresh stack
extern "C" __attribute__((naked, used)) void unused_interrupt_vector()
{
    asm volatile("mov r1, sp\n ldr r0, =_estack\n mov sp, r0\n mov r0, r1\n b coreC\n");
}
static void fromThread() { afterCore(); }
extern "C" __attribute__((used)) void coreC(uint32_t sp)
{
    spAfter = sp;
    *(volatile uint32_t*)0xE000ED28 = 0xFFFFFFFF;    // CFSR, HFSR cleared
    *(volatile uint32_t*)0xE000ED2C = 0xFFFFFFFF;
    static uint32_t frame[8] __attribute__((aligned(8)));
    frame[6] = (uint32_t)fromThread;
    frame[7] = 0x01000000;
    asm volatile("msr psp, %0\n ldr r0, =_estack\n msr msp, r0\n ldr lr, =0xFFFFFFF9\n"
                 "sub sp, sp, #32\n ldr r1, [%0, #24]\n str r1, [sp, #24]\n ldr r1, [%0, #28]\n str r1, [sp, #28]\n bx lr\n" : : "r"(frame) : "r0", "r1");
    for (;;) {}
}

static __attribute__((noinline)) uint32_t deep(volatile uint32_t n) { volatile uint32_t a[12]; a[n % 12] = n; return deep(n + 1) + a[0]; }

static void next()
{
    runs = pcSeen = spInC = spAfter = 0;
    test = test + 1;
    if (test == 1 || test == 2)
    {
        spThen = test == 1 ? (uint32_t)&_estack - 4096 : (uint32_t)&_ebss + 232;      // (the frame takes 32 of them)
        asm volatile("mov sp, %0\n .global faultPoint\n .thumb_func\n faultPoint: udf #0\n" : : "r"(spThen));
    }
    if (test == 3) deep(0);
    put(bad ? "fault: FAILED\n" : "fault: all good\n");
    quit(!bad);
}

extern "C" __attribute__((naked, used)) void dead() { asm volatile("ldr r0, =_estack\n mov sp, r0\n b deadC\n"); }
extern "C" __attribute__((used)) void deadC() { put("  BAD  a fault in the fault\n"); quit(false); }

extern "C" __attribute__((used)) void start()
{
    for (uint32_t* p = &_sbss; p < &_ebss; p++) *p = 0;
    *(volatile uint32_t*)0xE000ED24 |= 7u << 16;     // MemManage, BusFault, UsageFault on, as the Teensy core
    *(volatile uint32_t*)0xE000ED98 = 0;             // MPU region 0: the 32 bytes at _ebss, nobody reads or writes
    *(volatile uint32_t*)0xE000ED9C = (uint32_t)&_ebss;
    *(volatile uint32_t*)0xE000EDA0 = (1u << 28) | (4u << 1) | 1;
    *(volatile uint32_t*)0xE000ED94 = 5;             // on, the rest as it is without the MPU
    asm volatile("dsb\n isb\n");
    next();
}

__attribute__((section(".vectors"), used)) void* const vectors[16] = {
    (void*)&_estack, (void*)start, (void*)dead, (void*)faultHook, (void*)faultHook, (void*)faultHook, (void*)faultHook,
};
