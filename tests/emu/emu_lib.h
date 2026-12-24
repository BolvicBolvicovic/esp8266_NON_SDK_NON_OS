#ifndef EMU_LIB_H
#define EMU_LIB_H

#include "esp8266.h"
#include "arena_alloc.h"
#include "multitasking.h"

/* Stops QEMU with the given exit status (semihosting SYS_exit). */
static inline void
emu_exit(u32 status)
{
	register u32	a2 asm("a2") = 1;
	register u32	a3 asm("a3") = status;
	asm volatile ("simcall" :: "r"(a2), "r"(a3));
}

#define CHECK(cond)	do { if (!(cond)) { ets_printf("FAIL: " #cond "\n"); emu_exit(1); } } while (0)
#define PASS()		do { ets_printf("PASS\n"); emu_exit(0); } while (0)

#endif
