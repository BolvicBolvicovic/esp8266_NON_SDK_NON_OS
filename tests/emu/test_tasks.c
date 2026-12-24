#include "emu_lib.h"

static u32	stacks[3][1024];
static u32	trace;
static u32	ended;

static inline u32
read_sp(void)
{
	u32	sp;
	asm volatile ("mov %0, a1" : "=r"(sp));
	return sp;
}

/* Appends its digit to the trace on each turn, then returns. */
static void
worker(void* param)
{
	u32	sp = read_sp();

	for (u32 i = 0; i < 3; i++)
	{
		trace = trace * 10 + (u32)param;
		task_yield();
		CHECK(read_sp() == sp);
	}
	ended++;
}

static void
first(void* param)
{
	CHECK(param == (void*)0x1234);
	task_yield(); // Alone: must be a no-op.

	CHECK(task_create(worker, (void*)1, &stacks[1][1023]) != -1);
	CHECK(task_create(worker, (void*)2, &stacks[2][1023]) != -1);

	u32	sp = read_sp();
	while (ended < 2) task_yield();
	CHECK(read_sp() == sp);
	CHECK(trace == 121212);

	// The slots of the ended tasks can be reused.
	trace = 0;
	CHECK(task_create(worker, (void*)3, &stacks[1][1023]) != -1);
	while (ended < 3) task_yield();
	CHECK(trace == 333);
	PASS();
}

int
main(void)
{
	task_init(first, (void*)0x1234, &stacks[0][1023]);
	CHECK(!"task_init returned");
	return 0;
}
