#include "emu_lib.h"

static u32	stacks[2][1024];

static void
survivor(void* param)
{
	(void)param;
	task_yield();
	task_yield();
	PASS();
}

/* The task created by task_init returns while another one is still running. */
static void
first(void* param)
{
	(void)param;
	CHECK(task_create(survivor, 0, &stacks[1][1023]) != -1);
}

int
main(void)
{
	task_init(first, 0, &stacks[0][1023]);
	CHECK(!"task_init returned");
	return 0;
}
