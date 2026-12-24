#include "emu_lib.h"

int
main(void)
{
	void*	first = memory_allocate_block();
	void*	second = memory_allocate_block();

	CHECK(first);
	CHECK(second);
	CHECK(first != second);
	PASS();
	return 0;
}
