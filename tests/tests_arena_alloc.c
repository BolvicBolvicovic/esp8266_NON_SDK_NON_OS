#include "tests_lib.h"

INTERNAL void
tests_arena_alloc_basic_cycle()
{
	Arena*	arena = arena_new();
	u8*	start = arena->start;
	u8*	end = arena->end;
	u32	mark = arena->sp;

	assert(start);
	assert(end);
	assert((uptr)start != (uptr)arena);

	s32*	s32_array = (s32*)arena_push(arena, sizeof(int) * 15);

	assert(s32_array);

	for (s32 i = 0; i < 15; i++)
	{
		s32_array[i] = i;
	}

	for (s32 i = 0; i < 15; i++)
	{
		assert(s32_array[i] == i);
	}

	arena_pop(arena, mark);
	
	assert(arena->sp == 0);
	assert(arena->start == start);
	assert(arena->end == end);
	assert(arena_delete(arena));
}

INTERNAL void
tests_arena_alloc_null_push()
{
	Arena*	arena = arena_new();
	s32*	s32_array = (s32*)arena_push(arena, 0);
	assert(s32_array == 0);
	assert(arena_delete(arena));
}

INTERNAL void
tests_arena_alloc_pop_bigger_mark()
{
	Arena*	arena = arena_new();
	arena_push(arena, sizeof(s32) * 10);
	u32	mark = arena->sp;
	
	arena_pop(arena, mark + 1);
	assert(arena->sp == mark); // Unchanged
	assert(arena_delete(arena));
}

INTERNAL void
tests_arena_alloc_bounds(void)
{
	Arena*	arena = arena_new();
	u32	capacity = (uptr)arena->end - (uptr)arena->start;

	assert(!arena_push(arena, capacity + 1));
	assert(!arena_push(arena, 0xFFFFFFFF));
	assert(arena->sp == 0);
	assert(arena_push(arena, capacity));
	assert(!arena_push(arena, 1));
	assert(arena_delete(arena));
}

void
tests_arena_alloc(void)
{
	tests_arena_alloc_basic_cycle();
	tests_arena_alloc_null_push();
	tests_arena_alloc_pop_bigger_mark();
	tests_arena_alloc_bounds();
}
