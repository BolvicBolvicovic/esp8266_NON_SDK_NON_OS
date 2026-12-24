# AGENTS.md

Bare-metal framework and ROM function documentation for the ESP8266 (Xtensa LX106, call0 ABI). No SDK, no RTOS.

## Layout

- `lib/esp8266.h`: ROM function declarations and register definitions
- `lib/memory.*`: fixed-size (4 KB) block allocator
- `lib/arena_alloc.h`: header-only arena allocator on top of it
- `lib/multitasking.*`, `lib/context_switch.S`: cooperative multitasking
- `start.c`: entry point (`call_user_start1`); `user/main.c`: application
- `ld/addr.ld`: ROM addresses; `ld/app.ld`: memory layout
- `tests/*.c`: host unit tests; `tests/emu/`: tests run in QEMU

## Commands

```bash
make CC_DIR=/usr/bin            # Build the firmware
make tests                      # Host unit tests (needs gcc-multilib)
make emu-tests CC_DIR=/usr/bin  # Xtensa tests in QEMU (needs qemu-system-xtensa)
make flash                      # Needs a board and esptool.py
```

Toolchain setup is in `README.md`. Run `make clean` after changing a header: objects do not track header dependencies.

Run both test targets before calling a change done.

## Code style

- Tabs for indentation. Return type on its own line in definitions.
- Use the types from `c_types.h` (`u8`, `u32`, `s32`, `uptr`), and `INTERNAL` for file-local functions.
- Document ROM functions with the `Name` / `Address` / `Description` comment described in `README.md`. Do not guess: say when behaviour or a signature is uncertain.

## Things to know

- `task_stack_frame` and the `XT_STK_*` offsets in `context_switch.S` must change together.
- Tasks are cooperative. Ready tasks form a ring through `next`; `_task_ready_tail->next` is the running task.
- Inline assembly that writes a register must list it as clobbered (`a0` holds the return address).
- Host tests stub out the context switch, so test multitasking changes in `tests/emu/`.

## Emulator limits

`tests/emu/rom.S` stands in for the ROM. It only has the functions used so far: add a `rom` line when code calls a new one. `ets_printf` prints the format string without substituting arguments. `ets_delay_us` does not wait and stops QEMU after 8 calls. Peripherals behave as plain RAM, so timing, interrupts, the watchdog and real hardware behaviour are not covered. Never claim something works on hardware from an emulator run.
