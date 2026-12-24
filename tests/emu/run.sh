#!/bin/sh
# usage: run.sh firmware.elf
# Builds the ROM stand-ins for this firmware and runs it in QEMU.
# The exit status is QEMU's: the value passed to the exit simcall, or 124 on timeout.
set -e
here=$(cd "$(dirname "$0")" && pwd)
fw=$1
CC_DIR=${CC_DIR:-$HOME/.esp/tools/xtensa-lx106-elf/bin}
CC=$CC_DIR/xtensa-lx106-elf-gcc
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT

entry=$("$CC_DIR/xtensa-lx106-elf-readelf" -h "$fw" | awk '/Entry/{print $4}')
{
	echo "SECTIONS {"
	for v in debug:10 nmi:20 kernel:30 user:50 double:70 reset:80; do
		echo " .vec_${v%:*} 0x400000${v#*:} : { *(.vec_${v%:*}) }"
	done
	for f in $(sed -n 's/^ rom \([A-Za-z0-9_]*\),.*/\1/p' "$here/rom.S"); do
		addr=$(sed -n "s/.*PROVIDE *( *$f *= *\(0x[0-9a-fA-F]*\).*/\1/p" "$here/../../ld/addr.ld" | head -1)
		echo " .rom_$f $addr : { *(.rom_$f) }"
	done
	echo " .text 0x40010000 : { *(.literal*) *(.text*) }"
	echo " .data 0x3ffc0000 : { *(.data*) } }"
} > "$out/rom.ld"
"$CC" -nostdlib -mtext-section-literals -DENTRY="$entry" -Wl,-e,reset -Wl,-T,"$out/rom.ld" -o "$out/rom.elf" "$here/rom.S"

status=0
timeout 10 "${QEMU:-qemu-system-xtensa}" -M sim -cpu lx106 -nographic -semihosting -monitor none -serial none \
	-device loader,file="$out/rom.elf",cpu-num=0 -device loader,file="$fw" || status=$?
exit $status
