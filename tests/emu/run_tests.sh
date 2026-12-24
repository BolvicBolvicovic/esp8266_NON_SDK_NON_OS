#!/bin/sh
# usage: run_tests.sh blink.elf test.elf...
here=$(cd "$(dirname "$0")" && pwd)
failed=0
blink=$1
shift

# The blink firmware never returns: the ets_delay_us stand-in stops it after 8 calls.
if out=$(sh "$here/run.sh" "$blink") \
	&& [ "$(printf '%s\n' "$out" | grep -cx 'on')" -ge 3 ] \
	&& [ "$(printf '%s\n' "$out" | grep -cx 'off')" -ge 3 ]; then
	echo "ok   blink"
else
	echo "FAIL blink"; printf '%s\n' "$out"; failed=1
fi

for t in "$@"; do
	name=$(basename "$t" .elf)
	status=0
	out=$(sh "$here/run.sh" "$t") || status=$?
	if [ $status -eq 0 ] && printf '%s\n' "$out" | grep -qx PASS; then
		echo "ok   $name"
	else
		echo "FAIL $name (status $status)"; printf '%s\n' "$out"; failed=1
	fi
done
exit $failed
