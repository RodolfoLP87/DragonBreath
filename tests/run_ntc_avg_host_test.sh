#!/bin/sh
set -eu

root="$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)"
out="${TMPDIR:-/tmp}/dragonbreath-pb-ntc-avg-test"

cc -std=c11 -Wall -Wextra -Werror \
  -I"$root/components/pb_ntc/include" \
  -I"$root/components/pb_heater/include" \
  -I"$root/tests/stubs" \
  "$root/tests/pb_ntc_avg_host_test.c" \
  -lm -o "$out"

"$out"

# The production read path has to feed the host-tested average. The dev-board
# backend injects temperatures and does not own this filter.
grep -q 'pb_ntc_avg_push(' "$root/components/pb_ntc/pb_ntc.c"
grep -q 'pb_ntc_avg_mean(' "$root/components/pb_ntc/pb_ntc.c"
