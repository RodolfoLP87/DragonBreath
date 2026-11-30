#!/bin/sh
set -eu

root="$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)"
out="${TMPDIR:-/tmp}/dragonbreath-pb-heater-stall-test"
heater="$root/components/pb_heater/pb_heater.c"

cc -std=c11 -Wall -Wextra -Werror \
  -I"$root/components/pb_heater/include" \
  -I"$root/tests/stubs" \
  "$root/tests/pb_heater_stall_host_test.c" \
  -lm -o "$out"

"$out"

grep -q 'PB_HEATER_FAULT_STALLED_STR' "$heater"
grep -q 'pb_heater_stall_step(' "$heater"
grep -q 'pb_heater_combine_faults(' "$heater"

# Inside the control tick, the instant safety trip is decided before stalled-heat.
awk '
  /void pb_heater_tick\(/ { in_tick = 1 }
  in_tick && /pb_heater_eval_trip\(/ { eval_line = NR }
  in_tick && /pb_heater_stall_step\(/ { stall_line = NR }
  END {
    if (!(eval_line && stall_line && eval_line < stall_line)) exit 1
  }
' "$heater"
