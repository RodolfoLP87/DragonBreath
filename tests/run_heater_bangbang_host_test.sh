#!/bin/sh
set -eu

root="$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)"
out="${TMPDIR:-/tmp}/dragonbreath-pb-heater-bangbang-test"
heater="$root/components/pb_heater/pb_heater.c"

cc -std=c11 -Wall -Wextra -Werror \
  -I"$root/components/pb_heater/include" \
  -I"$root/tests/stubs" \
  "$root/tests/pb_heater_bangbang_host_test.c" \
  -lm -o "$out"

"$out"

# Production must call the host-tested helpers. Instant samples stay on the
# safety trip; the smoothed chamber temperature is the bang-bang process variable.
grep -q 'pb_heater_bangbang_intent(' "$heater"
grep -q 'pb_heater_bangbang_command(' "$heater"
grep -q 'pb_heater_local_regulation_c(' "$heater"
grep -q 'pb_heater_eval_trip(' "$heater"
grep -q 'pb_ntc_smoothed_c(PB_NTC_CHAMBER)' "$heater"
