#!/bin/sh
set -eu
root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
out="${TMPDIR:-/tmp}/jimny-teltonika-codec8-test"
c++ -std=c++17 -Wall -Wextra -Werror -I"$root/include" \
  "$root/src/teltonika_codec8.cpp" "$root/hosttest/teltonika_codec8_test.cpp" \
  -o "$out"
"$out"

power_out="${TMPDIR:-/tmp}/jimny-power-save-policy-test"
c++ -std=c++17 -Wall -Wextra -Werror -I"$root/include" \
  "$root/hosttest/power_save_policy_test.cpp" -o "$power_out"
"$power_out"

outbox_out="${TMPDIR:-/tmp}/jimny-teltonika-outbox-record-test"
c++ -std=c++17 -Wall -Wextra -Werror -I"$root/include" \
  "$root/src/teltonika_outbox_record.cpp" \
  "$root/hosttest/teltonika_outbox_record_test.cpp" -o "$outbox_out"
"$outbox_out"

utc_out="${TMPDIR:-/tmp}/jimny-utc-time-test"
c++ -std=c++17 -Wall -Wextra -Werror -I"$root/include" \
  "$root/src/utc_time.cpp" "$root/hosttest/utc_time_test.cpp" -o "$utc_out"
"$utc_out"
