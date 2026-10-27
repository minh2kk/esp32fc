#!/bin/bash
# Build + chạy mọi kịch bản SITL song song. Dùng: bash test/sitl/run.sh  (từ thư mục gốc dự án)
set -e
cd "$(dirname "$0")/../.."
OUT=${TMPDIR:-/tmp}/esp32fc_sitl
g++ -O2 -std=c++17 -pthread -Itest/sitl/shim -Isrc test/sitl/sitl.cpp src/flight.cpp src/rate_loop.cpp src/att_loop.cpp \
    src/calibration.cpp src/autotune_ctl.cpp src/params.cpp -o "$OUT"
fail=0; pids=(); names=$("$OUT" | awk 'NR>1{print $1}')
for s in $names; do "$OUT" "$s" -q > "$OUT.$s.log" 2>&1 & pids+=($!); done
i=0; for s in $names; do if ! wait ${pids[$i]}; then fail=$((fail+1)); fi; i=$((i+1)); sed -n '/^===/,$p' "$OUT.$s.log"; done
echo; [ $fail -eq 0 ] && echo "SITL: tất cả kịch bản ĐẠT" || echo "SITL: $fail kịch bản KHÔNG ĐẠT"
exit $fail
