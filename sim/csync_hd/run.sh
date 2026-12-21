#!/bin/sh
# Verilator 5 bench of rtl/csync_hd.v (csync_525i and csync_prog). Usage: sh run.sh
set -e
here=$(cd "$(dirname "$0")" && pwd)
out=${CS_SIM_OUT:-$(mktemp -d)}
verilator --binary --timing -Wno-fatal -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME -Wno-PINMISSING -Wno-TIMESCALEMOD \
    --top-module tb_csync_hd --Mdir "$out/obj" "$here/../../src/NeoGeo Cart/analogizer/csync_hd.v" "$here/tb_csync_hd.sv" \
    > "$out/build.log" 2>&1 || { cat "$out/build.log"; exit 1; }
"$out/obj/Vtb_csync_hd" | tee "$out/run.log" | grep -E "PASS|FAIL|info"
grep -q "^PASS" "$out/run.log"
