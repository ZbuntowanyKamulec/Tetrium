#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
# FP C benchmarks (TetriumDX; OpenWatcom -fpi87 -fp3 builds in bench/fp*.com, bench/c/build.sh
# fpwhet fplin fpfft fpnbody fpmand): each in lockstep with 86Box (random bus timing; the
# transcendentals' results go from the DUT into the model, +fpser), then free-running with its
# output checked (the values that depend on a transcendental by their decimals only).
cd "$(dirname "$0")/.."
SIM=${SIM:-build/sim/Vtetrium_core}
declare -A want=( [fpwhet]="m11 = 0.753218" [fplin]="sum = 32.000000 [4040000000000000]"
                  [fpfft]="bin17r = 32.000000 [4040000000000000]" [fpnbody]="e0 = -0.169075"
                  [fpmand]="sum = 399018, sumd = 28931" )
pass=0; n=0
for b in fpwhet fplin fpfft fpnbody fpmand; do
  n=$((n+1))
  lk=$($SIM -k -rb bench/$b.com 2>&1 | tail -1)
  out=$($SIM -b -con bench/$b.com 2>&1)
  if echo "$lk" | grep -q "LOCK OK" && echo "$out" | grep -qF "${want[$b]}" && ! echo "$out" | grep -qE "MISMATCH|TIMEOUT"; then
    pass=$((pass+1))
    echo "$b: $(echo "$lk" | grep -o 'cycles=[0-9]* .*') / $(echo "$out" | grep -o 'cycles=[0-9]*' | tail -1) free"
  else echo "FAIL $b: $lk"; echo "$out" | head -5; fi
done
echo "FP benchmarks OK: $pass / $n"
