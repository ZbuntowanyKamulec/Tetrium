#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
# x87 tests (TetriumDX):
#   unit      the FPU alone (tb/fpu/tb_fpu.cpp) against vector sets from 86Box's i486DX
#             (tb/fpu/x87vec.c, deterministic per seed), each set run plain, with commands
#             offered while the unit runs (-b) and with random gaps (-a)
#   directed  tests/fpu/*.s in lockstep, fixed and random bus timing (-rb)
#   forms     tests/fpu/genforms.py programs (every form, random operands), seeds 1-96, -rb
# usage: tests/fpu.sh [unit | directed | forms ...]      (default: all three; SIM=..., JOBS=...)
set -u
cd "$(dirname "$0")/.."
SIM=${SIM:-build/sim/Vtetrium_core}
JOBS=${JOBS:-$(nproc)}
O=${FPUOUT:-build/fpu}
mkdir -p "$O"
FAIL=0

unit() {
  make -s build/x86ref/libx86ref.a || return 1
  gcc -O2 -Itb/x86ref tb/fpu/x87vec.c build/x86ref/libx86ref.a -lstdc++ -lm -lpthread -o "$O/x87vec" || return 1
  tb/fpu/sim.sh || { echo "unit: FPU testbench build failed"; return 1; }
  local X=$O/x87vec V=$O/vec f
  mkdir -p "$V"
  # phase 1 (arithmetic, loads / stores) and the instruction blocks A-F (-g 2-7), -o: ordinary operands
  $X -s 1 -n 5000 > $V/v1.txt
  for s in 2 3 4; do $X -s $s -n 20000 > $V/v$s.txt; done
  $X -s 7 -n 100000 > $V/v7.txt; $X -o -s 11 -n 20000 > $V/vo.txt
  $X -g 2 -s 1 -n 20000 > $V/va1.txt; for s in 2 3; do $X -g 2 -s $s -n 30000 > $V/va$s.txt; done
  $X -g 2 -o -s 4 -n 10000 > $V/vao.txt
  for s in 1 2; do $X -g 3 -s $s -n 20000 > $V/vb$s.txt; done
  $X -g 4 -s 1 -n 20000 > $V/vc1.txt; $X -g 4 -s 2 -n 30000 > $V/vc2.txt; $X -g 4 -o -s 3 -n 10000 > $V/vco.txt
  $X -g 4 -b -f fist -s 41 -n 20000 > $V/vci.txt
  $X -g 5 -s 1 -n 20000 > $V/vd1.txt; $X -g 5 -s 2 -n 40000 > $V/vd2.txt; $X -g 5 -o -s 3 -n 5000 > $V/vdo.txt
  $X -g 6 -s 1 -n 20000 > $V/ve1.txt; $X -g 6 -s 2 -n 60000 > $V/ve2.txt; $X -g 6 -o -s 3 -n 5000 > $V/veo.txt
  $X -g 7 -s 1 -n 3000 > $V/vf1.txt; $X -g 7 -s 2 -n 40000 > $V/vf2.txt; $X -g 7 -o -s 3 -n 5000 > $V/vfo.txt
  # transcendentals (-g 8)
  $X -g 8 -f f2xm1 -s 1 -n 3000 > $V/vt_f2x.txt
  for f in fsin fcos fsincos fptan; do $X -g 8 -f $f -s 2 -n 2000 > $V/vt_$f.txt; done
  for f in fyl2x fyl2xp1; do $X -g 8 -f $f -s 2 -n 3000 | grep "# $f\$" > $V/vt_$f.txt; done
  $X -g 8 -f fpatan -s 2 -n 6000 > $V/vt_fpatan.txt
  for f in f2xm1 fsin fcos fsincos fptan; do
    ($X -g 8 -f $f -s 11 -n 5000 | grep "# $f\$"; $X -g 8 -f $f -s 12 -n 2000 -o | grep "# $f\$") > $V/vt2_$f.txt
  done
  for f in fyl2x fyl2xp1 fpatan; do
    ($X -g 8 -f $f -s 11 -n 8000 | grep "# $f\$"; $X -g 8 -f $f -s 12 -n 3000 -o | grep "# $f\$") > $V/vt2_$f.txt
  done
  for v in $V/v*.txt; do for f in "-" -b -a; do echo "$v $f"; done; done |
    xargs -P "$JOBS" -n 2 sh -c 'f=$1; [ "$f" = - ] && f=""; echo "$(basename $0) $f: $(build/fpusim/Vtetrium_fpu $0 $f 2>&1 | head -1)"' \
    | sort > "$O/unit.txt"
  local n ok; n=$(wc -l < "$O/unit.txt"); ok=$(grep -c " 0 failed" "$O/unit.txt")
  echo "unit: $ok / $n set runs passed ($(ls $V/v*.txt | wc -l) sets x plain / -b / -a)"
  grep -v " 0 failed" "$O/unit.txt" | head -5
  [ "$ok" = "$n" ]
}

directed() {
  mkdir -p "$O/tfpu"
  local t ok=0 n=0
  for t in basic fpm1 ovl forms env mf; do
    as --32 -o "$O/tfpu/$t.o" tests/fpu/$t.s && objcopy -O binary "$O/tfpu/$t.o" "$O/tfpu/$t.com" || return 1
  done
  d1() { local l=""; [ $1 = basic ] && l="-l 2"     # (basic: bus latency 2)
    echo "$1 ${2#-}: $(timeout 900 $SIM -k $l ${2#-} $O/tfpu/$1.com 2>&1 | tail -1 | cut -c1-120)"; }
  export -f d1; export O SIM
  for t in basic fpm1 ovl forms env mf; do echo "$t -"; echo "$t -rb"; done |
    xargs -P "$JOBS" -n 2 bash -c 'd1 "$@"' _ | sort > "$O/directed.txt"
  n=$(wc -l < "$O/directed.txt"); ok=$(grep -c "LOCK OK" "$O/directed.txt")
  echo "directed: $ok / $n runs in lockstep"
  grep -v "LOCK OK" "$O/directed.txt" | head -5
  [ "$ok" = "$n" ]
}

forms() {
  mkdir -p "$O/gf"
  gf1() { local b=$O/gf/g$1$2
    python3 tests/fpu/genforms.py $1 $2 > $b.s && as --32 -o $b.o $b.s && objcopy -O binary $b.o $b.com &&
    echo "$1$2 $($SIM -k -rb $b.com 2>&1 | tail -1)"; }
  export -f gf1; export O SIM
  for s in $(seq 1 96); do echo "$s u"; echo "$s n"; done | xargs -P "$JOBS" -n 2 bash -c 'gf1 "$@"' _ > "$O/genforms.txt" 2>&1
  local n ok; n=$(wc -l < "$O/genforms.txt"); ok=$(grep -c "LOCK OK" "$O/genforms.txt")
  echo "forms: $ok / $n programs in lockstep"
  grep -v "LOCK OK" "$O/genforms.txt" | head -5
  [ "$ok" = "$n" ]
}

make -s sim || exit 1
for s in "${@:-unit directed forms}"; do
  for t in $s; do
    case $t in
      unit|directed|forms) $t || FAIL=1 ;;
      *) echo "unknown: $t (unit, directed, forms)"; exit 2 ;;
    esac
  done
done
[ $FAIL = 0 ] && echo "x87 tests: ALL PASSED" || { echo "x87 tests: FAILED"; exit 1; }
