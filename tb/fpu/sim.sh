#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
# build the FPU unit simulator (build/fpusim/Vtetrium_fpu)
cd "$(dirname "$0")/../.." && G=$PWD/rtl/gen && python3 ucode/fpucode.py -o rtl/gen >/dev/null &&
verilator --cc --exe --build -O3 -j 8 -Wno-fatal -Wno-WIDTH -Wno-UNUSED -Irtl/gen -DSIM --top-module tetrium_fpu \
  -GROM_FILE="\"$G/fpu_rom.hex\"" -GDISP_FILE="\"$G/fpu_disp.hex\"" -GKON_FILE="\"$G/fpu_kon.hex\"" -CFLAGS -O2 --Mdir build/fpusim \
  rtl/tetrium_prims.sv rtl/tetrium_fpu.sv $PWD/tb/fpu/tb_fpu.cpp > build/fpusim.log 2>&1 || { grep -m5 -A3 -i error build/fpusim.log; exit 1; }
