// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 ZbuntowanyKamulec
// TetriumDX x87 FPU: microcoded, one shared datapath (the specification is ucode/fpmodel.py).
//
//  * register RAM 256 x 83 (two copies, one per read port): the stack R0-R7 (80-bit), the
//    temporaries T0-T3 (8-11), the FLD constants (16-31) and the transcendental constants (32-255,
//    {s, e[14:0], m[66:0]}); TOP, empty bits, CW, SW
//  * unpacked working registers X, Y, R: sign, 18-bit exponent (extended bias), 68-bit
//    significand m[67:0] (m[66] = integer bit, m[2:0] guard / round / sticky), class
//  * one 68-bit adder (ADD, HADD, NEGR, rounding, compares), a 68 x 68 multiplier in DSP blocks (the
//    product 2 cycles after the launch), a 68-bit shifter (right with sticky / left by the leading-zero
//    count), divide / square root one bit per cycle, held sequencer
//  * microcode ROM 1536 x 40 and dispatch ROM 1024 x 12 in block RAM (ucode/fpucode.py)
//
// Command: cmd_op = opcode & 7 (D8-DF), cmd_modrm, cmd_mem = the memory operand (up to 80 bits;
// m16 / m32 integers sign-extended to 32 bits in cmd_mem[63:32]).
// 'done' pulses when the instruction has finished; st_v / st_d: its memory store data (held until
// st_ack; a further store waits). FLDENV / FRSTOR take their items through cmd_mem (in_v, in_ack
// registered: an item is taken one cycle before; the command held stable meanwhile), FSTENV / FSAVE
// give theirs as stores. Items: FSTENV TW CW SW, FSAVE TW CW SW ST(0)-ST(7), FLDENV SW CW TW,
// FRSTOR SW CW ST(0)-ST(7) TW (the integration builds the memory layouts).
module tetrium_fpu #(
    parameter ROM_FILE  = "fpu_rom.hex",
    parameter DISP_FILE = "fpu_disp.hex",
    parameter KON_FILE  = "fpu_kon.hex"
) (
    input  logic         clk,
    input  logic         rst,
    // the uop in the stage before (opcode & 7, modrm; nx_adv: it moves on at this edge): the dispatch
    // ROM is read ahead, so a command's first word is read in the cycle it is accepted
    input  logic [2:0]   nx_op,
    input  logic [7:0]   nx_modrm,
    input  logic         nx_adv,
    input  logic         cmd_v,
    input  logic [2:0]   cmd_op,
    input  logic [7:0]   cmd_modrm,
    input  logic [79:0]  cmd_mem,
    output logic         busy,
    output logic         last,          // the last word executes (done follows)
    output logic         quick,         // the command offered needs no microcode (taken in its cycle)
    output logic         nx_quick,      // nx_op / nx_modrm would be quick in the present state
    output logic         full,          // a command waits in the buffer (offered while busy: taken when idle)
    output logic         safe,          // the running instruction can raise no exception CW unmasks (from its
                                        // second cycle; never while idle)
    output logic         wblk,          // full || (busy && !safe), registered (exec's x87 wait: fp_wt)
    output logic         es_n,          // SW.ES as it stands once the running instruction ends now (SW.ES idle)
    output logic [1:0]   done,          // instructions ended (2: a quick FXCH taken in the last word's cycle)
    output logic         st_v,
    output logic [79:0]  st_d,
    input  logic         st_ack,
    input  logic         in_v,
    output logic         in_ack,
    output logic [15:0]  o_cw,
    output logic         o_cwm,         // CW masks every exception (registered: CW[5:0] all set)
    output logic [15:0]  o_sw,
    output logic [7:0]   o_empty
`ifdef SIM
    // state writes for the unit tests: a register, CW / SW / empty bits
    , input  logic         ld_rv,
    input  logic [2:0]   ld_ri,
    input  logic [79:0]  ld_rd,
    input  logic         ld_sv,
    input  logic [15:0]  ld_cw,
    input  logic [15:0]  ld_sw,
    input  logic [7:0]   ld_empty,
    output logic [639:0] dbg_rf
`endif
);
`include "fpu_defs.svh"

  // ------------------------------------------------------------------ constants
  localparam logic [2:0] CZERO = 3'd0, CDEN = 3'd1, CNORM = 3'd2, CINF = 3'd3, CQNAN = 3'd4,
                         CSNAN = 3'd5, CUNS = 3'd6;
  // pending exceptions: IE DE ZE OE UE PE SF in bits 6:0, C1 in bit 7 (status word bit 9)
  localparam logic [7:0] IE = 8'h01, DE = 8'h02, ZE = 8'h04, OE = 8'h08, UE = 8'h10,
                         PE = 8'h20, SF = 8'h40, C1 = 8'h80;

  typedef struct packed {
    logic               z;      // the raw exponent field was 0 (rebuilds the raw word: XRAW)
    logic [2:0]         c;
    logic               s;
    logic signed [17:0] e;
    logic [67:0]        m;
  } ur_t;

  function automatic ur_t unpack80(input logic [79:0] w);
    ur_t r;
    r.s = w[79];
    r.m = {1'b0, w[63:0], 3'b000};
    r.e = {3'b000, w[78:64]};
    r.z = w[78:64] == 15'd0;
    if (w[78:64] == 15'd0) begin
      r.c = (w[63:0] == 64'd0) ? CZERO : CDEN;
      r.e = (w[63:0] == 64'd0) ? 18'sd0 : 18'sd1;
    end else if (!w[63])
      r.c = CUNS;
    else if (w[78:64] == 15'h7FFF)
      r.c = (w[62:0] == 63'd0) ? CINF : (w[62] ? CQNAN : CSNAN);
    else
      r.c = CNORM;
    return r;
  endfunction

  function automatic logic [79:0] pack80(input ur_t r);
    logic [14:0] ex;
    ex = (r.e == 18'sh7FFF) ? 15'h7FFF : (r.m[66] ? r.e[14:0] : 15'd0);
    // (an unmasked underflow beyond the bias: softfloat ORs the 16-bit exponent into the sign)
    return {r.s | (r.m[66] && r.e[15] && r.e != 18'sh7FFF), ex, r.m[66:3]};
  endfunction

  // b: the exponent rebiased to the format (the rounding's R.e - r_b)
  function automatic logic [79:0] packmem(input logic [2:0] f, input ur_t r, input logic [17:0] b);
    if (f == 3'd1)
      return {48'd0, r.s, (r.e == 18'sh7FFF) ? 8'hFF : (r.m[66] ? b[7:0] : 8'd0), r.m[65:43]};
    return {16'd0, r.s, (r.e == 18'sh7FFF) ? 11'h7FF : (r.m[66] ? b[10:0] : 11'd0), r.m[65:14]};
  endfunction

  // 86Box FPU_exception_record(): the result is written for these pending exceptions
  function automatic logic wok(input logic [7:0] p, input logic [15:0] c, input logic store);
    logic [5:0] u;
    u = p[5:0] & ~c[5:0];
    if (p[0] || p[2]) return !(u[0] || u[2]);
    if (p[1] && u[1]) return 1'b0;
    return !(store && (u[3] || u[4]));
  endfunction

  function automatic logic [15:0] commit(input logic [15:0] sw0, input logic [7:0] p,
                                         input logic [15:0] c, input logic store);
    logic [15:0] s, old, pb;
    logic [5:0]  u;
    s   = sw0 & ~16'h0200;
    old = s;
    pb  = {6'd0, p[7], 2'b00, p[6:0]};
    u   = p[5:0] & ~c[5:0];
    if (p[0] || p[2]) u = u & 6'h05;
    if (u != 6'd0) s = s | 16'h8080;
    if (p[0]) begin
      s = s | pb;
      if (p[6] && !p[7]) s = s & ~16'h0200;
    end else if (p[2])
      s = s | 16'h0004;
    else if (p[1] && u[1])
      s = s | 16'h0002;
    else begin
      s = s | pb;
      if (p[5] && !p[7]) s = s & ~16'h0200;
      if (store && (u[3] || u[4])) begin
        s = s & ~16'h0200;
        if (!old[5]) s = s & ~16'h0020;
      end
    end
    return s;
  endfunction

  // ------------------------------------------------------------------ state
  logic [15:0] cw, sw;
  logic        cwm;            // (cw[5:0] == 3Fh, kept with every CW write: exec's issue / wait logic)
  logic [2:0]  top;
  logic [7:0]  empty;
  ur_t         X, Y, R;
  ur_t         ldx, ldy;        // unpacked loads (X: stack or memory, Y: stack)
  ur_t         ux, uy, um;      // the register stack reads for X / Y (ST(0) / ST(i)), the memory operand
  logic        swp;             // the instruction's ports swapped: X reads ST(i), Y reads ST(0)
  logic [7:0]  pend;
  logic        sf, ovf, denc, dmode, tiny, lt, gt, uadj, oadj;
  logic        rnf;             // RND: the largest exponent without overflow (rounded by RNDF)
  logic        ebig_r;          // (FC_EBIG: the exponent adder's last result > DFFEh)
  logic        borrow, negp;    // ADD left a negative significand (NEGR next)
  logic        cmpq;            // the next CMPM compares X - Y (set by CMPE / QUIET Y)
  logic        rzf;             // R = 0 after ADD / NEGR (RZ)
  logic        zadd;            // the last word run was an ADD (not HADD) with an exact zero sum: RND's sign
  wire         nn_r = !rzf && !R.m[67] && !R.m[66];     // (R nonzero, not normalized)
  logic        bzr_c;           // BZR: BZN, or a nonzero R that RND would leave special (RNDW cannot end)
  // RNDW's register write, one cycle after its word (R rounded at its edge): the entry (pw_a) and valid
  logic        pw_v;
  logic [2:0]  pw_a;
  logic [2:0]  ii;
  logic        kmode;           // FLD constant: ST(i) reads the constant table
  logic [79:0] mem;             // the memory operand in the 80-bit layout
  logic signed [17:0] m_den;    // its exponent when denormal (an integer: DEN class too)
  logic        mfu;             // FLDU: an m32 / m64 operand neither normal nor zero (from cmd_mem's fields,
                                // beside the conversion: no class decode of mem in the condition mux)
  logic        mint;            // an integer memory operand (sign in m[67])
  logic [1:0]  isz;             // integer store size: 0 m16, 1 m32, 2 m64
  logic        sq, dstk;        // DIVL: square root (the adder subtracts R), sticky (remainder never 0)
  logic        rem;             // DIVL: FPREM's partial remainder (rcnt + 1 steps, R kept)
  logic [6:0]  rcnt;
  logic [1:0]  lm;              // DIVL loop mode (rem set): 0 FPREM, 1 FBLD, 2 FBSTP, 3 tag word
  logic        b0r;             // FBLD: the digit's low bit (subtracted with 2 x R)
  logic        bcdf;            // FBLD: the memory operand is BCD (DEN class, exponent 16449)
  logic [2:0]  qh;              // FPREM: the last three quotient bits
  logic        d67;             // DIVL: DIV67, the last bit at R.m[0]
  logic        ka, kb;          // the ports read the register RAM at the K pointers (constants, temporaries)
  logic [7:0]  kpa, kpb;
  logic [2:0]  uf;              // microcode flags f0-f2
  // rename map: absolute register (TOP + i) -> its register RAM entry; FXCH swaps two entries
  // (quick) instead of the two registers, the empty bits stay with the absolute registers
  logic [2:0]  rmap [0:7];
  logic        run;
  (* preserve *) logic run_o;   // run's copy for busy (exec's hold logic: away from the unit's own fan-out)
  (* preserve *) logic run_r;   // run's copy for R.m's exec (exec_r: off exec's fanout of 327)
  logic        exec_r;
  logic        e0, ei;          // ST(0) / ST(i) empty (registered: the next word's ports)
  logic [2:0]  ms_cnt;          // multiplier / shifter: cycles until its result lands (0: none runs)
  logic        acc, qk;         // a command taken (idle, or in the last word's cycle); quick (FXCH)

  assign o_cw = cw;
  assign o_cwm = cwm;
  assign o_sw = {sw[15:14], top, sw[10:0]};
  assign o_empty = empty;
`ifdef SIM
  logic [79:0] rf_sh [0:7];     // (a copy of the register stack for the testbench)
  always_comb for (int k = 0; k < 8; k++) dbg_rf[k*80 +: 80] = rf_sh[rmap[k]];
`endif

  // ------------------------------------------------------------------ microcode
  logic [10:0] rom_a, upc;
  logic [11:0] dsp_q;           // {ports swapped, first address}
  logic [39:0] uir;
  logic [11:0] dsp_sv, dsp_e;   // (dsp_e: the dispatch of the command now offered)
  logic        nx_new;          // the offered command's uop arrived at the last edge (dsp_q is its dispatch)
  // one-entry command buffer: a command offered while the unit runs waits here and is taken once the
  // unit is idle (exec offers one only while the buffer is empty; c_* is the command taken / looked at)
  logic        bv;
  logic [2:0]  b_op;
  logic [7:0]  b_modrm;
  logic [79:0] b_m80;          // (the operand as converted when buffered: cm80)
  logic        b_fu, cm_fu;     // (FLDU of the buffered / offered operand)
  logic [79:0] cm80;           // cmd_mem in the 80-bit layout (cmd_op's format)
  logic [11:0] b_dsp;
  wire         c_v     = cmd_v || bv;
  wire  [2:0]  c_op    = bv ? b_op : cmd_op;
  wire  [7:0]  c_modrm = bv ? b_modrm : cmd_modrm;
  wire  [79:0] c_m80   = bv ? b_m80 : cm80;   // (converted ahead of the buffer mux: cmd_mem -> mem is the long path)
  assign full = bv;
  tetrium_rom #(.AW(11), .N(1536), .DW(40), .FILE(ROM_FILE)) u_rom (.clk(clk), .re(1'b1), .addr(rom_a), .q(uir));
  tetrium_rom #(.AW(10), .DW(12), .FILE(DISP_FILE)) u_disp (.clk(clk), .re(1'b1),
      .addr({nx_modrm[7:6] == 2'b11, nx_op, nx_modrm[5:3], nx_modrm[7:6] == 2'b11 ? nx_modrm[2:0] : 3'd0}),
      .q(dsp_q));
  wire [11:0] dsp_o = nx_new ? dsp_q : dsp_sv;   // (the dispatch of the uop exec offers now)
  always_ff @(posedge clk) begin
    nx_new <= nx_adv && !rst;
    if (nx_new) dsp_sv <= dsp_q;
    if (rst || !run || acc) bv <= 1'b0;           // (!run: taken now, by the accept below)
    else if (cmd_v && !bv) begin
      bv <= 1'b1;
      b_op <= cmd_op; b_modrm <= cmd_modrm; b_m80 <= cm80; b_fu <= cm_fu; b_dsp <= dsp_o;
    end
  end
  assign dsp_e = bv ? b_dsp : dsp_o;
  // the command's ST(i) index and constant mode (registered when accepted; the first word's reads are
  // addressed in that cycle)
  // (the D9 F0-FF group: ST(i) = ST(1); ST(0) for F2XM1 FPTAN FSINCOS FSIN FCOS: Y reads it too)
  wire [2:0]  ii_c = (c_op == 3'd1 && c_modrm[7:4] == 4'hF) ? ((c_modrm == 8'hF0 || c_modrm == 8'hF2 ||
                     c_modrm == 8'hFB || c_modrm[3:1] == 3'b111) ? 3'd0 : 3'd1) : c_modrm[2:0];
  wire        kmode_c = c_op == 3'd1 && c_modrm[7:3] == 5'b11101;
  wire [2:0]  ii_e    = run ? ii : ii_c;

  wire [5:0]  u_op   = uir[5:0];
  wire [2:0]  u_a    = uir[8:6];
  wire [2:0]  u_b    = uir[11:9];
  wire [7:0]  u_imm  = uir[19:12];
  wire [2:0]  u_seq  = uir[22:20];
  wire [5:0]  u_cond = uir[28:23];
  wire [10:0] u_addr = uir[39:29];

  // ------------------------------------------------------------------ conditions
  wire pushf = !empty[top - 3'd1];
  // integer stores: the rounded magnitude above the size (R.e odd: rounded up to 2^64), the sign bit
  // (registered: IHI / ISGN at least two words after the write of R, checked by fpmodel.py)
  wire i_hi32 = |R.m[66:35];
  wire i_hi16 = |R.m[34:19];
  wire ihi_c  = R.e[0] || ((isz == 2'd0) ? (i_hi16 || i_hi32) : (isz == 2'd1) ? i_hi32 : 1'b0);
  wire isb_c  = (isz == 2'd0) ? R.m[18] : (isz == 2'd1) ? R.m[34] : R.m[66];
  logic ihi_r, isb_r;
  always_ff @(posedge clk) begin
    ihi_r <= ihi_c;
    isb_r <= isb_c;
  end
  // STM INTN (FIST(P) fast path, right after RNDF INT): the range from R directly (the bits below the sign
  // bit: a negative magnitude may be 2^(n-1) exactly); iov -> the integer indefinite, IE alone pending
  wire i_lo16 = |R.m[17:3];
  wire i_lo32 = |R.m[33:18];
  wire i_lo64 = |R.m[65:34];
  wire i_lo   = i_lo16 || (isz != 2'd0 && i_lo32) || (isz == 2'd2 && i_lo64);
  // (ibig_q: LD XR PD (FIST's fast path) found X.e > 403Eh, no integer: the indefinite as fist_inv's)
  logic ibig_q;
  wire iov    = ihi_c || ibig_q || (isb_c && (!X.s || i_lo));
  wire stmi   = (u_op == FO_STM) && (u_a == 3'd7);
  wire xnan = (X.c == CQNAN) || (X.c == CSNAN), ynan = (Y.c == CQNAN) || (Y.c == CSNAN);
  // X.e against constants: a group of its own, selected last (X.e -> compare -> one 2:1, not the leaves of
  // the 64-way mux)
  logic cnd, cnd_b, xcnd;
  always_comb
    case (u_cond)
      FC_IBIG: xcnd = X.e > 18'sd16446;
      FC_XGE1: xcnd = X.e >= 18'sh3FFF;
      FC_XGEH: xcnd = X.e >= 18'sh3FFE;
      FC_XOOR: xcnd = X.e >= 18'sh403E;
      FC_XTNY: xcnd = X.e <= 18'sh3FBB;
      FC_XLTQ: xcnd = X.e <= 18'sh3FFC;
      // (the exponent difference: the same kind, here too)
      FC_DLT:  xcnd = dxy[17] && !(&dxy[16:0]);     // (d < -1, d = -1, d >= 64 by bits)
      FC_DM1:  xcnd = &dxy;
      FC_DBIG: xcnd = dx_big;
      default: xcnd = X.e <= 18'sh3FFB;    // FC_XLTE
    endcase
  wire xcg = (u_cond == FC_IBIG) || (u_cond == FC_XGE1) || (u_cond == FC_XGEH) || (u_cond == FC_XOOR) ||
             (u_cond == FC_XTNY) || (u_cond == FC_XLTQ) || (u_cond == FC_XLTE) ||
             (u_cond == FC_DLT) || (u_cond == FC_DM1) || (u_cond == FC_DBIG);
  assign cnd = xcg ? xcnd : cnd_b;
  always_comb begin
    case (u_cond)
      FC_T:      cnd_b = 1'b1;
      FC_SF:     cnd_b = sf;
      FC_PUSHF:  cnd_b = pushf;
      FC_XZ:     cnd_b = X.c == CZERO;
      FC_YZ:     cnd_b = Y.c == CZERO;
      FC_XD:     cnd_b = X.c == CDEN;
      FC_YD:     cnd_b = Y.c == CDEN;
      FC_XI:     cnd_b = X.c == CINF;
      FC_YI:     cnd_b = Y.c == CINF;
      FC_XN:     cnd_b = xnan;
      FC_YN:     cnd_b = ynan;
      FC_XSN:    cnd_b = X.c == CSNAN;
      FC_YSN:    cnd_b = Y.c == CSNAN;
      FC_XU:     cnd_b = X.c == CUNS;
      FC_UNS2:   cnd_b = (X.c == CUNS) || (Y.c == CUNS);
      FC_NAN2:   cnd_b = xnan || ynan;
      FC_XSPC:   cnd_b = X.c != CNORM;
      FC_DEN2:   cnd_b = (X.c == CDEN) || (Y.c == CDEN);
      FC_ZERO2:  cnd_b = (X.c == CZERO) || (Y.c == CZERO);
      FC_BORROW: cnd_b = borrow;
      FC_RZ:     cnd_b = rzf;
      FC_OVF:    cnd_b = ovf;
      FC_DENC:   cnd_b = denc;
      FC_SGNNE:  cnd_b = X.s != Y.s;
      FC_LT:     cnd_b = lt;
      FC_GT:     cnd_b = gt;
      FC_IEUM:   cnd_b = !cw[0];
      FC_PUSHE:  cnd_b = pushf || ei;           // (FLD ST(i) in one word: no LD sets sf)
      FC_SPEC2:  cnd_b = sf || (X.c != CNORM) || (Y.c != CNORM);
      // (one zero operand takes the ADD / MUL / compare fast paths; a class neither NORM (2) nor ZERO (0):
      //  bit 0 or bit 2)
      FC_SPCZ:   cnd_b = sf || X.c[0] || X.c[2] || Y.c[0] || Y.c[2] || (X.c == CZERO && Y.c == CZERO);
      FC_RSPC:   cnd_b = ovf || denc || uadj || oadj || rnf;
      FC_BADJ:   cnd_b = uadj || oadj;
      FC_FLDU:   cnd_b = pushf || mfu;      // (the memory operand neither normal nor zero: um.c[0] || um.c[2])
      FC_SFX:    cnd_b = sf || (X.c != CNORM);
      FC_SFXZ:   cnd_b = sf || X.c[0] || X.c[2];
      FC_PUSHSF: cnd_b = pushf || sf;
      FC_E0:     cnd_b = e0;
      FC_EI:     cnd_b = ei;
      FC_RNEG:   cnd_b = R.m[67];
      FC_SQX:    cnd_b = sf || (X.c != CNORM) || X.s;
      FC_QODD:   cnd_b = qh[0];
      FC_XPD:    cnd_b = (X.c == CDEN) && X.m[66];
      FC_YS:     cnd_b = Y.s;
      FC_EBIG:   cnd_b = ebig_r;     // (R.e > DFFEh, from the exponent adder: the word after FSCALE's MOV)
      FC_XS:     cnd_b = X.s;
      FC_IHI:    cnd_b = ihi_r;
      FC_ISGN:   cnd_b = X.s ? (!rzf && !isb_r) : isb_r;
      // (transcendentals: X's magnitude ranges, the quotient bit 1, the microcode flags, a blocked write)
      FC_Q1:     cnd_b = qh[1];
      FC_F0:     cnd_b = uf[0];
      FC_F1:     cnd_b = uf[1];
      FC_F2:     cnd_b = uf[2];
      FC_WRB:    cnd_b = !wok(pend, cw, 1'b0);
      FC_BZN:    cnd_b = borrow || nn_r;    // (a borrow or a cancellation: NEGR / NORM before RND; an exact
                                             //  zero sum: RND, the sign by zadd)
      FC_BZR:    cnd_b = bzr_c;
      default:   cnd_b = 1'b0;
    endcase
  end
  wire br_seq = (u_seq == FS_BR) || (u_seq == FS_CALLC) || (u_seq == FS_ENDC);
  wire annul  = br_seq && cnd;

  // ------------------------------------------------------------------ accept overlapped with the last word
  // A command is taken in the cycle of the running instruction's last word (its first word reads in the
  // next cycle: no idle cycle between back-to-back instructions) when that word writes only the stack,
  // the tags, TOP or CC (WR, POP, NOP, CC without C1: the accept's resets do not meet its writes) and
  // ends for sure: END, or ENDC by one of the conditions of a small mux (the big one stays out of the
  // accept's enables).  The command's reads are addressed at the state after the word (rt_n / ri_n: the
  // RAM ports, e0_n / ei_n), a register the word writes is forwarded (fw_a / fw_b below).
  wire [2:0] wr_ph = (u_a == 3'd2) ? top - 3'd1 : top + ((u_a == 3'd1) ? ii : 3'd0);
  wire       wr_ok = u_imm[1] ? !(pend[0] && !cw[0]) : wok(pend, cw, 1'b0);
  wire       wr_t  = u_a[2];
  wire       cc_ok = wok(pend, cw, 1'b0);
  logic      cnd_s;
  always_comb
    case (u_cond)
      FC_RSPC:  cnd_s = ovf || denc || uadj || oadj || rnf;
      FC_SF:    cnd_s = sf;
      FC_E0:    cnd_s = e0;
      FC_PUSHF: cnd_s = pushf;
      FC_PUSHE: cnd_s = pushf || ei;
      FC_FLDU:  cnd_s = pushf || mfu;
      FC_BZR:   cnd_s = bzr_c;
      default:  cnd_s = 1'b1;
    endcase
  // (RNDW: its writes are R, the stack as a WR's and the RND flags, which equal the accept's resets for an
  //  ordinary result; its PE / C1 go into the commit; a WR held by RNDW's register write does not end)
  wire ovl_op = (u_op == FO_WR) || (u_op == FO_POP) || (u_op == FO_NOP) || (u_op == FO_RNDW) ||
                ((u_op == FO_CC) && ((u_a[1:0] == 2'b11) || (u_a[2:1] == 2'b00)));     // (CC 0 1 3 7: no C1)
  wire wr_hold = pw_v && (u_op == FO_WR);
  wire ovl_ok = run && (ms_cnt == 3'd0) && ovl_op && !wr_hold &&
                ((u_seq == FS_END) || ((u_seq == FS_ENDC) && !cnd_s));
  wire ce     = !run || ovl_ok;          // (the ROM and the RAM ports addressed at the command)
  // the last word's stack change (run: valid when ovl_ok, none while idle)
  wire o_wr   = run && ((u_op == FO_WR) || (u_op == FO_RNDW)) && wr_ok && !wr_t;
  wire o_pop  = (o_wr && u_imm[2]) || (run && (u_op == FO_POP) && wok(pend, cw, u_imm[0])) ||
                (run && (u_op == FO_CC) && !u_a[2] && u_imm[2] && cc_ok);
  wire o_push = o_wr && (u_a == 3'd2) && !u_imm[2];
  // the command's ST(0) / ST(i) empty after the word (e0_n / ei_n), per change from registers (the
  // empty bits at TOP, TOP + 1, TOP + ST(i) - 1 .. + 1), the WR's hit (its entry - TOP: 7, ii or 0 by a)
  // and the change selecting last (the ROM -> o_pop / o_push -> 3:1, no TOP adder / 8:1 behind them)
  wire       wh0 = (u_a == 3'd1) ? (ii == 3'd0) : (u_a != 3'd2);                                   // TOP
  wire       wh1 = (u_a == 3'd1) && (ii == 3'd1);                                                   // TOP + 1
  wire       whc = (u_a == 3'd2) ? (ii_c == 3'd7) : (u_a == 3'd1) ? (ii == ii_c) : (ii_c == 3'd0);  // + ST(i)
  wire       whp = (u_a == 3'd2) ? (ii_c == 3'd6) : (u_a == 3'd1) ? (ii == ii_c + 3'd1) : (ii_c == 3'd7);
  wire       e0_n = o_pop  ? (empty[top + 3'd1] && !(o_wr && wh1)) :
                    o_push ? 1'b0 :                                     // (the push's WR fills it)
                             (empty[top] && !(o_wr && wh0));
  wire       ei_n = o_pop  ? ((ii_c == 3'd7) || (empty[top + ii_c + 3'd1] && !(o_wr && whp))) :
                    o_push ? (empty[top + ii_c - 3'd1] && (ii_c != 3'd0)) :
                             (empty[top + ii_c] && !(o_wr && whc));
  // TOP and TOP + ST(i) after the word, one-hot (the rmap swap's enables)
  wire [7:0] oh_t  = 8'd1 << top;
  wire [7:0] oh_i  = 8'd1 << (top + ii_c);
  wire [7:0] oh_tn = o_pop ? {oh_t[6:0], oh_t[7]} : o_push ? {oh_t[0], oh_t[7:1]} : oh_t;
  wire [7:0] oh_in = o_pop ? {oh_i[6:0], oh_i[7]} : o_push ? {oh_i[0], oh_i[7:1]} : oh_i;
`ifdef SIM
  // reference: the empty bits after the word, at TOP / TOP + ST(i) after it
  wire [2:0] top_n = top + (o_pop ? 3'd1 : o_push ? 3'd7 : 3'd0);
  logic [7:0] empty_n;
  always_comb
    for (int j = 0; j < 8; j++)
      empty_n[j] = (empty[j] && !(o_wr && wr_ph == 3'(j))) || (o_pop && top == 3'(j));
  always_ff @(posedge clk)
    if (!rst && ce && c_v && (e0_n != empty_n[top_n] || ei_n != empty_n[top_n + ii_c] ||
                              oh_tn != 8'd1 << top_n || oh_in != 8'd1 << (top_n + ii_c)))
      $fatal(1, "FPU: e0_n / ei_n / one-hot after the word differ from the reference");
`endif
  // the command's ST(0) / ST(i) entries: the candidates for TOP - 1, TOP, TOP + 1 from registers, the
  // last mux by the word's change
  wire [2:0] rt_n  = o_pop ? rmap[top + 3'd1] : o_push ? rmap[top - 3'd1] : rmap[top];
  wire [2:0] ri_n  = o_pop ? rmap[top + ii_c + 3'd1] : o_push ? rmap[top + ii_c - 3'd1] : rmap[top + ii_c];

  // ------------------------------------------------------------------ operands
  // Everything the datapath needs is derived from registers: the register stack is read at
  // ST(0) and ST(i), the memory operand was unpacked at the dispatch (format from the opcode),
  // and the microinstruction only selects (the block RAM's output is late in the cycle).
  // One port per register: X reads ST(0), or ST(i) when the instruction's ports are swapped (a
  // dispatch ROM bit: its loads take X from ST(i) or Y from ST(0)), or the constant table (16-31:
  // {RC-adjusted, index}; L2T + 1 for RC up, the others - 1 for RC down / chop); Y the other one
  // (K mode: a port reads the register RAM at its K pointer: KP sets it, LD / LD2 KINC and HADD
  //  increment kpa; the RAMs are addressed by the pointers' next values, so the word after a change
  //  reads the new entry)
  // (ce: the command's reads; the running instruction's otherwise, by its K pointers)
  function automatic logic kadjf(input logic [2:0] i);
    return (i == 3'd1) ? (cw[11:10] == 2'b10) : cw[10];
  endfunction
  wire [2:0]  p_i  = top + ii_e;
  logic       exec;
  logic       ka_n, kb_n;
  logic [7:0] kpa_n, kpb_n;
  wire  [7:0] kimm = u_a[2] ? {u_imm[7:3], qh} : u_imm;     // (AQ / BQ: an 8-aligned table indexed by qh)
  wire        kinc = ((u_op == FO_LD || u_op == FO_LD2) && u_imm[1]) || (u_op == FO_ADD && u_a[0]);
  always_comb begin
    ka_n = ka; kb_n = kb; kpa_n = kpa; kpb_n = kpb;
    if (exec && kinc) kpa_n = kpa + 8'd1;
    if (exec && u_op == FO_KP)
      case (u_a)
        3'd0, 3'd4: begin ka_n = 1'b1; kpa_n = kimm; end
        3'd1, 3'd5: begin kb_n = 1'b1; kpb_n = kimm; end
        3'd2: begin ka_n = 1'b1; kb_n = 1'b1; kpa_n = u_imm; kpb_n = u_imm ^ 8'd1; end
        default: begin ka_n = 1'b0; kb_n = 1'b0; end
      endcase
  end
  wire [2:0]  r_top = rmap[top], r_i = rmap[top + ii];
  wire [7:0]  pa_r = ka_n ? kpa_n : kmode ? {4'b0001, kadjf(ii), ii} : {5'd0, swp ? r_i : r_top};
  wire [7:0]  pb_r = kb_n ? kpb_n : {5'd0, swp ? r_top : r_i};
  wire [7:0]  pa_c = kmode_c ? {4'b0001, kadjf(ii_c), ii_c} : {5'd0, dsp_e[11] ? ri_n : rt_n};
  wire [7:0]  pb_c = {5'd0, dsp_e[11] ? rt_n : ri_n};
  wire [7:0]  pa = ce ? pa_c : pa_r;
  wire [7:0]  pb = ce ? pb_c : pb_r;
  logic [82:0] rfa, rfb;
  logic        rf_we;
  logic [7:0]  rf_wa;
  logic [82:0] rf_wd;
  // the register RAM in block RAM, one copy per read port: read every cycle (a LD must not
  // directly follow a stack write or TOP change, a temporary not be read within two words of its
  // write: checked by ucode/fpmodel.py), unpacked from the RAM output (m[2:0]: the low bits)
  tetrium_bram_init #(.AW(8), .DW(83), .FILE(KON_FILE)) u_rfa (.clk(clk), .raddr(pa), .rdata(rfa),
      .we(rf_we), .waddr(rf_wa), .wdata(rf_wd));
  tetrium_bram_init #(.AW(8), .DW(83), .FILE(KON_FILE)) u_rfb (.clk(clk), .raddr(pb), .rdata(rfb),
      .we(rf_we), .waddr(rf_wa), .wdata(rf_wd));
  // forwarding: a read at the edge of a write to the same entry (the overlapped first word after the
  // last word's WR; read-during-write is undefined in the M10K) takes the written word (the compare
  // from registers in the read's cycle: ahead of the RAM outputs, the 2:1 at their consumers)
  logic        fq_we;
  logic [7:0]  fq_a, pa_q, pb_q;
  logic [82:0] wd_q;
  always_ff @(posedge clk) begin
    fq_we <= rf_we; fq_a <= rf_wa; wd_q <= rf_wd;
    pa_q <= pa; pb_q <= pb;
  end
  // (RNDW: the next command's reads addressed at its edge, before the write in the next cycle: that entry
  //  from R, rounded there; the other side of the same 2:1, the RAM outputs untouched)
  wire fw_a = (fq_we && (fq_a == pa_q)) || (pw_v && ({5'd0, pw_a} == pa_q));
  wire fw_b = (fq_we && (fq_a == pb_q)) || (pw_v && ({5'd0, pw_a} == pb_q));
  logic [2:0] rfmt;       // rounding format: 0 CW.PC, 1 m32, 2 m64, 3 integer, 4 64 bits, 5 FIX, 7 64 bits chopped
  ur_t uw;
  always_comb begin
    uw = unpack80(pw_v ? pack80(R) : wd_q[82:3]);
    uw.m[2:0] = pw_v ? R.m[2:0] : wd_q[2:0];
    ux = unpack80(rfa[82:3]);
    ux.m[2:0] = rfa[2:0];
    if (fw_a) ux = uw;
    uy = unpack80(rfb[82:3]);
    uy.m[2:0] = rfb[2:0];
    if (fw_b) uy = uw;
  end
  always_ff @(posedge clk) begin
    e0 <= ce ? e0_n : empty[top];
    ei <= ce ? (ei_n && !kmode_c) : (empty[top + ii] && !kmode);
  end
  // LD / LD2 sources: 0 ST(0), 1 ST(i), 2-4 memory, 5 K (the port's K pointer); LD a: X / Y
  wire [2:0] lsrc = (u_op == FO_LD2) ? u_a : u_b;
  always_comb begin
    ldx = (lsrc[1] || (lsrc[2] && !lsrc[0])) ? um : ux;
    ldy = (u_b[1] || (u_b[2] && !u_b[0])) ? um : uy;
  end
  wire xld = (u_op == FO_LD2) || (u_op == FO_LD && !u_a[0]) || (u_op == FO_ADD && u_a[0]);
  // LD2's exponent difference for an ALIGN in the next word (al_q): from the raw exponent fields after
  // the forwarding 2:1 (no class / zero significand logic), both nonzero, so they equal X.e / Y.e as
  // unpacked (zero / DEN classes: no preload; the fast FADD paths leave by SPCZ there anyway)
  wire [79:0] r_pk = pack80(R);
  wire [14:0] uw_e = pw_v ? r_pk[78:64] : wd_q[81:67];
  wire [14:0] ux_e = fw_a ? uw_e : rfa[81:67];
  wire [14:0] uy_e = fw_b ? uw_e : rfb[81:67];
  wire [14:0] lx_e = (lsrc[1] || (lsrc[2] && !lsrc[0])) ? mem[78:64] : ux_e;
  wire [14:0] ly_e = (u_b[1] || (u_b[2] && !u_b[0])) ? mem[78:64] : uy_e;
  wire [15:0] ld_dd = {1'b0, lx_e} - {1'b0, ly_e};
  wire        ld_ge = !ld_dd[15] && (lx_e != 15'd0) && (ly_e != 15'd0);     // (X.e >= Y.e: Y shifted)
  wire [6:0]  ld_d  = (|ld_dd[14:7]) ? 7'd127 : ld_dd[6:0];
  // LD imm[2] XR: R = the loaded X as well (MOV R,X merged: FST, FILD); imm[3] PD (with XR, FIST): DENR INT
  // launched from the load, the amount 403Eh - X.e from the raw exponent field (the integer format's
  // denormal exponent as a constant: r_dene is registered from rfmt, valid from the command's third cycle),
  // R.e <= 403Eh; < 0 (X.e > 403Eh, IBIG): the amount 127, ibig_q -> iov at STM INTN
  wire        ld_xr = (u_op == FO_LD) && u_imm[2];
  wire        ld_pd = (u_op == FO_LD) && u_imm[3];
  wire [15:0] ld_dn = 16'd16446 - {1'b0, lx_e};
  wire [6:0]  ld_dc = (|ld_dn[15:7]) ? 7'd127 : ld_dn[6:0];

  // ------------------------------------------------------------------ adders
  // X + Y, X - Y, Y - X at once: a subtraction never leaves a negative significand
  // one adder, its operands chosen by registers only (Cyclone V: the selection folds into the
  // arithmetic-mode LUTs): X +- Y, or 0 - R after a negative difference (NEGR)
  // (DIVL: X -+ Y, or X -+ R for the square root; X.s = Y.s, cmpq: subtract)
  // (FBLD loop: X - B - e, B = 0 R R 0 and e = 0 0 b0r b0r by the digit phase rcnt[1:0] = 3 2 1 0)
  wire        bld    = lm == 2'd1;
  wire        ad_inv = negp || cmpq || (X.s != Y.s) || bld;
  wire [67:0] ad_a   = negp ? 68'd0 : X.m;
  wire [67:0] ad_b   = (negp || sq || (bld && (rcnt[1] ^ rcnt[0]))) ? R.m : Y.m;
  wire        ad_ci  = ad_inv && !(bld && !rcnt[1] && b0r);
  wire [68:0] ad_s   = {1'b0, ad_a} + {1'b0, ad_b ^ {68{ad_inv}}} + 69'(ad_ci);   // [68]: no borrow
  wire        cm_mnz = ad_s[67:0] != 68'd0;

  // ------------------------------------------------------------------ rounding
  // configuration from the rounding format (latched from the instruction) and CW, registered
  // (rounding control registered: P64C chops; RND / RNDF / OVFR never directly follow a CW change)
  logic [1:0]  rc;
  logic [67:0] rmask, r_m0;
  logic signed [17:0] r_b, r_emax1, r_maxe, r_dene;   // (r_maxe / r_dene: largest / denormal exponent)
  logic [17:0] r_adj;
  logic        r_regd, r_carry, r_tiny, r_le0, r_ovf;
  logic [1:0]  r_p;                        // precision: 0 24, 1 53, 2 64 bits (3: FIX, no rounding)
  always_ff @(posedge clk) begin
    r_maxe <= r_emax1 + r_b;
    r_dene <= 18'sd1 + r_b;
    rc <= (rfmt == 3'd7) ? 2'd3 : cw[11:10];
    case (rfmt)
      // (FIX: RNDF only renormalizes the carry)
      3'd5:    begin r_p <= 2'd3; r_b <= 18'sd0; r_emax1 <= 18'sh7FFE; r_regd <= 1'b1; r_adj <= 18'h6000; end
      3'd1:    begin r_p <= 2'd0; r_b <= 18'sd16256; r_emax1 <= 18'sh0FE; r_regd <= 1'b0; r_adj <= 18'd192; end
      3'd2:    begin r_p <= 2'd1; r_b <= 18'sd15360; r_emax1 <= 18'sh7FE; r_regd <= 1'b0; r_adj <= 18'd1536; end
      // (integer store: 64 bits at the integer position, DENR to exponent 403Eh)
      3'd3:    begin r_p <= 2'd2; r_b <= 18'sd16445; r_emax1 <= 18'sh7FFE; r_regd <= 1'b0; r_adj <= 18'd0; end
      default: begin                    // (CW.PC, or 4: 64 bits)
        r_p <= (cw[9:8] == 2'b00 && !rfmt[2]) ? 2'd0 : (cw[9:8] == 2'b10 && !rfmt[2]) ? 2'd1 : 2'd2;
        r_b <= 18'sd0; r_emax1 <= 18'sh7FFE; r_regd <= 1'b1; r_adj <= 18'h6000;
      end
    endcase
  end
  always_comb begin
    rmask = (r_p == 2'd0) ? ((68'd1 << 43) - 68'd1) : (r_p == 2'd1) ? ((68'd1 << 14) - 68'd1) :
            (r_p == 2'd2) ? 68'd7 : 68'd0;
    r_m0 = R.m[67] ? {1'b0, R.m[67:2], R.m[1] | R.m[0]} : R.m;
  end
  // guard bit, sticky below it, lsb, all ones above (precision 24 / 53 / 64; FIX: none)
  wire r_g    = (r_p == 2'd0) ? r_m0[42] : (r_p == 2'd1) ? r_m0[13] : r_m0[2] && !r_p[0];
  wire r_lsb  = (r_p == 2'd0) ? r_m0[43] : (r_p == 2'd1) ? r_m0[14] : r_m0[3];
  wire r_sb   = (r_p == 2'd0) ? |r_m0[41:0] : (r_p == 2'd1) ? |r_m0[12:0] : |r_m0[1:0] && !r_p[0];
  wire r_ones = (r_p == 2'd0) ? &r_m0[66:43] : (r_p == 2'd1) ? &r_m0[66:14] : &r_m0[66:3];
  wire r_inx  = r_g || r_sb;                               // inexact
  // the increment reaches the lsb (round to nearest: the guard bit; directed: any remainder)
  wire r_incd = (rc == 2'd0) ? r_g : (rc == 2'd1) ? (R.s && r_inx) : (rc == 2'd2) ? (!R.s && r_inx) : 1'b0;
  assign r_carry = r_ones && r_incd;                       // ... and carries out (all ones: lsb set)
  wire [67:0] r_lsbm = (r_p == 2'd0) ? (68'd1 << 43) : (r_p == 2'd1) ? (68'd1 << 14) : 68'd8;
  // rounded up (also gives C1): to nearest even, or directed with a remainder
  wire r_up   = (rc == 2'd0) ? (r_g && (r_sb || r_lsb)) : r_incd;
  wire [67:0] r_m2a = (r_m0 & ~rmask) + (r_up ? r_lsbm : 68'd0);
  // (a carry out of the integer bit leaves only bit 67 set)
  wire [67:0] r_m2  = {1'b0, r_m2a[67] | r_m2a[66], r_m2a[65:0]};
  // exponents: e0 = R.e (+1 when the significand carried), the biased exponent B of the format
  wire signed [17:0] r_e1 = R.e + 18'sd1, r_e2 = R.e + 18'sd2;
  // B = R.e + R.m[67] - r_b against 0 and emax1, one carry chain each (R.m[67] the carry in; the
  // constants by the format, -r_b - 1 / -r_b / -r_maxe / -r_maxe - 1)
  // (registered from rfmt as r_p / r_b: RND / RNDF two cycles after FMT, the stores' too, checked below;
  //  the constant's decode off the RND -> rnd_we path)
  logic signed [18:0] k_le, k_lt, k_ge, k_gt;
  always_ff @(posedge clk)
    case (rfmt)
      3'd1:    begin k_lt <= -19'sd16256; k_le <= -19'sd16257; k_ge <= -19'sd16510; k_gt <= -19'sd16511; end
      3'd2:    begin k_lt <= -19'sd15360; k_le <= -19'sd15361; k_ge <= -19'sd17406; k_gt <= -19'sd17407; end
      3'd3:    begin k_lt <= -19'sd16445; k_le <= -19'sd16446; k_ge <= -19'sd49211; k_gt <= -19'sd49212; end
      default: begin k_lt <= 19'sd0;      k_le <= -19'sd1;     k_ge <= -19'sd32766; k_gt <= -19'sd32767; end
    endcase
  wire signed [18:0] s_le = 19'(R.e) + k_le + 19'(R.m[67]);
  wire signed [18:0] s_lt = 19'(R.e) + k_lt + 19'(R.m[67]);
  wire signed [18:0] s_ge = 19'(R.e) + k_ge + 19'(R.m[67]);
  wire signed [18:0] s_gt = 19'(R.e) + k_gt + 19'(R.m[67]);
  wire r_lt0 = s_lt < 0, r_geM = s_ge >= 0, r_gtM = s_gt >= 0;
  wire signed [17:0] rBa = 18'(s_lt);      // (B: the store's exponent, R.m[67] = 0 there)
  assign r_le0  = s_le < 0;
  assign r_tiny = r_lt0 || (r_le0 && !r_carry);
  assign r_ovf  = r_gtM || (r_geM && r_carry);
  wire r_nz      = |R.m;            // (= r_m0 != 0: r_m0 is R.m >> 1 with a sticky bit; off the r_m0 mux)
  // RND: to the microcode (not by the rounding carry: at the largest exponent too, rnf)
  wire r_special = r_le0 || r_geM;
  wire is_rndf   = u_op == FO_RNDF;
  wire signed [17:0] r_efin = r_carry ? (R.m[67] ? r_e2 : r_e1) : (R.m[67] ? r_e1 : R.e);
  wire rnd_we = (u_op == FO_RND || u_op == FO_RNDF || u_op == FO_RNDW) && r_nz && !(!is_rndf && r_special);
  assign bzr_c = borrow || nn_r || (!rzf && r_special);
  // the pending exceptions the commit takes: STM INTN's range (IE alone), RNDW's rounding (PE / C1: not
  // written into pend, the accept's reset there)
  wire [7:0] rw_fl  = (r_nz && r_inx) ? (PE | (r_up ? C1 : 8'd0)) : 8'd0;
  wire [7:0] pend_e = (stmi && iov) ? 8'h01 : (u_op == FO_RNDW) ? (pend | rw_fl) : pend;

  // ------------------------------------------------------------------ multiplier
  // MUL: launch -> A, B (ms_a, ms_b) -> column products (DSP) -> window, written 2 cycles after the launch
  logic        ms_cl;           // condition latched at the launch
  logic        mu_q;            // the last cycle executed LD2: ms_a / ms_b hold Y.m / X.m (MUL X * Y: product in 1)
  logic        al_q;            // ... with X.e >= Y.e (raw, nonzero): ms_d holds X.e - Y.e (ALIGN: the shift in its cycle)
  logic [67:0] ms_a, ms_b, ms_res;     // (ms_a: stable through the operation; ms_res: the product's window)
  logic [135:0] ms_p;
`ifndef FPU_MULFLAT
  wire  [26:0] ma0 = ms_a[26:0], ma1 = ms_a[53:27], mb0 = ms_b[26:0], mb1 = ms_b[53:27];
  wire  [13:0] ma2 = ms_a[67:54], mb2 = ms_b[67:54];
  logic [55:0] mc0, mc1, mc2;
  logic [41:0] mc3;
  logic [27:0] mc4;
  assign ms_p = 136'(mc0) + (136'(mc1) << 27) + (136'(mc2) << 54) + (136'(mc3) << 81) + (136'(mc4) << 108);
`endif
  logic        ms_mul;          // the running operation is MUL (else a shift)
  logic        ms_nrm;          // the running shift is a NORM (exponent - lzr)
  logic signed [17:0] ms_e;     // NORM: the exponent of the operand
  logic [1:0]  ms_dst;
  always_ff @(posedge clk) begin
    // (B is always Y: MUL X * Y, MULR R * Y; LD2: the loaded X (A the loaded Y: the shifter's input
    //  for an ALIGN, al_q), a MUL X * Y right after takes the products in its own cycle, mu_q)
    ms_b <= (u_op == FO_LD2) ? ldx.m : Y.m;
`ifdef FPU_MULFLAT
    ms_p   <= ms_a * ms_b;
`else
    // 68 x 68 in 27-bit columns: the products of one weight are summed in the DSP blocks'
    // chain-out adders, the five column sums in one ALM addition
    mc0 <= ma0 * mb0;
    mc1 <= ma0 * mb1 + ma1 * mb0;
    mc2 <= ma0 * mb2 + ma1 * mb1 + ma2 * mb0;
    mc3 <= ma1 * mb2 + ma2 * mb1;
    mc4 <= ma2 * mb2;
`endif
  end
  assign ms_res = {ms_p[133:68], ms_p[67], ms_p[66] | (|ms_p[65:0])};

  // ------------------------------------------------------------------ shifter
  // 68 bits right by a 7-bit amount with the sticky bit into bit 0 (ALIGN, DENR, MOV R,Y), or left by
  // the leading-zero count (NORM) through bit reversal at the input and the output.  Cyclone V: the
  // input mux is 5 inputs (two shared registered selects: two bits an ALM), three 4:1 stages by 2 amount
  // bits (a 6-LUT each), the 2:1 by amount bit 6 merged with the output reversal (<= 5 inputs).
  // (an amount of 68 .. 127 leaves the sticky bit alone: no clamp beyond 127 at the launch)
  logic        sh_r;            // input R.m (= ms_cnt == 0: NORM R / RX / RY in the word's own cycle)
  logic        sh_l;            // left: NORM (also every exec cycle, the LZC input R.m reversed)
  logic [6:0]  ms_d;            // right shift amount (clamped at the launch)
  logic [6:0]  lzr;             // leading zeros of the shifter's input (registered every cycle)
  logic        lz_ok;           // lzr = the leading zeros of R.m (no R.m write, the unit idle the cycle before)
  logic [67:0] sh_in, sh_s1, sh_s2, sh_s3, sh_o;
  wire  [6:0]  sh_n = sh_l ? lzr : ms_d;
  always_comb begin
    for (int k = 0; k < 68; k++)
      sh_in[k] = sh_l ? (sh_r ? R.m[67-k] : ms_a[67-k]) : ms_a[k];
    for (int k = 0; k < 68; k++) begin
      sh_s1[k] = (k + 3 < 68 && sh_n[1:0] == 2'd3) ? sh_in[(k + 3) % 68] : (k + 2 < 68 && sh_n[1:0] == 2'd2) ? sh_in[(k + 2) % 68] :
                 (k + 1 < 68 && sh_n[1:0] == 2'd1) ? sh_in[(k + 1) % 68] : (sh_n[1:0] == 2'd0) ? sh_in[k] : 1'b0;
    end
    for (int k = 0; k < 68; k++) begin
      sh_s2[k] = (k + 12 < 68 && sh_n[3:2] == 2'd3) ? sh_s1[(k + 12) % 68] : (k + 8 < 68 && sh_n[3:2] == 2'd2) ? sh_s1[(k + 8) % 68] :
                 (k + 4 < 68 && sh_n[3:2] == 2'd1) ? sh_s1[(k + 4) % 68] : (sh_n[3:2] == 2'd0) ? sh_s1[k] : 1'b0;
    end
    for (int k = 0; k < 68; k++) begin
      sh_s3[k] = (k + 48 < 68 && sh_n[5:4] == 2'd3) ? sh_s2[(k + 48) % 68] : (k + 32 < 68 && sh_n[5:4] == 2'd2) ? sh_s2[(k + 32) % 68] :
                 (k + 16 < 68 && sh_n[5:4] == 2'd1) ? sh_s2[(k + 16) % 68] : (sh_n[5:4] == 2'd0) ? sh_s2[k] : 1'b0;
    end
    // (r[j] = sh_n[6] ? s3[j + 64] : s3[j]; out[k] = sh_l ? r[67 - k] : r[k])
    for (int k = 0; k < 68; k++)
      sh_o[k] = sh_l ? (sh_n[6] ? (67 - k + 64 < 68 ? sh_s3[(131 - k) % 68] : 1'b0) : sh_s3[67 - k]) :
                       (sh_n[6] ? (k + 64 < 68 ? sh_s3[(k + 64) % 68] : 1'b0) : sh_s3[k]);
  end
  // sticky: the bits of ms_a below the amount (right shifts only: their input is ms_a, the amount ms_d;
  // a left shift drops only leading zeros)
  logic [67:0] sh_msk;
  always_comb
    for (int k = 0; k < 68; k++) sh_msk[k] = ms_d > 7'(k);
  wire         sh_stk = !sh_l && (|(ms_a & sh_msk));
  wire  [67:0] sh_res = {sh_o[67:1], sh_o[0] | sh_stk};
  // leading zeros of R.m[66:0] / ms_a[66:0] (a marker bit below: 0..67) from the reversed input (sh_l:
  // sh_in[j + 1] = m[66 - j]), a binary tree of zero / count pairs
  logic [6:0]   nlz;
  logic [127:0] lz_z [0:7];
  logic [6:0]   lz_c [0:7][0:127];
  logic [127:0] lz_v;
  always_comb begin
    lz_v = 128'd1 << 60;
    for (int j = 0; j < 67; j++) lz_v[127 - j] = sh_in[j + 1];
    for (int q = 0; q < 128; q++) begin
      lz_z[0][q] = !lz_v[q];
      lz_c[0][q] = 7'd0;
    end
    for (int l = 1; l <= 7; l++)
      for (int q = 0; q < 128; q++)
        if (q < (128 >> l)) begin
          lz_z[l][q] = lz_z[l-1][2*q+1] && lz_z[l-1][2*q];
          lz_c[l][q] = lz_z[l-1][2*q+1] ? (lz_c[l-1][2*q] | (7'd1 << (l - 1))) : lz_c[l-1][2*q+1];
        end else begin
          lz_z[l][q] = 1'b0;
          lz_c[l][q] = 7'd0;
        end
    nlz = lz_c[7][0];
  end
  // NORM's exponent: the operand's (R in the exec cycle, ms_e launched) - lzr
  wire signed [17:0] nrm_e = (sh_r ? R.e : ms_e) - 18'(lzr);

  // launch operands (from registers)
  wire signed [17:0] dxy = X.e - Y.e;
  wire               aswap = dxy < 0;
  // ALIGN amount |d|, 127 for |d| >= 68 (d >= 0: d[6:0]; d < 0: -d[6:0] = 128 - dl)
  wire [6:0]  al_dl = dxy[6:0];
  wire        al_bx = (|dxy[16:7]) || (al_dl >= 7'd68);      // d >= 68 (d >= 0)
  wire        al_by = !(&dxy[16:7]) || (al_dl <= 7'd60);     // d <= -68 (d < 0)
  wire [6:0]  al_d  = (aswap ? al_by : al_bx) ? 7'd127 : aswap ? 7'(-al_dl) : al_dl;
  // ALIGN b[2] (KSUB): keep, the smaller one shifted in place; else the larger one's m / s into X, the
  // smaller shifted into Y
  wire        al_sw = aswap && !u_b[2];
  // the shifter / multiplier A operand: 0 X, 1 Y, 2 R (ALIGN the smaller exponent's, NORM a, MUL X / R
  // (MULR), MOV R,Y Y, DENR R)
  wire [1:0] msa_s = (u_op == FO_ALIGN) ? {1'b0, !aswap} :
                     (u_op == FO_NORM)  ? ((u_a == 3'd0) ? 2'd0 : (u_a == 3'd1) ? 2'd1 : 2'd2) :
                     (u_op == FO_MUL)   ? {u_a[1], 1'b0} :
                     (u_op == FO_MOV) ? 2'd1 : 2'd2;
  // DENR: shift right by 1 - B (RY: to the fixed scale 0, 16383 - R.e, into Y); < 0: 0, >= 68: 127
  wire        [17:0] dn_d = 18'((u_b[0] ? 18'sd16383 : r_dene) - R.e);
  wire        [6:0]  dn_c = dn_d[17] ? 7'd0 : ((|dn_d[16:7]) || dn_d[6:0] >= 7'd68) ? 7'd127 : dn_d[6:0];
  // NORM: X / Y of class DEN (loaded operands) or UNS (an integer word read back from a temporary),
  // R: not zero (registered at ADD / NEGR / MOV), not normalized (checked by ucode/fpmodel.py)
  wire nn_x = X.c == CDEN || X.c == CUNS;
  wire nn_y = Y.c == CDEN || Y.c == CUNS;
  // (MOV R,Y: Y.m copied through the shifter (a shift by 0), R has no Y input)
  wire mov_y = (u_op == FO_MOV) && u_b[0];
  // NORM R / RX / RY in the word's own cycle (lz_ok), R.m through the shifter by lzr
  wire nrm_r  = (u_op == FO_NORM) && (u_a == 3'd2) && nn_r;
  wire nrm_rx = (u_op == FO_NORM) && (u_a == 3'd3 || u_a == 3'd4) && !rzf;
  wire nrm_q  = lz_ok && (nrm_r || nrm_rx);
  wire is_ms = (u_op == FO_ALIGN) || (u_op == FO_NORM) || (u_op == FO_MUL) || (u_op == FO_DENR) || mov_y || ld_pd;
  wire ms_need = (u_op == FO_MUL) || (u_op == FO_DENR) || mov_y || ld_pd ||
                 ((u_op == FO_NORM) && ((u_a == 3'd0) ? nn_x : (u_a == 3'd1) ? nn_y : (nrm_r || nrm_rx) && !lz_ok)) ||
                 ((u_op == FO_ALIGN) && (X.e != Y.e) && !al_q);  // (equality: off the subtractor; al_q: in its cycle)
  // (operations that may write R.m in their exec cycle: lzr invalid the next cycle)
`ifdef SIM
  // check: NORM in its own cycle sees lzr = the leading zeros of R.m[66:0] (67 for zero)
  function automatic logic [6:0] lzc_ref(input logic [67:0] m);
    for (int k = 66; k >= 0; k--) if (m[k]) return 7'(66 - k);
    return 7'd67;
  endfunction
  always_ff @(posedge clk)
    if (!rst && exec && nrm_q && lzr != lzc_ref(R.m))
      $fatal(1, "FPU lz_ok: lzr %0d, R.m %h (%0d)", lzr, R.m, lzc_ref(R.m));
`endif
`ifdef SIM
  // check: LD PD only for the integer format, with XR, its amount from X.e (a normal X: the raw field)
  always_ff @(posedge clk)
    if (!rst && exec && ld_pd && (rfmt != 3'd3 || !u_imm[2] || (ldx.c == CNORM && 18'(lx_e) != ldx.e)))
      $fatal(1, "FPU: LD PD with format %0d, X.e %h, raw %h", rfmt, ldx.e, lx_e);
`endif
  // X.m: one mux, one enable (the load, the shifter, DIVL's shifted difference, Y.m for ALIGN's swap and
  // REM CADD / CSUB); the single-bit edits (QUIET, DIVI) in their words
  wire        xm_y  = exec && (((u_op == FO_ALIGN) && al_sw) || ((u_op == FO_REM) && (u_a == 3'd1 || u_a == 3'd2 || u_a == 3'd7)));
  wire        xm_d  = exec && (u_op == FO_DIVL);
  wire [67:0] xm_n  = (exec && xld) ? ldx.m : xm_d ? {ad_s[66:0], bld && mem[rcnt]} : xm_y ? Y.m : sh_res;
  wire yld = exec && (((u_op == FO_LD) && u_a[0]) || (u_op == FO_LD2));
  wire x_shw = (ms_cnt == 3'd1 && ms_dst == 2'd0) || (exec && nrm_q && nrm_rx && !u_a[2]);
  wire y_shw = (ms_cnt == 3'd1 && ms_dst == 2'd1) || (exec && nrm_q && nrm_rx && u_a[2]) ||
               (exec && (u_op == FO_ALIGN) && al_q);
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && exec && nrm_q && sh_stk) $fatal(1, "FPU: NORM in its own cycle with a sticky bit");
`endif
  wire rmw_op = (u_op == FO_ADD) || (u_op == FO_NEGR) || (u_op == FO_DIVL) || (u_op == FO_RND) || (u_op == FO_RNDW) ||
                (u_op == FO_RNDF) || (u_op == FO_KON) || (u_op == FO_MOV) || (u_op == FO_QUIET) ||
                (u_op == FO_OVFR) || (u_op == FO_DIVI) || ((u_op == FO_NORM) && (u_a == 3'd2)) || ld_xr;

  // ------------------------------------------------------------------ divide / square root
  // DIVL: one bit per cycle at position p, the one-hot dv_pr; the root keeps !q at p - 1 and the marker 1 at p - 2; the last bit at
  // p = 2 writes R.m[1:0] = 0, sticky
  // (!q / 1 below p also for the divide; the last bit by CW.PC: p = 42 / 13 / 2, below it 0, sticky)
  // (DIV67: the last bit at p = 0, R.m[0] = q | sticky)
  logic [67:0] dv_pr;                               // (one-hot: the bit being decided)
  wire [69:0] dv_p    = {2'b00, dv_pr};
  wire        dv_q    = !ad_s[67];
  wire        dv_last = rem ? (rcnt == 7'd0) : d67 ? dv_p[0] :
                        (r_p == 2'd0) ? dv_p[42] : (r_p == 2'd1) ? dv_p[13] : dv_p[2];
  logic [67:0] dv_upd;
  always_comb begin
    for (int k = 1; k < 68; k++)
      dv_upd[k] = dv_p[k] ? dv_q : dv_p[k+1] ? (!dv_q && !dv_last) : dv_p[k+2] ? !dv_last : R.m[k];
    dv_upd[0] = dv_last ? ((dv_p[0] && dv_q) || (dstk && cm_mnz)) : R.m[0];
  end
  // R.m's next value: an executed word's write (rm_xw, rm_xv: selected by the word, early; the
  // adder / RND's carry late), else the shifter's result when it lands in R, else the divide /
  // root update (the identity outside its loop).  The shifter's result has one input: NORM in its
  // own cycle (sh_o = sh_res there: a left shift has no sticky bit, SIM check) and a landing shift.
  wire         ovr_inf = (rc == 2'd0) || (rc == 2'd2 && !R.s) || (rc == 2'd1 && R.s);
  logic        rm_xw;
  wire         rm_ld = (ms_cnt == 3'd1 && ms_dst == 2'd2);
  wire         rm_shr = (exec_r && rm_xw) ? (u_op == FO_NORM) : (rm_ld && !ms_mul);   // (exec_r: run_r's copy, for R.m)
  logic [67:0] rm_xv;
  always_comb begin
    rm_xw = 1'b1; rm_xv = ad_s[67:0];
    case (u_op)
      FO_ADD, FO_NEGR: ;
      FO_DIVL: rm_xw = bld && rcnt[1:0] == 2'd0;
      FO_RND, FO_RNDF, FO_RNDW: begin rm_xw = rnd_we; rm_xv = r_m2; end
      FO_KON: case (u_a)
        3'd0: rm_xv = {4'b0110, 64'd0};
        3'd1: rm_xv = 68'd0;
        3'd2: rm_xv = 68'd1 << 66;
        3'd4, 3'd5: rm_xw = 1'b0;
        default: rm_xv = (isz == 2'd0) ? 68'd1 << 18 : (isz == 2'd1) ? 68'd1 << 34 : 68'd1 << 66;
      endcase
      FO_MOV: begin rm_xw = u_b == 3'd0; rm_xv = X.m; end
      FO_LD: begin rm_xw = u_imm[2]; rm_xv = ldx.m; end         // (XR; PD: the shift lands next cycle)
      FO_NORM: rm_xw = nrm_r && lz_ok;     // (R.m: sh_res, = sh_o, a left shift has no sticky)
      FO_QUIET: begin rm_xw = u_a[2:1] != 2'b00; rm_xv = dv_upd | (68'd1 << 65); end
      FO_OVFR: rm_xv = ovr_inf ? 68'd1 << 66 : {1'b0, {67{1'b1}}} & ~rmask;
      FO_DIVI: rm_xv = u_a[1] ? 68'd1 << 66 : !u_a[0] ? 68'd0 : X.e[0] ? (68'd1 << 66) | (68'd1 << 64) : 68'd1 << 65;
      default: rm_xw = 1'b0;
    endcase
  end
  // one exponent adder X.e + b + c: DIVI divide R.e = X.e - Y.e + 16382 (q0 at R.m[67]), sqrt (X.e + 16383)
  // >> 1; REM EXP X.e - m - 1 (m = d or n); SCL X.e +- the integer at R.m[18:3] (FSCALE, sign Y.s)
  wire               dx_big = !dxy[17] && (|dxy[16:6]);
  wire signed [17:0] rm_m = dx_big ? 18'({1'b1, dxy[4:0]}) : dxy;
  logic signed [17:0] ex_b, ex_c;
  always_comb
    case (u_op)
      FO_REM:  begin ex_b = ~rm_m; ex_c = 18'sd0; end
      FO_MOV:  begin ex_b = {2'b00, R.m[18:3]} ^ {18{Y.s}}; ex_c = {17'd0, Y.s}; end
      default: begin ex_b = u_a[0] ? 18'sd0 : ~Y.e; ex_c = 18'sd16383; end
    endcase
  wire signed [17:0] dv_es = X.e + ex_b + ex_c;
  wire ex_we = (u_op == FO_DIVI && !u_a[1]) || (u_op == FO_REM && u_a == 3'd3) || (u_op == FO_MOV && u_imm[0]);
  // FXTRACT: X.e - 16383 as a raw integer word (WR XINT: exponent 403Eh, |e| in the significand, an unnormal
  // read back into Y and normalized as FILD does)
  // (imm[7]: X.e - 16382, FYL2X's e')
  wire signed [17:0] xt_e = X.e - 18'sd16383 + 18'(u_imm[7]);
  wire        [17:0] xt_a = xt_e[17] ? 18'(-xt_e) : 18'(xt_e);

  // FBSTP double dabble on st_d[71:0] (digits of 5 and more + 3), the tag of the register read for the
  // tag word (empty 11, zero 01, valid 00, special 10)
  logic [71:0] dd_c;
  always_comb
    for (int k = 0; k < 18; k++)
      dd_c[4*k +: 4] = (st_d[4*k +: 4] >= 4'd5) ? st_d[4*k +: 4] + 4'd3 : st_d[4*k +: 4];
  wire [1:0] tg = ei ? 2'b11 : (uy.c == CZERO) ? 2'b01 : (uy.c == CNORM) ? 2'b00 : 2'b10;
  // (tag word: ST(i) for i = -TOP .. 7 - TOP, read one cycle late: the first tag shifts out)

  // UFC sources: X.s, Y.s, qh[1], qh[0], f1, f2, 1, f0
  logic ufs;
  always_comb
    case (u_b)
      3'd0: ufs = X.s;
      3'd1: ufs = Y.s;
      3'd2: ufs = qh[1];
      3'd3: ufs = qh[0];
      3'd4: ufs = uf[1];
      3'd5: ufs = uf[2];
      3'd6: ufs = 1'b1;
      default: ufs = uf[0];
    endcase

  // ------------------------------------------------------------------ sequencer
  // (a store waits for the previous store's st_ack, MIN for an item)
  wire        is_stm = (u_op == FO_STM) || ((u_op == FO_CTL) && (u_a == 3'd3 || u_a == 3'd4));
  // (a WR in RNDW's write cycle: one cycle later, the register RAM has one write port)
  wire        io_hold = !annul && ((is_stm && st_v) || ((u_op == FO_MIN) && !in_v) || wr_hold);
  assign      exec   = run && (ms_cnt == 3'd0) && !annul && !io_hold;   // operation runs this cycle
  assign      exec_r = run_r && (ms_cnt == 3'd0) && !annul && !io_hold;   // (= exec, for R.m)
  wire        launch = exec && is_ms && ms_need;
`ifdef SIM
  // check: a MUL X * Y after LD2 (mu_q) finds Y.m / X.m in the multiplier's input registers
  always_ff @(posedge clk)
    if (!rst && launch && (u_op == FO_MUL) && !u_a[1] && mu_q && (ms_a != Y.m || ms_b != X.m))
      $fatal(1, "FPU: MUL after LD2 with ms_a %h / ms_b %h, X.m %h / Y.m %h", ms_a, ms_b, X.m, Y.m);
  // check: an ALIGN after LD2 (al_q) shifts Y by X.e - Y.e (>= 0) in its own cycle (right shift, Y.m in ms_a)
  always_ff @(posedge clk)
    if (!rst && exec && (u_op == FO_ALIGN) && al_q &&
        (aswap || sh_l || ms_a != Y.m || !((ms_d == al_d) || (al_d == 7'd127 && ms_d >= 7'd68))))
      $fatal(1, "FPU: ALIGN after LD2 with ms_d %0d (%0d), sh_l %0d, ms_a %h, Y.m %h", ms_d, al_d, sh_l, ms_a, Y.m);
`endif
  wire        dv_hold = (u_op == FO_DIVL) && !dv_last;           // (the loop word repeats)
  wire        step   = run && ((ms_cnt == 3'd0) ? (!launch && !dv_hold && !io_hold) : (ms_cnt == 3'd1));
  wire        ceff   = (ms_cnt == 3'd1) ? ms_cl : cnd;
  logic [10:0] stk0, stk1;
  logic        fin;
  logic [10:0] npc;
  always_comb begin
    fin = 1'b0;
    npc = upc + 11'd1;
    case (u_seq)
      FS_JMP, FS_CALL: npc = u_addr;
      FS_BR, FS_CALLC: if (ceff) npc = u_addr;
      FS_RET:          npc = stk0;
      FS_END:          fin = 1'b1;
      FS_ENDC:         if (ceff) npc = u_addr; else fin = 1'b1;
      default: ;
    endcase
  end
  always_comb begin
    if (ce) rom_a = dsp_e[10:0];             // (also with no command: the unit is idle next)
    else if (step && !fin) rom_a = npc;
    else rom_a = upc;
  end
  assign busy = run_o;
  assign last = run && step && fin;
  // FXCH (D9 / DD / DF C8-CF) of two valid registers, no exception pending: only the map entries
  // swap and C1 is cleared (an empty one: the microcode, stack underflow)
  function automatic logic fxchf(input logic [2:0] o, input logic [7:0] m);
    return (o == 3'd1 || o == 3'd5 || o == 3'd7) && (m[7:3] == 5'b11001);
  endfunction
  assign quick    = fxchf(c_op, c_modrm) && !empty[top] && !empty[p_i] && !sw[7];
  // the accept (idle, or the last word's cycle); quick against the state after the word (SW.ES after its
  // commit: the flags it leaves, STM not being a last word here, from pend)
  wire [5:0] es_up = pend[5:0] & ~cw[5:0] & ((pend[0] || pend[2]) ? 6'h05 : 6'h3F);
  assign     acc   = c_v && ce;
  // (RNDW's PE is not in pend: none at an unmasked PE)
  assign     qk    = fxchf(c_op, c_modrm) && !e0_n && !ei_n && !sw[7] && !(run && (es_up != 6'd0)) &&
                     !(run && (u_op == FO_RNDW) && !cw[5]);
  assign nx_quick = fxchf(nx_op, nx_modrm) && !empty[top] && !empty[top + nx_modrm[2:0]] && !sw[7];

  // ------------------------------------------------------------------ safe instruction recognition
  // (as the Pentium's SIR: exec lets the next x87 instruction into the buffer while the running one is
  //  safe, CW unmasking exceptions; a running instruction that may raise one keeps the next waiting)
  // The kind from the command (registered at the accept), judged in the first cycle from the operands
  // the first word reads (ST(0) / ST(i) at the ports, the memory operand, the empty bits, the push
  // room): the exceptions it may raise (pot); safe once CW masks them all.  Arithmetic with normal
  // operands of exponent 3000h-4FFFh (or zeros; the divide nonzero), integer operands: PE only (the
  // result's exponent stays far inside the range: no OE / UE); compares with normal / zero / infinite
  // operands, loads without a push overflow (FLD m32 / m64 of a normal / zero / infinity), FST ST(i),
  // FCHS, FABS of a valid ST(0): nothing; FSQRT of a positive normal, FRNDINT of a normal: PE.  The
  // rest (stores, controls, transcendentals, FPREM, FSCALE, FXTRACT, FBLD, the aliases): never.
  localparam logic [3:0] SK_NEVER = 4'd0, SK_ADD = 4'd1, SK_MUL = 4'd2, SK_DIV = 4'd3, SK_CMP = 4'd4,
                         SK_TST = 4'd5, SK_LDM = 4'd6, SK_PUSH = 4'd7, SK_LDI = 4'd8, SK_ST0 = 4'd9,
                         SK_SQRT = 4'd10, SK_RND = 4'd11, SK_NONE = 4'd12;
  function automatic logic [3:0] skf(input logic [2:0] o, input logic [7:0] m);
    logic [3:0] ar;
    ar = (m[5:3] == 3'd1) ? SK_MUL : (m[5:4] == 2'b11) ? SK_DIV : (m[5:4] == 2'b01) ? SK_CMP : SK_ADD;
    if (m[7:6] != 2'b11)
      case (o)
        3'd0, 3'd2, 3'd4, 3'd6: return ar;                                     // arithmetic / compares m32 m64 m16i m32i
        3'd1, 3'd5:             return (m[5:3] == 3'd0) ? SK_LDM : SK_NEVER;   // FLD m32 / m64
        3'd3:                   return (m[5:3] == 3'd0 || m[5:3] == 3'd5) ? SK_PUSH : SK_NEVER;   // FILD m32, FLD m80
        default:                return (m[5:3] == 3'd0 || m[5:3] == 3'd5) ? SK_PUSH : SK_NEVER;   // FILD m16 / m64
      endcase
    case (o)
      3'd0:    return ar;
      3'd4:    return (m[5:4] == 2'b01) ? SK_NEVER : ar;                         // (DC D0-DF: aliases)
      3'd6:    return (m == 8'hD9) ? SK_CMP : (m[5:4] == 2'b01) ? SK_NEVER : ar;  // FCOMPP
      3'd2:    return (m == 8'hE9) ? SK_CMP : SK_NEVER;                           // FUCOMPP
      3'd5:    return (m[7:4] == 4'hE) ? SK_CMP : (m[7:4] == 4'hD) ? SK_ST0 :     // FUCOM(P), FST(P) ST(i)
                      (m[7:3] == 5'b11000) ? SK_NONE : SK_NEVER;                  // FFREE
      3'd1:
        if (m[7:3] == 5'b11000) return SK_LDI;                                    // FLD ST(i)
        else if (m >= 8'hE8 && m <= 8'hEE) return SK_PUSH;                         // constants
        else case (m)
          8'hE0, 8'hE1:               return SK_ST0;                             // FCHS FABS
          8'hE4:                      return SK_TST;
          8'hD0, 8'hE5, 8'hF6, 8'hF7: return SK_NONE;                            // FNOP FXAM FDECSTP FINCSTP
          8'hFA:                      return SK_SQRT;
          8'hFC:                      return SK_RND;
          default:                    return SK_NEVER;
        endcase
      3'd7:    return (m[7:3] == 5'b11000) ? SK_NONE : SK_NEVER;                  // FFREEP
      default: return SK_NEVER;
    endcase
  endfunction
  logic [3:0] sk;
  logic       smem, frst, safe_r;
  // operand checks: ST(0) / ST(i) at the ports (swapped: X reads ST(i)), the memory operand (an
  // integer: exact, its class zero or DEN)
  ur_t  sa, sb;
  always_comb begin
    sa = swp ? uy : ux;
    sb = smem ? um : (swp ? ux : uy);
  end
  wire  bint = smem && mint;
  function automatic logic winf(input ur_t v);     // normal, exponent 3000h-4FFFh
    return (v.c == CNORM) && ((v.e[14:12] == 3'b011) || (v.e[14:12] == 3'b100));
  endfunction
  wire  a_ar = winf(sa) || (sa.c == CZERO);
  wire  b_ar = bint || winf(sb) || (sb.c == CZERO);
  wire  b_dv = bint ? (sb.c != CZERO) : winf(sb);
  wire  a_cm = (sa.c == CNORM) || (sa.c == CZERO) || (sa.c == CINF);
  wire  b_cm = bint || (sb.c == CNORM) || (sb.c == CZERO) || (sb.c == CINF);
  wire  stk2 = e0 || (!smem && ei);               // (an empty source)
  logic [5:0] pot;
  always_comb
    case (sk)
      SK_ADD, SK_MUL: pot = (stk2 || !a_ar || !b_ar) ? 6'h3F : 6'h20;
      SK_DIV:         pot = (stk2 || !winf(sa) || !b_dv) ? 6'h3F : 6'h20;
      SK_CMP:         pot = (stk2 || !a_cm || !b_cm) ? 6'h3F : 6'h00;
      SK_TST:         pot = (e0 || !a_cm) ? 6'h3F : 6'h00;
      SK_LDM:         pot = (pushf || !((um.c == CNORM) || (um.c == CZERO) || (um.c == CINF))) ? 6'h3F : 6'h00;
      SK_PUSH:        pot = pushf ? 6'h3F : 6'h00;
      SK_LDI:         pot = (pushf || ei) ? 6'h3F : 6'h00;
      SK_ST0:         pot = e0 ? 6'h3F : 6'h00;
      SK_SQRT:        pot = (e0 || (sa.c != CNORM) || sa.s) ? 6'h3F : 6'h20;
      SK_RND:         pot = (e0 || (sa.c != CNORM)) ? 6'h3F : 6'h20;
      SK_NONE:        pot = 6'h00;
      default:        pot = 6'h3F;
    endcase
  always_ff @(posedge clk) begin
    frst <= acc && !qk && !rst;
    if (acc) begin
      sk <= skf(c_op, c_modrm);
      smem <= c_modrm[7:6] != 2'b11;
    end
    // (cleared at the end and at the accept: 0 while idle and in the first cycle)
    if (rst || acc || (run && step && fin)) safe_r <= 1'b0;
    else if (frst) safe_r <= (sk != SK_NEVER) && !(|(pot & ~cw[5:0]));
  end
  assign safe = safe_r;
  // exec's wait condition as one register, from the next states of bv / run / safe_r (safe_r ->
  // exec fp_wt -> tblock -> complete / hold was a worst path)
  logic wblk_r;
  wire  bv_n   = !(rst || !run || acc) && (bv || cmd_v);
  wire  run_n  = !rst && (acc ? !qk : (run && !(step && fin)));
  wire  safe_n = !(rst || acc || (run && step && fin)) && (frst ? ((sk != SK_NEVER) && !(|(pot & ~cw[5:0]))) : safe_r);
  always_ff @(posedge clk) wblk_r <= bv_n || (run_n && !safe_n);
  assign wblk = wblk_r;
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && wblk_r != (bv || (run_o && !safe_r))) $fatal(1, "FPU: registered wait bit differs");
`endif
  // SW.ES after the commit of the running instruction's flags (the commit: ES from the unmasked ones;
  // IE / ZE alone when either is pending), from registers: exec samples it as the instruction ends
  // (es_e), a cycle before SW has it.  Mid-instruction the flags so far (the sample is taken again
  // while the next instruction waits); the control forms (not early-completing) are never sampled.
  wire [5:0] es_u = pend_e[5:0] & ~cw[5:0] & ((pend_e[0] || pend_e[2]) ? 6'h05 : 6'h3F);
  assign es_n = sw[7] || (run && (es_u != 6'd0));
`ifdef SIM
  // checks: a judged instruction raises nothing outside pot (whatever CW masks); es_n is SW.ES after the
  // last word (a commit, no control word)
  logic [5:0] pot_r;
  logic       pv, esl, esn_q;
  always_ff @(posedge clk) begin
    if (acc) pv <= 1'b0;
    else if (frst) begin pv <= 1'b1; pot_r <= pot; end
    if (run && pv && |(pend[5:0] & ~pot_r))
      $fatal(1, "FPU safe: kind %0d raised %02x outside %02x", sk, pend[5:0], pot_r);
    esl <= run && step && fin && !u_imm[3] && !(u_op == FO_CTL);
    esn_q <= es_n;
    if (esl && sw[7] != esn_q) $fatal(1, "FPU es_n %0d, SW.ES %0d", esn_q, sw[7]);
  end
`endif

  // ------------------------------------------------------------------ datapath operations
  // X as loaded (exact copies): rebuilt from the unpacked fields and the zero-exponent bit
  // (WR imm[4] / imm[5]: the sign inverted / cleared, FCHS / FABS)
  // (imm[6]: the exponent 3FFFh, FXTRACT; imm[7]: 3FFEh)
  wire [79:0] xraw   = {(X.s ^ u_imm[4]) && !u_imm[5], u_imm[7] ? 15'h3FFE : u_imm[6] ? 15'h3FFF : X.z ? 15'd0 : X.e[14:0],
                        X.m[66:3]};
  // (X: also the converted / normalized loads, NORM clears z)
  wire [79:0] yraw   = {Y.s, Y.z ? 15'd0 : Y.e[14:0], Y.m[66:3]};
  // (R, Y as loaded, else X: also for STM S80)
  // (5 MEM: the registered memory operand (cm80: exact for a normal / zero m32 / m64, m80 raw); 6 RA / 7 RB:
  //  the register RAM ports as read, RA with the FCHS / FABS bits: single-word FLD / FST ST(i) / FCHS.
  //  Cyclone V: the RAM outputs enter at the last LUT (b[2:0], rfa, rfb, the rest: 6 inputs), so the
  //  M10K output -> M10K write data path is one LUT)
  // (pw_v: RNDW's write, R rounded; a WR waits meanwhile: io_hold)
  wire [79:0] wr_oth = ((u_b == 3'd2) || pw_v) ? pack80(R) : (u_b == 3'd1) ? yraw :
                       (u_b == 3'd4) ? {xt_e[17], 15'h403E, 46'd0, xt_a} : (u_b == 3'd5) ? mem : xraw;
  //  (a forwarded port: its word through the other side of the last 2:1, which keeps the RAM outputs alone)
  wire        wr_rr  = (u_b[2:1] == 2'b11) && !pw_v;
  wire        wq_s   = u_b[0] ? wd_q[82] : (wd_q[82] ^ u_imm[4]) && !u_imm[5];
  wire [79:0] wr_v1  = wr_rr ? {wq_s, wd_q[81:3]} : wr_oth;
  wire        wr_sel = !wr_rr || (u_b[0] ? fw_b : fw_a);
  wire [79:0] wr_val = wr_sel ? wr_v1 : u_b[0] ? rfb[82:3] : {(rfa[82] ^ u_imm[4]) && !u_imm[5], rfa[81:3]};
  // (the temporaries T0-T3 (a = 4-7, RAM 8-11): R / Y with their low bits, XRAW / XINT with 0; not gated
  //  by the exceptions, the stack and TOP untouched)
  wire [2:0]  wr_lo  = ((u_b == 3'd2) || pw_v) ? R.m[2:0] : (u_b == 3'd1) ? Y.m[2:0] : 3'd0;
  wire        we     = exec && (u_op == FO_WR) && (wr_t || wr_ok);
  wire        x_eff_sub = X.s != Y.s;
  // CMP: magnitudes (exponents by ALIGN's subtractor, significands by the adder: X - Y)
  wire        cm_eqe = X.e == Y.e;
  wire        cm_lt  = aswap || (cm_eqe && !ad_s[68]);
  wire        cm_gt  = (!aswap && !cm_eqe) || (cm_eqe && ad_s[68] && cm_mnz);
  // store data: STM (m80 / an integer: as a register write; m32 / m64), FSTCW / FSTSW
  wire        st_ctl = u_op == FO_CTL;
  wire        st_we  = exec && (((u_op == FO_STM) && wok(pend_e, cw, 1'b1)) || (st_ctl && (u_a == 3'd3 || u_a == 3'd4)));
  // (STM KEEP / BCD: st_d as built by the TAG / FBSTP loops, BCD: the sign into bit 79)
  wire        st_kb  = (u_op == FO_STM) && u_a[2] && (u_a[1] ^ u_a[0]);
  wire        st_dd  = exec && (u_op == FO_DIVL) && (lm == 2'd2);
  wire        st_tg  = exec && (u_op == FO_DIVL) && (lm == 2'd3);
  // (INTN: the magnitude, or 0 - R.m from the adder (RNDF INT set negp); the indefinite on an overflow)
  wire [63:0] st_int = iov ? {isz == 2'd2, 31'd0, isz == 2'd1, 15'd0, isz == 2'd0, 15'd0} :
                       X.s ? ad_s[66:3] : R.m[66:3];
  wire [79:0] st_nx  = st_ctl ? {64'd0, (u_a == 3'd3) ? cw : o_sw} : (u_a == 3'd7) ? {16'd0, st_int} :
                       (u_a == 3'd3) ? wr_val : packmem(rfmt, R, 18'(rBa));
`ifdef SIM
  // st_d is cleared in frst (not at the accept): its first word builds no part of st_d, and no earlier
  // store data is still waiting then; an item (MIN) never meets a buffered command (c_m80 = cm80)
  logic [2:0] rfmt_q;
  always_ff @(posedge clk) rfmt_q <= rfmt;
  always_ff @(posedge clk) if (!rst) begin
    if (run_o != run || run_r != run) $fatal(1, "FPU: run_o / run_r differs from run");
    if (frst && (st_dd || st_tg || (st_we && st_kb)))
      $fatal(1, "FPU: st_d built in the first cycle of a run");
    if (frst && st_v && !st_ack)
      $fatal(1, "FPU: store data waiting at a run's first cycle");
    if (exec && (u_op == FO_MIN) && bv)
      $fatal(1, "FPU: item with a buffered command");
    if (exec && (u_op == FO_STM || u_op == FO_RND || u_op == FO_RNDF) && rfmt != rfmt_q)
      $fatal(1, "FPU: STM / RND directly after a format change (k_* registered)");
    if (run && u_cond == FC_FLDU && mfu != (um.c[0] || um.c[2]))
      $fatal(1, "FPU: FLDU flag %0d, memory operand class %0d", mfu, um.c);
    if (ovl_ok && !(step && fin && !annul))
      $fatal(1, "FPU: overlap at a word that does not end the instruction");
    if (cwm != (cw[5:0] == 6'h3F))
      $fatal(1, "FPU: cwm out of step with CW");
  end
`endif
  // FLDCW: reserved bits 0, bit 6 set; ES / B from the exceptions it unmasks
  wire [15:0] ldcw    = (mem[15:0] & 16'h1F3F) | 16'h0040;
  wire        ldcw_es = |(sw[5:0] & ~ldcw[5:0]);
  // CC: {C3, C2, C0}
  logic [2:0] cc_v;
  wire  [2:0] cc_q  = qh;                         // (QUOI: REM CSUB incremented it)
  always_comb begin
    case (u_a)
      3'd0: cc_v = u_b;
      3'd1: cc_v = (u_imm[5] ? gt : lt) ? 3'b001 : (u_imm[5] ? lt : gt) ? 3'b000 : 3'b100;
      3'd2:
        if (sf) cc_v = 3'b101;
        else case (X.c)
          CZERO: cc_v = 3'b100;
          CDEN:  cc_v = 3'b110;
          CNORM: cc_v = 3'b010;
          CINF:  cc_v = 3'b011;
          CQNAN, CSNAN: cc_v = 3'b001;
          default: cc_v = 3'b000;
        endcase
      default: cc_v = {2'b00, X.s};
    endcase
  end

  wire [7:0]  wr_a = wr_t ? {6'b000010, u_a[1:0]} : {5'd0, rmap[wr_ph]};
  always_ff @(posedge clk) begin
    pw_v <= !rst && exec && (u_op == FO_RNDW) && wr_ok;
    pw_a <= rmap[wr_ph];
  end
`ifdef SIM
  assign rf_we = we || pw_v || ld_rv;
  assign rf_wa = pw_v ? {5'd0, pw_a} : we ? wr_a : {5'd0, rmap[ld_ri]};
  assign rf_wd = (we || pw_v) ? {wr_val, wr_lo} : {ld_rd, 3'b000};
`else
  assign rf_we = we || pw_v;
  assign rf_wa = pw_v ? {5'd0, pw_a} : wr_a;
  assign rf_wd = {wr_val, wr_lo};
`endif
`ifdef SIM
  // (RNDW: the register copy at its edge, with done; the RAM write a cycle later must match it)
  ur_t rr_s;
  always_comb begin
    rr_s = R;
    if (zadd) rr_s.s = cw[11:10] == 2'b01;
    if (rnd_we) begin rr_s.m = r_m2; rr_s.e = r_efin; end
  end
  always_ff @(posedge clk) begin
    if (rf_we && rf_wa[7:3] == 5'd0) rf_sh[rf_wa[2:0]] <= rf_wd[82:3];
    if (exec && (u_op == FO_RNDW) && wr_ok) rf_sh[rmap[wr_ph]] <= pack80(rr_s);
    if (!rst) begin
      if (pw_v && rf_sh[pw_a] != pack80(R))
        $fatal(1, "FPU: RNDW's write %h differs from the register copy %h", pack80(R), rf_sh[pw_a]);
      if (pw_v && (we || ld_rv || fq_we))
        $fatal(1, "FPU: RNDW's write with another register write (we %0d ld_rv %0d fq_we %0d)", we, ld_rv, fq_we);
      if (pw_v && exec && (u_op == FO_STM) && (u_a == 3'd3))
        $fatal(1, "FPU: STM S80 in RNDW's write cycle (wr_val is R)");
      if (exec && (u_op == FO_RNDW) && (rzf != (R.m == 68'd0)))
        $fatal(1, "FPU: RNDW with rzf %0d, R.m %h", rzf, R.m);
      if (exec && (u_op == FO_RNDW) && r_nz && r_special)
        $fatal(1, "FPU: RNDW of a special result");
    end
  end
`endif

  // memory operand: m32 / m64 rearranged to the 80-bit layout when the command arrives (a
  // denormal keeps its own exponent: m_den), unpacked by the one 80-bit unpacker
  logic signed [17:0] cm_den;
  // (DA / DE: m32 / m16 arithmetic; DB /0 FILD m32, DF /0 FILD m16, DF /5 FILD m64)
  wire cm_int = c_op == 3'd2 || c_op == 3'd6 || (c_op == 3'd3 && c_modrm[5:3] == 3'd0) ||
                (c_op == 3'd7 && (c_modrm[5:3] == 3'd0 || c_modrm[5:3] == 3'd5));
  // (D9 / DD: only /0 is a load of m32 / m64; FLDCW etc. take the raw bytes)
  wire cm_f32 = c_op == 3'd0 || (c_op == 3'd1 && c_modrm[5:3] == 3'd0);
  wire cm_f64 = c_op == 3'd4 || (c_op == 3'd5 && c_modrm[5:3] == 3'd0);
  // (the conversion from cmd_*: a buffered command keeps its converted operand, b_m80)
  wire k_int = cmd_op == 3'd2 || cmd_op == 3'd6 || (cmd_op == 3'd3 && cmd_modrm[5:3] == 3'd0) ||
               (cmd_op == 3'd7 && (cmd_modrm[5:3] == 3'd0 || cmd_modrm[5:3] == 3'd5));
  wire k_f32 = cmd_op == 3'd0 || (cmd_op == 3'd1 && cmd_modrm[5:3] == 3'd0);
  wire k_f64 = cmd_op == 3'd4 || (cmd_op == 3'd5 && cmd_modrm[5:3] == 3'd0);
  // (the exponent rebias by bits, no adder: e + 3F80h / 3C00h is e's top bit, its inverse repeated,
  //  e's low bits; 0 -> 0 and all ones -> 7FFFh change only the repeated bits (h32 / h64))
  wire [7:0]  ce32 = cmd_mem[30:23];
  wire [10:0] ce64 = cmd_mem[62:52];
  wire        cz32 = ce32 == 8'd0, cz64 = ce64 == 11'd0;
  wire        ch32 = (&ce32) || (!ce32[7] && !cz32);
  wire        ch64 = (&ce64) || (!ce64[10] && !cz64);
  // (FLDU: m32 / m64 infinity / NaN (exponent all ones) or denormal (exponent 0, fraction nonzero); FLD m80
  //  and the integer loads never test it, checked against um's class below)
  assign cm_fu = k_f32 ? ((&ce32) || (cz32 && (|cmd_mem[22:0]))) :
                 k_f64 ? ((&ce64) || (cz64 && (|cmd_mem[51:0]))) : 1'b0;
  always_comb begin
    // (an integer: the raw 64-bit two's complement as a DEN-class value, exponent field 0)
    cm80 = k_f32 ? {cmd_mem[31], ce32[7], {7{ch32}}, ce32[6:0], !cz32, cmd_mem[22:0], 40'd0} :
           k_f64 ? {cmd_mem[63], ce64[10], {4{ch64}}, ce64[9:0], !cz64, cmd_mem[51:0], 11'd0} :
                   {k_int ? 16'd0 : cmd_mem[79:64], cmd_mem[63:0]};
  end
  always_comb begin
    // (m64 integer / m16, m32 in the high dword)
    cm_den = cm_f32 ? 18'sd16257 : cm_f64 ? 18'sd15361 : !cm_int ? ((c_op == 3'd7) ? 18'sd16449 : 18'sd1) :
             (c_op == 3'd7 && c_modrm[5:3] == 3'd5) ? 18'sd16446 : 18'sd16414;
  end
  // FBLD: 4 x (the most significant nonzero digit) + 3, the loop's first step
  logic [6:0] bld_n;
  always_comb begin
    bld_n = 7'd3;
    for (int k = 1; k < 18; k++) if (mem[4*k +: 4] != 4'd0) bld_n = 7'(4 * k + 3);
  end
  ur_t mu;
  assign um = mu;               // (from the registered operand, as ux / uy from the register RAM)
  always_comb begin
    mu = unpack80(mem);
    if (mu.c == CDEN || bcdf) mu.e = m_den;
    // (FBLD: only the sign and exponent, the significand 0 for the loop; clearing X / Y there cost ~190 LUTs)
    mu.m[67] = mint && mem[63];
    if (bcdf) mu.m = 68'd0;
  end

  always_ff @(posedge clk) begin
    done <= 2'(run && step && fin) + 2'(acc && qk && !rst);
    if (rst) begin
      run <= 1'b0; run_o <= 1'b0; run_r <= 1'b0; ms_cnt <= 3'd0; sh_r <= 1'b1; sh_l <= 1'b1; lz_ok <= 1'b0; st_v <= 1'b0; in_ack <= 1'b0; lm <= 2'd0;
      // RESET state of the i486 (86Box SF_FPU_reset): CW 0040h, SW 0, every register +0 and
      // tagged valid (the register RAM powers up zero; a later reset keeps its contents)
      cw <= 16'h0040; cwm <= 1'b0; sw <= 16'h0000; top <= 3'd0; empty <= 8'h00; dv_pr <= 68'd0; ka <= 1'b0; kb <= 1'b0;
      for (int j = 0; j < 8; j++) rmap[j] <= 3'(j);
    end else begin
`ifdef SIM
      if (ld_sv) begin
        cw <= ld_cw; cwm <= &ld_cw[5:0]; sw <= ld_sw; top <= ld_sw[13:11]; empty <= ld_empty;
      end
`endif
      in_ack <= 1'b0;
      ka <= ka_n && !ce; kb <= kb_n && !ce; kpa <= kpa_n; kpb <= kpb_n;
      if (st_ack) st_v <= 1'b0;
      // command: its first microinstruction is read in this cycle (dispatch ROM read ahead)
      if (acc && qk)
        // (ST(0) / ST(i) of the command after the last word; that word's write uses the map before)
        for (int j = 0; j < 8; j++)
          if (oh_tn[j]) rmap[j] <= ri_n;
          else if (oh_in[j]) rmap[j] <= rt_n;
      // (a quick command takes the rest too: harmless, the unit idle next)
      if (acc) begin
        run <= !qk; run_o <= !qk; run_r <= !qk;
        upc <= dsp_e[10:0];
        swp <= dsp_e[11];
        pend <= 8'd0; sf <= 1'b0; ovf <= 1'b0; denc <= 1'b0; dmode <= 1'b0; uadj <= 1'b0; oadj <= 1'b0; rnf <= 1'b0;
        // (rzf too, as ucode/fpmodel.py: a NORM RX / RY after a DIVL in a later instruction read the
        //  previous instruction's R = 0 and skipped the normalization: FPATAN's quotient)
        borrow <= 1'b0; negp <= 1'b0; cmpq <= 1'b0; tiny <= 1'b0; sq <= 1'b0; rem <= 1'b0; qh <= 3'd0; rzf <= 1'b0;
        zadd <= 1'b0; lm <= 2'd0; uf <= 3'd0; d67 <= 1'b0;
        ii <= ii_c;
        mem <= c_m80; m_den <= cm_den; mfu <= bv ? b_fu : cm_fu;
        kmode <= kmode_c;
        mint <= cm_int;
        bcdf <= c_op == 3'd7 && c_modrm[7:6] != 2'b11 && c_modrm[5:3] == 3'd4;
        // (FSCALE: 16 bits, IHI checks b's integer)
        isz <= (c_op == 3'd7) ? ((c_modrm[5:4] == 2'b11) ? 2'd2 : 2'd0) : (c_op == 3'd1 && c_modrm == 8'hFD) ? 2'd0 : 2'd1;
        // D8 / D9 memory: m32, DC / DD: m64, DB: m80; rounding: D9 / DD stores to m32 / m64
        // (DB /2 /3, DF /2 /3 /7: integer stores)
        // (FRNDINT: integer; FXTRACT, FPREM1, FPREM, FSCALE and the transcendentals: 64 bits; FYL2XP1:
        //  64 bits chopped)
        rfmt <= (c_modrm[7:6] != 2'b11 && c_op == 3'd1) ? 3'd1 :
                (c_modrm[7:6] != 2'b11 && c_op == 3'd5) ? 3'd2 :
                (c_modrm[7:6] != 2'b11 && (c_op == 3'd3 || c_op == 3'd7) &&
                 (c_modrm[5:4] == 2'b01 || (c_op == 3'd7 && c_modrm[5:4] == 2'b11))) ? 3'd3 :
                (c_op == 3'd1 && c_modrm == 8'hFC) ? 3'd3 :
                (c_op == 3'd1 && c_modrm == 8'hF9) ? 3'd7 :
                (c_op == 3'd1 && (c_modrm[7:2] == 6'b111100 || c_modrm == 8'hF4 || c_modrm == 8'hF5 ||
                                    c_modrm == 8'hF8 || c_modrm == 8'hFB || c_modrm == 8'hFD ||
                                    c_modrm == 8'hFE || c_modrm == 8'hFF)) ? 3'd4 : 3'd0;
      end
      // sequencing
      if (run && step) begin
        if (fin) begin
          if (!acc) begin run <= 1'b0; run_o <= 1'b0; run_r <= 1'b0; end
          if (!u_imm[3]) sw <= commit(sw, pend_e, cw, u_imm[0]);   // (CC: bits 14, 10, 8 below)
        end else begin
          upc <= npc;
          case (u_seq)
            FS_CALL: begin stk1 <= stk0; stk0 <= upc + 11'd1; end
            FS_CALLC: if (ceff) begin stk1 <= stk0; stk0 <= upc + 11'd1; end
            FS_ENDC: if (ceff) begin stk1 <= stk0; stk0 <= upc; end
            FS_RET: stk0 <= stk1;
            default: ;
          endcase
        end
      end
      if (acc && qk) sw[9] <= 1'b0;           // (FXCH's C1: after the last word's commit)
      // R.m: one mux, exec at its last 2:1 (rm_xw / rm_xv above; the shifter's result one input, rm_shr)
      R.m <= (exec_r && rm_xw && (u_op != FO_NORM)) ? rm_xv : rm_shr ? sh_res : rm_ld ? ms_res : dv_upd;
      // multiplier / shifter
      lzr <= nlz;
      // (sh_l off: lzr counted ms_a, not R.m; after an executed LD2: sh_l off in the next cycle, the
      //  shifter not a left shift of R.m there either)
      lz_ok <= (ms_cnt == 3'd0) && !(exec && (rmw_op || (u_op == FO_LD2))) && sh_l;
      // (after an executed LD2 a right shift of ms_a by ms_d: an ALIGN there in its own cycle, al_q)
      if (launch) begin sh_r <= 1'b0; sh_l <= u_op == FO_NORM; end
      else if (ms_cnt == 3'd0 || ms_cnt == 3'd1) begin sh_r <= 1'b1; sh_l <= !(exec && (u_op == FO_LD2)); end
      if (ms_cnt != 3'd0) begin
        ms_cnt <= ms_cnt - 3'd1;
        if (ms_cnt == 3'd1)
          case (ms_dst)
            2'd0: if (ms_nrm) X.z <= 1'b0;      // (X.m / Y.m: x_shw / y_shw; X.e / Y.e: their muxes below)
            2'd1: if (ms_nrm) Y.z <= 1'b0;
            default: begin if (ms_nrm) R.e <= nrm_e; end     // (R.m: rm_shr / ms_res)
          endcase
      end
      // the shifter's result into X.m / Y.m: its write-back, or NORM RX / RY in the word's own cycle (one
      // source, one enable: sh_res = sh_o there, a left shift has no sticky bit)
      if (x_shw || xm_d || xm_y || (exec && xld)) X.m <= xm_n;
      // X.e / Y.e: one mux each (a NORM's exponent landing or in its own cycle, ALIGN's larger one, the load)
      if ((ms_cnt == 3'd1 && ms_dst == 2'd0 && ms_nrm) || (exec && ((u_op == FO_NORM && nrm_q && u_a == 3'd3) ||
          (u_op == FO_ALIGN && aswap) || xld)))
        X.e <= (exec && xld) ? ldx.e : (exec && u_op == FO_ALIGN) ? Y.e : nrm_e;
      if ((ms_cnt == 3'd1 && ms_dst == 2'd1 && ms_nrm) || (exec && ((u_op == FO_NORM && nrm_q && u_a == 3'd4) ||
          (u_op == FO_ALIGN && !aswap))) || yld)
        Y.e <= yld ? ldy.e : (exec && u_op == FO_ALIGN) ? X.e : nrm_e;
      if (y_shw || yld) Y.m <= yld ? ldy.m : sh_res;
      // (ms_a: loaded whenever no operation runs, not only at the launch: read only while ms_cnt counts,
      //  so the enable is off a register and not exec's conditions / annul -> 68 bits)
      //  LD2: the loaded Y (with ms_b <= ldx.m: a MUL X * Y in the next word finds its products ready
      //  at its edge, mu_q, the result one cycle earlier; with ms_d <= X.e - Y.e an ALIGN in the next word
      //  shifts Y in its own cycle when X.e >= Y.e, al_q)
      //  LD (PD): the loaded X, DENR INT launched from it
      if (ms_cnt == 3'd0) ms_a <= (u_op == FO_LD2) ? ldy.m : (u_op == FO_LD) ? ldx.m : msa_s[1] ? R.m : msa_s[0] ? Y.m : X.m;
      if (ms_cnt == 3'd0 && u_op == FO_LD2) ms_d <= ld_d;
      mu_q <= exec && (u_op == FO_LD2);
      al_q <= exec && (u_op == FO_LD2) && ld_ge;
      if (launch) begin
        // (NORM X / Y: the count of ms_a first (ms_cnt 2); MUL: the product (2, 1 after LD2); shifts 1)
        ms_cnt <= ((u_op == FO_MUL && !(mu_q && !u_a[1])) || (u_op == FO_NORM && !u_a[2:1])) ? 3'd2 : 3'd1;
        ms_cl  <= cnd;
        ms_mul <= u_op == FO_MUL;
        ms_nrm <= u_op == FO_NORM;
        case (u_op)
          FO_ALIGN: begin                // the smaller exponent's significand shifted right into Y (keep: in place)
            ms_d <= al_d; ms_dst <= (aswap && u_b[2]) ? 2'd0 : 2'd1;
          end
          FO_NORM: begin                 // (RX: R normalized into X)
            ms_dst <= (u_a == 3'd3) ? 2'd0 : (u_a == 3'd4) ? 2'd1 : 2'(u_a);
            ms_e <= (u_a == 3'd0) ? X.e : (u_a == 3'd1) ? Y.e : R.e;
            if (u_a == 3'd3) begin X.s <= R.s; X.c <= CNORM; end
            if (u_a == 3'd4) begin Y.s <= R.s; Y.c <= CNORM; end
          end
          FO_MUL: ms_dst <= 2'd2;        // (MUL R: R * Y)
          FO_MOV: begin ms_d <= 7'd0; ms_dst <= 2'd2; end      // (MOV R,Y: R = Y)
          FO_LD: begin ms_d <= ld_dc; ms_dst <= 2'd2; end      // (LD XR PD: DENR INT of the loaded X)
          default: begin                // DENR (RY: into Y, its sign R's)
            ms_d <= dn_c; ms_dst <= u_b[0] ? 2'd1 : 2'd2;
            if (u_b[0]) Y.s <= R.s;
          end
        endcase
      end
      // store data (one mux and one enable: STM, FSTCW / FSTSW)
      if (st_we) st_v <= 1'b1;
      // st_d: one block with its own enables (not in the case arms: a u_op-keyed mux)
      // (cleared in the run's first cycle, frst: a registered enable, not exec's issue -> the 80 bits;
      //  the TAG / FBSTP loops build on it; nothing reads it before: SIM check below)
      if (st_we && !st_kb) st_d <= st_nx;
      else if (frst) st_d <= 80'd0;
      else begin
        if (st_dd) st_d[71:0] <= {dd_c[70:0], X.m[66]};
        if (st_tg) st_d[15:0] <= {tg, st_d[15:2]};
        if (st_we && !u_a[0]) st_d[79] <= X.s;          // (STM BCD: the sign)
      end
      // operations
      if (exec) zadd <= (u_op == FO_ADD) && !u_a[0] && ad_s[67:0] == 68'd0;
      if (exec) begin
        case (u_op)
          FO_MIN: begin                  // an item into the memory operand (unpacked into um next)
            mem <= c_m80; in_ack <= 1'b1;
          end
          FO_LD, FO_LD2: begin           // LD: X / Y (a); LD2: X (stack or memory) and Y (stack)
            // (X <= ldx: one enable with HADD's, xld below)
            if (u_op == FO_LD && u_a[0]) begin Y.s <= ldy.s; Y.c <= ldy.c; Y.z <= ldy.z; end
            // (XR: MOV R,X merged; PD: R.e the integer position, R.m the shift's write-back)
            if (u_op == FO_LD) ibig_q <= u_imm[3] && ld_dn[15];
            if (ld_xr) begin
              R.s <= ldx.s; R.e <= u_imm[3] ? 18'sd16446 : ldx.e; R.c <= ldx.c; R.z <= ldx.z;
              rzf <= ldx.c == CZERO;
              negp <= ldx.m[67];         // (a negative integer: NEGR next)
            end
            if ((lsrc == 3'd0 && e0) || (lsrc == 3'd1 && ei)) sf <= 1'b1;
            if (u_op == FO_LD2) begin
              Y.s <= ldy.s; Y.c <= ldy.c; Y.z <= ldy.z;
              cmpq <= 1'b1;              // (the adder is set to X - Y: CMP, CMPM)
              if ((u_b == 3'd0 && e0) || (u_b == 3'd1 && ei)) sf <= 1'b1;
            end
          end
          FO_WR: if (wr_ok && !wr_t) begin
            if (u_a == 3'd2) top <= top - 3'd1;
            empty[wr_ph] <= 1'b0;
            if (u_imm[2]) begin
              empty[top] <= 1'b1;
              top <= top + 3'd1;
            end
          end
          FO_POP: if (wok(pend, cw, u_imm[0])) begin
            empty[top] <= 1'b1;
            top <= top + 3'd1;
          end
          FO_STM: if (wok(pend_e, cw, 1'b1)) begin    // (data: st_we below)
            if (u_imm[2]) begin
              empty[top] <= 1'b1;
              top <= top + 3'd1;
            end
          end
          FO_FLG: pend <= (u_a[0] ? 8'd0 : pend) | u_imm[7:0];    // (a: 1 SET)
          FO_FLGIF: if (cnd) pend <= pend | u_imm[7:0];
          FO_KON: case (u_a)
            3'd0: begin R.s <= 1'b1; R.e <= 18'sh7FFF; end      // (R.m: rm_xv)
            3'd1: R.e <= 18'sd0;
            3'd2: R.e <= 18'sh7FFF;
            3'd4: R.e <= 18'sh7FFF;                                       // EMAX
            3'd5: R.e <= -18'sh3FFF;                                      // EMIN
            default: ;                                                    // IIND (R.m: rm_xv)
          endcase
          FO_SGN: case (u_a)
            3'd0: R.s <= cw[11:10] == 2'b01;     // (CW's RC, also under P64C)
            3'd1: R.s <= X.s ^ Y.s;
            3'd2: R.s <= X.s;
            3'd3: R.s <= Y.s;
            3'd6: R.s <= uf[0];
            3'd7: R.s <= !X.s;
            default: R.s <= u_a[0];
          endcase
          FO_UFC: begin                  // f[a] = the source (imm[0]: ^=)
            case (u_a[1:0])
              2'd0: uf[0] <= (uf[0] && u_imm[0]) ^ ufs;
              2'd1: uf[1] <= (uf[1] && u_imm[0]) ^ ufs;
              default: uf[2] <= (uf[2] && u_imm[0]) ^ ufs;
            endcase
          end
          FO_MOV: begin                  // (R only)
            if (u_b == 3'd0) begin R.s <= X.s; R.e <= X.e; R.c <= X.c; R.z <= X.z; end   // (R.m: rm_xv)
            else begin R.s <= Y.s; R.e <= Y.e; R.c <= Y.c; R.z <= Y.z; end
            rzf <= ((u_b == 3'd0) ? X.c : Y.c) == CZERO;
            negp <= (u_b == 3'd0) ? X.m[67] : Y.m[67];     // (a negative integer: NEGR next)
          end
          FO_NEGX: X.s <= !X.s;
          FO_STK: case (u_a)
            3'd0: top <= top + 3'd1;
            3'd2: top <= top - 3'd1;
            3'd3: ii <= u_imm[2:0];
            default: empty[wr_ph] <= 1'b1;   // (FREE: ST(i))
          endcase
          FO_CMP: begin                  // X <=> Y, signed (not both zero, no NaN)
            if (X.s != Y.s) begin
              lt <= X.s; gt <= !X.s;
            end else begin
              lt <= X.s ? cm_gt : cm_lt;
              gt <= X.s ? cm_lt : cm_gt;
            end
          end
          FO_CTL: case (u_a)
            3'd0: begin cw <= 16'h037F; cwm <= 1'b1; sw <= 16'h0000; top <= 3'd0; empty <= 8'hFF; end   // FINIT
            3'd1: begin sw[15] <= 1'b0; sw[7:0] <= 8'h00; end                              // FCLEX
            3'd2: begin                                                                  // FLDCW
              cw <= ldcw; cwm <= &ldcw[5:0];
              sw[15] <= ldcw_es; sw[7] <= ldcw_es;
            end
            // FLDENV / FRSTOR: SW, ES / B kept until the CW item sets them from the flags it unmasks
            // (not taken from the image; a dip here would drop FERR# for an error that stays)
            3'd5: begin sw <= {sw[15], mem[14:8], sw[7], mem[6:0]}; top <= mem[13:11]; end
            3'd6: for (int j = 0; j < 8; j++) empty[j] <= &mem[2*j +: 2];                   // TW
            3'd7: begin cw[5:0] <= 6'h3F; cwm <= 1'b1; sw[15] <= 1'b0; sw[7] <= 1'b0; end               // FSTENV: masked
            default: ;                                                                   // FSTCW / FSTSW: st_we
          endcase
          FO_CC: if (u_a[2]) begin       // FPREM: QUO / QUOI / PART when the result is written, C2Z
            sw[10] <= (u_a == 3'd7) ? u_b[0] : (u_a == 3'd6) && cc_ok;
            if (u_a != 3'd7 && cc_ok) begin
              sw[14] <= !u_a[1] && cc_q[1];
              sw[8]  <= !u_a[1] && cc_q[2];
              if (!u_a[1] && cc_q[0]) pend[7] <= 1'b1;
            end
          end else begin
            sw[14] <= cc_v[2]; sw[10] <= cc_v[1]; sw[8] <= cc_v[0];
            if (u_a == 3'd2 && X.s) pend[7] <= 1'b1;          // (FXAM: C1 = sign)
            if (u_imm[2] && wok(pend, cw, 1'b0)) begin
              empty[top] <= 1'b1;
              top <= top + 3'd1;
            end
          end
          FO_QUIET: case (u_a)
            3'd0: begin X.m[65] <= 1'b1; if (X.c == CSNAN) X.c <= CQNAN; end
            3'd1: begin Y.m[65] <= 1'b1; if (Y.c == CSNAN) Y.c <= CQNAN; cmpq <= 1'b1; end
            default: ;                  // (R.m[65]: rm_xv; R's class and z are not used)
          endcase
          FO_NEGY: Y.s <= !Y.s;
          FO_ALIGN: begin
            cmpq <= 1'b0; sq <= 1'b0;      // (sq: an ADD after a MUL)
            // signs (b: 1 X - Y, 2 Y - X); both take the larger exponent; unless keep (b[2]), X takes
            // the larger one's significand and sign, Y the smaller one's (shifted: the launch) and sign,
            // so a subtraction borrows only at equal exponents (ADD is symmetric)
            if (al_sw) begin
              X.s <= Y.s ^ (u_b[1:0] == 2'd1);
              Y.s <= X.s ^ (u_b[1:0] == 2'd2);
            end else begin
              X.s <= X.s ^ (u_b[1:0] == 2'd2);
              Y.s <= Y.s ^ (u_b[1:0] == 2'd1);
            end
          end
          FO_NORM: if (nrm_q) begin      // (lz_ok: lzr counts R.m; R.m: sh_res, rm_shr)
            if (u_a == 3'd2) R.e <= nrm_e;
            if (u_a == 3'd3) begin X.s <= R.s; X.c <= CNORM; X.z <= 1'b0; end   // (X.m: x_shw)
            if (u_a == 3'd4) begin Y.s <= R.s; Y.c <= CNORM; Y.z <= 1'b0; end   // (Y.m: y_shw)
          end
          FO_ADD: begin                  // X +- Y (a negative difference: NEGR; FPREM: X - Y / X +- R)
            // (HADD, a = 1: R = X +- R, sq kept, X = the next coefficient at kpa)
            if (!u_a[0]) sq <= 1'b0;     // (HADD's X <= ldx (b = 0: ux): xld below)
            R.e <= X.e;
            R.s <= X.s;                  // (R.m: rm_xv)
            borrow <= x_eff_sub && !ad_s[68];
            rzf <= ad_s[67:0] == 68'd0;
            negp <= x_eff_sub && !ad_s[68];
          end
          FO_MUL: begin                  // (the adder set up for HADD: X +- R)
            R.s <= (u_a[1] ? R.s : X.s) ^ Y.s; R.e <= (u_a[1] ? R.e : X.e) + Y.e - 18'sd16383;
            // (rzf: MUL X * Y with a zero operand, the product zero: RNDW's BZR; MULR clears it)
            sq <= 1'b1; negp <= 1'b0; cmpq <= 1'b0; rzf <= !u_a[1] && ((X.c == CZERO) || (Y.c == CZERO));
          end
          FO_DENR: if (!u_b[0]) begin
            R.e <= r_dene;
            dmode <= 1'b1;
          end
          FO_RND, FO_RNDF, FO_RNDW: begin
            // RND: an ordinary result is rounded; a tiny / overflowing one is left (renormalized)
            // for the microcode with its case (DENR, OVFR, BIAS); RNDF: rounding only
            ovf <= 1'b0; denc <= 1'b0; uadj <= 1'b0; oadj <= 1'b0; rnf <= 1'b0;
            dmode <= 1'b0;
            if (!is_rndf) tiny <= r_tiny;     // (a special result stays in R unrenormalized)
            if (rfmt == 3'd3) negp <= 1'b1;   // (an integer store: NEGR may follow)
            if (!is_rndf && zadd) R.s <= cw[11:10] == 2'b01;   // (an exact zero sum: +0, -0 rounding down)
            if (r_nz) begin
              if (!is_rndf && r_special) begin
                if (r_le0) begin
                  if (r_tiny && !cw[4]) uadj <= 1'b1; else denc <= 1'b1;
                end else if (!r_ovf)
                  rnf <= 1'b1;
                else begin
                  if (r_regd && !cw[3]) oadj <= 1'b1; else ovf <= 1'b1;
                end
              end else begin
                // (R.m <= r_m2, R.e <= r_efin: rnd_we at the end of the block)
                // (RNDW: its PE / C1 by pend_e into the commit)
                if (u_op != FO_RNDW)
                  pend <= pend | (r_inx ? (PE | (r_up ? C1 : 8'd0) | ((is_rndf && dmode && tiny) ? UE : 8'd0)) : 8'd0);
              end
            end
          end
          FO_BIAS: begin                 // unmasked under / overflow: the exponent biased
            uadj <= 1'b0; oadj <= 1'b0;
            R.e <= R.e + (uadj ? 18'(r_adj) : -18'sh6000);
            pend <= pend | (uadj ? UE : OE);
          end
          FO_OVFR: begin
            ovf <= 1'b0; denc <= 1'b0; uadj <= 1'b0; oadj <= 1'b0; rnf <= 1'b0;
            if (rc == 2'd0 || (rc == 2'd2 && !R.s) || (rc == 2'd1 && R.s)) begin
              R.e <= 18'sh7FFF;
              pend <= pend | OE | PE | C1;
            end else begin
              R.e <= r_maxe;                          // (R.m: the largest finite value, rm_xv)
              pend <= pend | OE | PE;
            end
          end
          // (exponent compares through ALIGN's subtractor: NaN selection, exponents in 0..7FFF)
          FO_CMPE: begin lt <= aswap; gt <= !aswap && (X.e != Y.e); cmpq <= 1'b1; end
          FO_CMPM: begin lt <= !ad_s[68]; gt <= ad_s[68] && cm_mnz; cmpq <= 1'b0; end
          FO_NEGR: begin R.s <= !R.s; borrow <= 1'b0; negp <= 1'b0; rzf <= ad_s[67:0] == 68'd0; end
          FO_DIVI: if (u_a[1]) begin   // SQP: R = 1.0, the adder X - R (DIVI SQRT: the sticky bit)
            sq <= 1'b1;
          end else begin
            R.s <= u_a[0] ? X.s : X.s ^ Y.s;
            Y.s <= X.s;
            cmpq <= 1'b1; sq <= u_a[0]; d67 <= u_a[2]; rem <= 1'b0;   // (rem: a REM INIT whose loop was skipped)
            dv_pr <= {!u_a[0], u_a[0] && !X.e[0], u_a[0] && X.e[0], 65'd0};
            dstk <= !(u_a[0] && X.e[0]) || cm_mnz;
            // (R.m: 0 / X - 1 from root bit 2^-1 for an even unbiased exponent / 2^-1, rm_xv)
            if (u_a[0] && X.e[0]) X.m[66] <= 1'b0;
          end
          FO_DIVL: begin
            cmpq <= dv_q;
            dstk <= dstk && cm_mnz;
            dv_pr <= dv_last ? 68'd0 : {1'b0, dv_pr[67:1]};
            if (dv_last) begin sq <= 1'b0; rem <= 1'b0; lm <= 2'd0; end
            if (rem && lm == 2'd0) qh <= {qh[1:0], dv_q};      // (FPREM only: a DIV67 keeps n)
            rcnt <= rcnt - 7'd1;
            // FBLD: X = 2 (X - B - e) + the BCD bit, MSB first: X = 10 X + digit per digit (R.m: rm_xv)
            if (bld && rcnt[1:0] == 2'd0) b0r <= mem[rcnt];
            // FBSTP: X's top bits into the double dabble (st_dd; a carry out of digit 17: overflow)
            if (lm == 2'd2 && dd_c[71]) ovf <= 1'b1;
          end
          FO_FMT: rfmt <= u_a;
          FO_REM: case (u_a)
            3'd0: begin                  // INIT: m + 1 steps
              rcnt <= {1'b0, rm_m[5:0]}; qh <= 3'd0; rem <= 1'b1; cmpq <= 1'b1; sq <= 1'b0; Y.s <= X.s;
            end
            3'd3: ;                      // EXP (R.e: ex_we below)
            3'd4: begin                  // BLD: 4 steps a digit from X = Y = 0 (LD2 M80, M80: um.m = 0) and R = 0
              // (from the most significant nonzero digit: leading zero digits only add 0 to 0)
              rcnt <= bld_n; rem <= 1'b1; lm <= 2'd1; b0r <= 1'b0;
              negp <= 1'b0; sq <= 1'b0; cmpq <= 1'b1;
            end
            3'd5: begin                  // BST: X.e[5:0] + 2 steps, X shifted through the adder (R = 0)
              rcnt <= {1'b0, X.e[5:0] + 6'd1}; rem <= 1'b1; lm <= 2'd2; negp <= 1'b0; sq <= 1'b1;
            end
            3'd6: begin                  // TAG: 9 steps, i = -TOP
              rcnt <= 7'd8; rem <= 1'b1; lm <= 2'd3;
            end
            default: begin               // CADD / CSUB (X = Y)
              sq <= 1'b1; cmpq <= u_a[1];
              if (u_a[1]) begin X.s <= !X.s; Y.s <= !Y.s; qh <= qh + 3'd1; end
            end
          endcase

          FO_CMPSE: begin
            lt <= (X.s != Y.s) ? Y.s : aswap;
            gt <= (X.s != Y.s) ? X.s : (!aswap && (X.e != Y.e));
          end
          default: ;
        endcase
        // i: -TOP (REM TAG), + 1 (the TAG loop, LD / LD2 / MIN imm[0])
        if (u_op == FO_REM && u_a == 3'd6) ii <= -top;
        if (((u_op == FO_LD || u_op == FO_LD2 || u_op == FO_MIN) && u_imm[0]) || (u_op == FO_DIVL && lm == 2'd3))
          ii <= ii + 3'd1;
        // RNDW: the stack change of its WR (the write itself a cycle later, pw_v)
        if (u_op == FO_RNDW && wr_ok) begin
          empty[wr_ph] <= 1'b0;
          if (u_imm[2]) begin
            empty[top] <= 1'b1;
            top <= top + 3'd1;
          end
        end
        // R.e from the exponent adder (one enable, its own mux): DIVI, REM EXP, MOV R,X imm 1 (FSCALE)
        if (ex_we) begin
          R.e <= (u_op == FO_DIVI && u_a[0]) ? (dv_es >>> 1) : dv_es;
          ebig_r <= ((u_op == FO_DIVI && u_a[0]) ? (dv_es >>> 1) : dv_es) > 18'shDFFE;
        end
        // X from the load mux (one enable): LD X, LD2, HADD (the next coefficient)
        if (xld) begin X.s <= ldx.s; X.c <= ldx.c; X.z <= ldx.z; end
        // RND's rounded R last (one enable, not by the carry: the late r_carry / r_m2 at the final 2:1)
        if (rnd_we) R.e <= r_efin;      // (R.m: rm_xv)
      end
    end
  end
`ifdef FPTRACE
  // (a trace like ucode/fpmodel.py FPTRACE=1: each word's address and X / Y / R after it)
  logic        tr_v;
  logic [10:0] tr_pc;
  always_ff @(posedge clk) begin
    tr_v <= run && step;
    tr_pc <= upc;
    if (tr_v)
      $display("  %4d | X %0d %05x %018x  Y %0d %05x %018x  R %0d %05x %018x", tr_pc, X.s, X.e, X.m, Y.s, Y.e, Y.m,
               R.s, R.e, R.m);
  end
`endif
endmodule
