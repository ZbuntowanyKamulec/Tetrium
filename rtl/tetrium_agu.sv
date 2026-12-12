// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 ZbuntowanyKamulec
// Tetrium address stages A1 and A2
`include "tetrium_cfg.svh"
//  A1: register reads, offset = base + index * scale + displacement (16-bit wrap
//      applied), A-origin register updates, A-executed ops, early branches,
//      scoreboard for the GPR / CS / DF / T0 sources
//  A2: linear address = segment base + offset, D-cache row address (into the BRAM),
//      secondary (store) address, the limit / rights descriptors of both accesses
//      (compared in M), data micro-TLB lookup; segment interlock
//  A1 register view: the A-copy plus the E write being applied this cycle and the
//  A-executed result of the previous uop (no wait for the A-copy write), plus the
//  data of a plain load in E once it is final (load -> address: 2 stall cycles)
//  * keeps a speculative copy of GPRs / segment regs / DF ("A-copy").
//    (E)SP, (E)SI, (E)DI and (E)CX are updated here directly by stack, string
//    and loop uops (68040-style EA-stage register update), so push/pop/string
//    sequences never interlock.  Everything else is written from E.
//  * scoreboard: A-stage sources vs. E-computed destinations in M and E
//  * effective/linear address generation (primary load/RMW address and
//    secondary store address for PUSH / STOS / MOVS), 16- and 32-bit
//    addressing (base + index * scale + displacement)
//  * resolves direct jumps, LOOP and JCXZ early (2-cycle penalty)
import tetrium_pkg::*;
module tetrium_agu #(
    parameter bit HAS_FPU = 1'b0         // x87: an ESC memory form checks its whole operand
) (
    input  logic        clk,
    input  logic        rst,
    // from decode
    input  logic        a_vld_eff,
    input  logic        a_last,
    input  logic [AF_BITS-1:0] a_af,
    input  logic [45:0] a_sel,
    input  logic [UW_BITS-1:0] a_uw,
`ifdef UCOV
    input  logic [ROM_AW-1:0] a_upc,
    output logic [ROM_AW:0]   m_upc,   // {the uop runs (not skipped / killed), ROM address}
`endif
    input  logic [7:0]  c_op,
    input  logic        c_pg,
    input  logic [7:0]  c_modrm,
    input  logic [31:0] c_disp,
    input  logic [31:0] c_imm,
    input  logic [31:0] c_ip_start,
    input  logic [31:0] c_ip_nx,
    input  logic [1:0]  c_rep,
    input  logic        c_os32,
    input  logic        c_as32,
    input  logic        c_lock,
    input  logic        c_ud,
    input  logic [2:0]  c_sreg,
    input  logic        c_pt,
    input  logic [31:0] c_ptgt,
    input  logic [3:0]  c_bid,
    input  logic        c_inj,
    input  logic [5:0]  c_srdm,
    output logic        a_repkill,
    // stall / flush
    input  logic        hold_m,
    output logic        hold_a,
    input  logic        hold_m_d,     // copy of hold_m (decode's hold only)
    output logic        hold_a_d,     // copies of hold_a for decode: its A registers / ROM ...
    output logic        hold_a_l,     // ... and D1 (IR capture, position / prefix state)
    input  logic        a20m,          // force linear address bit 20 to 0
    input  logic [15:0] init_seg [6],  // reset selectors (descriptor cache bases)
    input  logic [31:0] init_csbase,   // reset CS base
    input  logic        flush_e,       // restore A-copy from E-copy
    input  logic [255:0] e_gpr,
    input  logic        e_df,
    input  logic        e_pm,          // protected mode (CR0.PE, not V86): access rights checked
    input  logic [31:0] e_t0,          // microcode temporary T0 (address of an AM_TA uop)
    input  logic        e_byp_t0,      // plain load into T0 in E (e_byp_d, final with e_byp_ok)
    input  logic [31:0] e_idtb,        // IDTR base (interrupt vector reads)
    input  logic [31:0] e_gdtb,        // GDTR / LDTR / TR bases (system table accesses)
    input  logic [31:0] e_ldtb,
    input  logic [31:0] e_trb,
    input  logic [31:0] e_trl,          // TSS limit
    input  logic [15:0] e_gdtl,        // table limits: a descriptor / gate read beyond is not done
    input  logic [15:0] e_idtl,        //   (E raises the #GP; no translation, no A bit, no #PF)
    input  logic [31:0] e_ldtl,
    output logic        m_noacc,
    input  logic        e_tss32,       // TR is a 386 TSS (TSZ size, TSS slot offsets)
    input  logic        c_ecv,         // the delivery in progress pushes an error code (ifec uops)
    input  logic        e_ldtw,        // the uop in E loads LDTR
    output logic [31:0] a_ssbase,      // SS base and access bytes for E
    output logic [47:0] a_sacc,
    // E-computed register writes (also applied to the A-copy)
    input  logic [23:0] ewh0, input logic [23:0] ewh1,    // [3*reg+lane]
    input  logic [31:0] ewv0, input logic [31:0] ewv1,
    // segment register writes (the descriptor cache lives here only; E keeps the selectors)
    input  logic        esw_en, input logic [2:0] esw_r,
    input  logic [1:0]  esw_k,          // 0 descriptor, 1 real-mode data, 2 real-mode CS, 3 V86
    input  logic [31:0] esw_base, input logic [31:0] esw_lim,
    input  logic [7:0]  esw_acc, input logic esw_db, input logic esw_nul,
    input  logic        edf_en, input logic edf_v,
    input  logic        ss_snap, input logic ss_rest,   // SS checkpoint (see exec)
    // scoreboard: destinations of uops in M and E ([7:0] GPR, [13:8] segment, [14] DF, [15] T0)
    input  logic [15:0] m_dmask_in,
    input  logic [15:0] e_dmask_in,     // E uop + pending (written next cycle) destinations
    input  logic [7:0]  e_dm_e,         // GPR destinations of the uop in E alone
    input  logic [7:0]  e_byp_m,        // plain load in E: its GPR
    input  logic        e_byp_ok,       // ... with final data
    input  logic        e_byp_32,
    input  logic [31:0] e_byp_d,
    // combinational address for the D-cache BRAM
    output logic [9:0]  ac_row,        // D-cache rows (odd-word bank: lin, even-word bank: lin + 4)
    output logic [9:0]  ac_row1,
    output logic [1:0]  ac_w2,         // word address bit 2 of lin + 4 / lin (with the rows: page offset bits 11:2)
    // A -> M pipeline register
    output logic        m_valid,
    output logic [UW_BITS-1:0] m_uw,
    output logic        m_last,
    output logic        m_bnd,
    output logic        m_w,
    output logic [1:0]  m_sz,          // operand size of the uop: 0 byte, 1 word, 2 dword
    output logic [1:0]  m_msz,         // size of its memory load
    output logic [7:0]  m_op,
    output logic        m_pg,
    output logic [7:0]  m_modrm,
    output logic [31:0] m_imm,
    output logic [31:0] m_disp,
    output logic [31:0] m_ip_start,
    output logic [31:0] m_ip_next,
    output logic [2:0]  m_sreg,
    output logic [1:0]  m_rep,
    output logic        m_os32,
    output logic        m_as32,
    output logic        m_lock,
    output logic        m_pt,
    output logic [31:0] m_ptgt,
    output logic [3:0]  m_bid,
    output logic        m_inj,
    output logic [2:0]  m_abr,
    output logic [31:0] m_lin,         // linear address of the first byte
    output logic [31:2] m_lin4,        // word address of the next word (lin + 4)
    // D-cache tag sets per line-parity bank: the set of whichever of the two lines (lin,
    // lin + 4) has that parity (registered here: the tag LUTRAM address comes from a register)
    output logic [$clog2(`DC_KB * 1024 / `DC_WAYS) - $clog2(`LINE_B) - 2:0] m_tset0, m_tset1,
    output logic [31:0] m_off,         // effective address (offset), for LEA
    output logic [31:0] m_slin,        // secondary (store) address
    output logic [31:2] m_slin4,
    // bit 20 of the linear addresses before the A20 gate {slin4, slin, lin4, lin} (debug
    // register compares: the 486 compares linear addresses, A20M# masks the physical one)
    output logic [3:0]  m_l20,
    output logic        m_spw, output logic [31:0] m_spv,
    output logic        m_siw, output logic [31:0] m_siv,
    output logic        m_diw, output logic [31:0] m_div,
    output logic        m_cxw, output logic [31:0] m_cxv,
    output logic [31:0] m_tgt,
    output logic        m_teq,         // m_tgt == m_ptgt (the predicted target is the direct one)
    output logic        m_tbad,        // the direct branch target is beyond the code segment limit
    output logic [31:0] m_brlin,
    output logic        m_cxnz,
    output logic        m_ataken,
    output logic        m_aex,
    output logic [15:0] m_dmask,
    output logic [7:0]  m_ldm,         // plain 16/32-bit load into this GPR (one-hot)
    output logic        m_ld32,
    output logic        m_ldt0,        // plain load into T0
    output logic [1:0]  m_amis,        // {secondary, primary} access misaligned (#AC if enabled, decided in E)
    output logic [2:0]  m_xc,          // exception of the uop: 0 none, 1 #UD, 2 #GP, 3 #SS (combinational in M)
    output logic        m_xs,          // ... found only on the secondary (store) address
    // paging: data micro-TLB (MMU) checked in A2; M replays a miss through the TLB
    input  logic        pg,            // CR0.PG (and PE)
    input  logic        wp,            // CR0.WP
    input  logic [1:0]  e_cpl,
    input  logic [(1<<`UT_SB)*`UT_WAYS-1:0]    ut_v,   // data micro-TLB (MMU), [set * UT_WAYS + way]
    input  logic [(1<<`UT_SB)*`UT_WAYS*42-1:0] ut_e,
    input  logic        ut_we,         // micro-TLB entry write (its LUT RAM copies here: 16 x 1)
    input  logic [4:0]  ut_wa,         //   entry index [set * UT_WAYS + way]
    input  logic [41:0] ut_wd,
    input  logic [(1<<`UT_SB)*`UT_WAYS*3-1:0]  ut_lo,
    input  logic [(1<<`UT_SB)*`UT_WAYS*2-1:0]  ut_w,
    output logic [1:0]  ut_tv,         // its hits used (uop leaving M): {secondary, primary}
    output logic [9:0]  ut_tsw,        //   entry index each
    output logic [31:12] dl_a,         // TLB D port (M replay)
    input  logic        dl_gnt,        // the TLB read port is the replay's this cycle
    input  logic        dl_hit,
    input  logic [41:0] dl_e,
    output logic        dl_user,       // rights of the replayed access (checked per TLB way)
    output logic        dl_wr,
    input  logic        dl_okp,
    input  logic        dl_okw,
    output logic        m_rp,          // M replays a micro-TLB miss this cycle (M holds)
    input  logic        x_act,         // E's late port has the D-cache read port this cycle
    output logic        mlp_p_ld,      // load the micro-TLB from the replay lookup (primary / secondary)
    output logic        mlp_s_ld,
    output logic [31:12] mlp_vpn,
    output logic [2:0]  lt_v,          // LRU touches of micro-TLB hits {-, secondary, primary}
    output logic [14:0] lt_sw,
    output logic [31:12] m_pppn,       // physical page of the primary / secondary access
    output logic        m_pok,         //   usable: rights (and D for a write) checked
    output logic        m_ppcd,
    output logic [31:12] m_sppn,
    output logic        m_sok,
    output logic [1:0]  m_ucpl,
    // early redirect + BTB training
    output logic        ra_v,
    output logic [31:0] ra_csb,        // code segment base of the redirect
    output logic [31:0] ra_ip,
    output logic        ba_we,
    output logic [31:0] ba_lin,
    output logic        ba_taken,
    output logic        ba_inval,
    output logic [1:0]  ba_kind,
    output logic [3:0]  ba_bid,        // predictor snapshot id (training and A redirects)
    output logic        ra_rpush,
    output logic [31:0] ra_rip,
    output logic [31:0] ba_tgt,
    output logic        a2_valid,      // a uop in A2 (pipeline-empty checks)
    // A-copy for debug
    output logic [191:0] dbg_sbase,
    output logic [191:0] dbg_slim,
    output logic [59:0]  dbg_sattr      // per segment {nul, db, acc[7:0]}
);
  // width of the limit-check extent (size - 1): 4 bits, 7 with the x87 environment / state forms
  localparam int NXW = HAS_FPU ? 7 : 4;
  wire [31:0] c_ip_next = c_ip_nx;
`include "tetrium_asel.svh"

  // A20 gate on every linear address formed here
  // (paging: A20M# masks the physical address, after translation: tetrium_mmu)
  function automatic logic [31:0] a20(input logic [31:0] x);
    return {x[31:21], x[20] && !(a20m && !pg), x[19:0]};
  endfunction

  // ---------------------------------------------------------------- A-copy
  logic [31:0] g [8];
  logic        df;
  // descriptor caches (ES CS SS DS FS GS): base, limit, access byte, B/D, null (protected-mode
  // null selector: every access faults); cs_lim1 = CS limit + 1 (instruction end check)
  logic [31:0] sb [6], sl [6];
  logic [7:0]  sa [6];
  logic [5:0]  sd, sn;
  logic [32:0] cs_lim1;
  genvar gi;

  // A1 register view (see header): gb = A-copy + E write of this cycle + A-executed
  // result of the last uop, ga = gb + plain-load bypass from E
  // (the result is registered first: written into the A-copy directly, the adder and the
  // write select made a path from decode's selects to the A-copy among the slowest)
  logic        aexp_v, aexp_d32;
  logic [2:0]  aexp_r;
  logic [31:0] aexp_val;
  logic [31:0] gb [8], ga [8];
  always_comb begin
    for (int i = 0; i < 8; i++) gb[i] = g[i];
    if (aexp_v) begin
      gb[aexp_r][15:0] = aexp_val[15:0];
      if (aexp_d32) gb[aexp_r][31:16] = aexp_val[31:16];
    end
    for (int i = 0; i < 8; i++) begin
      if (ewh0[3*i])   gb[i][7:0]   = ewv0[7:0];
      if (ewh0[3*i+1]) gb[i][15:8]  = ewv0[15:8];
      if (ewh0[3*i+2]) gb[i][31:16] = ewv0[31:16];
      if (ewh1[3*i])   gb[i][7:0]   = ewv1[7:0];
      if (ewh1[3*i+1]) gb[i][15:8]  = ewv1[15:8];
      if (ewh1[3*i+2]) gb[i][31:16] = ewv1[31:16];
    end
    for (int i = 0; i < 8; i++)
      ga[i] = !e_byp_m[i] ? gb[i] : e_byp_32 ? e_byp_d : {gb[i][31:16], e_byp_d[15:0]};
  end

  // ---------------------------------------------------------------- fields
  wire [4:0] amode  = a_af[AF_AMODE_L +: AF_AMODE_W];
  wire [6:0] aoff0  = a_af[AF_AOFF_L +: AF_AOFF_W];
  // (a 286 TSS: the SS:SP slots are at half the 386 offsets; TAH (x87 environment fields): half
  //  with a 16-bit operand size, the 16-bit layout)
  wire [6:0] aoff   = (((amode == AM_TSS) && !e_tss32) || (HAS_FPU && (amode == AM_TAH) && !c_os32)) ? {1'b0, aoff0[6:1]} : aoff0;
  // error code push of a delivery without one: a no-op
  wire       uskip  = a_af[AF_IFEC_L] && !c_ecv;
  wire [1:0] sec    = a_af[AF_SEC_L +: AF_SEC_W];
  wire       repchk = a_af[AF_REPCHK_L];
  wire [2:0] abr    = a_af[AF_ABR_L +: AF_ABR_W];
  wire       rep    = c_rep[1];
  wire [6:0] eop    = a_uw[UW_EOP_L +: UW_EOP_W];
  wire [4:0] d1     = a_uw[UW_D1_L +: UW_D1_W];
  wire [4:0] d2     = a_uw[UW_D2_L +: UW_D2_W];
  wire [3:0] esz    = a_uw[UW_ESZ_L +: UW_ESZ_W];
  wire [2:0] rfix   = a_uw[UW_RFIX_L +: UW_RFIX_W];
  wire       um16   = a_uw[UW_M16_L];
  // operand size of the uop
  wire       w      = (esz == SZ_W0) ? c_op[0] : (esz == SZ_W3) ? c_op[3] : (esz != SZ_B);
  wire       st32   = sd[2];                       // 32-bit stack (SS.B)
  // (SS: the stack size, for SP / ESP and BP / EBP of ENTER / LEAVE)
  wire [1:0] sz     = !w ? 2'd0 : (esz == SZ_W16 || esz == SZ_SEL) ? 2'd1 : (esz == SZ_D32) ? 2'd2 :
                      (esz == SZ_SS) ? (st32 ? 2'd2 : 2'd1) :
                      (esz == SZ_TSZ) ? (e_tss32 ? 2'd2 : 2'd1) :
                      c_os32 ? 2'd2 : 2'd1;
  // step size of stack / string uops (bytes), from the A fields: 0 byte or operand
  // size by opcode bit 0, 1 operand size, 2 16 bit
  wire [1:0] asz    = a_af[AF_ASZ_L +: AF_ASZ_W];
  wire [2:0] szb    = (asz == 2'd2) ? 3'd2 : ((asz == 2'd0) && !c_op[0]) ? 3'd1 : c_os32 ? 3'd4 : 3'd2;
  // address sizes: the instruction's for memory operands, strings and the
  // count register; the stack's for push / pop (16 bit until protected mode)
  wire       is_stk = (amode == AM_POP) || (amode == AM_POPN);
  wire       is_dsc = (amode == AM_DSCR) || (amode == AM_DSCI) || (amode == AM_DSCT);
  // T0 as the base: TA / TAH / TAS (segment-relative), DSCT (selector), TSS / LIN (system)
  wire       is_ta  = (amode == AM_TA) || (amode == AM_TAH) || (amode == AM_TAS) || (amode == AM_DSCT) ||
                      (amode == AM_TSS) || (amode == AM_LIN);
  // (vector and system table reads: 32-bit, the tables may lie anywhere)
  wire       is_vec = (amode == AM_VEC) || (amode == AM_VEC2);
  wire       is_sys = is_vec || is_dsc || (amode == AM_IDT) || (amode == AM_TSS) || (amode == AM_LIN) ||
                      (amode == AM_TSSA);
  wire       a32    = (is_stk || (amode == AM_TAS)) ? st32 : is_sys ? 1'b1 : c_as32;
  // (A-executed register ops other than LEA: the full 32-bit sum, see aexp_val)
  wire       aexr   = a_sel[AS_AEX] && (amode != AM_EAC);
  wire [31:0] amask = (a32 || aexr) ? 32'hFFFF_FFFF : 32'h0000_FFFF;

  // ---------------------------------------------------------------- EA
  logic [31:0] disp2;      // displacement of the second part of a far pointer
  // (0F 01: SGDT / SIDT / LGDT / LIDT, the base after the 16-bit limit at either size)
  // (registered from the instruction's fields: valid from its second uop on, so an EA2
  //  uop is never the first of a sequence)
  // (x87 escapes: EA2 = EA + 4, EA3 = EA + 8, the parts of 64 / 80-bit operands)
  wire       c_esc = !c_pg && (c_op[7:3] == 5'b11011);
  // (an ESC memory form's EA uop checks the segment limit for the whole operand (86Box
  //  CHECK_READ_EA / CHECK_WRITE_EA): its size - 1 by the opcode, as tetrium_exec's fn1;
  //  FLDENV / FNSTENV 14 / 28 bytes, FRSTOR / FNSAVE 94 / 108 by the operand size)
  logic [NXW-1:0] esc_n1;
  always_comb
    case (c_op[2:0])
      3'd0, 3'd2: esc_n1 = NXW'(3);
      3'd1:       esc_n1 = !c_modrm[5] ? NXW'(3) : c_modrm[3] ? NXW'(1) : c_os32 ? NXW'(27) : NXW'(13);
      3'd3:       esc_n1 = (c_modrm[5] && c_modrm[3]) ? NXW'(9) : NXW'(3);
      3'd4:       esc_n1 = NXW'(7);
      3'd5:       esc_n1 = !c_modrm[5] ? NXW'(7) : c_modrm[3] ? NXW'(1) : c_os32 ? NXW'(107) : NXW'(93);
      3'd6:       esc_n1 = NXW'(1);
      default:    esc_n1 = !c_modrm[5] ? NXW'(1) : c_modrm[3] ? NXW'(7) : NXW'(9);
    endcase
  // (#AC: the operand's alignment by the i486 table (PRM 9.8.17), checked at the EA uop alone (its
  //  other uops, parts and items, are not): m16 2, m32 4, m64 / m80 (BCD too) 8, the FLDENV / FNSTENV /
  //  FRSTOR / FNSAVE image 2 or 4 by the operand size.  Coded as LC_N: 1 word, 3 dword, 2 qword)
  logic [1:0] esc_al;
  always_comb
    case (c_op[2:0])
      3'd0, 3'd2: esc_al = 2'd3;
      3'd1:       esc_al = (!c_modrm[5] || (!c_modrm[3] && c_os32)) ? 2'd3 : 2'd1;
      3'd3:       esc_al = (c_modrm[5] && c_modrm[3]) ? 2'd2 : 2'd3;
      3'd4:       esc_al = 2'd2;
      3'd5:       esc_al = !c_modrm[5] ? 2'd2 : (c_modrm[3] || !c_os32) ? 2'd1 : 2'd3;
      3'd6:       esc_al = 2'd1;
      default:    esc_al = !c_modrm[5] ? 2'd1 : 2'd2;
    endcase
  logic [31:0] disp3;
  always_ff @(posedge clk) begin
    disp2 <= c_disp + (((c_os32 || c_esc) && !(c_pg && c_op == 8'h01)) ? 32'd4 : 32'd2);
    disp3 <= c_disp + 32'd8;
  end

  wire [7:0]  bsel = a_sel[AS_B +: 8];
  wire [8:0]  isel = a_sel[AS_I +: 9];
  wire [11:0] dsel = a_sel[AS_D +: AS_DW];
  wire [8:0]  ssel = a_sel[AS_S +: AS_SW];      // ES CS SS DS FS GS, descriptor table, IDT, TSS
  wire        aex  = a_sel[AS_AEX];             // A-executed register op (tetrium_asel.svh)
  wire        asub = a_sel[AS_ASUB];
  wire [2:0]  areg = a_sel[AS_AREG +: 3];
  wire [1:0]  scl  = a_sel[AS_SCL +: 2];
  wire        dscm = a_sel[AS_DSCM];            // base = selector: masked to its index
  // T0 with the plain-load bypass from E
  wire [31:0] t0v  = !e_byp_t0 ? e_t0 : e_byp_32 ? e_byp_d : {16'h0, e_byp_d[15:0]};
  logic [31:0] bv, iv0, iv, dv;
  // Base / index read: the register is selected from the A-copy, in parallel
  // with whether the selected register has a newer value (registered one-hot
  // terms), and that value replaces it per lane.  Age, oldest first: A-copy,
  // pending E write (port 0, port 1), plain load in E, A-executed result (the
  // last two never target a register that is also in an older pending write).
  logic [31:0] rsel [2];
  // (rsl: a local name must not hide a module-level one, Quartus 17 crashes)
  always_comb
    for (int k = 0; k < 2; k++) begin
      logic [7:0]  rsl;
      logic [31:0] gv, r;
      logic [2:0]  h0, h1;
      logic        hl, hx;
      rsl = (k == 0) ? bsel : (isel[7:0] | {7'd0, isel[8]});
      gv = '0; h0 = '0; h1 = '0;
      for (int i = 0; i < 8; i++) begin
        gv = gv | ({32{rsl[i]}} & g[i]);
        for (int l = 0; l < 3; l++) begin
          h0[l] = h0[l] | (rsl[i] & ewh0[3*i+l]);
          h1[l] = h1[l] | (rsl[i] & ewh1[3*i+l]);
        end
      end
      hl = |(rsl & e_byp_m);
      hx = aexp_v && rsl[aexp_r];
      r = gv;
      if (hx)         r[7:0] = aexp_val[7:0];
      else if (hl)    r[7:0] = e_byp_d[7:0];
      else if (h1[0]) r[7:0] = ewv1[7:0];
      else if (h0[0]) r[7:0] = ewv0[7:0];
      if (hx)         r[15:8] = aexp_val[15:8];
      else if (hl)    r[15:8] = e_byp_d[15:8];
      else if (h1[1]) r[15:8] = ewv1[15:8];
      else if (h0[1]) r[15:8] = ewv0[15:8];
      if (hx && aexp_d32)      r[31:16] = aexp_val[31:16];
      else if (hl && e_byp_32) r[31:16] = e_byp_d[31:16];
      else if (h1[2])          r[31:16] = ewv1[31:16];
      else if (h0[2])          r[31:16] = ewv0[31:16];
      rsel[k] = r;
    end
  always_comb begin
    bv = rsel[0]; iv0 = rsel[1];
    // T0 (bit-string / ENTER / system addresses, a selector) takes the base register's place
    if (is_ta) bv = bv | t0v;
    if (dscm) bv = bv & 32'h0000_FFF8;
    // XLAT: AL as the index
    if (isel[8]) iv0 = {24'h0, iv0[7:0]};
    bv  = bv & amask;
    iv  = (iv0 & amask) << scl;
    dv = ({32{dsel[0]}} & c_disp) | ({32{dsel[1]}} & disp2) |
         ({32{dsel[2]}} & {22'd0, c_imm[7:0], 2'b00}) | ({32{dsel[3]}} & {22'd0, c_imm[7:0], 2'b10}) |
         ({32{dsel[4]}} & c_imm) | ({32{dsel[5]}} & ~c_imm) |
         ({32{dsel[6]}} & 32'h0000_0001) | ({32{dsel[7]}} & 32'hFFFF_FFFF) |
         ({32{dsel[8]}} & {25'd0, aoff}) | ({32{dsel[9]}} & {16'd0, c_imm[15:3], aoff[2:0]}) |
         ({32{dsel[10]}} & {21'd0, c_imm[7:0], aoff[2:0]}) | ({32{dsel[11]}} & disp3);
  end
  // displacement as an address term (the A-executed ops use dv unmasked)
  wire [31:0] dva   = dv & amask;
  // offset: carry-save (3:2) + one adder; 16-bit addressing wraps at 64 KB here
  wire [31:0] o_s   = bv ^ iv ^ dva;
  wire [31:0] o_m   = (bv & iv) | (bv & dva) | (iv & dva);
  // (the second part of a far pointer / BOUND (EA2) wraps too: (EA + 2 / 4) mod 64K, each
  //  part limit-checked on its own, as the 386EX SingleStepTests show)
  // (A-executed ops: amask is all ones and T0 / XLAT / selector masking never apply, so off is
  //  their result base + (index << scl) + disp, + 1 for SUB r, imm (asub, the carry in);
  //  scl: the SIB scale, or the count of SHL r, imm)
  // (a three-input sum: Cyclone V's ternary adder takes the 3:2 compression into the adder's
  //  ALMs; asub, the carry in, rides in bit 0 of the index, which an op with asub does not use)
  wire [31:0] off   = (bv + (iv | {31'd0, asub}) + dva) & amask;
`ifdef SIM
  always_ff @(posedge clk) if (!rst && a_vld_eff && asub && iv[0]) $fatal(1, "agu: asub with an index");
  always_ff @(posedge clk) if (!rst && a_vld_eff && off != ((o_s + {o_m[30:0], asub}) & amask)) $fatal(1, "agu: offset sum differs");
`endif

  // secondary (store) address offset: PUSH (SP - size) or (E)DI; segment SS / ES
  wire        s_push = (sec == SEC_PUSH);
  wire        s_dsca = (sec == SEC_DSCA);
  // selector of a descriptor access (DSC* modes): its TI picks the GDT or LDT; the
  // secondary address of DSCA is its access byte
  wire [15:0] dsc_sel = (amode == AM_DSCI) ? c_imm[15:0] : (amode == AM_DSCT) ? t0v[15:0] : rsel[0][15:0];
  wire        dsc_ti  = dsc_sel[2];
  // (E)SP - size at the stack address size (16 bit: the upper half is kept)
  wire [31:0] sp_d32 = ga[4] - {29'd0, szb};
  wire [31:0] sp_dec = st32 ? sp_d32 : {ga[4][31:16], sp_d32[15:0]};
  wire [31:0] soff   = s_dsca ? {16'h0, dsc_sel[15:3], 3'b101} :
                       s_push ? (st32 ? sp_d32 : {16'h0, sp_d32[15:0]}) : (c_as32 ? ga[7] : {16'h0, ga[7][15:0]});

  // ---------------------------------------------------------------- segment limit / rights
  // An access [offset, offset + n] (n = size - 1) outside the segment faults: #SS(0)
  // through SS, #GP(0) otherwise; so does a write to a read-only (or, in protected
  // mode, code) segment, a read of an execute-only code segment and any access
  // through a null selector.  A2 selects the descriptor (limit already reduced by n)
  // and registers it; M compares the registered offset (the fault is acted on in E).
  //   expand-up:   fault = o > lim - n  (or lim < n)
  //   expand-down: fault = o <= lim  or  o + n beyond FFFF / FFFFFFFF (B)
  wire        u_mrd  = a_uw[UW_MRD_L];
  wire [1:0]  u_wr   = a_uw[UW_WR_L +: UW_WR_W];
  // (DHI reads the descriptor's high dword and stores its access byte)
  wire [1:0]  psz    = um16 ? 2'd1 : (eop == E_MOVX) ? {1'b0, c_op[0]} : (eop == E_DHI) ? 2'd2 : sz;
  wire        pchk   = (u_mrd || (u_wr == WR_PRI)) &&
                       ((amode == AM_EA) || (amode == AM_EA2) || (amode == AM_EA3) || (amode == AM_TA) || (amode == AM_TAH) || (amode == AM_TAS) || is_stk ||
                        (amode == AM_SI) || (amode == AM_DI));
  logic        q_pchk, q_pss, q_schk, q_sss, q_ud;     // (M stage, from mp)
  logic [31:0] q_soff;
  // per access, registered in A2: compare value, expand-down, B, limit < n, high-end check, rights fault
  // (a flat vector: Quartus 17 fails on struct-typed function arguments)
  // (LC_N: the access size - 1, the alignment checked (an x87 operand's: esc_al, 2 = qword); LC_NX: the extent checked, size - 1 of the
  //  whole operand for an x87 ESC memory form's EA uop (up to 107: FNSAVE), else LC_N)
  localparam int LC_X = 0, LC_N = 32, LC_RF = 34, LC_LT = 35, LC_BIG = 36, LC_ED = 37, LC_NX = 38, LC_W = 38 + NXW;
  logic [LC_W-1:0] q_pl, q_sl;
  // (o + n beyond FFFF / FFFFFFFF, n < 2^NXW)
  function automatic logic hiend(input logic [31:0] o, input logic [NXW-1:0] n, input logic b);
    return b ? ((&o[31:NXW]) && ({1'b0, o[NXW-1:0]} + {1'b0, n} > {1'b0, {NXW{1'b1}}}))
             : ((o[31:16] != 16'h0) || ((&o[15:NXW]) && ({1'b0, o[NXW-1:0]} + {1'b0, n} > {1'b0, {NXW{1'b1}}})));
  endfunction
  function automatic logic lflt(input logic [31:0] o, input logic [LC_W-1:0] c);
    logic gt;
    gt = (o > c[LC_X +: 32]);
    return c[LC_RF] || (c[LC_ED] ? (!gt || hiend(o, c[LC_NX +: NXW], c[LC_BIG])) : (gt || c[LC_LT]));
  endfunction
  wire        cflt   = !m_inj && ({1'b0, m_ip_next} > cs_lim1);
  wire        pflt   = q_pchk && lflt(m_off, q_pl);
  wire        sflt   = q_schk && lflt(q_soff, q_sl);
  // alignment (#AC): a word not at an even, a dword not at a multiple-of-4, an x87 m64 / m80 not at a
  // multiple-of-8 linear address (LC_N 1 / 3 / 2)
  function automatic logic misal(input logic [2:0] a, input logic [1:0] n);
    return (n == 2'd1) ? a[0] : (n == 2'd3) ? (a[1:0] != 2'd0) : (n == 2'd2) ? (a != 3'd0) : 1'b0;
  endfunction
  assign m_amis = {q_schk && misal(m_slin[2:0], q_sl[LC_N +: 2]), q_pchk && !m_noacc && misal(m_lin[2:0], q_pl[LC_N +: 2])};
  assign m_xc = cflt ? 3'd2 : q_ud ? 3'd1 : pflt ? (q_pss ? 3'd3 : 3'd2) : sflt ? (q_sss ? 3'd3 : 3'd2) : 3'd0;
  // (the load of such a uop is translated first: its #PF comes before the store's fault,
  // as the 386 microcode reads before it forms the store address: MOVS, PUSH m)
  assign m_xs = !cflt && !q_ud && !pflt && sflt;

  // ---------------------------------------------------------------- A-origin register updates
  logic        spw, siw, diw, cxw;
  logic [31:0] spv, siv, div_, cxv;
  wire  [31:0] step = df ? -{29'd0, szb} : {29'd0, szb};
  // count register: (E)CX by the address size
  // (E)CX of REP / LOOP / JCXZ from the A-copy itself (no bypass: the count
  // feeds the REP kill to decode); such uops wait for every older CX write
  wire  [31:0] cnt   = c_as32 ? g[1] : {16'h0, g[1][15:0]};
  wire         cnt_h = (cnt[31:1] == 31'd0);
  wire         cnt_z = cnt_h && !cnt[0];
  wire         cnt_1 = cnt_h && cnt[0];
  always_comb begin
    logic [31:0] spi, sis, dis, cxs;
    // (E)SP + size (+ imm16: RET n) at the stack address size
    spw = 1'b0;
    spi = ga[4] + {29'd0, szb} + ((amode == AM_POPN) ? {16'h0, c_imm[15:0]} : 32'h0);
    spv = st32 ? spi : {ga[4][31:16], spi[15:0]};
    if (amode == AM_POP || amode == AM_POPN) spw = 1'b1;
    if (s_push) begin spw = 1'b1; spv = sp_dec; end
    // (16-bit address size: the low half of the same sum, the upper half kept)
    sis  = ga[6] + step;
    dis  = ga[7] + step;
    cxs  = g[1] - 32'd1;
    siw  = (amode == AM_SI);
    siv  = {c_as32 ? sis[31:16] : ga[6][31:16], sis[15:0]};
    diw  = (amode == AM_DI) || (sec == SEC_STDI);
    div_ = {c_as32 ? dis[31:16] : ga[7][31:16], dis[15:0]};
    cxw  = (repchk && rep) || (abr == ABR_LOOP) || (abr == ABR_LOOPZ) || (abr == ABR_LOOPNZ);
    cxv  = {c_as32 ? cxs[31:16] : g[1][31:16], cxs[15:0]};
  end

  // ---------------------------------------------------------------- scoreboard
  // A1 sources: GPRs (bypassed: the pending E write and a final plain load in E),
  // CS / DF / T0; A-origin destinations wait for every older E write of the
  // register (the A-copy write order).  Segment sources are checked in A2.
  logic [7:0]  srcg, dsta;
  logic [15:0] srco;              // CS, DF, T0
  logic [5:0]  srcs;              // segments (A2)
  always_comb begin
    srcg = '0; srco = '0; srcs = '0;
    // address sources only when the uop really forms an address here
    if (amode != AM_NONE) srcg = bsel | isel[7:0] | {7'd0, isel[8]};
    srco[15] = is_ta;
    srcs = ssel[5:0] | c_srdm;
    case (amode)
      AM_POP, AM_POPN: begin srcg[4] = 1'b1; srcs[2] = 1'b1; end
      AM_SI: begin srcg[6] = 1'b1; srco[14] = 1'b1; end
      AM_DI: begin srcg[7] = 1'b1; srco[14] = 1'b1; end
      default: ;
    endcase
    if (s_push) begin srcg[4] = 1'b1; srcs[2] = 1'b1; end
    // stack uops use SS.B here (stack address size): wait for a pending SS write
    if (is_stk || s_push || amode == AM_TAS) srco[10] = 1'b1;
    if (sec == SEC_STDI) begin srcg[7] = 1'b1; srcs[0] = 1'b1; srco[14] = 1'b1; end
    if (cxw || abr == ABR_JCXZ || (repchk && rep)) srcg[1] = 1'b1;
    if (abr == ABR_JMPD || abr == ABR_LOOP || abr == ABR_JCXZ || (abr == ABR_NONE && c_pt))
      srco[9] = 1'b1;   // CS for redirect / BTB address
    dsta = {diw, siw, 1'b0, spw, 2'b00, cxw, 1'b0};
  end
  // destinations of the older uops in A2 / M / E (+ pending)
  logic        b_valid;
  logic [15:0] b_dmask_q;
  wire  [15:0] pm_b   = b_valid ? b_dmask_q : 16'h0;
  // The E write being applied this cycle is in gb and an A1 write of the same
  // register is younger (it overrides it in gn): only writes still in A2 / M / E
  // matter.  A plain load in E serves as a source (bypass), but an A1 write of
  // its register must wait (the load's write lands after it).
  // (T0: a plain load into T0 in E is bypassed, see t0v)
  wire  [15:0] pend_f = pm_b | m_dmask_in | {e_dmask_in[15] && !(e_byp_t0 && e_byp_ok), e_dmask_in[14:0]};
  wire  [7:0]  pend_g = pm_b[7:0] | m_dmask_in[7:0] | e_dm_e;
  wire  [7:0]  pend_s = pm_b[7:0] | m_dmask_in[7:0] | (e_dm_e & ~(e_byp_m & {8{e_byp_ok}}));
  wire cx_rd    = cxw || (abr == ABR_JCXZ) || (repchk && rep);
  wire cx_pend  = pend_f[1] || (aexp_v && aexp_r == 3'd1);
  wire sb_stall = |(srcg & pend_s) || |(dsta & pend_g) || |(srco & pend_f) || (cx_rd && cx_pend);
  // A-execute opportunistically: only if its sources and destination have no
  // older pending E-computed write; otherwise it runs in E as usual (no stall)
  wire [7:0] aex_src = bsel | isel[7:0] | {7'd0, isel[8]};
  wire       aex_ok  = aex && !(|(aex_src & pend_s)) && !pend_g[areg];
  logic hold_a2;
  assign hold_a = hold_a2 || (a_vld_eff && sb_stall);
  wire adv = a_vld_eff && !hold_a;

  // REP exhausted: kill the iteration, it becomes a retire marker
  assign a_repkill = a_vld_eff && repchk && rep && cnt_z;

  // ---------------------------------------------------------------- dmask of this uop
  function automatic logic [15:0] dbit(input logic [4:0] d);
    logic [15:0] r;
    r = '0;
    case (d)
      D_REG: r[w ? c_modrm[5:3] : {1'b0, c_modrm[4:3]}] = 1'b1;
      D_RM:  r[w ? c_modrm[2:0] : {1'b0, c_modrm[1:0]}] = 1'b1;
      D_ACC: r[0] = 1'b1;
      D_OPR: r[w ? c_op[2:0] : {1'b0, c_op[1:0]}] = 1'b1;
      D_FIX: r[rfix] = 1'b1;
      D_SEG: r[8 + c_sreg] = 1'b1;
      D_SSR: r[10] = 1'b1;
      D_SEGF: r[8 + rfix] = 1'b1;
      D_T0:  r[15] = 1'b1;
      default: ;
    endcase
    return r;
  endfunction
  logic [15:0] dmask;
  wire u_cmp = ((eop == E_ALUOP) && (c_op[5:3] == 3'd7)) || ((eop == E_ALUREG) && (c_modrm[5:3] == 3'd7));
  always_comb begin
    dmask = (u_cmp ? 16'd0 : dbit(d1)) | dbit(d2);
    if (aex_ok) dmask[areg] = 1'b0;
    case (eop)
      E_MUL, E_DIV, E_CWD: dmask[2:0] = dmask[2:0] | 3'b101;
      E_AAM, E_AAD, E_DAA, E_DAS, E_AAA, E_AAS, E_CBW, E_SALC, E_LAHF, E_IN:
        dmask[0] = 1'b1;
      E_POPF, E_IRET, E_FLAGOP: dmask[14] = 1'b1;
      default: ;
    endcase
    // JFAR: one that changes CS unpredicted redirects and flushes everything younger, one
    // that keeps CS writes the same value; one predicted to change it sets A's speculative
    // CS base (csb_a, for addresses) but the selector is read as a value (PUSH CS, CALL
    // FAR, MOV r, CS: c_srdm) only once E has written it
    // (a predicted protected-mode far JMP / CALL / RETF (LDCS, abr BRI) is verified in E to
    // keep CS, else E redirects)
    if (eop == E_IRET || (eop == E_LDCS && !(c_pt && abr == ABR_BRI)) ||
        (eop == E_JFAR && c_pt && c_ptgt[31:16] != 16'h0))
      dmask[9] = 1'b1;
    if (eop == E_SEGVAL || eop == E_SEGNUL) dmask[8 + rfix] = 1'b1;
    if (eop == E_LDV86) dmask[9] = 1'b1;
  end

  // ---------------------------------------------------------------- early branches
  // relative target: truncated to 16 bits with a 16-bit operand size
  wire [31:0] tgt32  = c_ip_next + c_imm;
  wire [31:0] tgt    = c_os32 ? tgt32 : {16'h0, tgt32[15:0]};
  // Speculative CS base (real mode / V86): a far transfer predicted to change CS (JFAR,
  // predicted target {selector, offset}) sets it when it leaves A1; any flush clears it.
  // A1 (branch redirect / BTB addresses) and A2 (CS-relative data, from the uop after
  // that JFAR on) use it in place of the CS copy E writes later.
  logic        a_csv, b_setcs;
  logic [31:0] a_csb;
  wire  [31:0] csb_a  = a_csv ? a_csb : sb[1];
  wire         setcs  = adv && !killrep && (eop == E_JFAR) && c_pt && (c_ptgt[31:16] != 16'h0);
  always_ff @(posedge clk) begin
    if (rst || flush_e) a_csv <= 1'b0;
    else if (setcs) begin a_csv <= 1'b1; a_csb <= {12'h0, c_ptgt[31:16], 4'h0}; end
  end
  wire [31:0] brlin  = a20(csb_a + c_ip_next - 32'd1);
  logic a_res, a_taken;
  always_comb begin
    a_res = 1'b0; a_taken = 1'b0;
    case (abr)
      ABR_JMPD: begin a_res = 1'b1; a_taken = 1'b1; end
      ABR_LOOP: begin a_res = 1'b1; a_taken = !cnt_1; end
      ABR_JCXZ: begin a_res = 1'b1; a_taken = cnt_z; end
      default: ;
    endcase
  end
  // predicted target == ip_next + imm without the carry chain:
  //   a + b == c  <=>  a ^ b ^ c == maj(a, b, ~c) << 1
  wire [31:0] te_x = c_ip_next ^ c_imm ^ c_ptgt;
  wire [31:0] te_m = (c_ip_next & c_imm) | (c_ip_next & ~c_ptgt) | (c_imm & ~c_ptgt);
  wire        te16 = (te_x[15:0] == {te_m[14:0], 1'b0});
  wire        t_eq = c_os32 ? (te16 && (te_x[31:16] == te_m[30:15])) : (te16 && (c_ptgt[31:16] == 16'h0));
  wire a_misp  = a_res ? ((a_taken != c_pt) || (a_taken && !t_eq))
                       : ((abr == ABR_NONE) && c_pt && a_last);
  wire killrep = a_repkill;

  // ---------------------------------------------------------------- registers
  always_ff @(posedge clk) begin
    if (rst) begin
      ra_v  <= 1'b0;
      ba_we <= 1'b0;
    end else begin
      ra_v  <= adv && !killrep && a_misp;
      ba_we <= adv && !killrep && (a_res || ((abr == ABR_NONE) && c_pt && a_last));
    end
    ra_csb   <= csb_a;
    ra_ip    <= (a_res && a_taken) ? tgt : c_ip_next;
    ba_lin   <= brlin;
    ba_taken <= a_taken;
    ba_inval <= !a_res;
    ba_tgt   <= tgt;
    ba_kind  <= (abr == ABR_JMPD) ? (s_push ? 2'd1 : 2'd3) : 2'd0;   // call / jmp rel / LOOP, JCXZ
    ba_bid   <= c_bid;
    ra_rpush <= (abr == ABR_JMPD && s_push);    // redirecting CALL rel (stack restored first)
    ra_rip   <= c_ip_next;
  end

  // ---------------------------------------------------------------- A1 -> A2 -> M
  typedef struct packed {
    logic [UW_BITS-1:0] uw;
    logic        last, bnd, w;
    logic [1:0]  sz, msz;
    logic [7:0]  op;
    logic        pg;
    logic [7:0]  modrm;
    logic [31:0] imm, disp, ip_start, ip_next;
    logic [2:0]  sreg;
    logic [1:0]  rep;
    logic        os32, as32, lock, pt;
    logic [31:0] ptgt;
    logic [3:0]  bid;
    logic        inj;
    logic [2:0]  abr;
    logic [31:0] off;
    logic        spw;  logic [31:0] spv;
    logic        siw;  logic [31:0] siv;
    logic        diw;  logic [31:0] dvv;
    logic        cxw;  logic [31:0] cxv;
    logic [31:0] tgt;
    logic        teq;
    logic [31:0] brlin;
    logic        cxnz, ataken, aex;
    logic [15:0] dmask;
    logic        ud, pchk, pss;
    logic [1:0]  pnb1;
    logic [1:0]  pal;      // the alignment checked (#AC): pnb1, or an x87 operand's at its EA uop alone
    logic [NXW-1:0] pnx;   // the extent checked against the limit (size - 1): pnb1, or an x87 operand's
    logic        prd, pwr;     // the primary access reads / writes
    logic        schk, sss;
    logic [1:0]  snb1;
    logic [31:0] soff;
    logic [7:0]  ldm;
    logic        ld32, ldt0;
    logic        ldtw;         // loads LDTR (LLDT, task switch): the LDT base changes
`ifdef UCOV
    logic [ROM_AW:0] upc;
`endif
  } ap_t;
  ap_t a1p, bp, mp;
  // plain 16/32-bit load into a GPR (E passes the memory operand unchanged)
  wire ldp = u_mrd && (eop == E_PASSB) && (a_uw[UW_SB_L +: UW_SB_W] == 5'(S_MEM)) && (d2 == 5'(D_NONE)) && w &&
             ((d1 == 5'(D_REG)) || (d1 == 5'(D_OPR)) || (d1 == 5'(D_ACC)));
  wire [15:0] d1bit = dbit(d1);
  always_comb begin
    a1p.uw = a_uw;
    if (uskip) begin
      a1p.uw[UW_EOP_L +: UW_EOP_W] = 7'(E_NOP);
      a1p.uw[UW_MRD_L]             = 1'b0;
      a1p.uw[UW_WR_L +: UW_WR_W]   = 2'(WR_NONE);
      a1p.uw[UW_D1_L +: UW_D1_W]   = 5'(D_NONE);
      a1p.uw[UW_D2_L +: UW_D2_W]   = 5'(D_NONE);
    end
    if (killrep) begin
      a1p.uw[UW_EOP_L +: UW_EOP_W] = 7'(E_RETIRE);
      a1p.uw[UW_MRD_L]             = 1'b0;
      a1p.uw[UW_WR_L +: UW_WR_W]   = 2'(WR_NONE);
      a1p.uw[UW_D1_L +: UW_D1_W]   = 5'(D_NONE);
      a1p.uw[UW_D2_L +: UW_D2_W]   = 5'(D_NONE);
    end
    a1p.last     = a_last;
`ifdef UCOV
    a1p.upc      = {!uskip && !killrep, a_upc};
`endif
    a1p.bnd      = a_af[AF_ENDNR_L] && rep;
    a1p.w        = w;
    a1p.sz       = sz;
    // (MOVZX / MOVSX load their source size, a far pointer's selector is 16 bits)
    a1p.msz      = psz;
    a1p.op       = c_op;
    a1p.pg       = c_pg;
    a1p.modrm    = c_modrm;
    a1p.imm      = c_imm;
    a1p.disp     = c_disp;
    a1p.ip_start = c_ip_start;
    a1p.ip_next  = c_ip_next;
    a1p.sreg     = c_sreg;
    a1p.rep      = c_rep;
    a1p.os32     = c_os32;
    a1p.as32     = c_as32;
    a1p.lock     = c_lock;
    // a non-branch with a taken prediction is redirected here; E must not repeat it
    a1p.pt       = c_pt && !(!killrep && (abr == ABR_NONE) && a_last);
    a1p.ptgt     = c_ptgt;
    a1p.bid      = c_bid;
    a1p.inj      = c_inj;
    a1p.abr      = killrep ? 3'(ABR_NONE) : abr;
    a1p.off      = off;
    a1p.spw      = spw && !killrep && !uskip;  a1p.spv = spv;
    a1p.siw      = siw && !killrep;  a1p.siv = siv;
    a1p.diw      = diw && !killrep;  a1p.dvv = div_;
    a1p.cxw      = cxw && !killrep;  a1p.cxv = cxv;
    a1p.tgt      = tgt;
    a1p.teq      = t_eq;
    a1p.brlin    = brlin;
    a1p.cxnz     = !(cxw ? cnt_1 : cnt_z);      // (a CMPS iteration's second uop: already counted)
    a1p.ataken   = a_res && a_taken && !killrep;
    a1p.aex      = aex_ok;
    a1p.dmask    = (killrep || uskip) ? 16'd0 : dmask;
    // (an exhausted REP still raises the faults of the instruction itself)
    a1p.ud       = c_ud;
    a1p.pchk     = pchk && !killrep;
    a1p.pss      = ssel[2];
    a1p.pnb1     = (psz == 2'd0) ? 2'd0 : (psz == 2'd1) ? 2'd1 : 2'd3;
    a1p.pnx      = (HAS_FPU && c_esc && (amode == AM_EA)) ? esc_n1 : NXW'(a1p.pnb1);
    a1p.pal      = !(HAS_FPU && c_esc) ? a1p.pnb1 : (amode == AM_EA) ? esc_al : 2'd0;
    a1p.prd      = u_mrd;
    // (CMP r/m: the uop has a W slot, never writes; CMPXCHG's read is checked as a write, segment
    // and page: the destination is always written, the old value on a mismatch)
    a1p.pwr      = ((u_wr == WR_PRI) && !u_cmp) || ((eop == E_CMP) && (amode == AM_EA));
    a1p.schk     = (u_wr == WR_SEC) && !s_dsca && !killrep && !uskip;
    a1p.sss      = s_push;
    a1p.snb1     = (szb == 3'd1) ? 2'd0 : (szb == 3'd2) ? 2'd1 : 2'd3;
    a1p.soff     = soff;
    a1p.ldm      = (ldp && !killrep) ? d1bit[7:0] : 8'h0;
    a1p.ld32     = (sz == 2'd2);
    a1p.ldtw     = (eop == E_DHI) && ((a_uw[UW_CK_L +: UW_CK_W] == 5'(CK_LDT)) || (a_uw[UW_CK_L +: UW_CK_W] == 5'(CK_TLDT)));
    a1p.ldt0     = u_mrd && (eop == E_PASSB) && (a_uw[UW_SB_L +: UW_SB_W] == 5'(S_MEM)) &&
                   (d1 == 5'(D_T0)) && (d2 == 5'(D_NONE)) && !killrep;
  end

  // A2 registers: the uop, its segment selects and interlock sources
  logic [9:0]  b_ssel;           // ES CS SS DS FS GS, GDT, LDT, IDT, TR
  logic [31:0] b_sbase, b_ssb;   // its primary / secondary segment base, selected a cycle ahead
  logic        e_ldtw_q;         // an LDTR load left E last cycle (the LDT base is new)
  logic [5:0]  b_srcs;
  logic        b_spush, b_sdsc, b_dti;
  // (a descriptor access through the LDT waits for an older LDTR load in M / E)
  wire  seg_stall = b_valid && (|(b_srcs & (m_dmask_in[13:8] | e_dmask_in[13:8])) ||
                                ((b_ssel[7] || (b_sdsc && b_dti)) && ((m_valid && mp.ldtw) || e_ldtw || e_ldtw_q)));
  assign hold_a2 = hold_m || seg_stall;
  // decode's copies of hold_a, off hold_a2's B-stage enables (fo 585)
  (* keep = "true" *) wire hold_a_dk = hold_m_d || seg_stall || (a_vld_eff && sb_stall);
  (* keep = "true" *) wire hold_a_lk = hold_m_d || seg_stall || (a_vld_eff && sb_stall);
  assign hold_a_d = hold_a_dk;
  assign hold_a_l = hold_a_lk;
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && (hold_a_d != hold_a || hold_a_l != hold_a || hold_m_d != hold_m))
      $fatal(1, "agu: decode's hold copies differ");
`endif
  wire  b_adv = b_valid && !hold_a2;
  assign b_dmask_q = bp.dmask;
  assign a2_valid  = b_valid;
  assign a_ssbase  = sb[2];
  generate
  for (gi = 0; gi < 6; gi = gi + 1) begin : g_sacc assign a_sacc[gi*8 +: 8] = sa[gi]; end
  endgenerate
  always_ff @(posedge clk) begin
    if (rst || flush_e) b_valid <= 1'b0;
    else if (!hold_a2)  b_valid <= adv;
  end
  always_ff @(posedge clk) begin
    if (!hold_a2) begin
      bp      <= a1p;
      b_ssel  <= {ssel[8:7], ssel[6] && dsc_ti, ssel[6] && !dsc_ti, ssel[5:0]};
      b_srcs  <= srcs;
      b_spush <= s_push;
      b_sdsc  <= s_dsca;
      b_dti   <= dsc_ti;
      b_setcs <= setcs;
    end
  end
  wire [31:0] csb_b = (a_csv && !b_setcs) ? a_csb : sb[1];     // CS base for A2

  // A2: segment base + offset
  logic [31:0] sbase, plim, slim_s;
  logic [7:0]  pacc, sacc;
  logic        pdb, pnul, sdb, snul;
  assign sbase = b_sbase;
  always_comb begin
    plim = '0; pacc = '0; pdb = 1'b0; pnul = 1'b0;
    for (int i = 0; i < 6; i++) begin
      plim  = plim  | ({32{b_ssel[i]}} & sl[i]);
      pacc  = pacc  | ({8{b_ssel[i]}} & sa[i]);
      pdb   = pdb   | (b_ssel[i] & sd[i]);
      pnul  = pnul  | (b_ssel[i] & sn[i]);
    end
    // secondary (store) address: SS (push) or ES (string destination)
    slim_s = b_spush ? sl[2] : sl[0];
    sacc   = b_spush ? sa[2] : sa[0];
    sdb    = b_spush ? sd[2] : sd[0];
    snul   = b_spush ? sn[2] : sn[0];
  end
  // (the next word's sums take the offset + 4, formed from the register in parallel with the
  //  base select: no adder behind the other)
  wire [31:0] off4    = {bp.off[31:2] + 30'd1, bp.off[1:0]};
  wire [31:0] soff4   = {bp.soff[31:2] + 30'd1, bp.soff[1:0]};
  wire [31:0] ac_lnr  = sbase + bp.off;               // (before the A20 gate)
  wire [31:0] ac_l4r  = sbase + off4;
  wire [31:0] ac_lin  = a20(ac_lnr);
  wire [31:0] ac_lin4 = a20(ac_l4r);
  localparam int TLB = $clog2(`LINE_B);                 // D-cache geometry (tetrium_mem.sv)
  localparam int TWB = $clog2(`DC_KB * 1024 / `DC_WAYS);
  // D-cache rows (the BRAM read address): low 13 bits only
  wire [12:0] rsum0 = bp.off[12:0] + sbase[12:0];
  wire [12:0] rsum4 = off4[12:0] + sbase[12:0];
  assign ac_row  = rsum0[12:3];
  assign ac_row1 = rsum4[12:3];
  assign ac_w2   = {rsum4[2], rsum0[2]};
  wire [31:0] ssb   = b_ssb;
  wire [31:0] slnr  = ssb + bp.soff;
  wire [31:0] sl4r  = ssb + soff4;
  wire [31:0] slin  = a20(slnr);
  wire [31:0] slin4 = a20(sl4r);
  // limit / rights descriptors of both accesses (see the limit check above)
  //   writable: access bit 1 (and, in protected mode, not code); execute-only: code without R
  function automatic logic [LC_W-1:0] lcd(input logic [31:0] lm, input logic [7:0] ac, input logic db,
                                          input logic nul, input logic [1:0] n, input logic [NXW-1:0] nx, input logic rd,
                                          input logic wr, input logic pm);
    logic [LC_W-1:0] c;
    logic ed;
    ed = (ac[4:3] == 2'b10) && ac[2];
    c[LC_ED]      = ed;
    c[LC_BIG]     = db;
    c[LC_N +: 2]  = n;
    c[LC_NX +: NXW] = nx;
    c[LC_LT]      = (lm < 32'(nx));
    c[LC_X +: 32] = ed ? lm : lm - 32'(nx);
    c[LC_RF]      = nul || (wr && (!ac[1] || (pm && ac[3]))) || (rd && pm && (ac[3] && !ac[1]));
    return c;
  endfunction
  logic [LC_W-1:0] n_pl, n_sl;
  assign n_pl = lcd(plim, pacc, pdb, pnul, bp.pal, bp.pnx, bp.prd, bp.pwr, e_pm);
  assign n_sl = lcd(slim_s, sacc, sdb, snul, bp.snb1, NXW'(bp.snb1), 1'b0, 1'b1, e_pm);
  // direct branch target beyond the code segment limit
  wire  n_tbad = (bp.tgt > sl[1]);

  // ---------------------------------------------------------------- paging: micro-TLB check
  // The page of each access is looked up in the data micro-TLB (set linear[12 +: UT_SB]); the
  // physical page and the rights check for the uop's access go to M with it.  A miss
  // (paging on) makes M replay the uop through the TLB (one cycle per address).
  //   entry {tag[16:0], ppn[19:0], U, W, D, PCD, PWT}
  localparam int PE_U = 4, PE_W = 3, PE_D = 2, PE_PCD = 1;
  function automatic logic lp_ok(input logic [41:0] e, input logic user, input logic wr,
                                 input logic wpb);
    return !(user && !e[PE_U]) && !(wr && ((!e[PE_W] && (user || wpb)) || !e[PE_D]));
  endfunction
  wire        b_mrd  = bp.uw[UW_MRD_L];
  wire [1:0]  b_wr   = bp.uw[UW_WR_L +: UW_WR_W];
  wire        b_user = (e_cpl == 2'd3) && !bp.uw[UW_SV_L];
  // (protected mode: a descriptor or IDT gate beyond its table's limit is not read)
  // (a GDT access with the null selector is not done either: the 486 loads a null selector
  // without reading the GDT, which with paging would set the page's accessed bit)
  wire        b_oob  = e_pm && ((b_ssel[6] && (((bp.off | 32'd7) > {16'h0, e_gdtl}) || (bp.off[31:3] == 29'h0))) ||
                                (b_ssel[7] && ((bp.off | 32'd7) > e_ldtl)) ||
                                (b_ssel[8] && ((bp.off | 32'd7) > {16'h0, e_idtl}))) ||
                     // (the I/O permission bitmap word, also in V86: E raises #GP(0); none of it is read)
                     (b_ssel[9] && (bp.off > e_trl));
  // (RPROBE: limit / rights check only, the address is not accessed)
  wire        b_nacc = b_oob || (bp.uw[UW_EOP_L +: UW_EOP_W] == 7'(E_RPROBE));
  wire        pgacc  = (b_mrd || bp.pwr) && !b_nacc;  // the uop accesses its primary / secondary address
  wire        sgacc  = (b_wr == WR_SEC);
  // micro-TLB lookup: {ok (hit with the rights of the access), hit, micro way, TLB way, entry};
  // the rights are checked on every way of the set in parallel with the tag compares
  localparam int USB = `UT_SB, UWY = `UT_WAYS, UNS = 1 << USB;
  function automatic logic [50:0] ulook(input logic [31:12] a, input logic user, input logic wr,
                                        input logic wpb, input logic w0);
    // {ok, hit, entry index, TLB way, entry}: the ways of set a[12 +: USB] (w0: way 0 only)
    // (entries selected by compares with constants: an index times the entry width became
    //  DSP multipliers in Quartus)
    logic [41:0] e; logic h, hi, ok; logic [4:0] ix; logic [1:0] tw; int s;
    s = (USB == 0) ? 0 : (int'(a[15:12]) & (UNS - 1));
    e = '0; h = 1'b0; ok = 1'b0; ix = '0; tw = '0;
    for (int q = 0; q < UNS * UWY; q++)
      if ((q / UWY) == s && (q % UWY) == 0) begin e = ut_e[q * 42 +: 42]; ix = 5'(q); tw = ut_w[q * 2 +: 2]; end
    for (int q = 0; q < UNS * UWY; q++)
      if ((q / UWY) == s && !(w0 && (q % UWY) != 0)) begin
        hi = ut_v[q] && (ut_e[q * 42 + 25 +: 17] == a[31:15]) && (USB >= 3 || ut_lo[q * 3 +: 3] == a[14:12]);
        ok = ok || (hi && lp_ok(ut_e[q * 42 +: 42], user, wr, wpb));
        h = h || hi;
        if (hi) begin e = ut_e[q * 42 +: 42]; ix = 5'(q); tw = ut_w[q * 2 +: 2]; end
      end
    return {ok, h, ix, tw, e};
  endfunction
  // 4, 8 or 16 sets, one or two ways: sum-addressed.  The set linear[12 +: USB] is base + off +
  // c12 there (c12: carry out of the low 12 bits); both candidate sets are read in
  // parallel with the add and their tags compared with base + off without the carry chain
  // (a + b + cin == t: at each bit a ^ b ^ t is the carry in, which a, b, t of the bit
  // below determine); c12 picks one at the end.  (Paging only: no A20 mask then.)
  localparam int UTB = 20 - USB;        // tag bits above the set
  function automatic logic sumeq(input logic [UTB-1:0] x, input logic [UTB-1:0] y, input logic [UTB-1:0] t,
                                 input logic cin);
    logic [UTB-1:0] k;
    k = (x & y) | ((x ^ y) & ~t);
    return ~|((x ^ y ^ t) ^ {k[UTB-2:0], cin});
  endfunction
  // one candidate set: {ok, hit, entry index, TLB way, entry} (no hit: way 0)
  function automatic logic [50:0] uset(input logic [3:0] st, input logic cy, input logic [31:12] bs,
                                       input logic [31:12] of, input logic user, input logic wr, input logic wpb);
    logic [41:0] e0, e1; logic [1:0] w0, w1; logic [2:0] l0, l1; logic v0, v1, h0, h1;
    logic [31:12] t0x, t1x;
    e0 = '0; e1 = '0; w0 = '0; w1 = '0; v0 = 1'b0; v1 = 1'b0; l0 = '0; l1 = '0;
    for (int kq = 0; kq < UNS; kq++)
      if (st == 4'(kq)) begin
        l0 = ut_lo[(kq * UWY) * 3 +: 3]; l1 = ut_lo[(kq * UWY + UWY - 1) * 3 +: 3];
        e0 = ut_e[(kq * UWY) * 42 +: 42]; w0 = ut_w[(kq * UWY) * 2 +: 2]; v0 = ut_v[kq * UWY];
        if (UWY == 2) begin
          e1 = ut_e[(kq * UWY + UWY - 1) * 42 +: 42]; w1 = ut_w[(kq * UWY + UWY - 1) * 2 +: 2]; v1 = ut_v[kq * UWY + UWY - 1];
        end
      end
    t0x = {e0[41:25], l0}; t1x = {e1[41:25], l1};
    h0 = v0 && sumeq(bs[31:12+USB], of[31:12+USB], t0x[31:12+USB], cy);
    h1 = v1 && sumeq(bs[31:12+USB], of[31:12+USB], t1x[31:12+USB], cy);
    if (UWY == 1) return {1'b0, h0, 1'b0, st, w0, e0};
    return {(h0 && lp_ok(e0, user, wr, wpb)) || (h1 && lp_ok(e1, user, wr, wpb)),
            h0 || h1, st, h1, h1 ? w1 : w0, h1 ? e1 : e0};
  endfunction
  // one way: the two candidate sets s0 and s0 + 1 always differ in parity, so one 8:1 (USB 4)
  // read of the even sets (index s1 / 2) and one of the odd sets (index s0 / 2) cover both; the
  // set s0 + c12 is the odd one when c12 ^ s0[0]
  function automatic logic [50:0] upar(input logic pa, input logic [3:0] ix, input logic cy, input logic [31:12] bs,
                                       input logic [31:12] of);
    logic [41:0] e0; logic [1:0] w0; logic [2:0] l0; logic v0, h0;
    logic [31:12] t0x;
    logic [3:0] st;
    e0 = '0; w0 = '0; v0 = 1'b0; l0 = '0;
    st = {ix[2:0], pa} & 4'(UNS - 1);
    for (int kq = 0; kq < UNS; kq++)
      if ((kq % 2) == int'(pa) && (kq / 2) == int'(ix)) begin
        l0 = ut_lo[kq * 3 +: 3]; e0 = ut_e[kq * 42 +: 42]; w0 = ut_w[kq * 2 +: 2]; v0 = ut_v[kq];
      end
    t0x = {e0[41:25], l0};
    h0 = v0 && sumeq(bs[31:12+USB], of[31:12+USB], t0x[31:12+USB], cy);
    return {1'b0, h0, 1'b0, st, w0, e0};
  endfunction
  // (16 x 1: the entries in LUT RAM, one copy per parity and access, read with the set
  //  indices of the sum; the valid bits and TLB ways stay in the MMU's registers)
  function automatic logic [50:0] upm(input logic pa, input logic [2:0] ix, input logic cy, input logic [31:12] bs,
                                      input logic [31:12] of, input logic [41:0] e0);
    logic [1:0] w0; logic v0, h0;
    w0 = '0; v0 = 1'b0;
    for (int kq = 0; kq < 16; kq++)
      if ((kq % 2) == int'(pa) && (kq / 2) == int'(ix)) begin w0 = ut_w[kq * 2 +: 2]; v0 = ut_v[kq]; end
    h0 = v0 && sumeq(bs[31:16], of[31:16], e0[41:26], cy);
    // (tag bit linear[15] is the set's bit 3, as the MMU's copy shows it: not stored)
    return {1'b0, h0, 1'b0, ix, pa, w0, e0[41:26], ix[2], e0[24:0]};
  endfunction
  function automatic logic [50:0] ufm(input logic [31:0] bs, input logic [31:0] of, input logic [41:0] ue,
                                      input logic [41:0] uo);
    logic [4:0] s0, s1; logic [5:0] s1x; logic [12:0] lo; logic [50:0] re, ro;
    lo = {1'b0, bs[11:0]} + {1'b0, of[11:0]};
    s0 = {1'b0, bs[15:12]} + {1'b0, of[15:12]};
    s1x = {1'b0, bs[15:12], 1'b1} + {1'b0, of[15:12], 1'b1};     // (s0 + 1, its own sum)
    s1 = s1x[5:1];
    re = upm(1'b0, s1[3:1], s0[0] ? s1[4] : s0[4], bs[31:12], of[31:12], ue);
    ro = upm(1'b1, s0[3:1], s0[0] ? s0[4] : s1[4], bs[31:12], of[31:12], uo);
    return (lo[12] ^ s0[0]) ? ro : re;
  endfunction
  localparam bit UML = (UWY == 1) && (USB == 4);
  // (16 x 2: as 16 x 1 with one LUT RAM copy per way; UT_SEC0: the secondary address reads way 0 only)
  localparam bit U2M = (UWY == 2) && (USB == 4);
  localparam bit US0 = U2M && (`UT_SEC0 != 0);
  wire [3:0]  ups0 = sbase[15:12] + bp.off[15:12], uss0 = ssb[15:12] + bp.soff[15:12];
  wire [4:0]  ups1x = {sbase[15:12], 1'b1} + {bp.off[15:12], 1'b1};   // (+ 1: own sums, not chained)
  wire [4:0]  uss1x = {ssb[15:12], 1'b1} + {bp.soff[15:12], 1'b1};
  wire [3:0]  ups1 = ups1x[4:1], uss1 = uss1x[4:1];
  // (way 1's own copies of the set sums: each drives its way's RAM read addresses only)
  (* keep = "true" *) wire [3:0] ups0b = sbase[15:12] + bp.off[15:12];
  (* keep = "true" *) wire [4:0] ups1bx = {sbase[15:12], 1'b1} + {bp.off[15:12], 1'b1};
  (* keep = "true" *) wire [3:0] uss0b = ssb[15:12] + bp.soff[15:12];
  (* keep = "true" *) wire [4:0] uss1bx = {ssb[15:12], 1'b1} + {bp.soff[15:12], 1'b1};
  wire [41:0] ue_p, ue_s, uo_p, uo_s;      // (16 x 2: way 0)
  wire [41:0] ve_p, ve_s, vo_p, vo_s;      // (16 x 2: way 1)
  generate if (UML) begin : g_uml
    tetrium_lutram #(.AW(3), .DW(42), .NR(2)) u_ue (
        .clk(clk), .clr(1'b0), .we(ut_we && !ut_wa[0]), .waddr(ut_wa[3:1]), .wdata(ut_wd),
        .raddr({uss1[3:1], ups1[3:1]}), .rdata({ue_s, ue_p}));
    tetrium_lutram #(.AW(3), .DW(42), .NR(2)) u_uo (
        .clk(clk), .clr(1'b0), .we(ut_we && ut_wa[0]), .waddr(ut_wa[3:1]), .wdata(ut_wd),
        .raddr({uss0[3:1], ups0[3:1]}), .rdata({uo_s, uo_p}));
    assign ve_p = '0; assign ve_s = '0; assign vo_p = '0; assign vo_s = '0;
  end else if (U2M) begin : g_u2m
    // ut_wa = {set, way}: even / odd sets of each way
    tetrium_lutram #(.AW(3), .DW(42), .NR(2)) u_ue (
        .clk(clk), .clr(1'b0), .we(ut_we && !ut_wa[1] && !ut_wa[0]), .waddr(ut_wa[4:2]), .wdata(ut_wd),
        .raddr({uss1[3:1], ups1[3:1]}), .rdata({ue_s, ue_p}));
    tetrium_lutram #(.AW(3), .DW(42), .NR(2)) u_uo (
        .clk(clk), .clr(1'b0), .we(ut_we && ut_wa[1] && !ut_wa[0]), .waddr(ut_wa[4:2]), .wdata(ut_wd),
        .raddr({uss0[3:1], ups0[3:1]}), .rdata({uo_s, uo_p}));
    if (US0) begin : g_s0
      tetrium_lutram #(.AW(3), .DW(42), .NR(1)) u_ve (
          .clk(clk), .clr(1'b0), .we(ut_we && !ut_wa[1] && ut_wa[0]), .waddr(ut_wa[4:2]), .wdata(ut_wd),
          .raddr(ups1bx[4:2]), .rdata(ve_p));
      tetrium_lutram #(.AW(3), .DW(42), .NR(1)) u_vo (
          .clk(clk), .clr(1'b0), .we(ut_we && ut_wa[1] && ut_wa[0]), .waddr(ut_wa[4:2]), .wdata(ut_wd),
          .raddr(ups0b[3:1]), .rdata(vo_p));
      assign ve_s = '0; assign vo_s = '0;
    end else begin : g_s1
      tetrium_lutram #(.AW(3), .DW(42), .NR(2)) u_ve (
          .clk(clk), .clr(1'b0), .we(ut_we && !ut_wa[1] && ut_wa[0]), .waddr(ut_wa[4:2]), .wdata(ut_wd),
          .raddr({uss1bx[4:2], ups1bx[4:2]}), .rdata({ve_s, ve_p}));
      tetrium_lutram #(.AW(3), .DW(42), .NR(2)) u_vo (
          .clk(clk), .clr(1'b0), .we(ut_we && ut_wa[1] && ut_wa[0]), .waddr(ut_wa[4:2]), .wdata(ut_wd),
          .raddr({uss0b[3:1], ups0b[3:1]}), .rdata({vo_s, vo_p}));
    end
  end else begin : g_nouml
    assign ue_p = '0; assign ue_s = '0; assign uo_p = '0; assign uo_s = '0;
    assign ve_p = '0; assign ve_s = '0; assign vo_p = '0; assign vo_s = '0;
  end endgenerate
  function automatic logic [50:0] ufast(input logic [31:0] bs, input logic [31:0] of, input logic user,
                                        input logic wr, input logic wpb);
    logic [4:0] s0, s1; logic [12:0] lo; logic [50:0] r0, r1, re, ro;
    lo = {1'b0, bs[11:0]} + {1'b0, of[11:0]};
    s0 = {1'b0, bs[15:12] & 4'(UNS - 1)} + {1'b0, of[15:12] & 4'(UNS - 1)};
    s1 = s0 + 5'd1;
    if (UWY == 1) begin
      re = upar(1'b0, {1'b0, s1[3:1]} & 4'((UNS - 1) >> 1), s0[0] ? s1[USB] : s0[USB], bs[31:12], of[31:12]);
      ro = upar(1'b1, {1'b0, s0[3:1]} & 4'((UNS - 1) >> 1), s0[0] ? s0[USB] : s1[USB], bs[31:12], of[31:12]);
      return (lo[12] ^ s0[0]) ? ro : re;
    end
    r0 = uset(s0[3:0] & 4'(UNS - 1), s0[USB], bs[31:12], of[31:12], user, wr, wpb);
    r1 = uset(s1[3:0] & 4'(UNS - 1), s1[USB], bs[31:12], of[31:12], user, wr, wpb);
    return lo[12] ? r1 : r0;
  endfunction
  localparam bit UFAST = (UWY <= 2) && (USB >= 2) && (UWY * UNS <= 16);
  // 16 x 2: each way and parity as upm, plus its micro-tag match (the tag's low bits linear[19:16],
  // their sumeq terms): the valid ways of a set never share a micro-tag (the MMU's fill rule), so
  // the data is the way whose micro-tag matches, without waiting for the full compare
  // {micro-tag match, hit, TLB way, entry}
  function automatic logic [45:0] u2p(input logic pa, input logic [2:0] ix, input logic wy, input logic cy,
                                      input logic [31:12] bs, input logic [31:12] of, input logic [41:0] e0);
    logic [1:0] w0; logic v0; logic [15:0] x, y, t, k, d;
    w0 = '0; v0 = 1'b0;
    for (int kq = 0; kq < 16; kq++)
      if ((kq % 2) == int'(pa) && (kq / 2) == int'(ix)) begin
        w0 = ut_w[(kq * 2 + int'(wy)) * 2 +: 2]; v0 = ut_v[kq * 2 + int'(wy)];
      end
    x = bs[31:16]; y = of[31:16]; t = e0[41:26];
    k = (x & y) | ((x ^ y) & ~t);
    d = (x ^ y ^ t) ^ {k[14:0], cy};
    return {v0 && ~|d[3:0], v0 && ~|d, w0, e0[41:26], ix[2], e0[24:0]};
  endfunction
  // {way 1 hit, way 0 hit, ok, hit, {set, way}, TLB way, entry} (w0o: way 0 only; ok: the selected
  // entry's rights for the access).  The way is picked within each parity first (the micro-tag
  // compares do not wait for c12), so c12 drives only the last 2:1 mux, as with one way.
  function automatic logic [52:0] u2l(input logic [31:0] bs, input logic [31:0] of, input logic [41:0] ue,
                                      input logic [41:0] uo, input logic [41:0] ve, input logic [41:0] vo,
                                      input logic w0o, input logic user, input logic wr, input logic wpb);
    logic [4:0] s0, s1; logic [5:0] s1x; logic [12:0] lo; logic [45:0] a0, b0, a1, b1, xe, xo, r;
    logic pa, me, mo, ce, co, ke, ko; logic [3:0] st;
    lo = {1'b0, bs[11:0]} + {1'b0, of[11:0]};
    s0 = {1'b0, bs[15:12]} + {1'b0, of[15:12]};
    s1x = {1'b0, bs[15:12], 1'b1} + {1'b0, of[15:12], 1'b1};
    s1 = s1x[5:1];
    ce = s0[0] ? s1[4] : s0[4];
    co = s0[0] ? s0[4] : s1[4];
    a0 = u2p(1'b0, s1[3:1], 1'b0, ce, bs[31:12], of[31:12], ue);
    b0 = u2p(1'b1, s0[3:1], 1'b0, co, bs[31:12], of[31:12], uo);
    a1 = u2p(1'b0, s1[3:1], 1'b1, ce, bs[31:12], of[31:12], ve);
    b1 = u2p(1'b1, s0[3:1], 1'b1, co, bs[31:12], of[31:12], vo);
    me = !w0o && a1[45];
    mo = !w0o && b1[45];
    xe = me ? a1 : a0;
    xo = mo ? b1 : b0;
    ke = me ? lp_ok(a1[41:0], user, wr, wpb) : lp_ok(a0[41:0], user, wr, wpb);
    ko = mo ? lp_ok(b1[41:0], user, wr, wpb) : lp_ok(b0[41:0], user, wr, wpb);
    pa = lo[12] ^ s0[0];
    r = pa ? xo : xe;
    st = pa ? {s0[3:1], 1'b1} : {s1[3:1], 1'b0};
    return {!w0o && (pa ? b1[44] : a1[44]), pa ? b0[44] : a0[44], pa ? ko : ke,
            (pa ? b0[44] : a0[44]) || (!w0o && (pa ? b1[44] : a1[44])), st, pa ? mo : me, r[43:0]};
  endfunction
  wire [52:0] u2p_n = U2M ? u2l(sbase, bp.off, ue_p, uo_p, ve_p, vo_p, 1'b0, b_user, bp.pwr, wp) : '0;
  wire [52:0] u2s_n = U2M ? u2l(ssb, bp.soff, ue_s, uo_s, ve_s, vo_s, US0, b_user, 1'b1, wp) : '0;
  wire [50:0] upl_n  = U2M ? u2p_n[50:0] : UML ? ufm(sbase, bp.off, ue_p, uo_p) :
                       UFAST ? ufast(sbase, bp.off, b_user, bp.pwr, wp) : ulook(ac_lin[31:12], b_user, bp.pwr, wp, 1'b0);
  wire [50:0] usl_n  = U2M ? u2s_n[50:0] : UML ? ufm(ssb, bp.soff, ue_s, uo_s) :
                       UFAST ? ufast(ssb, bp.soff, b_user, 1'b1, wp) : ulook(slin[31:12], b_user, 1'b1, wp, 1'b0);
  // per-way misses (registered apart: M's replay decision ANDs them; other configurations: way 0)
  wire        pm0 = U2M ? !u2p_n[51] : !upl_n[49], pm1 = U2M ? !u2p_n[52] : 1'b1;
  wire        sm0 = U2M ? !u2s_n[51] : !usl_n[49], sm1 = U2M ? !u2s_n[52] : 1'b1;
`ifdef SIM
  // (the sum-addressed lookup must agree with the plain one whenever paging is on; 16 x 2: on hits)
  wire [50:0] upl_r = ulook(ac_lin[31:12], b_user, bp.pwr, wp, 1'b0);
  wire [50:0] usl_r = ulook(slin[31:12], b_user, 1'b1, wp, US0);
  always_ff @(posedge clk)
    if (pg && b_adv && !hold_m && !rst &&
        ((UFAST && !U2M && (upl_n[49:0] != upl_r[49:0] || usl_n[49:0] != usl_r[49:0] ||
                            (UWY > 1 && (upl_n[50] != upl_r[50] || usl_n[50] != usl_r[50])))) ||
         (U2M && (upl_n[49] != upl_r[49] || usl_n[49] != usl_r[49] ||
                  (upl_n[49] && upl_n[48:0] != upl_r[48:0]) || (usl_n[49] && usl_n[48:0] != usl_r[48:0])))))
      $fatal(1, "agu: sum-addressed micro-TLB lookup differs: lin %08x %08x p %013x/%013x s %013x/%013x base %08x off %08x ssb %08x soff %08x", ac_lin, slin, upl_n, upl_r, usl_n, usl_r, sbase, bp.off, ssb, bp.soff);
`endif
  wire [41:0] pe_n   = upl_n[41:0];
  wire [41:0] se_n   = usl_n[41:0];
  // rights of the access, registered into M: with one way the set's entry is the only
  // candidate, so its rights are taken without the tag compare (a miss is replayed in M,
  // which writes the TLB's result, or 0 when the TLB misses too: the walk is left to E);
  // 16 x 2: those of the way whose micro-tag matches (u2l)
  wire        pok_n  = (UWY == 1) ? lp_ok(pe_n, b_user, bp.pwr, wp) : upl_n[50];
  wire        sok_n  = (UWY == 1) ? lp_ok(se_n, b_user, 1'b1, wp) : usl_n[50];
  // (q_rpp / q_rps / q_phit / q_shit: per-way terms, registered)
  logic        q_rpa, q_rpb, q_rsa, q_rsb, q_pha, q_phb, q_sha, q_shb;
  wire         q_rpp = q_rpa && q_rpb, q_rps = q_rsa && q_rsb;
  wire         q_phit = q_pha || q_phb, q_shit = q_sha || q_shb;
  logic        q_pacc, q_sacc;
  logic [1:0]  q_pway, q_sway;
  logic [4:0]  q_puw, q_suw;     // micro-TLB entry of the hits
  // (the replay ends with a re-read of the uop's own rows: one more cycle if E's late
  // port had the read port)
  logic        q_rr;
  assign m_rp   = m_valid && (q_rpp || q_rps || q_rr);
  always_ff @(posedge clk) q_rr <= hold_m && m_valid && m_rp && x_act;
  // (the TLB port's own copies of the pages: m_lin / m_slin have a wide fanout)
  (* preserve *) logic [31:12] m_lint, m_slint;
  assign dl_a   = q_rpp ? m_lint : m_slint;
  wire   m_user = (e_cpl == 2'd3) && !mp.uw[UW_SV_L];
  wire   m_wpri = mp.pwr;
  assign dl_user = m_user;
  assign dl_wr   = q_rpp ? m_wpri : 1'b1;
  assign mlp_p_ld = m_valid && q_rpp && dl_gnt && dl_hit;
  assign mlp_s_ld = m_valid && !q_rpp && q_rps && dl_gnt && dl_hit;
  assign mlp_vpn  = dl_a;
  // micro-TLB hits touch the TLB LRU bits when the uop leaves M
  wire   m_go   = m_valid && !hold_m;
  assign lt_v   = {1'b0, pg && m_go && q_sacc && q_shit, pg && m_go && q_pacc && q_phit};
  assign lt_sw  = {5'd0, m_slin[14:12], q_sway, m_lin[14:12], q_pway};
  assign ut_tv  = {m_go && q_sacc && q_shit, m_go && q_pacc && q_phit};
  assign ut_tsw = {q_suw, q_puw};

  always_ff @(posedge clk) begin
    if (rst || flush_e) m_valid <= 1'b0;
    else if (!hold_m)   m_valid <= b_adv;
  end
  always_ff @(posedge clk) begin
    if (!hold_m) begin
      mp      <= bp;
      q_pl    <= n_pl;
      q_sl    <= n_sl;
      m_tbad  <= n_tbad;
      m_lin   <= ac_lin;
      m_lint  <= ac_lin[31:12];
      m_lin4  <= ac_lin4[31:2];
      m_tset0 <= ac_lin[TLB] ? ac_lin4[TWB-1:TLB+1] : ac_lin[TWB-1:TLB+1];
      m_tset1 <= ac_lin[TLB] ? ac_lin[TWB-1:TLB+1] : ac_lin4[TWB-1:TLB+1];
      m_slin  <= slin;
      m_slint <= slin[31:12];
      m_slin4 <= slin4[31:2];
      m_l20   <= {sl4r[20], slnr[20], ac_l4r[20], ac_lnr[20]};
      // paging (off: identity, all rights)
      q_pacc  <= pgacc;
      m_noacc <= b_nacc;
      q_sacc  <= sgacc;
      q_pha   <= !pm0;
      q_phb   <= !pm1;
      q_sha   <= !sm0;
      q_shb   <= !sm1;
      q_pway  <= upl_n[43:42];
      q_sway  <= usl_n[43:42];
      q_puw   <= upl_n[48:44];
      q_suw   <= usl_n[48:44];
      q_rpa   <= pg && pgacc && pm0;
      q_rpb   <= pm1;
      q_rsa   <= pg && sgacc && sm0;
      q_rsb   <= sm1;
      m_pppn  <= pg ? pe_n[24:5] : ac_lin[31:12];
      m_pok   <= !pg || pok_n;
      m_ppcd  <= pg && pe_n[PE_PCD];
      m_sppn  <= pg ? se_n[24:5] : slin[31:12];
      m_sok   <= !pg || sok_n;
      m_ucpl  <= e_cpl;
    end else if (m_valid && q_rpp && dl_gnt) begin
      // replay of the primary access: the TLB result (a miss leaves it to E)
      q_rpa <= 1'b0;
      q_pha <= 1'b0; q_phb <= 1'b0;         // (the lookup touched the LRU bits)
      m_pok <= 1'b0;
      if (dl_hit) begin
        m_pppn <= dl_e[24:5];
        m_pok  <= dl_okp;
        m_ppcd <= dl_e[PE_PCD];
        m_ucpl <= e_cpl;
        // (an untranslated secondary on the same page needs no second lookup)
        if (q_rps && dl_a == m_slin[31:12]) begin
          q_rsa <= 1'b0; q_sha <= 1'b0; q_shb <= 1'b0;
          m_sppn <= dl_e[24:5];
          m_sok  <= dl_okw;
        end
      end
    end else if (m_valid && q_rps && dl_gnt) begin
      q_rsa <= 1'b0;
      q_sha <= 1'b0; q_shb <= 1'b0;
      m_sok <= 1'b0;
      if (dl_hit) begin
        m_sppn <= dl_e[24:5];
        m_sok  <= dl_okw;
        m_ucpl <= e_cpl;
      end
    end
  end
`ifdef UCOV
  assign m_upc = mp.upc;
`endif
  assign m_uw = mp.uw;       assign m_last = mp.last;     assign m_bnd = mp.bnd;
  assign m_w = mp.w;         assign m_sz = mp.sz;         assign m_msz = mp.msz;
  assign m_op = mp.op;       assign m_pg = mp.pg;         assign m_modrm = mp.modrm;
  assign m_imm = mp.imm;     assign m_disp = mp.disp;     assign m_ip_start = mp.ip_start;
  assign m_ip_next = mp.ip_next;  assign m_sreg = mp.sreg; assign m_rep = mp.rep;
  assign m_os32 = mp.os32;   assign m_as32 = mp.as32;     assign m_lock = mp.lock;
  assign m_pt = mp.pt;       assign m_ptgt = mp.ptgt;     assign m_bid = mp.bid;
  assign m_inj = mp.inj;     assign m_abr = mp.abr;       assign m_off = mp.off;
  assign m_spw = mp.spw;     assign m_spv = mp.spv;       assign m_siw = mp.siw;
  assign m_siv = mp.siv;     assign m_diw = mp.diw;       assign m_div = mp.dvv;
  assign m_cxw = mp.cxw;     assign m_cxv = mp.cxv;       assign m_tgt = mp.tgt;     assign m_teq = mp.teq;
  assign m_brlin = mp.brlin;   assign m_cxnz = mp.cxnz;
  assign m_ataken = mp.ataken; assign m_aex = mp.aex;     assign m_dmask = mp.dmask;
  assign m_ldm = mp.ldm;     assign m_ld32 = mp.ld32;     assign m_ldt0 = mp.ldt0;
  assign q_ud = mp.ud;       assign q_pchk = mp.pchk;     assign q_pss = mp.pss;
  assign q_schk = mp.schk;     assign q_sss = mp.sss;
  assign q_soff = mp.soff;

  // ---------------------------------------------------------------- A-copy update
  // A-origin writes are younger than the E write / A-executed result in gb (an
  // A-origin destination waits for older E writes of the same register)
  logic [31:0] gn [8];
  always_comb begin
    for (int i = 0; i < 8; i++) gn[i] = gb[i];
    if (adv && !killrep) begin
      if (spw && !uskip) gn[4] = spv;
      if (siw) gn[6] = siv;
      if (diw) gn[7] = div_;
      if (cxw) gn[1] = cxv;
    end
  end
  always_ff @(posedge clk) begin
    if (rst || flush_e) aexp_v <= 1'b0;
    else                aexp_v <= adv && !killrep && aex_ok;
    aexp_r   <= areg;
    aexp_d32 <= c_os32;
    aexp_val <= off;                                   // (LEA: the effective address)
  end
  always_ff @(posedge clk) begin
    if (rst || flush_e) begin
      for (int i = 0; i < 8; i++) g[i] <= e_gpr[i*32 +: 32];
      df <= e_df;
    end else begin
      for (int i = 0; i < 8; i++) g[i] <= gn[i];
      if (edf_en) df <= edf_v;
    end
  end
  // descriptor caches: written by E only (one cycle after the write completes; the
  // segment interlocks cover the delay), so a flush needs no restore.  Reset: real
  // mode, base = selector << 4, limit FFFF, writable data (86Box's real-mode access
  // bytes: data E2, CS 82).  The debug outputs show the next state (the write in flight).
  logic [31:0] sb_n [6], sl_n [6];
  logic [7:0]  sa_n [6];
  logic [5:0]  sd_n, sn_n;
  logic [32:0] cs_lim1_n;
  logic [31:0] ss0_base, ss0_lim;
  logic [7:0]  ss0_acc;
  logic        ss0_db, ss0_nul;
  // (per element: Quartus 17 crashes on variable-index writes to these arrays)
  always_comb begin
    for (int i = 0; i < 6; i++) begin
      sb_n[i] = sb[i]; sl_n[i] = sl[i]; sa_n[i] = sa[i]; sd_n[i] = sd[i]; sn_n[i] = sn[i];
      if (esw_en && (esw_r == 3'(i))) begin
        sb_n[i] = esw_base;
        case (esw_k)
          2'd0: begin                                  // descriptor (protected mode)
            sl_n[i] = esw_lim; sa_n[i] = esw_acc; sd_n[i] = esw_db; sn_n[i] = esw_nul;
          end
          2'd1: begin sa_n[i] = 8'hE2; sn_n[i] = 1'b0; end                  // real mode: limit and B kept
          2'd2: begin sl_n[i] = 32'h0000_FFFF; sa_n[i] = 8'h82; sn_n[i] = 1'b0; end   // real-mode CS
          default: begin                               // V86
            sl_n[i] = 32'h0000_FFFF; sa_n[i] = 8'hE2; sd_n[i] = 1'b0; sn_n[i] = 1'b0;
          end
        endcase
      end
    end
    if (ss_rest) begin
      sb_n[2] = ss0_base; sl_n[2] = ss0_lim; sa_n[2] = ss0_acc; sd_n[2] = ss0_db; sn_n[2] = ss0_nul;
    end
    cs_lim1_n = (esw_en && (esw_r == 3'd1)) ? {1'b0, sl_n[1]} + 33'd1 : cs_lim1;
  end
  // SS descriptor cache at the start of the instruction in E (next state: includes the
  // write of the previous instruction still in flight)
  // A2's segment bases, registered: selected from the next state of the segment bases (sb_n: the
  // write in flight) and of A2's selects (A1's when A2 moves on), so they equal the select from the
  // registers in every cycle; the table bases are E's registers, written by serializing
  // instructions (the uops behind are flushed) or by an LDTR load (interlocked, plus e_ldtw_q).
  // (b_ssel / b_dti -> base select -> micro-TLB sums -> q_* was a worst path)
  // (both selects formed from registers, hold_a2 picks last: an A1 uop that does not move on
  //  (not valid, killed, stalled) leaves A2 empty, so the new select ignores those; with the
  //  hold / flush in the select the paths had -5.0 .. -5.3 ns slack)
  wire        setcs_x = !killrep && (eop == E_JFAR) && c_pt && (c_ptgt[31:16] != 16'h0);
  wire [9:0]  ssel_a  = {ssel[8:7], ssel[6] && dsc_ti, ssel[6] && !dsc_ti, ssel[5:0]};
  wire [31:0] csb_na  = (a_csv && !setcs_x) ? a_csb : sb_n[1];     // A1's uop into A2
  wire [31:0] csb_nb  = (a_csv && !b_setcs) ? a_csb : sb_n[1];     // A2's uop held
  logic [31:0] sbn_a, sbn_b;
  always_comb begin
    sbn_a = ({32{ssel_a[6]}} & e_gdtb) | ({32{ssel_a[7]}} & e_ldtb) | ({32{ssel_a[8]}} & e_idtb) | ({32{ssel_a[9]}} & e_trb);
    sbn_b = ({32{b_ssel[6]}} & e_gdtb) | ({32{b_ssel[7]}} & e_ldtb) | ({32{b_ssel[8]}} & e_idtb) | ({32{b_ssel[9]}} & e_trb);
    for (int i = 0; i < 6; i++) begin
      sbn_a = sbn_a | ({32{ssel_a[i]}} & ((i == 1) ? csb_na : sb_n[i]));
      sbn_b = sbn_b | ({32{b_ssel[i]}} & ((i == 1) ? csb_nb : sb_n[i]));
    end
  end
  wire [31:0] ssb_na = s_dsca ? (dsc_ti ? e_ldtb : e_gdtb) : s_push ? sb_n[2] : sb_n[0];
  wire [31:0] ssb_nb = b_sdsc ? (b_dti ? e_ldtb : e_gdtb) : b_spush ? sb_n[2] : sb_n[0];
  always_ff @(posedge clk) begin
    b_sbase  <= hold_a2 ? sbn_b : sbn_a;
    b_ssb    <= hold_a2 ? ssb_nb : ssb_na;
    e_ldtw_q <= e_ldtw && !rst;
  end
`ifdef SIM
  logic [31:0] sbase_r;
  always_comb begin
    sbase_r = ({32{b_ssel[6]}} & e_gdtb) | ({32{b_ssel[7]}} & e_ldtb) | ({32{b_ssel[8]}} & e_idtb) | ({32{b_ssel[9]}} & e_trb);
    for (int i = 0; i < 6; i++) sbase_r = sbase_r | ({32{b_ssel[i]}} & ((i == 1) ? csb_b : sb[i]));
  end
  wire [31:0] ssb_r = b_sdsc ? (b_dti ? e_ldtb : e_gdtb) : b_spush ? sb[2] : sb[0];
  always_ff @(posedge clk)
    if (!rst && b_valid && !flush_e && !seg_stall && (b_sbase != sbase_r || b_ssb != ssb_r))
      $fatal(1, "agu: registered segment base differs (sel %b: %08x / %08x, secondary %08x / %08x)",
             b_ssel, b_sbase, sbase_r, b_ssb, ssb_r);
`endif
  always_ff @(posedge clk)
    if (ss_snap) begin
      ss0_base <= sb_n[2]; ss0_lim <= sl_n[2]; ss0_acc <= sa_n[2]; ss0_db <= sd_n[2]; ss0_nul <= sn_n[2];
    end
  generate
  for (gi = 0; gi < 6; gi = gi + 1) begin : g_dsc
    assign dbg_sbase[gi*32 +: 32] = sb_n[gi];
    assign dbg_slim[gi*32 +: 32]  = sl_n[gi];
    assign dbg_sattr[gi*10 +: 10] = {sn_n[gi], sd_n[gi], sa_n[gi]};
  end
  endgenerate
  always_ff @(posedge clk) begin
    if (rst) begin
      for (int i = 0; i < 6; i++) begin
        sb[i] <= (i == 1) ? init_csbase : {12'h0, init_seg[i], 4'h0}; sl[i] <= 32'h0000_FFFF; sa[i] <= (i == 1) ? 8'h82 : 8'hE2;
      end
      sd <= '0; sn <= '0;
      cs_lim1 <= 33'h0_0001_0000;
    end else begin
      for (int i = 0; i < 6; i++) begin sb[i] <= sb_n[i]; sl[i] <= sl_n[i]; sa[i] <= sa_n[i]; end
      sd <= sd_n; sn <= sn_n; cs_lim1 <= cs_lim1_n;
    end
  end
endmodule
