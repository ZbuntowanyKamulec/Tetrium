// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 ZbuntowanyKamulec
// Tetrium memory stage (M) + L1 data cache
//  * DC_KB, DC_WAYS-way set associative (tree PLRU), LINE_B lines (tetrium_cfg.svh),
//    write-through / no-write-allocate; all ways are read in parallel and the
//    hit way is selected after the byte select
//  * data array = 2 banks (even / odd 32-bit word) x 4 byte lanes; any
//    access of 1, 2 or 4 contiguous bytes (unaligned, across lines) is one read
//  * separate write port (W stage) => loads in M and stores in W proceed
//    in the same cycle (1-cycle RMW)
//  * M never stalls the pipeline by itself: a load that misses, conflicts
//    with an older in-flight store or is uncacheable is passed to E with
//    'ldwait' set; E then re-reads through the late port (x_*) and requests
//    line fills / uncached reads itself.  This keeps the stall network short.
//  * the store hit check is done here for the store in E (its own tag ports); W writes
//    the words that hit.
import tetrium_pkg::*;
`include "tetrium_cfg.svh"
module tetrium_mem #(
    parameter logic [63:0] CACHEABLE = 64'hFFFF_00FF_FFFF_FFFF,   // per 16 KB region below 1 MB
    parameter logic [63:0] WCOMB     = 64'h0000_FF00_0000_0000,
    // memory types above 1 MB: up to 4 ranges {base, mask} of address bits [31:12]
    // (20 bits each, range 0 in the low bits), type {wcomb, cacheable} per range
    parameter int          MT_N    = 0,
    parameter logic [79:0] MT_BASE = '0,
    parameter logic [79:0] MT_MASK = '0,
    parameter logic [7:0]  MT_TYPE = '0
) (
    input  logic        clk,
    input  logic        rst,
    // from A
    input  logic [9:0]  ac_row,       // odd-word bank row  (row of lin)
    input  logic [9:0]  ac_row1,      // even-word bank row (row of lin + 4)
    input  logic [1:0]  ac_w2,        // word bit 2 of lin + 4 / lin (page offsets: {row[8:0], bit 2})
    input  logic        hold_w,       // W holds its store this cycle
    input  logic        m_valid,
    input  logic [UW_BITS-1:0] m_uw,
    input  logic [1:0]  m_sz,         // 0: 1 byte, 1: 2 bytes, 2: 4 bytes
    input  logic [31:0] m_lin,        // linear address of the first byte
    input  logic [31:2] m_lin4,       // word address of the next word
    input  logic [$clog2(`DC_KB * 1024 / `DC_WAYS) - $clog2(`LINE_B) - 2:0] m_tset0, m_tset1,   // tag sets per line-parity bank (lin / lin + 4)
    // paging: physical page of the access (A2 micro-TLB check / M replay), usable for the
    // uop's access (rights, D), PCD; M replays a micro-TLB miss (holds, re-reads its rows)
    input  logic [31:12] m_ppn,
    input  logic        m_pok,
    input  logic        m_pcd,
    input  logic        m_rp,
    input  logic        pg,           // paging on (else the next word's page is its own)
    input  logic        e_st_xp,      // the store in E is not translated yet: loads wait
    input  logic        e_st_fx,      // of e_st_xp: translated, waiting for x87 data only (0 without FPU)
    input  logic        m_noacc,      // the load is beyond its table: not done
    // pipeline control
    input  logic        hold_e,
    input  logic        hold_e_d,     // its copy for hold_m_d
    input  logic        flush_e,
    output logic        hold_m,
    output logic        hold_m_d,     // copy of hold_m for decode's hold (agu hold_a_d / hold_a_l)
    output logic        m_adv,
    // store completing in E (forwarded by E one cycle later, from W)
    input  logic        e_st_v,
    input  logic [31:2] e_st_a0,
    input  logic [31:2] e_st_a1,
    input  logic [3:0]  e_st_be0,
    input  logic [3:0]  e_st_be1,
    // W stage store (cache write port, forwarding), aligned word entries
    input  logic        w_v,
    input  logic [31:2] w_a0,
    input  logic [31:2] w_a1,
    input  logic [3:0]  w_be0,
    input  logic [3:0]  w_be1,
    input  logic [31:0] w_d,          // data in its byte lanes (the same for both words)
    input  logic        w_hlo,        // store hit (checked in E): first word's line
    input  logic        w_hhi,        //                           second word's line
    input  logic [7:0]  w_wlo,        // ... and its way (one-hot)
    input  logic [7:0]  w_whi,
    // the store that was in W last cycle (forwarding: its cache write is not readable yet)
    input  logic        l_st_v,
    input  logic [31:2] l_a0,
    input  logic [31:2] l_a1,
    input  logic [3:0]  l_be0,
    input  logic [3:0]  l_be1,
    input  logic [31:0] l_d,
    // E-stage store address (hit check)
    input  logic [31:0] e_st_lin,
    input  logic [31:2] e_st_lin4,
    input  logic [3*2*($clog2(`DC_KB * 1024 / `DC_WAYS) - $clog2(`LINE_B))-1:0] e_st_rc,   // copies of the store's rows (exec)
    output logic        e_st_hlo,
    output logic        e_st_hhi,
    output logic [7:0]  e_st_wlo,     // D-cache way of the store's words (one-hot: the hit vector)
    output logic [7:0]  e_st_whi,
    // E late port: re-read for a waiting load, line fill
    input  logic        x_act,        // E owns the read port this cycle (registered in E)
    input  logic [31:0] x_lin,
    input  logic [31:2] x_lin4,
    input  logic [1:0]  x_sz,
    input  logic        x_pcd,
    output logic [31:0] x_data,       // data for x address (read issued last cycle)
    output logic        x_hit,        // all needed bytes present
    output logic [3:0]  x_hb,         // per byte of x_data: its line hit
    output logic        x_cached,
    input  logic        x_fill,       // request a line fill of x address' missing line
    output logic        x_fill_done,
    // early restart (DC_ER): a fill is running (or its tag not written yet); the bytes of
    // the x access in the missing line that the fill writes this cycle, and their data
    output logic        x_fbg,
    output logic        x_fsame,      // ... and the store in E may touch its line (it waits)
    output logic        x_fvi,        // x_fsame's term without the line compare (exec registers the compare)
    output logic        w_fhold,      // hold W: its store hits the way being filled (another set)
    // prefetch (DC_PF): E uses the late port's tags this cycle; CR0.CD (no fills)
    input  logic        x_tb,         // (also: the E tag port reads the late port's addresses)
    input  logic        x_cd,
    output logic [3:0]  x_fcov,
    output logic [31:0] x_fdat,
    // BIU: line fill
    output logic        fill_req,
    output logic [31:4] fill_line,
    output logic [6:2]  fill_cw,      // word needed first (DC_CWF)
    input  logic        fill_we,      // row write: fill_hm words of row fill_row
    input  logic [3:0]  fill_row,
    input  logic [1:0]  fill_hm,
    input  logic [63:0] fill_data,
    input  logic        fill_done,
    // snoop invalidate (DMA, page walker A / D writes)
    input  logic        inv_all,      // invalidate every line (INVD / WBINVD / FLUSH): the tag sweep
    output logic        inv_busy,     // ... requested or running
    input  logic        snp_v,
    input  logic [31:4] snp_line,
    // results to E
    output logic [31:0] m_data,
    output logic        m_ldwait,
    output logic [15:0] m_fwd         // per load byte {valid, entry, lane[1:0]} of the store in E
);
  genvar w, b;
`include "tetrium_mtype.svh"
  wire mrd = m_uw[UW_MRD_L] && !m_noacc;

  // geometry
  localparam int NW    = `DC_WAYS;
  localparam int LB    = $clog2(`LINE_B);            // line offset bits
  localparam int WAYB  = $clog2(`DC_KB * 1024 / NW);  // bytes per way (log2)
  localparam int ROWB  = WAYB - 3;                    // 8-byte rows per way
  localparam int SETB  = WAYB - LB;
  localparam int TAGB  = 32 - WAYB;
  localparam int TE    = TAGB + 1;                    // tag entry {valid, tag}
  // virtually indexed, physically tagged: the index must lie within the 4 KB page
  initial assert (WAYB <= 12) else $error("D-cache way larger than 4 KB (DC_KB / DC_WAYS)");
  // physical word addresses of the access (page from the micro-TLB or the replay)
  wire [31:2] p_a0 = {m_ppn, m_lin[11:2]};
  wire [31:2] p_a4 = {pg ? m_ppn : m_lin4[31:12], m_lin4[11:2]};

  typedef enum logic [1:0] {S_INIT, S_RUN, S_FILL, S_FILLTAG} st_t;
  st_t st;
  // prefetch on miss (DC_PF): line N+1 of the last demand fill, looked up through the late
  // port's tags in a cycle E does not use them (pfl), then filled like a demand miss
  localparam bit PF = `DC_PF;
  initial assert (!PF || `DC_ER) else $error("DC_PF needs DC_ER");
  logic        pf_pend, pf_fill;
  logic [31:2] pf_wa;               // first word of line N+1
  // (a store in E uses the tags: the lookup waits)
  wire         pfl     = PF && pf_pend && (st == S_RUN) && !x_tb && !e_st_v && !e_st_xp;
  wire  [31:0] tx_lin  = pfl ? {pf_wa, 2'b00} : x_lin;    // late port tag address
  wire  [31:2] tx_lin4 = pfl ? pf_wa : x_lin4;
  // E's store hit check and its late port share one tag read port: a uop whose load waits
  // (the late port's cycles, x_tb) does not complete, so its store is not checked then
  wire         tsel    = x_tb || pfl;
  wire  [31:0] te_lin  = tsel ? tx_lin  : e_st_lin;
  wire  [31:2] te_lin4 = tsel ? tx_lin4 : e_st_lin4;
  logic [SETB-2:0] init_cnt;

  function automatic logic [3:0] szm(input logic [1:0] sz);     // byte mask of an access size
    return (sz == 2'd0) ? 4'b0001 : (sz == 2'd1) ? 4'b0011 : 4'b1111;
  endfunction
  // number of bytes - 1
  function automatic logic [2:0] szl(input logic [1:0] sz);
    return (sz == 2'd0) ? 3'd0 : (sz == 2'd1) ? 3'd1 : 3'd3;
  endfunction

  // ---------------------------------------------------------------- data array
  // per way: even / odd 32-bit word bank, byte write enables.  An access of up
  // to 4 bytes touches the word holding its first byte and at most the next
  // word: one of them is in each bank.
  // (a replaying uop re-reads its own rows for the cycle after the replay)
  wire [ROWB-1:0] rrow_o = x_act ? x_lin[WAYB-1:3]  : m_rp ? m_lin[WAYB-1:3]  : ac_row[ROWB-1:0];
  wire [ROWB-1:0] rrow_e = x_act ? x_lin4[WAYB-1:3] : m_rp ? m_lin4[WAYB-1:3] : ac_row1[ROWB-1:0];
  logic [31:0] rd_e [NW], rd_o [NW];
  wire         filling = (st == S_FILL);
  logic [2:0]  fw;                 // way being filled
  // DC_ER: stores in W go on during a fill. The fill writes its own way only (its tag was
  // invalidated first, so no store hits it), the other ways take the store: per way its own
  // write address / data select. Without early restart one select for all ways.
  logic [NW-1:0] fown;             // way written by the fill
  always_comb
    for (int w = 0; w < NW; w++) fown[w] = filling && (!(`DC_ER && `DC_STF) || fw == 3'(w));
  // (a store hitting the fill's way in another set waits for the end of the fill's writes)
  // (the hit vectors are one-hot, w_hlo / w_hhi their ORs; fw one-hot as fw1h: an AND-OR, no 8:1 muxes,
  //  fw -> w_fhold -> hold_w -> hold_e -> decode was a worst path)
  logic [NW-1:0] fw1h;
  assign w_fhold = `DC_ER && `DC_STF && filling && w_v && |((w_wlo | w_whi) & fw1h);
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && (w_fhold != (`DC_ER && `DC_STF && filling && w_v && ((w_hlo && w_wlo[fw]) || (w_hhi && w_whi[fw])))))
      $fatal(1, "mem: one-hot fill way hold differs");
  always_ff @(posedge clk)
    if (!rst && filling && fw1h != NW'(1) << fw) $fatal(1, "mem: fw1h differs from fw");
`endif
  logic [3:0]  wbe_e [NW], wbe_o [NW];
  always_comb begin
    for (int w = 0; w < NW; w++) begin wbe_e[w] = '0; wbe_o[w] = '0; end
    for (int w = 0; w < NW; w++) begin
      if (w_v && w_hlo && w_wlo[w]) begin
        if (w_a0[2]) wbe_o[w] = w_be0;
        else         wbe_e[w] = w_be0;
      end
      if (w_v && w_hhi && w_whi[w]) begin
        if (w_a1[2]) wbe_o[w] = wbe_o[w] | w_be1;
        else         wbe_e[w] = wbe_e[w] | w_be1;
      end
    end
    for (int w = 0; w < NW; w++)
      if (fown[w]) begin
        wbe_e[w] = {4{fill_we && fill_hm[0] && fw == 3'(w)}};
        wbe_o[w] = {4{fill_we && fill_hm[1] && fw == 3'(w)}};
      end
  end
  logic [31:4] fl;
  wire [ROWB-1:0] frow   = {fl[WAYB-1:LB], fill_row[LB-4:0]};
  // the two words of a store are in different banks
  wire [ROWB-1:0] srow_e = w_a0[2] ? w_a1[WAYB-1:3] : w_a0[WAYB-1:3];
  wire [ROWB-1:0] srow_o = w_a0[2] ? w_a0[WAYB-1:3] : w_a1[WAYB-1:3];
  generate
  for (w = 0; w < NW; w = w + 1) begin : g_way
    tetrium_bram_be #(.AW(ROWB), .NB(4)) u_e (
        .clk(clk), .re(1'b1), .raddr(rrow_e), .rdata(rd_e[w]),
        .we(wbe_e[w]), .waddr(fown[w] ? frow : srow_e), .wdata(fown[w] ? fill_data[31:0] : w_d));
    tetrium_bram_be #(.AW(ROWB), .NB(4)) u_o (
        .clk(clk), .re(1'b1), .raddr(rrow_o), .rdata(rd_o[w]),
        .we(wbe_o[w]), .waddr(fown[w] ? frow : srow_o), .wdata(fown[w] ? fill_data[63:32] : w_d));
  end
  endgenerate
  // the address the BRAM output belongs to (M's or E's)
  logic        rx;                 // last read was for E
  always_ff @(posedge clk) rx <= x_act;

  // ---------------------------------------------------------------- tags
  // Per way, split into even / odd line banks.  The bytes of an access are in
  // the line of its first byte and at most the next line (the line of the
  // next word), which have opposite parity, so per access each bank needs one
  // read port: 3 accesses (M load, E store hit, E late load); M reads both of
  // its lines' sets straight from the M registers.
  function automatic logic [SETB-2:0] bra(input logic [31:0] a, input logic [31:2] a4, input logic par);
    return (a[LB] == par) ? a[WAYB-1:LB+1] : a4[WAYB-1:LB+1];
  endfunction
  // E port row and compared tag per bank, formed per source (registers) before the select
  logic [SETB-2:0] te_ra [2];
  logic [TAGB-1:0] te_tg [2];
  logic [SETB-2:0] te_rx [2], te_rp [2], te_re [2];
  always_comb
    for (int b = 0; b < 2; b++) begin
      logic [TAGB-1:0] gx, gp, ge;
      te_rx[b] = bra(x_lin, x_lin4, 1'(b));
      te_rp[b] = bra({pf_wa, 2'b00}, pf_wa, 1'(b));
      te_re[b] = bra(e_st_lin, e_st_lin4, 1'(b));
      gx = (x_lin[LB] == 1'(b)) ? x_lin[31:WAYB] : x_lin4[31:WAYB];
      gp = pf_wa[31:WAYB];
      ge = (e_st_lin[LB] == 1'(b)) ? e_st_lin[31:WAYB] : e_st_lin4[31:WAYB];
      te_ra[b] = !tsel ? te_re[b] : pfl ? te_rp[b] : te_rx[b];
      te_tg[b] = !tsel ? ge : pfl ? gp : gx;
    end
  // the E port row once per pair of ways and bank (te_ra drove all 8 ways' tag RAMs, fanout
  // 168, a 2.4 ns first hop on the store-port / late-load paths); te_ra itself
  // feeds the valid bits only.  Pairs 1-3 take the store's row from exec's register copies
  // (e_st_rc): with the same inputs Quartus merged the copies
  localparam int TRG = (NW + 1) / 2;
  localparam int RW  = WAYB - LB;
  logic [TRG*(SETB-1)-1:0] te_rak0, te_rak1;
  generate
    for (w = 0; w < TRG; w = w + 1) begin : g_trak
      wire [2*RW-1:0]  rc  = (w == 0) ? {e_st_lin4[WAYB-1:LB], e_st_lin[WAYB-1:LB]} : e_st_rc[((w - 1) % 3)*2*RW +: 2*RW];
      wire [SETB-2:0]  re0 = !rc[0] ? rc[RW-1:1] : rc[2*RW-1:RW+1];    // bank 0: the line of even parity
      wire [SETB-2:0]  re1 =  rc[0] ? rc[RW-1:1] : rc[2*RW-1:RW+1];
      assign te_rak0[w*(SETB-1) +: SETB-1] = !tsel ? re0 : pfl ? te_rp[0] : te_rx[0];
      assign te_rak1[w*(SETB-1) +: SETB-1] = !tsel ? re1 : pfl ? te_rp[1] : te_rx[1];
    end
  endgenerate
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && (te_rak0 != {TRG{te_ra[0]}} || te_rak1 != {TRG{te_ra[1]}})) $fatal(1, "mem: E-port row copy differs");
`endif
`ifdef SIM
  always_ff @(posedge clk)
    for (int b = 0; b < 2; b++)
      if (!rst && (te_ra[b] != bra(te_lin, te_lin4, 1'(b)) ||
                   te_tg[b] != ((te_lin[LB] == 1'(b)) ? te_lin[31:WAYB] : te_lin4[31:WAYB])))
        $fatal(1, "mem: E port row / tag select differs");
`endif
  // [bank][way]: ports [0] M (each bank: the set of whichever of lin / lin + 4 has its line
  // parity: both lines of a line-crossing access in one read), [1] E (store check / late load).
  // Tags alone (20-bit entries fill an MLAB / LUT RAM width); the valid bits of a set's
  // ways are one RAM per bank with the same read ports, written read-modify-write
  // through a fourth port at the write address.
  logic [2*TAGB-1:0] tg [2][NW];
  logic [2*NW-1:0]   vb [2];       // [p*NW + w]
  logic [NW-1:0]     vb_cur [2];
  logic [1:0]      tag_we [2];     // per bank: write one way / all ways
  logic [NW-1:0]   tag_wv;         // ways written
  logic [SETB-2:0] tag_wa;
  logic [TE-1:0]   tag_wd;         // {valid, tag}
  generate
  for (b = 0; b < 2; b = b + 1) begin : g_tbank
    for (w = 0; w < NW; w = w + 1) begin : g_tway
      tetrium_lutram #(.AW(SETB-1), .DW(TAGB), .NR(2)) u_tag (
          .clk(clk), .clr(rst), .we(tag_we[b][0] && tag_wv[w]), .waddr(tag_wa), .wdata(tag_wd[TAGB-1:0]),
          .raddr({b ? te_rak1[(w/2)*(SETB-1) +: SETB-1] : te_rak0[(w/2)*(SETB-1) +: SETB-1], b ? m_tset1 : m_tset0}),
          .rdata(tg[b][w]));
    end
    logic [NW-1:0] vwd;
    always_comb
      for (int i = 0; i < NW; i++) vwd[i] = tag_wv[i] ? tag_wd[TAGB] : vb_cur[b][i];
    tetrium_lutram #(.AW(SETB-1), .DW(NW), .NR(3)) u_vb (
        .clk(clk), .clr(rst), .we(tag_we[b][0]), .waddr(tag_wa), .wdata(vwd),
        .raddr({tag_wa, te_ra[b], b ? m_tset1 : m_tset0}),
        .rdata({vb_cur[b], vb[b]}));
  end
  endgenerate
  // hit vector of the line of word address a on port p (its line's bank)
  function automatic logic [NW-1:0] hv(input logic [31:2] a, input int p);
    logic [NW-1:0] r;
    for (int w = 0; w < NW; w++) begin
      logic [TAGB-1:0] t;
      logic            v;
      t = a[LB] ? tg[1][w][p*TAGB +: TAGB] : tg[0][w][p*TAGB +: TAGB];
      v = a[LB] ? vb[1][p*NW + w] : vb[0][p*NW + w];
      r[w] = v && (t == a[31:WAYB]);
    end
    return r;
  endfunction
  function automatic logic [2:0] wenc(input logic [NW-1:0] v);
    logic [2:0] r;
    r = '0;
    for (int w = 0; w < NW; w++) if (v[w]) r = r | 3'(w);
    return r;
  endfunction
  // valid bits of the ways of word address a's set (port p)
  function automatic logic [NW-1:0] vv(input logic [31:2] a, input int p);
    return a[LB] ? vb[1][p*NW +: NW] : vb[0][p*NW +: NW];
  endfunction
  // M: compare both banks' entries with the page of lin (that of lin + 4 too, but for an
  // access crossing into the next page with paging off), then pick by the line's parity
  // (the bank select sits after the compare). A page crossing goes from the page's last line
  // (odd) to the next page's first (even): its second line is in bank 0, compared on its own.
  // (a page crossing with paging off: the first word is in the page's last line, odd, bank 1, so
  //  bank 0 serves only the second word then and compares with its page, selected ahead of the
  //  compare from registers: the bank select after the compare is a 2:1 (it was 3:1 with a
  //  compare of its own: tag RAM -> hv_hi -> mdat was a worst path))
  logic [NW-1:0] mhv_b [2];
  wire          m_upx  = !pg && (m_lin4[11:2] == '0);     // (else p_a4's page is p_a0's)
  // (paging off: lin + 4's own tag serves bank 0 in every case, as the first word in bank 0 has
  //  its second in the same line, and the page of lin is its own; the page-crossing compare
  //  m_upx is off the path, m_lin4 -> m_upx -> mtg0 -> mdat was a worst path)
  wire [TAGB-1:0] mtg0 = pg ? p_a0[31:WAYB] : m_lin4[31:WAYB];
`ifdef SIM
  wire [TAGB-1:0] r_mtg0 = m_upx ? m_lin4[31:WAYB] : p_a0[31:WAYB];
  always_ff @(posedge clk)
    if (!rst && m_valid && mrd && (!m_lin[LB] || !m_lin4[LB]) && mtg0 != r_mtg0)
      $fatal(1, "mem: bank 0 tag differs from the page-crossing form (%08x)", m_lin);
`endif
  always_comb
    for (int w = 0; w < NW; w++) begin
      mhv_b[0][w] = vb[0][w] && (tg[0][w][0 +: TAGB] == mtg0);
      mhv_b[1][w] = vb[1][w] && (tg[1][w][0 +: TAGB] == p_a0[31:WAYB]);
    end
  wire [NW-1:0] hv_lo  = m_lin[LB] ? mhv_b[1] : mhv_b[0];
  wire [NW-1:0] hv_hi  = m_lin4[LB] ? mhv_b[1] : mhv_b[0];
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && m_valid && m_upx && !m_lin[LB]) $fatal(1, "mem: page crossing with the first word in bank 0 (%08x)", m_lin);
`endif
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && m_valid && mrd && !pg && m_ppn != m_lin[31:12]) $fatal(1, "mem: paging off but the page of lin differs (%08x)", m_lin);
`endif
  // E port: each bank compares its entries with the tag of the line it read (that of lin,
  // or of lin + 4 when that line has the bank's parity), then lo / hi pick their bank
  // (a non-crossing access reads both of its words' lines from the same bank)
  logic [NW-1:0] ehv_b [2];
  always_comb
    for (int b = 0; b < 2; b++) begin
      for (int w = 0; w < NW; w++) ehv_b[b][w] = vb[b][NW + w] && (tg[b][w][TAGB +: TAGB] == te_tg[b]);
    end
  wire [NW-1:0] ehv_lo = te_lin[LB] ? ehv_b[1] : ehv_b[0];
  wire [NW-1:0] ehv_hi = te_lin4[LB] ? ehv_b[1] : ehv_b[0];
  wire [NW-1:0] xhv_lo = ehv_lo;                  // (E samples these only when !pfl)
  wire [NW-1:0] xhv_hi = ehv_hi;
  wire h_lo   = |hv_lo;
  wire h_hi   = |hv_hi;
  wire xh_lo0 = |xhv_lo;
  wire xh_hi0 = |xhv_hi;
  assign e_st_hlo = |ehv_lo;
  assign e_st_hhi = |ehv_hi;
  // (the hit vectors themselves, one-hot: W decodes nothing, and the way encode is off the
  //  st_lin4 -> tag row -> tag compare -> w_whi path, a worst path)
  assign e_st_wlo = 8'(ehv_lo);
  assign e_st_whi = 8'(ehv_hi);
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && (!$onehot0(ehv_lo) || !$onehot0(ehv_hi) || (w_v && w_hlo && !$onehot(w_wlo)) || (w_v && w_hhi && !$onehot(w_whi))))
      $fatal(1, "mem: store hit vector not one-hot (lo %b hi %b, W %b %b)", ehv_lo, ehv_hi, w_wlo, w_whi);
`endif

  // the access needs its second word / its bytes cross into the next line
  wire       m_two  = ({1'b0, m_lin[1:0]} + szl(m_sz)) > 3'd3;
  wire       x_two  = ({1'b0, x_lin[1:0]} + szl(x_sz)) > 3'd3;
  // per load byte k: it lies in the next line (line offset + k overflows)
  function automatic logic [3:0] xline(input logic [LB-1:0] o);
    logic [3:0] r;
    for (int k = 0; k < 4; k++) r[k] = (({1'b0, o} + (LB+1)'(k)) >> LB) != 0;
    return r;
  endfunction
  wire [3:0] m_xl = xline(m_lin[LB-1:0]);
  wire [3:0] x_xl = xline(x_lin[LB-1:0]);
  wire       m_xline = |(m_xl & szm(m_sz));
  wire       x_xline = |(x_xl & szm(x_sz));

  // Byte select per way, shared by M and the late port: in a late-port cycle
  // (rx) M cannot use the cache data (ok_now needs !rx), so the byte offset
  // follows the registered rx (a mux on registers, parallel to the BRAM read).
  // The hit-way selects stay separate (each port's own hit vectors).
  wire [2:0] so = rx ? x_lin[2:0] : m_lin[2:0];
  logic [31:0] wd [NW];             // the 4 bytes at the access address, per way
  always_comb
    for (int w = 0; w < NW; w++)
      wd[w] = 32'((so[2] ? {rd_e[w], rd_o[w]} : {rd_o[w], rd_e[w]}) >> {so[1:0], 3'b000});
  function automatic logic [31:0] wsel(input logic [NW-1:0] hlo, input logic [NW-1:0] hhi, input logic [3:0] xl);
    logic [31:0] r;
    r = '0;
    for (int k = 0; k < 4; k++)
      for (int w = 0; w < NW; w++)
        if (xl[k] ? hhi[w] : hlo[w]) r[k*8 +: 8] = r[k*8 +: 8] | wd[w][k*8 +: 8];
    return r;
  endfunction
  wire [31:0] cdat = wsel(hv_lo, hv_hi, m_xl);        // M path
  assign x_data    = wsel(xhv_lo, xhv_hi, x_xl);      // E late port

  // ---------------------------------------------------------------- store-to-load forwarding
  // Byte lanes of aligned words: the load's two words {m_lin[31:2], m_lin4}
  // against the word entries of the store in W and of the store that was in W
  // the cycle before (their data is in registers); the store in E is forwarded in
  // E (it is in W by then).  Youngest store first.
  // The data select uses the page offsets alone (word address bits 11:2), compared the cycle
  // before and registered: the load's (A's row sums, or its own while M holds) against the
  // stores that will be in W (E's, or W's while W holds) and the store W has now.  The pages
  // are compared here: a matching offset in another page makes the load wait (E re-reads it
  // once the stores are written).
  wire [9:0] fa_o0 = {ac_row[8:0], ac_w2[0]};       // A: lin, lin + 4
  wire [9:0] fa_o1 = {ac_row1[8:0], ac_w2[1]};
  logic [1:0] fq_w [2], fq_l [2];      // [load word][store word]: offset match, W / last W
  always_ff @(posedge clk)
    for (int k = 0; k < 2; k++) begin
      logic [9:0] lo;
      lo = hold_m ? (k ? m_lin4[11:2] : m_lin[11:2]) : (k ? fa_o1 : fa_o0);
      fq_w[k] <= hold_w ? {lo == w_a1[11:2], lo == w_a0[11:2]} : {lo == e_st_a1[11:2], lo == e_st_a0[11:2]};
      fq_l[k] <= {lo == w_a1[11:2], lo == w_a0[11:2]};
    end
  // forwarded lane bytes of load word k: {hit[3:0], data[31:0]}
  function automatic logic [35:0] fwdw(input int k);
    logic [3:0]  h;
    logic [31:0] d;
    logic m0, m1, m2, m3;
    m0 = w_v && fq_w[k][0];
    m1 = w_v && fq_w[k][1];
    m2 = l_st_v && fq_l[k][0];
    m3 = l_st_v && fq_l[k][1];
    h = '0; d = '0;
    for (int b = 0; b < 4; b++) begin
      if ((m0 && w_be0[b]) || (m1 && w_be1[b]))      begin h[b] = 1'b1; d[b*8 +: 8] = w_d[b*8 +: 8]; end
      else if ((m2 && l_be0[b]) || (m3 && l_be1[b])) begin h[b] = 1'b1; d[b*8 +: 8] = l_d[b*8 +: 8]; end
    end
    return {h, d};
  endfunction
  wire [35:0] fw0 = fwdw(0);
  wire [35:0] fw1 = fwdw(1);
  // an offset match in another page (the forwarded data is wrong): the load waits
  function automatic logic fpbad(input int k, input logic [31:12] pg_k);
    return (w_v    && fq_w[k][0] && |w_be0 && pg_k != w_a0[31:12]) ||
           (w_v    && fq_w[k][1] && |w_be1 && pg_k != w_a1[31:12]) ||
           (l_st_v && fq_l[k][0] && |l_be0 && pg_k != l_a0[31:12]) ||
           (l_st_v && fq_l[k][1] && |l_be1 && pg_k != l_a1[31:12]);
  endfunction
  wire fbad = fpbad(0, p_a0[31:12]) || (m_two && fpbad(1, p_a4[31:12]));
  // lanes -> load bytes (byte k of the load is lane m_lin[1:0] + k of the word pair)
  wire [7:0]  fh8 = {fw1[35:32], fw0[35:32]};
  wire [63:0] fd8 = {fw1[31:0], fw0[31:0]};
  wire [3:0]  fhit = 4'(fh8 >> m_lin[1:0]);
  wire [31:0] fdat = 32'(fd8 >> {m_lin[1:0], 3'b000});
`ifdef SIM
  // the full-address forwarding it replaces: same bytes wherever the load does not wait
  function automatic logic [35:0] fwdr(input logic [31:2] a);
    logic [3:0]  h;
    logic [31:0] d;
    h = '0; d = '0;
    for (int b = 0; b < 4; b++) begin
      if (w_v && a == w_a0 && w_be0[b])           begin h[b] = 1'b1; d[b*8 +: 8] = w_d[b*8 +: 8]; end
      else if (w_v && a == w_a1 && w_be1[b])      begin h[b] = 1'b1; d[b*8 +: 8] = w_d[b*8 +: 8]; end
      else if (l_st_v && a == l_a0 && l_be0[b])   begin h[b] = 1'b1; d[b*8 +: 8] = l_d[b*8 +: 8]; end
      else if (l_st_v && a == l_a1 && l_be1[b])   begin h[b] = 1'b1; d[b*8 +: 8] = l_d[b*8 +: 8]; end
    end
    return {h, d};
  endfunction
  wire [3:0]  fr_m = szm(m_sz);
  wire [35:0] fr0 = fwdr(p_a0), fr1 = fwdr(p_a4);
  wire [3:0]  fr_h = 4'({fr1[35:32], fr0[35:32]} >> m_lin[1:0]);
  wire [31:0] fr_d = 32'({fr1[31:0], fr0[31:0]} >> {m_lin[1:0], 3'b000});
  always_ff @(posedge clk)
    if (!rst && m_valid && mrd && !fbad && !rx && !dsaved)
      for (int k = 0; k < 4; k++)
        if (fr_m[k] && (fr_h[k] != fhit[k] || (fr_h[k] && fr_d[k*8 +: 8] != fdat[k*8 +: 8])))
          $fatal(1, "mem: offset forwarding differs from the full compare (lin %08x byte %0d)", m_lin, k);
`endif
  logic [31:0] mb;
  always_comb
    for (int k = 0; k < 4; k++) mb[k*8 +: 8] = fhit[k] ? fdat[k*8 +: 8] : cdat[k*8 +: 8];
  // store in E: which of its (future W) entry lanes each load byte takes
  function automatic logic [15:0] fwde();
    logic [15:0] r;
    logic e0a, e1a, e0b, e1b;
    logic [2:0] p;
    logic [3:0] bm;
    r = '0;
    bm = szm(m_sz);
    e0a = e_st_v && (p_a0 == e_st_a0);          // load word 0 = store entry 0
    e1a = e_st_v && (p_a0 == e_st_a1);          // load word 0 = store entry 1
    e0b = e_st_v && (p_a4 == e_st_a0);          // load word 1 = store entry 0
    e1b = e_st_v && (p_a4 == e_st_a1);
    for (int k = 0; k < 4; k++) begin
      p = {1'b0, m_lin[1:0]} + 3'(k);
      if (bm[k]) begin
        if (!p[2]) begin
          if (e0a && e_st_be0[p[1:0]])      r[k*4 +: 4] = {1'b1, 1'b0, p[1:0]};
          else if (e1a && e_st_be1[p[1:0]]) r[k*4 +: 4] = {1'b1, 1'b1, p[1:0]};
        end else begin
          if (e0b && e_st_be0[p[1:0]])      r[k*4 +: 4] = {1'b1, 1'b0, p[1:0]};
          else if (e1b && e_st_be1[p[1:0]]) r[k*4 +: 4] = {1'b1, 1'b1, p[1:0]};
        end
      end
    end
    return r;
  endfunction
  wire [1:0] mt_m0 = mtype(p_a0);
  wire [1:0] mt_m1 = mtype(p_a4);
  wire [1:0] mt_x0 = mtype(x_lin[31:2]);
  wire [1:0] mt_x1 = mtype(x_lin4);
  wire cached   = mt_m0[0] && (mt_m1[0] || !m_two) && !m_pcd;
  // (paging: the page usable, the access within it, no untranslated store in E)
  wire m_xpage  = (m_sz == 2'd1) ? (m_lin[11:0] == 12'hFFF) : (m_sz == 2'd2) ? (m_lin[11:0] > 12'hFFC) : 1'b0;
  // (ok_nx: except an x87 store in E waiting for its data, e_st_fx: such a store holds E, so the load
  //  is held in M (dsaved, dsok by ok_nx), waits there and takes the store's bytes by m_fwd when E
  //  moves on, instead of E's late path; without an FPU e_st_fx is 0 and ok_nx = ok_now)
  wire ok_nx    = cached && h_lo && (h_hi || !m_xline) && !rx && m_pok && !(pg && m_xpage) &&
                  !(e_st_xp && !e_st_fx) && !fbad;
  wire ok_now   = ok_nx && !e_st_fx;

  logic        dsaved, dsok;
  logic [31:0] dsave;
  logic        sinv_v;               // snoop invalidation pending (applied to the tags next)
  logic [31:4] sinv_l;
  // an empty M takes the next uop from A even while E is busy (absorbs decode bubbles),
  // except when E's late load uses the D-cache read port this cycle
  assign hold_m = (hold_e && (m_valid || x_act)) || m_rp;
  // (decode's copy, kept apart from hold_m's ~1,000 clock enables: hold_e -> decode's
  //  A registers / D1 state was hold_m (fo 1,025) -> hold_a2 (585) -> decode)
  (* keep = "true" *) wire hold_m_dk = (hold_e_d && (m_valid || x_act)) || m_rp;
  assign hold_m_d = hold_m_dk;
  assign m_adv  = m_valid && !hold_e && !m_rp;
  // (a line invalidation while the data is held, or still on its way to the tags, makes
  // it stale: the page walker's A / D writes are older than the load (in E, holding M);
  // DMA snoops: conservative.  E then reads it through the late port.)
  always_ff @(posedge clk) begin
    if (rst || flush_e || m_adv) dsaved <= 1'b0;
    else if (m_valid && mrd && hold_e && !dsaved && !rx && !m_rp) begin
      dsaved <= 1'b1;
      dsok   <= ok_nx && !snp_v && !sinv_v;
      dsave  <= mb;
    end else if (snp_v) dsok <= 1'b0;
  end
  assign m_data   = dsaved ? dsave : mb;
  assign m_ldwait = mrd && (dsaved ? (!dsok || e_st_fx) : !ok_now);
  // (not gated by the hit check: a load that misses is re-read later anyway)
  assign m_fwd    = mrd ? fwde() : 16'h0;

  // ---------------------------------------------------------------- E late port results
  assign x_hit    = xh_lo0 && (xh_hi0 || !x_xline);
  always_comb for (int k = 0; k < 4; k++) x_hb[k] = x_xl[k] ? xh_hi0 : xh_lo0;
  assign x_cached = mt_x0[0] && (mt_x1[0] || !x_two) && !x_pcd;

  // ---------------------------------------------------------------- replacement (tree PLRU)
  // The tree bits of a set in one RAM, written read-modify-write through a port at
  // the write address (only the bits on the access's path change); read when
  // choosing a victim.
  // Updated (one cycle late) on M load hits and on fills.
  localparam int PB = (NW > 1) ? NW - 1 : 1;
  localparam int PD = (NW > 1) ? $clog2(NW) : 1;   // tree levels
  logic          pu_v;
  logic [SETB-1:0] pu_set;
  logic [2:0]    pu_way;
  logic [PB-1:0] pl_rd;
  logic [SETB-1:0] pl_ra;
  logic [PB-1:0] pl_cur, pl_wd;
  // node n's children: 2n + 1 (way bit 0), 2n + 2 (way bit 1); level l decides way bit PD-1-l
  always_comb begin
    int n;
    pl_wd = pl_cur;
    n = 0;
    if (NW > 1)
      for (int l = 0; l < PD; l++) begin
        pl_wd[n] = !pu_way[PD-1-l];          // point away from the accessed way
        n = 2 * n + 1 + pu_way[PD-1-l];
      end
  end
  tetrium_lutram #(.AW(SETB), .DW(PB), .NR(2)) u_pl (
      .clk(clk), .clr(rst), .we(pu_v), .waddr(pu_set), .wdata(pl_wd),
      .raddr({pu_set, pl_ra}), .rdata({pl_cur, pl_rd}));
  function automatic logic [2:0] plru_victim(input logic [PB-1:0] b);
    logic [2:0] v;
    int n;
    v = '0; n = 0;
    if (NW > 1)
      for (int l = 0; l < PD; l++) begin
        v[PD-1-l] = b[n];
        n = 2 * n + 1 + b[n];
      end
    return v;
  endfunction

  // ---------------------------------------------------------------- fills
  // Early restart: E goes on once its bytes are in, M loads run while the rest of the line
  // comes in, so the victim's tag is written invalid first (in the first fill cycle; the
  // request waits while a snoop has the tag port), before any of its rows is overwritten.
  localparam bit ER = `DC_ER;
  logic        fvi;                  // victim tag invalidation pending
  logic [6:2]  fcw;
  assign fill_line   = fl;
  assign fill_cw     = fcw;
  assign fill_req    = (st == S_FILL) && !(fvi && sinv_v);
  assign x_fbg       = (st == S_FILL) || (st == S_FILLTAG);
  // (the line's offset in the page alone, from E registers: a store to that offset in another
  // page waits too; both words, a word in the next line included; and while the victim's tag
  // is not invalidated yet, any store)
  assign x_fsame     = !`DC_STF || fvi || (e_st_a0[11:LB] == fl[11:LB]) || (e_st_a1[11:LB] == fl[11:LB]);
  assign x_fvi       = !`DC_STF || fvi;
  // a snoop of the line being filled (its data may predate the DMA write): the fill's
  // tag is written invalid and the waiting load re-reads (misses, fills again)
  logic        fsn;
  wire         fsn_now = snp_v && (snp_line == fl);
  // the pending invalidation goes first; the fill's tag write waits for it
  wire         ftag = (st == S_FILLTAG) && !sinv_v;
  logic        ia_pend;
  assign inv_busy = ia_pend || (st == S_INIT);
  // the missing line of the waiting load and its set's valid ways
  logic xh_lo;      // first line hit of the last E re-read (registered)
  always_ff @(posedge clk) if (rx) xh_lo <= xh_lo0;
  wire [31:2]   mline = pfl ? pf_wa : xh_lo ? x_lin4 : x_lin[31:2];
  wire [NW-1:0] mval  = vv(mline, 1);
  assign pl_ra = mline[WAYB-1:LB];
  always_comb begin
    for (int k = 0; k < 4; k++) begin
      logic [LB-1:0] o;               // byte k's offset in its line
      o = x_lin[LB-1:0] + LB'(k);
      // (the missing line: the second one if the first hit)
      x_fcov[k] = ER && filling && fill_we && (x_xl[k] == xh_lo) &&
                  (fill_row[LB-4:0] == o[LB-1:3]) && fill_hm[o[2]];
      x_fdat[k*8 +: 8] = fill_data[o[2:0]*8 +: 8];
    end
  end
  logic [2:0] vict;
  always_comb begin
    vict = plru_victim(pl_rd);
    for (int w = NW - 1; w >= 0; w--) if (!mval[w]) vict = 3'(w);    // an empty way first
  end
  always_comb begin
    tag_we[0] = 2'b00; tag_we[1] = 2'b00;
    tag_wv = '0; tag_wa = fl[WAYB-1:LB+1]; tag_wd = {1'b1, fl[31:WAYB]};
    if (st == S_INIT) begin
      tag_we[0] = 2'b01; tag_we[1] = 2'b01; tag_wv = '1; tag_wa = init_cnt; tag_wd = '0;
    end else if (sinv_v) begin
      tag_we[sinv_l[LB]] = 2'b01; tag_wv = '1; tag_wa = sinv_l[WAYB-1:LB+1]; tag_wd = '0;
    end else if (st == S_FILLTAG) begin
      tag_we[fl[LB]] = 2'b01; tag_wv[fw] = 1'b1; tag_wd = {!(fsn || fsn_now), fl[31:WAYB]};
    end else if (fvi) begin
      tag_we[fl[LB]] = 2'b01; tag_wv[fw] = 1'b1; tag_wd = '0;
    end
  end
  assign x_fill_done = ftag;
`ifdef SIM
  // a line is never filled while present (two ways would hold it)
  always_ff @(posedge clk)
    if (!rst && st == S_RUN && x_fill && |hv(mline, 1)) $fatal(1, "mem: fill of a line already present (%08x)", {mline, 2'b00});
  always_ff @(posedge clk)
    if (!rst && pfl && x_fill) $fatal(1, "mem: prefetch lookup while E requests a fill");
`endif

  always_ff @(posedge clk) begin
    // PLRU update: the filled way, else the way a load hit in M
    pu_v   <= !rst && (ftag || (m_valid && mrd && h_lo && !rx && !m_rp));
    pu_set <= (st == S_FILLTAG) ? fl[WAYB-1:LB] : m_lin[WAYB-1:LB];
    pu_way <= (st == S_FILLTAG) ? fw : wenc(hv_lo);
    if (rst) begin
`ifdef SIM
      st <= S_RUN;
`else
      st <= S_INIT;
`endif
      init_cnt <= '0;
      sinv_v   <= 1'b0;
      ia_pend  <= 1'b0;
      fvi      <= 1'b0;
      pf_pend  <= 1'b0;
      pf_fill  <= 1'b0;
    end else begin
      if (fvi && !sinv_v) fvi <= 1'b0;
      if (inv_all) ia_pend <= 1'b1;
      // the next line after a demand fill (same page); a later demand fill replaces it
      if (ftag && PF && !pf_fill && fl[11:LB] != '1) begin
        pf_pend <= 1'b1;
        pf_wa   <= {fl[31:LB] + 1'b1, (LB-2)'(0)};
      end else if (pfl || ia_pend) pf_pend <= 1'b0;
      // snoop (DMA, walker write): invalidate all ways of the set (conservative), the cycle after it
      // (it has the tag port first: a new snoop never replaces one not yet applied)
      if (snp_v) begin sinv_v <= 1'b1; sinv_l <= snp_line; end
      else if (st != S_INIT) sinv_v <= 1'b0;
      if (st == S_RUN) fsn <= 1'b0;
      else if (fsn_now) fsn <= 1'b1;
      case (st)
        S_INIT: begin
          init_cnt <= init_cnt + 1'b1;
          if (&init_cnt) st <= S_RUN;
        end
        S_RUN: if (x_fill || (pfl && !ia_pend && !x_cd && !(|xhv_lo))) begin
          st  <= S_FILL;
          fl  <= mline[31:4];
          fcw <= mline[6:2];
          fw  <= vict;
          fw1h <= NW'(1) << vict;
          fvi <= ER;
          pf_fill <= !x_fill;
        end else if (ia_pend) begin               // (a requested fill first: E waits for it)
          st       <= S_INIT;
          init_cnt <= '0;
          ia_pend  <= inv_all;
        end
        S_FILL: if (fill_done) st <= S_FILLTAG;
        default: if (!sinv_v) st <= S_RUN;      // S_FILLTAG: tag written this cycle
      endcase
    end
  end
endmodule
