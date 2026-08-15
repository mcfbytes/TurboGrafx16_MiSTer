//============================================================================
//  mister_doorbell.v  --  Wave-P pilot doorbell block (G-F1)
//
//  One doorbell line (f2h_irq[8] = GIC SPI 48 = uio0 / mister_doorbell1
//  under the revised G-D1 DTS), one cause register, class BLK, on the LW
//  register bus out of hps_lw_bridge.  Everything (cause word, level
//  driver, clearing read, timestamp) lives in ONE clock domain (clk_100m)
//  so spec "deassert within one LW read round-trip" holds by construction.
//
//  Register map -- byte offsets inside the 2 MB LW window (0xFF200000).
//  The block claims 0x1000..0x101F; the matching CONF_STR declaration for
//  a future host is "IRQ:BLK=1:1000" (spec-draft s4.1 + the 1-based-ordinal ruling).  EVERY other
//  offset of the window answers 0xDEADBEEF (H-1: decoded-but-unused is
//  safe, unanswered is a hang; the task pins the default data value).
//
//   0x1000  CAUSE   R : {12'h0, tag[3:0], payload[15:0]}  zero iff idle.
//                       tag is one-hot BLK ([16]) gated by pending --
//                       NEVER a hardwired 1 (spec s1 zero-iff-idle; a
//                       hardwired tag holds the line asserted forever).
//                       Read-to-clear, WHOLE WORD (BLK = value kind):
//                       commit happens on the accepted R beat, and a raise
//                       landing after the returned snapshot survives
//                       COMPLETE (generation compare) -- spec s1 no-loss.
//                       ONLY a word-exact access clears: single beat,
//                       ARSIZE=2, word-aligned (lw_rd_word).  Sub-word
//                       reads and burst beats stepping through this offset
//                       return the data but commit NOTHING -- a diagnostic
//                       sweep of the window cannot drain a live event.
//                   W : force-clear (pilot bring-up escape hatch; a raise
//                       in the same cycle still wins).
//   0x1004  RAISE   W : [15:0] payload, [31:16] delay N in clk cycles;
//                       schedules one raise N cycles after the write
//                       (N=0 -> next cycle).  G-F1(c).
//                   R : {armed, 15'h0, countdown[15:0]}.
//   0x1008  GEN     R : monotonic raise-generation counter (increments at
//                       each line assert; GO-2(b) free-running compare).
//                       FREE-RUNNING: never cleared by core reset, which
//                       pulses on every OSD action -- a counter that
//                       restarts at 0 makes "reset happened" and "no
//                       raises since the last poll" indistinguishable and
//                       reads as a false pass on the GO-2(b) loss gate.
//   0x100C  TSTAMP  R : free-running cycle counter latched at last assert
//                       (10 ns granularity at 100 MHz).  Re-based to
//                       CYCLES at reset, so the (CYCLES - TSTAMP) raise
//                       age reads "time since reset" rather than a garbage
//                       figure when no raise has happened yet.
//   0x1010  CYCLES  R : the free-running cycle counter, live (wraps ~43 s).
//   0x1014  FRAMES  R : {fcount[15:0], frame_div[15:0]}
//                   W : [15:0] frame_div -- raise every N frames (vsync),
//                       0 = off (DEFAULT).  [31:16] presets fcount.
//                       The pilot's hardware-periodic trigger: lets the
//                       ARM measure wake latency against vsync cadence
//                       with zero Main changes.  NOTE for G-F4 analysis:
//                       the frame raise payload is fcount BEFORE the
//                       increment, i.e. frame N carries N-1.
//   0x1018  CTRL    RW: [0] ACK_PACED  -- next raise only after the
//                       previous clearing read (GO-2(a): raises == drains
//                       by construction; deferred raises are held, not
//                       dropped, one deep per source -- and each source
//                       gets its OWN generation, see svc_* below),
//                       [1] STORM_WEDGE -- wedge the line high (GO-4;
//                       deliberate conformance violation for storm tests),
//                       [2] STORM_AUTO  -- auto-raise every STORM_DIV
//                       cycles (default 100000 = 1 kHz at 100 MHz).
//   0x101C  ID      R : 32'h4D444231 "MDB1" (provenance readback, B3).
//
//  Reset: clears cause/pending/raise/control state ONLY -- the line is low
//  and CAUSE reads 0 from configuration through reset release (spec s5.1,
//  s5.4).  GEN/CYCLES/TSTAMP are deliberately outside it (above).  The bus
//  response path itself lives in hps_lw_bridge and is reset-independent;
//  reads here complete during reset by construction (combinational decode,
//  never stalls).
//
//  The `reset` input is sysmem's reset_out, which is COMBINATIONAL over
//  three terms (sysmem.sv: ~init_reset_n | ~hps_h2f_reset_n |
//  reset_core_req), two of which are generated outside this clock domain
//  (reset_core_req in the FPGA_CLK2_50 domain, the HPS terms in the HPS
//  domain).  It is therefore asynchronous to clk_100m and is 2-FF
//  synchronized here before use -- the same idiom sysmem.sv applies to the
//  very same signal on this very same clock for the vbuf terminator.
//
//  vsync is asynchronous (hdmi_tx_clk domain).  The sys_top.sdc exclusive
//  clock groups cut this path, so TimeQuest neither reports nor protects
//  it: the 2-FF synchronizer below is the required manual CDC (single
//  bit only -- nothing multi-bit crosses in).  Both synchronizers carry
//  SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS because menu.qsf
//  enables register duplication and retiming project-wide: Quartus exempts
//  identified synchronizer chains from those transforms, and under the SDC's
//  -exclusive clock groups automatic identification cannot be relied on.
//
//  ORDER-INDEPENDENCE (do not undo): every register below is written by
//  exactly ONE statement, and the raise-beats-clear / write-beats-fire
//  tie-breaks live inside those expressions (clr_cause, svc_*, wr_*).
//  Nothing here depends on the order of statements in the always block --
//  an earlier revision leaned on "the fire block is last", which a
//  reorder or a zero-wait-state bridge rewrite silently breaks, and which
//  no test in tree could see.  tb/mister_doorbell_race_tb.v pins the three
//  contended cycles (RACE-A/B/C).
//============================================================================

module mister_doorbell #(parameter STORM_DIV = 32'd100000)
(
	input             clk,        // clk_100m == h2f_user0_clk
	input             reset,      // async (see header); clears doorbell state only

	// LW register bus (from hps_lw_bridge)
	input      [20:0] lw_raddr,
	input             lw_ren,     // fetch: NO side effects
	input             lw_rd_ack,  // accepted R beat: read-to-clear commits
	input             lw_rd_word, // this read is single-beat, 32-bit, aligned
	output reg [31:0] lw_rdata,   // combinational, answers EVERY offset
	input      [20:0] lw_waddr,
	input             lw_write,   // accepted W beat
	input      [31:0] lw_wdata,
	input       [3:0] lw_be,

	input             vsync,      // async frame source (HDMI_TX_VS)
	output            doorbell    // level, LEVEL_HIGH -> f2h_irq[8]
);

localparam [15:0] BLOCK_SEL = 16'h0080;   // byte 0x1000 >> 5: claims 0x1000..0x101F

// register state
reg        pending       = 1'b0;
reg [15:0] payload       = 16'd0;
reg [31:0] gen           = 32'd0;   // free-running, never reset (GO-2(b))
reg [31:0] snap_gen      = 32'd0;   // bus-side, reset-independent
reg [31:0] tstamp        = 32'd0;
reg [31:0] cycles        = 32'd0;   // free-running, never reset
reg        raise_armed   = 1'b0;
reg [15:0] raise_cnt     = 16'd0;
reg [15:0] raise_payload = 16'd0;
reg [15:0] fcount        = 16'd0;
reg [15:0] frame_div     = 16'd0;   // 0 = frame trigger off (default)
reg [15:0] frame_ctr     = 16'd0;
reg        ack_paced     = 1'b0;
reg        storm_wedge   = 1'b0;
reg        storm_auto    = 1'b0;
reg [31:0] storm_ctr     = 32'd0;
reg        man_deferred  = 1'b0;
reg        frm_deferred  = 1'b0;
reg        stm_deferred  = 1'b0;

// reset CDC (2-FF).  reset_out is combinational over async terms; see header.
// Held asserted from configuration by the initializers, so the block cannot
// raise before the first synchronized release (spec s5.1 drive-low).
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg reset_0 = 1'b1;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg reset_1 = 1'b1;
wire reset_s = reset_1;

// vsync CDC (2-FF) + edge detect; free-running, never reset.  vs0/vs1 are the
// synchronizer chain (attributed); vs2 is the edge-detect delay of an already
// resolved sample, not part of the chain.
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg vs0 = 1'b0;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg vs1 = 1'b0;
reg vs2 = 1'b0;
wire frame_tick = vs1 & ~vs2;

// decode
wire        rsel = (lw_raddr[20:5] == BLOCK_SEL);
wire        wsel = (lw_waddr[20:5] == BLOCK_SEL);
wire        cause_off = (lw_raddr[4:2] == 3'd0);
// Read-to-clear is defined on the host's 32-bit cause read.  Requiring
// lw_rd_word keeps sub-word reads and burst beats that merely step through
// 0x1000 non-destructive: they return data (H-1 still answers everything)
// but commit no clear, so no diagnostic sweep of the window can silently
// drain a live event and leave the payload unrecoverable.
wire        rd_cause_fetch = lw_ren    & rsel & cause_off & lw_rd_word;
wire        rd_cause_ack   = lw_rd_ack & rsel & cause_off & lw_rd_word;
wire        wr_cause  = lw_write & wsel & (lw_waddr[4:2] == 3'd0);
wire        wr_raise  = lw_write & wsel & (lw_waddr[4:2] == 3'd1);
wire        wr_frames = lw_write & wsel & (lw_waddr[4:2] == 3'd5);
wire        wr_ctrl   = lw_write & wsel & (lw_waddr[4:2] == 3'd6);

// cause word: ZERO IFF IDLE.  Tag is combinational, gated by pending.
wire [31:0] cause_word = pending ? {12'd0, 4'b0001, payload} : 32'd0;

// raise sources
wire manual_hit = raise_armed & (raise_cnt == 16'd0);
wire frame_hit  = frame_tick & (frame_div != 16'd0)
                  & ({1'b0, frame_ctr} + 17'd1 >= {1'b0, frame_div});
wire storm_hit  = storm_auto & (storm_ctr == 32'd0);

// GO-2(a): with ACK_PACED set, the next raise waits until the previous
// clearing read has been observed (pending low again).
wire blocked     = ack_paced & pending;
wire want_manual = manual_hit | man_deferred;
wire want_frame  = frame_hit  | frm_deferred;
wire want_storm  = storm_hit  | stm_deferred;
wire fire        = ~reset_s & ~blocked & (want_manual | want_frame | want_storm);

// ONE source is serviced per raise, by fixed priority.  The others stay
// deferred and take their OWN generation on a later cycle (ACK_PACED: on a
// later drain) -- that is what "one deep per source" means, and it keeps a
// concurrently-armed frame cadence from being silently swallowed by a manual
// raise, which is exactly the puncture G-F4 would otherwise measure.
wire svc_manual = fire &  want_manual;
wire svc_frame  = fire & ~want_manual &  want_frame;
wire svc_storm  = fire & ~want_manual & ~want_frame & want_storm;

wire [15:0] fire_payload = svc_manual ? raise_payload :
                           svc_frame  ? fcount        : gen[15:0];

// The clearing side.  A raise ALWAYS beats a concurrent clear: this is the
// spec s1 no-loss rule at the contended cycle, and it is expressed here (in
// the pending/payload next-state) rather than by statement order.
wire clr_cause = (rd_cause_ack & (gen == snap_gen)) | wr_cause;

// next-state helpers so every register has exactly one assignment
wire [15:0] dec_cnt      = (raise_armed && raise_cnt != 16'd0) ? raise_cnt - 16'd1
                                                              : raise_cnt;
wire [15:0] fcount_inc   = frame_tick ? fcount + 16'd1 : fcount;
wire [15:0] frame_ctr_nx = frame_tick ? (((frame_div == 16'd0) | frame_hit) ? 16'd0
                                                                           : frame_ctr + 16'd1)
                                      : frame_ctr;

// read mux: combinational, total -- every offset of the 2MB answers
always @(*) begin
	if (rsel) begin
		case (lw_raddr[4:2])
			3'd0: lw_rdata = cause_word;
			3'd1: lw_rdata = {raise_armed, 15'd0, raise_cnt};
			3'd2: lw_rdata = gen;
			3'd3: lw_rdata = tstamp;
			3'd4: lw_rdata = cycles;
			3'd5: lw_rdata = {fcount, frame_div};
			3'd6: lw_rdata = {29'd0, storm_auto, storm_wedge, ack_paced};
			3'd7: lw_rdata = 32'h4D444231;              // "MDB1"
		endcase
	end
	else lw_rdata = 32'hDEADBEEF;                       // H-1 default data
end

always @(posedge clk) begin
	// free-running observables and both CDC chains: never reset
	cycles <= cycles + 32'd1;
	reset_0 <= reset;
	reset_1 <= reset_0;
	vs0    <= vsync;
	vs1    <= vs0;
	vs2    <= vs1;

	// GEN is monotonic across core reset (OSD actions pulse it); `fire' is
	// already reset-gated, so it simply stops counting while reset is held.
	gen <= gen + {31'd0, fire};

	// TSTAMP: latched at each assert, and re-based at reset so the host's
	// (CYCLES - TSTAMP) age is "time since reset" instead of garbage.
	if (fire | reset_s) tstamp <= cycles;

	// bus-side snapshot: reset-independent, like the rest of the read path
	if (rd_cause_fetch) snap_gen <= gen;

	if (reset_s) begin
		pending      <= 1'b0;
		payload      <= 16'd0;
		raise_armed  <= 1'b0;
		raise_cnt    <= 16'd0;
		raise_payload<= 16'd0;
		fcount       <= 16'd0;
		frame_div    <= 16'd0;
		frame_ctr    <= 16'd0;
		ack_paced    <= 1'b0;
		storm_wedge  <= 1'b0;
		storm_auto   <= 1'b0;
		storm_ctr    <= 32'd0;
		man_deferred <= 1'b0;
		frm_deferred <= 1'b0;
		stm_deferred <= 1'b0;
	end
	else begin
		// ---- cause word: raise wins the tie, structurally --------------
		pending <= fire | (pending & ~clr_cause);
		payload <= fire      ? fire_payload :
		           clr_cause ? 16'd0        : payload;

		// ---- deferrals: one deep PER SOURCE, cleared only when serviced
		man_deferred <= want_manual & ~svc_manual;
		frm_deferred <= want_frame  & ~svc_frame;
		stm_deferred <= want_storm  & ~svc_storm;

		// ---- manual raise: a RAISE write in the fire cycle wins --------
		raise_armed <= wr_raise | (raise_armed & ~svc_manual);
		if (wr_raise) begin
			raise_cnt[7:0]      <= lw_be[2] ? lw_wdata[23:16] : dec_cnt[7:0];
			raise_cnt[15:8]     <= lw_be[3] ? lw_wdata[31:24] : dec_cnt[15:8];
			if (lw_be[0]) raise_payload[7:0]  <= lw_wdata[7:0];
			if (lw_be[1]) raise_payload[15:8] <= lw_wdata[15:8];
		end
		else raise_cnt <= dec_cnt;

		// ---- frame trigger: a FRAMES write in the tick cycle wins ------
		if (wr_frames) begin
			fcount[7:0]      <= lw_be[2] ? lw_wdata[23:16] : fcount_inc[7:0];
			fcount[15:8]     <= lw_be[3] ? lw_wdata[31:24] : fcount_inc[15:8];
			if (lw_be[0]) frame_div[7:0]  <= lw_wdata[7:0];
			if (lw_be[1]) frame_div[15:8] <= lw_wdata[15:8];
		end
		else fcount <= fcount_inc;
		frame_ctr <= wr_frames ? 16'd0 : frame_ctr_nx;

		// ---- storm divider --------------------------------------------
		if (storm_auto) storm_ctr <= (storm_ctr == 32'd0) ? (STORM_DIV - 32'd1)
		                                                  : (storm_ctr - 32'd1);
		else            storm_ctr <= 32'd0;

		// ---- control ---------------------------------------------------
		if (wr_ctrl && lw_be[0]) begin
			ack_paced   <= lw_wdata[0];
			storm_wedge <= lw_wdata[1];
			storm_auto  <= lw_wdata[2];
		end
	end
end

// LEVEL_HIGH: assert while cause != 0 (plus the deliberate GO-4 wedge).
// Low at reset and from configuration (all state initialized to 0).
assign doorbell = pending | storm_wedge;

endmodule
