//============================================================================
//  mister_cd_ring.v  --  CD-over-AXI ring consumer (Wave-P milestone 1)
//
//  Replaces the legacy SPI sector ingest of the PCE-CD path: the ARM
//  publishes complete legacy download images ("records") into a DDR slot
//  ring at aperture 0x1F00_0000 (phys 0x3F00_0000) and delivers them with a
//  single LW HEAD write; this module burst-reads each record through the
//  sys-side DDR injector and replays it -- byte-identical to what hps_io
//  delivers today -- into the core's existing CD deserializer via the
//  cdr_* stream.  The core's credit event (CD_DATA_END, the legacy mailbox
//  16'h0002) arrives as a toggle and raises the BLK doorbell on f2h_irq[8].
//  Everything downstream of the deserializer input mux is untouched.
//
//  Register block: LW sub-window 0x1100..0x113F (64 B), clk_100m, on the
//  hps_lw_bridge register bus, following the pilot MDB block's every
//  discipline (see sys/mister_doorbell.v):
//   * combinational TOTAL read mux -- every offset of the 2 MB window
//     answers; unclaimed offsets return 0xDEADBEEF (H-1: decoded-but-unused
//     is safe, unanswered is a power-cycle-only hang).
//   * read-to-clear commits ONLY on the accepted word-exact R beat
//     (lw_rd_ack & lw_rd_word); sub-word reads and burst sweeps are
//     non-destructive.
//   * zero-iff-idle cause word; the BLK tag is gated by pending, NEVER
//     hardwired; a raise beats a concurrent clear (snap_gen idiom).
//   * core reset clears doorbell/mode state ONLY; GEN and CYCLES are
//     free-running and never reset; TSTAMPs are re-based at reset.
//
//  Map (byte offsets in the 2 MB LW window; CONF_STR declares
//  "IRQ:BLK=1:1100,AXI:1100:40:LW,AXI:1F000000:20000:DDR"):
//   0x1100  CAUSE   R : {12'h0, tag[3:0], payload[15:0]}, zero iff idle.
//                       tag = one-hot BLK (bit 16).  payload = 0x8105, the
//                       honest SD-request word: valid | count 1 | blksz
//                       2^11 | slot 1 ("CD ingest stream") | op read.
//                       Read-to-clear (whole word, BLK = value kind).
//                   W : force-clear (a concurrent raise still wins).
//   0x1104  RING_BASE R : 0x1F00_0000 -- aperture offset of the ring
//                       (gateware constant; host cross-checks the AXI token).
//   0x1108  RING_CFG  R : {8'h0, ver=8'd1, stride_log2=8'd12, slots_log2=8'd4}
//   0x110C  HEAD    RW: ARM-written free-running producer index [15:0].
//                       THE WRITE IS THE DELIVERY SIGNAL -- no second
//                       doorbell and no polling exist in this direction.
//                       Latches TSTAMP_HEAD.
//   0x1110  TAIL    R : core-written free-running consumer index [15:0];
//                       advances when a record is fully replayed (or
//                       skipped on a counted error).
//   0x1114  CTRL    RW: [0] RING_EN (reset default 0 = legacy ingest);
//                       [1] SUM_CLR  (W1: clears SUM and ERRS);
//                       [8] TEST_CREDIT (W1: raise one credit as if
//                           CD_DATA_END fired -- bring-up loopback).
//   0x1118  STATUS  R : [0] ring enable as seen by the DDR-side engine,
//                       [1] credit pending, [2] reader busy, [3] replayer
//                       busy, [7:4] reader FSM state, [15:8] beat-FIFO
//                       fill, [31:16] records retired (== TAIL low 16).
//   0x111C  REQ_LBA RW: ARM seeds at READ6 grant; fabric increments by 1
//                       per data-class record retired.  Data-class is
//                       index == 2 AND byte_len == 2050 (OPEN-CDR-12: the
//                       design section 2 rule, already normative host-side)
//                       -- an index-2 record of any other length (status
//                       12 / dirinfo 6 shapes ride index 2 too) replays
//                       but does NOT step the request pair.  The index
//                       test is on the FULL header index byte, the same
//                       eight bits the host's cd_record_is_data_class()
//                       compares; the 6-bit cdr_index the replay path
//                       carries is a routing width, not the rule.
//   0x1120  REQ_CNT RW: ARM seeds; fabric decrements per data record
//                       retired.  Together the pair makes the credit
//                       self-describing and turns a lost-credit stall into
//                       a detectable divergence.
//   0x1124  GEN     R : free-running credit-raise counter, never reset.
//   0x1128  TSTAMP_REQ  R : CYCLES latched at credit assert.
//   0x112C  TSTAMP_HEAD R : CYCLES latched at last HEAD write.
//                       (TSTAMP_HEAD - TSTAMP_REQ) = hardware-timestamped
//                       request-to-delivery latency (measurement M-2).
//   0x1130  CYCLES  R : free-running clk_100m cycle counter (10 ns).
//   0x1134  SUM     R : additive 32-bit byte-sum over every record byte
//                       replayed into the deserializer since SUM_CLR --
//                       the on-device correctness oracle (M-3).
//   0x1138  ERRS    R : saturating 8-bit counters
//                       {hdr_timeout, len_bad, magic_bad, seq_mismatch}.
//   0x113C  ID      R : 32'h4344_5231 "CDR1" (provenance readback; the
//                       hwpass --core-decodes-this attestation target).
//   0x1140  DIAG    R : {16'h0, wd_fires[7:0], 1'b0, pstate[2:0],
//                       estate[3:0]} -- the M-series observability word
//                       (CDR-H1 lesson: the last anomaly was diagnosed
//                       blind; the next one must be readable from the ARM).
//                       estate/pstate are the reader/replayer FSM states via
//                       the same coherent B->A snapshot STATUS rides;
//                       wd_fires counts E_DRAIN starvation-watchdog fires
//                       ONLY (err_tmo aggregates all three timeout paths,
//                       so a drain wedge was not distinguishable from a
//                       dropped beat).  Saturating; cleared by SUM_CLR.
//                       NOTE: sits one word past the declared AXI:1100:40
//                       token window -- deliberately, so the deployed
//                       host's token cross-check stays green.  Unclaimed
//                       offsets answer under H-1 with an unspecified value,
//                       so claiming 0x1140 breaks no reader; the token
//                       widens to :44 at the next negotiated CONF_STR rev
//                       together with the host lexer table.
//
//  Ring geometry (fixed, mirrored in RING_CFG):
//    aperture 0x1F00_0000: 4 KiB descriptor page (ARM-written mirror --
//    the fabric NEVER reads it; the authoritative pointers are the LW
//    registers), then 16 slots x 4 KiB.  Record format per slot:
//      +0x00 {seq[15:0], magic[15:0]}   magic = 0xCD5A, seq = publish index
//      +0x04 {byte_len[15:0], rsvd[7:0], index[7:0]}
//      +0x08 the verbatim legacy download image (2-byte {DM,len} core
//            header + payload; 2050/2354/100/12/6 bytes)
//    A torn or stale slot is DETECTED, not consumed: the reader re-reads
//    the header up to 8 times, then counts the fault in ERRS, skips the
//    record and advances TAIL -- never silent corruption, never a hang.
//
//  Clock domains (the study's three-domain shape):
//   * clk       (clk_100m == h2f_user0_clk): registers + doorbell.
//   * clk_ddr   (ram_clk == the emu's clk_ram driving sysmem ram1): DDR
//     burst reader, record replayer, and the cdr_* replay stream.
//   * clk_sys lives on the emu side of the cdr_* stream (cdr_emu_tap
//     below crosses into it through a gray-pointer dual-clock FIFO).
//  Multi-bit values NEVER cross through raw synchronizers: HEAD crosses
//  clk -> clk_ddr and {TAIL, SUM, ERRS, status} cross back through
//  toggle-handshake capture channels (the value is registered and stable
//  while the handshake transits).  Single-bit events (credit, SUM_CLR,
//  retire) cross as toggles through attributed 2-FF synchronizers.
//
//  Replay pacing is open-loop and deterministic: one 16-bit word per
//  16 clk_ddr cycles (= 8 clk_sys; clk_ram is exactly 2x clk_sys from the
//  same PLL), safely above the deserializer FSM's ~5 clk_sys word
//  consumption.  No feedback from the FSM is needed and none is tapped.
//============================================================================

module mister_cd_ring #(
	// aperture offset of the ring window (RING_BASE register value)
	parameter [31:0] RING_APERTURE = 32'h1F00_0000,
	// physical DDR3 byte address of the ring (aperture + 0x2000_0000)
	parameter [31:0] RING_PHYS     = 32'h3F00_0000,
	// pacing/gap constants in clk_ddr cycles (shrinkable in TB)
	parameter [15:0] PACE_CYCLES   = 16'd16,
	parameter [15:0] GAP_INDEX     = 16'd8,
	parameter [15:0] GAP_START     = 16'd64,
	parameter [15:0] GAP_END       = 16'd256,
	parameter [15:0] HDR_RETRIES   = 16'd8,
	parameter [15:0] BEAT_TIMEOUT  = 16'hFFFF
)
(
	input             clk,          // clk_100m == h2f_user0_clk
	input             reset,        // async (sysmem reset_out); mode/doorbell state only

	// LW register bus (from hps_lw_bridge), clk domain
	input      [20:0] lw_raddr,
	input             lw_ren,       // fetch: NO side effects
	input             lw_rd_ack,    // accepted R beat: read-to-clear commits
	input             lw_rd_word,   // this read is single-beat, 32-bit, aligned
	output reg [31:0] lw_rdata,     // combinational, answers EVERY offset
	input      [20:0] lw_waddr,
	input             lw_write,     // accepted W beat
	input      [31:0] lw_wdata,
	input       [3:0] lw_be,

	output            doorbell,     // level, LEVEL_HIGH -> f2h_irq[8]

	// DDR read master toward mister_ddr_injector, clk_ddr domain
	input             clk_ddr,      // == ram_clk (emu clk_ram)
	output     [28:0] ddr_address,  // 64-bit-word address (byte addr >> 3)
	output      [7:0] ddr_burstcnt,
	output            ddr_read,     // held until !ddr_waitrequest
	input      [63:0] ddr_readdata,
	input             ddr_readdatavalid,
	input             ddr_waitrequest,

	// replay stream toward the emu (clk_ddr domain; emu re-times to clk_sys)
	output reg [15:0] cdr_dout,
	output reg        cdr_strobe,   // 1-cycle pulse per 16-bit word
	output reg  [5:0] cdr_index,    // legacy io index: 2 data / 3 cdda / 4 subcode
	output reg        cdr_download, // frames one record, like ioctl_download
	output            cdr_enable,   // ring_en as seen in clk_ddr

	input             cdr_credit_toggle  // async toggle from emu (clk_sys)
);

// Power-up values for the port-declared output regs (matches silicon
// power-up; also keeps the emu-side async FIFO's write pointer from
// sampling X on the first clock edge in simulation).
initial begin
	cdr_dout     = 16'd0;
	cdr_strobe   = 1'b0;
	cdr_index    = 6'd0;
	cdr_download = 1'b0;
end

localparam [15:0] BLOCK_SEL   = 16'h0044;   // byte 0x1100 >> 6: claims 0x1100..0x113F
localparam [15:0] REC_MAGIC   = 16'hCD5A;
localparam [15:0] MAX_LEN     = 16'd2354;
localparam [15:0] DATA_LEN    = 16'd2050;   // the cooked-sector image: 2-byte
                                            // {DM,len} core header + 2048
localparam [15:0] BLK_PAYLOAD = 16'h8105;   // valid|count 1|blksz 2^11|slot 1|op read

// ring window in 64-bit-beat coordinates
localparam [28:0] RING_BEAT   = RING_PHYS[31:3];

//////////////////////////////////////////////////////////////////////////
//  clk (clk_100m) domain: register file + doorbell
//////////////////////////////////////////////////////////////////////////

// register state
reg        pending     = 1'b0;
reg [15:0] payload     = 16'd0;
reg [31:0] gen         = 32'd0;   // free-running, never reset
reg [31:0] snap_gen    = 32'd0;   // bus-side, reset-independent
reg [31:0] cycles      = 32'd0;   // free-running, never reset
reg [31:0] tstamp_req  = 32'd0;
reg [31:0] tstamp_head = 32'd0;
reg        ring_en     = 1'b0;    // reset default 0 = legacy ingest
reg [15:0] head        = 16'd0;   // NOT cleared by reset: free-running pair
                                  // with TAIL, so a mid-session core reset
                                  // leaves head==tail (idle stays idle)
reg [31:0] req_lba     = 32'd0;
reg [31:0] req_cnt     = 32'd0;
reg        sum_clr_t   = 1'b0;    // toggle event toward clk_ddr

// reset CDC (2-FF): reset_out is combinational over async terms
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg reset_0 = 1'b1;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg reset_1 = 1'b1;
wire reset_s = reset_1;

// credit toggle CDC (2-FF) + edge detect; cr2 is the resolved-sample delay
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg cr0 = 1'b0;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg cr1 = 1'b0;
reg cr2 = 1'b0;
wire credit_edge = cr1 ^ cr2;

// data-record-retired toggle CDC (from clk_ddr)
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg rt0 = 1'b0;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg rt1 = 1'b0;
reg rt2 = 1'b0;
wire retired_edge = rt1 ^ rt2;

// decode
wire rsel = (lw_raddr[20:6] == BLOCK_SEL[14:0]);
wire wsel = (lw_waddr[20:6] == BLOCK_SEL[14:0]);
// DIAG: the single word at 0x1140, read-only, one word past the block
// (see the map note: outside the declared AXI token until the next rev)
wire rsel_diag = (lw_raddr[20:2] == 19'h00450);
wire cause_off = (lw_raddr[5:2] == 4'd0);
wire rd_cause_fetch = lw_ren    & rsel & cause_off & lw_rd_word;
wire rd_cause_ack   = lw_rd_ack & rsel & cause_off & lw_rd_word;
wire wr_cause   = lw_write & wsel & (lw_waddr[5:2] == 4'd0);
wire wr_head    = lw_write & wsel & (lw_waddr[5:2] == 4'd3);
wire wr_ctrl    = lw_write & wsel & (lw_waddr[5:2] == 4'd5);
wire wr_req_lba = lw_write & wsel & (lw_waddr[5:2] == 4'd7);
wire wr_req_cnt = lw_write & wsel & (lw_waddr[5:2] == 4'd8);

// cause word: ZERO IFF IDLE.  Tag is combinational, gated by pending.
wire [31:0] cause_word = pending ? {12'd0, 4'b0001, payload} : 32'd0;

// raise sources: the core's credit event (ring mode only -- the emu side
// additionally gates the toggle by its own synchronized enable, so this is
// belt-and-braces) and the TEST_CREDIT loopback.
wire test_fire = wr_ctrl & lw_be[1] & lw_wdata[8];
wire fire      = ~reset_s & ((credit_edge & ring_en) | test_fire);

// a raise ALWAYS beats a concurrent clear (spec s1 no-loss at the
// contended cycle), expressed in the next-state logic, not statement order
wire clr_cause = (rd_cause_ack & (gen == snap_gen)) | wr_cause;

// B->A capture channel (tail/sum/errs/status/diag from clk_ddr), declared below
wire [105:0] snap_ddr;
reg  [105:0] snap_a   = 106'd0;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg snd0 = 1'b0;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg snd1 = 1'b0;
reg snd2 = 1'b0;
reg snap_ack = 1'b0;                 // returned toggle (clk domain register)

wire [15:0] tail_a   = snap_a[15:0];
wire [31:0] sum_a    = snap_a[47:16];
wire [31:0] errs_a   = snap_a[79:48];
wire  [7:0] fill_a   = snap_a[87:80];
wire  [3:0] pstate_a = snap_a[91:88];   // reader estate (STATUS[7:4] name kept)
wire        rpbusy_a = snap_a[92];
wire        rdbusy_a = snap_a[93];
wire        enrr_a   = snap_a[94];
wire  [2:0] rpst_a   = snap_a[97:95];   // replayer pstate (DIAG)
wire  [7:0] wdf_a    = snap_a[105:98];  // E_DRAIN watchdog fire count (DIAG)

// read mux: combinational, TOTAL -- every offset of the 2 MB answers
always @(*) begin
	if (rsel) begin
		case (lw_raddr[5:2])
			4'd0 : lw_rdata = cause_word;
			4'd1 : lw_rdata = RING_APERTURE;
			4'd2 : lw_rdata = {8'h00, 8'd1, 8'd12, 8'd4};
			4'd3 : lw_rdata = {16'd0, head};
			4'd4 : lw_rdata = {16'd0, tail_a};
			4'd5 : lw_rdata = {31'd0, ring_en};
			4'd6 : lw_rdata = {tail_a, fill_a, pstate_a, rpbusy_a, rdbusy_a, pending, enrr_a};
			4'd7 : lw_rdata = req_lba;
			4'd8 : lw_rdata = req_cnt;
			4'd9 : lw_rdata = gen;
			4'd10: lw_rdata = tstamp_req;
			4'd11: lw_rdata = tstamp_head;
			4'd12: lw_rdata = cycles;
			4'd13: lw_rdata = sum_a;
			4'd14: lw_rdata = errs_a;
			4'd15: lw_rdata = 32'h43445231;               // "CDR1"
		endcase
	end
	else if (rsel_diag) lw_rdata = {16'd0, wdf_a, 1'b0, rpst_a, pstate_a};
	else lw_rdata = 32'hDEADBEEF;                        // H-1 default data
end

always @(posedge clk) begin
	// free-running observables and every CDC chain: never reset
	cycles  <= cycles + 32'd1;
	reset_0 <= reset;
	reset_1 <= reset_0;
	cr0 <= cdr_credit_toggle;
	cr1 <= cr0;
	cr2 <= cr1;
	rt0 <= rt_t;
	rt1 <= rt0;
	rt2 <= rt1;

	// B->A snapshot channel: latch on toggle edge, echo the toggle as ack
	snd0 <= snd_t;
	snd1 <= snd0;
	snd2 <= snd1;
	if (snd1 ^ snd2) begin
		snap_a   <= snap_ddr;
		snap_ack <= snd1;
	end

	// GEN is monotonic across core reset; `fire' is already reset-gated
	gen <= gen + {31'd0, fire};

	// TSTAMPs: latched at their events, re-based at reset so host-side
	// deltas read "time since reset" instead of garbage
	if (fire | reset_s)    tstamp_req  <= cycles;
	if (wr_head | reset_s) tstamp_head <= cycles;

	// bus-side snapshot: reset-independent, like the rest of the read path
	if (rd_cause_fetch) snap_gen <= gen;

	// HEAD: ARM-owned, free-running, NOT cleared by reset (see decl)
	if (wr_head) begin
		if (lw_be[0]) head[7:0]  <= lw_wdata[7:0];
		if (lw_be[1]) head[15:8] <= lw_wdata[15:8];
	end

	if (reset_s) begin
		pending  <= 1'b0;
		payload  <= 16'd0;
		ring_en  <= 1'b0;   // core reset drops ring mode: legacy fallback
		req_lba  <= 32'd0;
		req_cnt  <= 32'd0;
	end
	else begin
		// ---- cause word: raise wins the tie, structurally --------------
		pending <= fire | (pending & ~clr_cause);
		payload <= fire      ? BLK_PAYLOAD :
		           clr_cause ? 16'd0       : payload;

		// ---- CTRL ------------------------------------------------------
		if (wr_ctrl & lw_be[0]) begin
			ring_en <= lw_wdata[0];
			if (lw_wdata[1]) sum_clr_t <= ~sum_clr_t;    // W1: SUM/ERRS clear
		end

		// ---- REQ_LBA/REQ_CNT: ARM write wins over a fabric step --------
		if (wr_req_lba) begin
			if (lw_be[0]) req_lba[7:0]   <= lw_wdata[7:0];
			if (lw_be[1]) req_lba[15:8]  <= lw_wdata[15:8];
			if (lw_be[2]) req_lba[23:16] <= lw_wdata[23:16];
			if (lw_be[3]) req_lba[31:24] <= lw_wdata[31:24];
		end
		else if (retired_edge) req_lba <= req_lba + 32'd1;

		if (wr_req_cnt) begin
			if (lw_be[0]) req_cnt[7:0]   <= lw_wdata[7:0];
			if (lw_be[1]) req_cnt[15:8]  <= lw_wdata[15:8];
			if (lw_be[2]) req_cnt[23:16] <= lw_wdata[23:16];
			if (lw_be[3]) req_cnt[31:24] <= lw_wdata[31:24];
		end
		// CLAMPED at zero. Unclamped, the first retire past the ARM's seed
		// wrapped req_cnt to 0xFFFFFFFF and the host's tick-heal fallback --
		// which dispatches whenever REQ_CNT != 0 -- then fired on every quiet
		// poll slice forever, injecting sectors nobody requested into the CD
		// path. A credit counter that has run out reads as run out.
		else if (retired_edge && req_cnt != 32'd0) req_cnt <= req_cnt - 32'd1;
	end
end

// LEVEL_HIGH: assert while cause != 0.  Low at reset and from configuration.
assign doorbell = pending;

// A->B head channel: continuous ping-pong; head is stable while the
// handshake transits (single writer, writes milliseconds apart)
reg        hgo_t   = 1'b0;
reg [15:0] head_pp = 16'd0;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg hak0 = 1'b0;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg hak1 = 1'b0;
always @(posedge clk) begin
	hak0 <= hgo_ack;
	hak1 <= hak0;
	if (hgo_t == hak1) begin        // channel idle: send a fresh sample
		head_pp <= head;
		hgo_t   <= ~hgo_t;
	end
end

//////////////////////////////////////////////////////////////////////////
//  clk_ddr (ram_clk) domain: burst reader + replayer
//////////////////////////////////////////////////////////////////////////

// head capture (A->B)
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg hgo0 = 1'b0;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg hgo1 = 1'b0;
reg        hgo2    = 1'b0;
reg        hgo_ack = 1'b0;
reg [15:0] head_r  = 16'd0;

// ring_en into clk_ddr (single bit, 2-FF)
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg en0 = 1'b0;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg en1 = 1'b0;
wire en_rr = en1;
assign cdr_enable = en_rr;

// SUM_CLR toggle into clk_ddr
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg sc0 = 1'b0;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg sc1 = 1'b0;
reg sc2 = 1'b0;
wire sumclr_edge = sc1 ^ sc2;

// reader FSM
localparam [3:0] E_IDLE    = 4'd0;
localparam [3:0] E_HDR_CMD = 4'd1;
localparam [3:0] E_HDR_WT  = 4'd2;
localparam [3:0] E_CHECK   = 4'd3;
localparam [3:0] E_DATA    = 4'd4;
localparam [3:0] E_DRAIN   = 4'd5;
localparam [3:0] E_RETIRE  = 4'd6;
localparam [3:0] E_SKIP    = 4'd7;

reg  [3:0] estate    = E_IDLE;
reg [15:0] tail      = 16'd0;   // free-running consumer index
reg [63:0] hdr       = 64'd0;
reg        rec_is_data = 1'b0;  // OPEN-CDR-12: latched at E_CHECK-good
reg [15:0] retry     = 16'd0;
reg  [8:0] beats_left= 9'd0;
reg [28:0] beat_addr = 29'd0;
reg  [8:0] exp_beats = 9'd0;    // issued, not yet arrived
reg [15:0] tmo       = 16'd0;
reg        rt_t      = 1'b0;    // data-record-retired toggle -> clk

// header fields
wire [15:0] hdr_magic = hdr[15:0];
wire [15:0] hdr_seq   = hdr[31:16];
wire  [7:0] hdr_index = hdr[39:32];
wire [15:0] hdr_len   = hdr[63:48];

// command register (held until accepted)
reg        cmd_valid = 1'b0;
reg [28:0] cmd_addr  = 29'd0;
reg  [7:0] cmd_cnt   = 8'd0;
assign ddr_address  = cmd_addr;
assign ddr_burstcnt = cmd_cnt;
assign ddr_read     = cmd_valid;
wire cmd_accept = cmd_valid & ~ddr_waitrequest;

// slot base beat address: base + 0x1000 bytes (descriptor page) + slot*0x1000
wire  [4:0] slot_plus1 = 5'd1 + {1'b0, tail[3:0]};
wire [28:0] slot_beat  = RING_BEAT + {15'd0, slot_plus1, 9'd0};

// beat FIFO (single clock): DDR beats toward the replayer
reg         bf_clr = 1'b0;
reg         bf_wr  = 1'b0;
reg  [63:0] bf_wdata = 64'd0;
wire        bf_rd;
wire [63:0] bf_q;
wire  [6:0] bf_count;
wire        bf_empty;

cdr_sync_fifo #(.DW(64), .AW(6)) beat_fifo
(
	.clk(clk_ddr),
	.clr(bf_clr),
	.wr(bf_wr),
	.wdata(bf_wdata),
	.rd(bf_rd),
	.q(bf_q),
	.count(bf_count),
	.empty(bf_empty)
);

// replayer handshake
reg        rp_start = 1'b0;   // pulse: begin replaying words_total words
reg        rp_abort = 1'b0;   // pulse: kill any replay in progress
reg [11:0] rp_words = 12'd0;  // 16-bit words in the record image
reg  [5:0] rp_index = 6'd0;
wire       rp_busy;
wire       rp_done;           // pulse: record fully replayed
wire       rp_starved;        // replayer wants a word the FIFO will never hold
                              // (driven with the replayer, below): E_DRAIN's
                              // watchdog condition

// error counters (saturating) + byte sum
reg  [7:0] err_seq   = 8'd0;
reg  [7:0] err_magic = 8'd0;
reg  [7:0] err_len   = 8'd0;
reg  [7:0] err_tmo   = 8'd0;
reg  [7:0] wd_fires  = 8'd0;    // E_DRAIN starvation-watchdog fires ONLY (DIAG)
reg [31:0] sum       = 32'd0;

// B->A snapshot channel source side
reg         snd_t    = 1'b0;
reg [105:0] snap_reg = 106'd0;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg sak0 = 1'b0;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg sak1 = 1'b0;
assign snap_ddr = snap_reg;

wire [31:0] errs_w = {err_tmo, err_len, err_magic, err_seq};

always @(posedge clk_ddr) begin
	// CDC chains: free-running
	hgo0 <= hgo_t;
	hgo1 <= hgo0;
	hgo2 <= hgo1;
	if (hgo1 ^ hgo2) begin
		head_r  <= head_pp;
		hgo_ack <= hgo1;
	end
	en0 <= ring_en;
	en1 <= en0;
	sc0 <= sum_clr_t;
	sc1 <= sc0;
	sc2 <= sc1;

	// B->A snapshot: capture a fresh bundle whenever the channel is idle
	sak0 <= snap_ack;
	sak1 <= sak0;
	if (snd_t == sak1) begin
		snap_reg <= {wd_fires, pstate, en_rr, (estate != E_IDLE), rp_busy,
		             estate, {1'b0, bf_count}, errs_w, sum, tail};
		snd_t    <= ~snd_t;
	end

	// defaults
	bf_wr    <= 1'b0;
	bf_clr   <= 1'b0;
	rp_start <= 1'b0;
	rp_abort <= 1'b0;

	// SUM_CLR clears the oracle and the fault counters
	if (sumclr_edge) begin
		sum       <= 32'd0;
		err_seq   <= 8'd0;
		err_magic <= 8'd0;
		err_len   <= 8'd0;
		err_tmo   <= 8'd0;
		wd_fires  <= 8'd0;
	end
	else if (rp_sum_add) sum <= sum + {24'd0, rp_sum_bytes};

	// beat arrival: header beats are captured, data beats go to the FIFO;
	// stray beats (post-timeout stragglers) are dropped by exp_beats.
	//
	// The accounting is ONE unguarded expression on purpose. The earlier form
	// nested the whole update under `if (exp_beats != 0)`, so a post-timeout
	// straggler beat landing on the SAME cycle a burst was accepted swallowed
	// that burst's `+ cmd_cnt` as well as the decrement it was meant to
	// suppress. Those beats were then never counted, the FIFO ended short, and
	// the replayer parked with rp_done that never pulsed -- the E_DRAIN wedge.
	// Decrement and credit are independent terms; only the decrement is
	// conditional. The timeout paths below still force exp_beats to 0 by
	// assigning later in this same always block.
	exp_beats <= exp_beats
	           - ((ddr_readdatavalid && exp_beats != 9'd0) ? 9'd1 : 9'd0)
	           + (cmd_accept ? {1'd0, cmd_cnt} : 9'd0);

	if (ddr_readdatavalid) begin
		if (estate == E_HDR_WT) hdr <= ddr_readdata;
		else if (estate == E_DATA && exp_beats != 9'd0) begin
			bf_wr    <= 1'b1;
			bf_wdata <= ddr_readdata;
		end
	end

	if (cmd_accept) cmd_valid <= 1'b0;

	case (estate)
	E_IDLE: begin
		tmo   <= 16'd0;
		retry <= 16'd0;
		if (en_rr && (head_r != tail)) estate <= E_HDR_CMD;
	end

	E_HDR_CMD: begin
		// single-beat header read at the slot base
		if (!cmd_valid && exp_beats == 9'd0) begin
			cmd_valid <= 1'b1;
			cmd_addr  <= slot_beat;
			cmd_cnt   <= 8'd1;
			tmo       <= 16'd0;
			estate    <= E_HDR_WT;
		end
	end

	E_HDR_WT: begin
		if (ddr_readdatavalid) begin
			estate <= E_CHECK;
			tmo    <= 16'd0;
		end
		else if (!cmd_valid) begin
			tmo <= tmo + 16'd1;
			if (tmo == BEAT_TIMEOUT) begin
				if (err_tmo != 8'hFF) err_tmo <= err_tmo + 8'd1;
				// forget the lost beat so the engine can re-issue; a
				// straggler landing later is caught by header validation
				exp_beats <= 9'd0;
				estate    <= E_SKIP;
			end
		end
	end

	E_CHECK: begin
		if (hdr_magic != REC_MAGIC) begin
			if (retry != HDR_RETRIES) begin retry <= retry + 16'd1; estate <= E_HDR_CMD; end
			else begin
				if (err_magic != 8'hFF) err_magic <= err_magic + 8'd1;
				estate <= E_SKIP;
			end
		end
		else if (hdr_seq != tail) begin
			if (retry != HDR_RETRIES) begin retry <= retry + 16'd1; estate <= E_HDR_CMD; end
			else begin
				if (err_seq != 8'hFF) err_seq <= err_seq + 8'd1;
				estate <= E_SKIP;
			end
		end
		else if (hdr_len == 16'd0 || hdr_len > MAX_LEN || hdr_len[0]) begin
			if (err_len != 8'hFF) err_len <= err_len + 8'd1;
			estate <= E_SKIP;
		end
		else begin
			beats_left <= (({1'b0, hdr_len} + 10'd7) >> 3);
			beat_addr  <= slot_beat + 29'd1;
			rp_start   <= 1'b1;
			rp_words   <= hdr_len[12:1];
			rp_index   <= hdr_index[5:0];
			// OPEN-CDR-12: data-class is index 2 AND the cooked-sector
			// length, exactly the predicate the host applies before it
			// counts a sector against REQ_LBA/REQ_CNT.  Index-2 records
			// of other lengths (status/dirinfo ride index 2) replay
			// identically but retire without stepping the request pair.
			//
			// The index test is on the WHOLE header byte, not the six bits
			// the replay path uses.  hdr[39:32] is the host's uint8_t
			// io_index and cd_record_is_data_class() compares all eight of
			// them; comparing hdr_index[5:0] made 0x42/0x82/0xC2 data-class
			// to the fabric and not to the ARM, which is the two ends
			// disagreeing about what a served sector is -- the exact drift
			// OPEN-CDR-12 closes.  rp_index stays 6-bit: cdr_index is 6 bits
			// wide and the tap routes on it, so REPLAY is unchanged.
			rec_is_data <= (hdr_index == 8'd2) && (hdr_len == DATA_LEN);
			tmo        <= 16'd0;
			estate     <= E_DATA;
		end
	end

	E_DATA: begin
		// issue the next chunk when the FIFO can absorb it whole
		if (!cmd_valid && beats_left != 9'd0
		    && ({2'd0, bf_count} + exp_beats) <= 9'd32) begin
			cmd_valid  <= 1'b1;
			cmd_addr   <= beat_addr;
			cmd_cnt    <= (beats_left > 9'd32) ? 8'd32 : beats_left[7:0];
			beat_addr  <= beat_addr + ((beats_left > 9'd32) ? 29'd32 : {20'd0, beats_left});
			beats_left <= (beats_left > 9'd32) ? (beats_left - 9'd32) : 9'd0;
			tmo        <= 16'd0;
		end
		else if (ddr_readdatavalid | cmd_accept) tmo <= 16'd0;
		else if (exp_beats != 9'd0) begin
			tmo <= tmo + 16'd1;
			if (tmo == BEAT_TIMEOUT) begin
				if (err_tmo != 8'hFF) err_tmo <= err_tmo + 8'd1;
				// forget lost beats (see E_HDR_WT note); stragglers are
				// dropped outside E_DATA and validated in E_HDR_WT
				exp_beats <= 9'd0;
				rp_abort  <= 1'b1;
				bf_clr    <= 1'b1;
				estate    <= E_SKIP;
			end
		end
		if (beats_left == 9'd0 && exp_beats == 9'd0 && !cmd_valid
		    && !ddr_readdatavalid) begin
			tmo    <= 16'd0;   // arm E_DRAIN's own bound
			estate <= E_DRAIN;
		end
	end

	E_DRAIN: begin
		// BOUNDED. This was the module's only unbounded wait: if the beat
		// FIFO ever ended short the replayer never pulsed rp_done and the
		// ring stopped forever with every error counter reading zero -- a
		// silent hang, which the header contract forbids.
		//
		// The bound is on STARVATION, not on elapsed time. A healthy drain
		// legitimately spends the whole PACED replay here (PACE_CYCLES per
		// word, thousands of cycles for a 2050-byte record), so a flat timer
		// would fire on every good record. By E_DRAIN no beats remain
		// outstanding -- E_DATA leaves only when beats_left and exp_beats are
		// both zero -- so a replayer parked in P_WORDS with nothing unpacked
		// and an empty FIFO is waiting on words that can never arrive. That,
		// and only that, is counted; any progress rearms the counter. The
		// exit is the one every other fault takes: abort the replayer, clear
		// the FIFO, skip the record, keep the ring moving.
		if (rp_done) estate <= E_RETIRE;
		else if (!rp_starved) tmo <= 16'd0;
		else begin
			tmo <= tmo + 16'd1;
			if (tmo == BEAT_TIMEOUT) begin
				if (err_tmo != 8'hFF) err_tmo <= err_tmo + 8'd1;
				// DIAG: the drain watchdog gets its OWN count -- err_tmo
				// aggregates all three timeout paths and left CDR-H1's
				// investigation unable to tell a drain wedge from a
				// dropped beat without a simulator
				if (wd_fires != 8'hFF) wd_fires <= wd_fires + 8'd1;
				rp_abort <= 1'b1;
				bf_clr   <= 1'b1;
				estate   <= E_SKIP;
			end
		end
	end

	E_RETIRE: begin
		tail <= tail + 16'd1;
		if (rec_is_data) rt_t <= ~rt_t;        // data-class record retired
		estate <= E_IDLE;
	end

	E_SKIP: begin
		// counted fault: skip the record, never wedge the ring
		tail   <= tail + 16'd1;
		bf_clr <= 1'b1;
		estate <= E_IDLE;
	end

	default: estate <= E_IDLE;
	endcase
end

//////////////////////////////////////////////////////////////////////////
//  replayer: paced word playback of the record image (clk_ddr)
//////////////////////////////////////////////////////////////////////////

localparam [2:0] P_IDLE  = 3'd0;
localparam [2:0] P_SETIX = 3'd1;
localparam [2:0] P_SGAP  = 3'd2;
localparam [2:0] P_WORDS = 3'd3;
localparam [2:0] P_EGAP  = 3'd4;

reg  [2:0] pstate     = P_IDLE;
reg [15:0] gapcnt     = 16'd0;
reg [15:0] pace       = 16'd0;
reg [11:0] words_left = 12'd0;
reg [63:0] cur        = 64'd0;
reg  [1:0] phase      = 2'd0;
reg        have       = 1'b0;
reg        rp_done_r  = 1'b0;
reg        rp_sum_add = 1'b0;
reg  [8:0] rp_sum_bytes = 9'd0;

assign rp_busy = (pstate != P_IDLE);
assign rp_done = rp_done_r;
// pop a beat into the unpack register whenever it is empty
assign bf_rd = (pstate == P_WORDS) && !have && !bf_empty;
// ...and the same want with an EMPTY fifo is starvation. Meaningful only in
// E_DRAIN, where no beats are outstanding and therefore none are coming.
assign rp_starved = (pstate == P_WORDS) && !have && bf_empty;

wire [15:0] cur_word = (phase == 2'd0) ? cur[15:0]  :
                       (phase == 2'd1) ? cur[31:16] :
                       (phase == 2'd2) ? cur[47:32] : cur[63:48];

always @(posedge clk_ddr) begin
	rp_done_r  <= 1'b0;
	rp_sum_add <= 1'b0;

	if (rp_abort) begin
		pstate       <= P_IDLE;
		cdr_download <= 1'b0;
		cdr_strobe   <= 1'b0;
		have         <= 1'b0;
	end
	else begin
		cdr_strobe <= 1'b0;

		case (pstate)
		P_IDLE: begin
			cdr_download <= 1'b0;
			have         <= 1'b0;
			if (rp_start) begin
				cdr_index  <= rp_index;
				words_left <= rp_words;
				gapcnt     <= GAP_INDEX;
				pstate     <= P_SETIX;
			end
		end

		// index settles before download asserts; download is high a full
		// GAP_START before the first word -- the emu-side 2-FF syncs see
		// each transition long before any FIFO word can pass it
		P_SETIX: begin
			gapcnt <= gapcnt - 16'd1;
			if (gapcnt == 16'd0) begin
				cdr_download <= 1'b1;
				gapcnt       <= GAP_START;
				pstate       <= P_SGAP;
			end
		end

		P_SGAP: begin
			gapcnt <= gapcnt - 16'd1;
			if (gapcnt == 16'd0) begin
				pace   <= PACE_CYCLES;
				pstate <= P_WORDS;
			end
		end

		P_WORDS: begin
			if (bf_rd) begin
				cur   <= bf_q;
				have  <= 1'b1;
				phase <= 2'd0;
			end
			if (pace != 16'd0) pace <= pace - 16'd1;
			else if (have) begin
				cdr_dout     <= cur_word;
				cdr_strobe   <= 1'b1;
				rp_sum_add   <= 1'b1;
				rp_sum_bytes <= {1'b0, cur_word[7:0]} + {1'b0, cur_word[15:8]};
				pace         <= PACE_CYCLES;
				words_left   <= words_left - 12'd1;
				if (phase == 2'd3) have <= 1'b0;
				else phase <= phase + 2'd1;
				if (words_left == 12'd1) begin
					gapcnt <= GAP_END;
					pstate <= P_EGAP;
				end
			end
		end

		// hold download through the emu FIFO drain + deserializer byte
		// writes (~5 clk_sys) with a wide margin, then frame-close
		P_EGAP: begin
			gapcnt <= gapcnt - 16'd1;
			if (gapcnt == 16'd0) begin
				cdr_download <= 1'b0;
				have         <= 1'b0;
				rp_done_r    <= 1'b1;
				pstate       <= P_IDLE;
			end
		end

		default: pstate <= P_IDLE;
		endcase
	end
end

endmodule


//============================================================================
//  cdr_sync_fifo -- single-clock FIFO (DDR beats toward the replayer).
//  Combinational read data (LUTRAM/MLAB class); `clr' empties it in one
//  cycle (pointer reset -- used on the counted-fault skip path).
//============================================================================

module cdr_sync_fifo #(parameter DW = 64, parameter AW = 6)
(
	input             clk,
	input             clr,
	input             wr,
	input  [DW-1:0]   wdata,
	input             rd,
	output [DW-1:0]   q,
	output [AW:0]     count,
	output            empty
);

reg [DW-1:0] mem [0:(1<<AW)-1];
reg [AW:0]   wptr = {AW+1{1'b0}};
reg [AW:0]   rptr = {AW+1{1'b0}};

assign count = wptr - rptr;
assign empty = (wptr == rptr);
assign q     = mem[rptr[AW-1:0]];

always @(posedge clk) begin
	if (clr) begin
		wptr <= {AW+1{1'b0}};
		rptr <= {AW+1{1'b0}};
	end
	else begin
		if (wr) begin
			mem[wptr[AW-1:0]] <= wdata;
			wptr <= wptr + {{AW{1'b0}}, 1'b1};
		end
		if (rd && (wptr != rptr)) rptr <= rptr + {{AW{1'b0}}, 1'b1};
	end
end

endmodule


//============================================================================
//  cdr_async_fifo -- dual-clock FIFO, gray-coded pointers, 2-FF pointer
//  synchronizers (attributed).  Carries the paced replay words from the
//  clk_ram stream domain into clk_sys on the emu side.  Sized so the
//  open-loop pacing can never fill it (one word per 8 clk_sys arrival
//  against a ~2 clk_sys drain).
//============================================================================

module cdr_async_fifo #(parameter DW = 16, parameter AW = 6)
(
	input             wclk,
	input             wr,
	input  [DW-1:0]   wdata,

	input             rclk,
	input             rd,
	output [DW-1:0]   q,
	output            rempty
);

reg [DW-1:0] mem [0:(1<<AW)-1];

reg  [AW:0] wbin = {AW+1{1'b0}}, wgray = {AW+1{1'b0}};
reg  [AW:0] rbin = {AW+1{1'b0}}, rgray = {AW+1{1'b0}};

(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg [AW:0] rgray_w0 = {AW+1{1'b0}};
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg [AW:0] rgray_w1 = {AW+1{1'b0}};
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg [AW:0] wgray_r0 = {AW+1{1'b0}};
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg [AW:0] wgray_r1 = {AW+1{1'b0}};

wire [AW:0] wbin_n  = wbin + {{AW{1'b0}}, wr & ~wfull};
wire [AW:0] wgray_n = (wbin_n >> 1) ^ wbin_n;
wire        wfull   = (wgray == {~rgray_w1[AW:AW-1], rgray_w1[AW-2:0]});

wire [AW:0] rbin_n  = rbin + {{AW{1'b0}}, rd & ~rempty};
wire [AW:0] rgray_n = (rbin_n >> 1) ^ rbin_n;
assign      rempty  = (rgray == wgray_r1);
assign      q       = mem[rbin[AW-1:0]];

always @(posedge wclk) begin
	if (wr & ~wfull) mem[wbin[AW-1:0]] <= wdata;
	wbin  <= wbin_n;
	wgray <= wgray_n;
	rgray_w0 <= rgray;
	rgray_w1 <= rgray_w0;
end

always @(posedge rclk) begin
	rbin  <= rbin_n;
	rgray <= rgray_n;
	wgray_r0 <= wgray;
	wgray_r1 <= wgray_r0;
end

endmodule


//============================================================================
//  cdr_emu_tap -- the emu-side splice (clk_sys), instantiated by
//  TurboGrafx16.sv.  Re-times the cdr_* replay stream into clk_sys through
//  cdr_async_fifo, synchronizes the framing/enable bits, and muxes the
//  five deserializer inputs between hps_io (legacy) and the ring replayer.
//
//  KNOB-OFF EQUIVALENCE (the GO-3 discipline, probed by
//  tb/cd_ring_tap_equiv_tb.v): while ring_en_sys is 0 the cdd_* outputs
//  are combinationally IDENTICAL to the legacy inputs -- the mux is pure
//  wiring and the constant select folds away.
//
//  The mux select changes ONLY at a download-idle boundary (no legacy
//  download active, no ring record in flight, word FIFO empty), so an
//  in-progress transfer is never torn.
//
//  cdr_index is quasi-static: the replayer holds it stable for GAP_INDEX +
//  GAP_START clk_ram cycles before the first word can arrive, so latching
//  it on the synchronized download edge is a settled sample, never a race.
//============================================================================

module cdr_emu_tap
(
	input             clk_sys,

	// ring replay stream (clk_ram domain, from mister_cd_ring via sys_top)
	input             clk_stream,      // == clk_ram
	input      [15:0] cdr_dout,
	input             cdr_strobe,
	input       [5:0] cdr_index,
	input             cdr_download,
	input             cdr_enable,

	// credit tap: CD_DATA_END edge (clk_sys) -> toggle toward the doorbell
	input             cd_dat_req,
	output            cdr_credit,

	// legacy ingest (clk_sys, from hps_io)
	input             ioctl_wr,
	input      [15:0] ioctl_dout,
	input             cd_data_download,
	input             cd_audio_download,
	input             cd_subcode_download,

	// muxed deserializer inputs (replace the five legacy signals)
	output            cdd_wr,
	output     [15:0] cdd_dout,
	output            cdd_data_dl,
	output            cdd_audio_dl,
	output            cdd_sub_dl,

	output            ring_en_sys
);

reg ring_en_r    = 1'b0;
reg cdr_credit_r = 1'b0;
reg cd_dat_req_d = 1'b0;
assign ring_en_sys = ring_en_r;
assign cdr_credit  = cdr_credit_r;

// word FIFO: clk_ram -> clk_sys
wire        wf_empty;
wire [15:0] wf_q;
reg         wf_rd = 1'b0;

cdr_async_fifo #(.DW(16), .AW(6)) word_fifo
(
	.wclk(clk_stream),
	.wr(cdr_strobe),
	.wdata(cdr_dout),

	.rclk(clk_sys),
	.rd(wf_rd),
	.q(wf_q),
	.rempty(wf_empty)
);

// framing/enable synchronizers (single bits)
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg dl0 = 1'b0;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg dl1 = 1'b0;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg en0 = 1'b0;
(* altera_attribute = {"-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS"} *) reg en1 = 1'b0;
reg       dl2   = 1'b0;
reg [5:0] idx_s = 6'd0;

// replay-side word playback into the deserializer shape
reg        ring_wr   = 1'b0;
reg [15:0] ring_dout = 16'd0;
reg  [2:0] popgap    = 3'd0;

always @(posedge clk_sys) begin
	dl0 <= cdr_download;
	dl1 <= dl0;
	dl2 <= dl1;
	en0 <= cdr_enable;
	en1 <= en0;

	// settled sample on the frame-open edge (see header)
	if (dl1 & ~dl2) idx_s <= cdr_index;

	// pop one word at a time; arrivals are paced 8 clk_sys apart, the
	// guard only spaces the wr pulses the deserializer FSM consumes
	wf_rd   <= 1'b0;
	ring_wr <= wf_rd;
	if (wf_rd) ring_dout <= wf_q;
	if (popgap != 3'd0) popgap <= popgap - 3'd1;
	else if (!wf_empty && dl1 && !wf_rd) begin
		wf_rd  <= 1'b1;
		popgap <= 3'd6;
	end

	// mode select: only at a download-idle boundary
	if (!cd_data_download && !cd_audio_download && !cd_subcode_download
	    && !dl1 && wf_empty) ring_en_r <= en1;

	// credit tap: rising CD_DATA_END edge in ring mode toggles toward the
	// doorbell (the legacy mailbox branch is suppressed by ring_en_sys)
	cd_dat_req_d <= cd_dat_req;
	if (cd_dat_req & ~cd_dat_req_d & ring_en_r) cdr_credit_r <= ~cdr_credit_r;
end

// the deserializer input mux: pure wiring, identity when ring_en_sys == 0
assign cdd_wr       = ring_en_r ? ring_wr                  : ioctl_wr;
assign cdd_dout     = ring_en_r ? ring_dout                : ioctl_dout;
assign cdd_data_dl  = ring_en_r ? (dl1 & (idx_s == 6'd2))  : cd_data_download;
assign cdd_audio_dl = ring_en_r ? (dl1 & (idx_s == 6'd3))  : cd_audio_download;
assign cdd_sub_dl   = ring_en_r ? (dl1 & (idx_s == 6'd4))  : cd_subcode_download;

endmodule
