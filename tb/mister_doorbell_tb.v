//============================================================================
//  tb/mister_doorbell_tb.v  --  Wave-P pilot doorbell testbench (G-F1)
//
//  Drives the pure-RTL pair out of sys/: lw_axi_regbus (the AXI3->register
//  bus adapter inside hps_lw_bridge.sv -- the atom itself is not simulable
//  off-board and is NOT instantiated here) + mister_doorbell.  The TB is the
//  AXI3 master, i.e. it stands where the HPS lwhps2fpga master stands.
//
//  Run (Icarus):
//    iverilog -g2012 -s mister_doorbell_tb -o mister_doorbell_tb.vvp \
//        sys/hps_lw_bridge.sv sys/mister_doorbell.v tb/mister_doorbell_tb.v
//    vvp mister_doorbell_tb.vvp
//  (-s pins the TB as the only elaboration root so the unresolvable
//   cyclonev_* atom inside hps_lw_bridge is never elaborated.)
//  Optional: +quick samples the 2 MB sweep at 1/64 density instead of
//  reading all 524288 word offsets.
//
//  Coverage (task deliverable 4):
//   T1  reset state: line LOW, CAUSE reads 0 -- INCLUDING while reset is
//       held (spec s5.4: cause registers decode from configuration onward);
//       ID/default-data readable under reset (bus is reset-independent).
//   T2  register write/readback over the bus model (RAISE, FRAMES, CTRL,
//       byte-enable granularity).
//   T3  raise/ack cycle: N-cycle delayed raise, LEVEL-until-ack (line holds
//       across an arbitrarily stalled RREADY; side effect fires ONLY on the
//       accepted R beat), deassert within 2 cycles of the accepted beat,
//       zero-iff-idle after the clearing read, GEN/TSTAMP sanity.
//   T4  no-loss under concurrent raise (spec s1, value kind): raise lands
//       between the CAUSE fetch and the accepted beat -> the returned
//       snapshot is the OLD word, the clear is suppressed, the line stays
//       asserted, the next read returns the NEW complete value.
//   T5  every-offset-answers sweep (H-1): all 2 MB, plus burst shapes
//       (INCR crossing into the claimed page, WRAP, FIXED, byte-size
//       beats) and writes to unclaimed offsets -- every transaction must
//       complete under watchdog; unclaimed data == 0xDEADBEEF.
//   T6  frame-trigger cadence: div=0 (default) never fires; div=3 fires
//       every 3rd vsync; FRAMES readback; payload = fcount at fire.
//   T7  ack-paced loopback (GO-2(a)): while pending, further raises defer
//       (held, not dropped); each drain releases exactly one.
//   T8  storm modes (GO-4): auto-raise cadence at STORM_DIV; wedge-high
//       overrides with CAUSE == 0; both clear.
//   T10 destructive-read discipline: only a word-exact single beat commits
//       the read-to-clear.  Byte / halfword / unaligned reads and burst
//       beats stepping through 0x1000 answer but must NOT drain the event.
//   T11 deferrals are one deep PER SOURCE: a manual raise and a frame raise
//       deferred at once consume two generations, not one (the frame
//       cadence G-F4 measures must not be swallowed).
//   T9  force-clear write; reset during pending drops the line (through the
//       2-FF reset synchronizer); GEN is monotonic ACROSS reset and TSTAMP
//       is re-based at reset; raises resume afterwards.
//============================================================================

`timescale 1ns/1ps

module mister_doorbell_tb;

// ------------------------------------------------------------------ clocks
reg clk = 1'b0;
always #5 clk = ~clk;                    // 100 MHz == clk_100m

reg reset = 1'b1;
reg vsync = 1'b0;

// --------------------------------------------------------------- AXI3 wires
reg  [11:0] awid    = 12'd0;
reg  [20:0] awaddr  = 21'd0;
reg   [3:0] awlen   = 4'd0;
reg   [2:0] awsize  = 3'd2;
reg   [1:0] awburst = 2'b01;
reg         awvalid = 1'b0;
wire        awready;
reg  [31:0] wdata_r = 32'd0;
reg   [3:0] wstrb_r = 4'hF;
reg         wlast_r = 1'b0;
reg         wvalid_r= 1'b0;
wire        wready;
wire [11:0] bid;
wire  [1:0] bresp;
wire        bvalid;
reg         bready  = 1'b1;
reg  [11:0] arid    = 12'd0;
reg  [20:0] araddr  = 21'd0;
reg   [3:0] arlen   = 4'd0;
reg   [2:0] arsize  = 3'd2;
reg   [1:0] arburst = 2'b01;
reg         arvalid = 1'b0;
wire        arready;
wire [11:0] rid;
wire [31:0] rdata;
wire  [1:0] rresp;
wire        rlast;
wire        rvalid;
reg         rready  = 1'b0;

// ------------------------------------------------------------- register bus
wire [20:0] lw_raddr, lw_waddr;
wire        lw_ren, lw_rd_ack, lw_rd_word, lw_write;
wire [31:0] lw_rdata, lw_wdata;
wire  [3:0] lw_be;
wire        doorbell;

lw_axi_regbus adapter
(
	.clk(clk),

	.awid(awid), .awaddr(awaddr), .awlen(awlen), .awsize(awsize),
	.awburst(awburst), .awvalid(awvalid), .awready(awready),

	.wdata(wdata_r), .wstrb(wstrb_r), .wlast(wlast_r),
	.wvalid(wvalid_r), .wready(wready),

	.bid(bid), .bresp(bresp), .bvalid(bvalid), .bready(bready),

	.arid(arid), .araddr(araddr), .arlen(arlen), .arsize(arsize),
	.arburst(arburst), .arvalid(arvalid), .arready(arready),

	.rid(rid), .rdata(rdata), .rresp(rresp), .rlast(rlast),
	.rvalid(rvalid), .rready(rready),

	.lw_raddr(lw_raddr), .lw_ren(lw_ren), .lw_rd_ack(lw_rd_ack),
	.lw_rd_word(lw_rd_word), .lw_rdata(lw_rdata),
	.lw_waddr(lw_waddr), .lw_write(lw_write), .lw_wdata(lw_wdata),
	.lw_be(lw_be)
);

// STORM_DIV shrunk so T8 sees several storm periods in microseconds.
mister_doorbell #(.STORM_DIV(32'd50)) dut
(
	.clk(clk),
	.reset(reset),

	.lw_raddr(lw_raddr),
	.lw_ren(lw_ren),
	.lw_rd_ack(lw_rd_ack),
	.lw_rd_word(lw_rd_word),
	.lw_rdata(lw_rdata),
	.lw_waddr(lw_waddr),
	.lw_write(lw_write),
	.lw_wdata(lw_wdata),
	.lw_be(lw_be),

	.vsync(vsync),
	.doorbell(doorbell)
);

// ------------------------------------------------------------ register map
localparam [20:0] A_CAUSE  = 21'h001000;
localparam [20:0] A_RAISE  = 21'h001004;
localparam [20:0] A_GEN    = 21'h001008;
localparam [20:0] A_TSTAMP = 21'h00100C;
localparam [20:0] A_CYCLES = 21'h001010;
localparam [20:0] A_FRAMES = 21'h001014;
localparam [20:0] A_CTRL   = 21'h001018;
localparam [20:0] A_ID     = 21'h00101C;

localparam [31:0] DFLT     = 32'hDEADBEEF;   // H-1 default data (task-pinned)
localparam [31:0] ID_MAGIC = 32'h4D444231;   // "MDB1"
localparam        TAG_BLK  = 16;             // one-hot BLK tag bit

integer errors = 0;
integer checks = 0;

task check;
	input        cond;
	input [79*8:1] msg;
	begin
		checks = checks + 1;
		if (!cond) begin
			errors = errors + 1;
			$display("FAIL @%0t: %0s", $time, msg);
		end
	end
endtask

task chk_eq;
	input [31:0] got;
	input [31:0] exp;
	input [79*8:1] msg;
	begin
		checks = checks + 1;
		if (got !== exp) begin
			errors = errors + 1;
			$display("FAIL @%0t: %0s (got %08x exp %08x)", $time, msg, got, exp);
		end
	end
endtask

// watchdog helper: every handshake wait is bounded (H-1 in miniature -- a
// transaction that does not complete is the hang class this block firewalls)
integer wd;
`define WATCHDOG(cond, what) \
	wd = 0; \
	while (cond) begin \
		wd = wd + 1; \
		if (wd > 1000) begin \
			$display("FATAL @%0t: bus hung waiting for %0s", $time, what); \
			$display("TB: FAIL (bus hang)"); \
			$finish; \
		end \
		@(negedge clk); \
	end

// --------------------------------------------------------------- bus tasks
// Drive at negedge, let the following posedge be the accepting edge, sample
// returned data at the negedge where VALID&READY are both high (values are
// stable there; the adapter holds RDATA registered while RVALID&~RREADY).

reg [31:0] rd_data;
reg  [1:0] rd_resp;
reg [31:0] rbuf [0:15];

// single-beat read, with an optional RREADY stall of `stall` cycles after
// RVALID is first seen (side effects must NOT fire during the stall).
// stall_db samples the doorbell level mid-stall so callers can prove the
// clear did not fire early (i.e. at fetch/ARVALID instead of the R beat).
reg stall_db;
task axi_rd_stall;
	input [20:0] addr;
	input integer stall;
	integer s;
	begin
		@(negedge clk);
		araddr  = addr; arlen = 4'd0; arsize = 3'd2; arburst = 2'b01;
		arid    = arid + 12'd1;
		arvalid = 1'b1;
		`WATCHDOG(!arready, "ARREADY")
		@(posedge clk); #1 arvalid = 1'b0;
		@(negedge clk);
		`WATCHDOG(!rvalid, "RVALID")
		for (s = 0; s < stall; s = s + 1) begin
			if (s == stall/2) stall_db = doorbell;
			@(negedge clk);
		end
		rready  = 1'b1;
		rd_data = rdata;
		rd_resp = rresp;
		chk_eq({31'd0, rlast}, 32'd1, "single-beat read must assert RLAST");
		chk_eq({30'd0, rresp}, 32'd0, "RRESP must be OKAY");
		chk_eq({20'd0, rid},   {20'd0, arid}, "RID must echo ARID");
		@(posedge clk); #1 rready = 1'b0;
	end
endtask

task axi_rd;
	input [20:0] addr;
	begin
		axi_rd_stall(addr, 0);
	end
endtask

// single-beat read with an explicit ARSIZE / raw address: the shape a
// diagnostic peek or a debugger takes.  Anything that is not size=2 and
// word-aligned must be NON-DESTRUCTIVE on a read-to-clear register (T10).
task axi_rd_size;
	input [20:0] addr;
	input  [2:0] size;
	begin
		@(negedge clk);
		araddr  = addr; arlen = 4'd0; arsize = size; arburst = 2'b01;
		arid    = arid + 12'd1;
		arvalid = 1'b1;
		`WATCHDOG(!arready, "ARREADY(size)")
		@(posedge clk); #1 arvalid = 1'b0;
		@(negedge clk);
		`WATCHDOG(!rvalid, "RVALID(size)")
		rready  = 1'b1;
		rd_data = rdata;
		chk_eq({30'd0, rresp}, 32'd0, "sub-word read must still be answered");
		@(posedge clk); #1 rready = 1'b0;
	end
endtask

// burst read into rbuf[]; checks RLAST placement and beat count
task axi_rd_burst;
	input [20:0] addr;
	input  [3:0] len;
	input  [2:0] size;
	input  [1:0] burst;
	integer b;
	begin
		@(negedge clk);
		araddr  = addr; arlen = len; arsize = size; arburst = burst;
		arid    = arid + 12'd1;
		arvalid = 1'b1;
		`WATCHDOG(!arready, "ARREADY(burst)")
		@(posedge clk); #1 arvalid = 1'b0;
		for (b = 0; b <= len; b = b + 1) begin
			@(negedge clk);
			`WATCHDOG(!rvalid, "RVALID(burst)")
			rready  = 1'b1;
			rbuf[b] = rdata;
			check(rlast === (b == len), "RLAST only on the final beat");
			chk_eq({30'd0, rresp}, 32'd0, "burst RRESP must be OKAY");
			@(posedge clk); #1 rready = 1'b0;
		end
	end
endtask

task axi_wr_strb;
	input [20:0] addr;
	input [31:0] data;
	input  [3:0] strb;
	begin
		@(negedge clk);
		awaddr  = addr; awlen = 4'd0; awsize = 3'd2; awburst = 2'b01;
		awid    = awid + 12'd1;
		awvalid = 1'b1;
		`WATCHDOG(!awready, "AWREADY")
		@(posedge clk); #1 awvalid = 1'b0;
		@(negedge clk);
		wdata_r = data; wstrb_r = strb; wlast_r = 1'b1; wvalid_r = 1'b1;
		`WATCHDOG(!wready, "WREADY")
		@(posedge clk); #1 wvalid_r = 1'b0; wlast_r = 1'b0;
		@(negedge clk);
		`WATCHDOG(!bvalid, "BVALID")
		chk_eq({30'd0, bresp}, 32'd0, "BRESP must be OKAY");
		chk_eq({20'd0, bid},   {20'd0, awid}, "BID must echo AWID");
		@(posedge clk); #1;
	end
endtask

task axi_wr;
	input [20:0] addr;
	input [31:0] data;
	begin
		axi_wr_strb(addr, data, 4'hF);
	end
endtask

// vsync frame generator (async-ish source; CDC inside the DUT)
task pulse_frames;
	input integer n;
	integer f;
	begin
		for (f = 0; f < n; f = f + 1) begin
			repeat (8)  @(negedge clk);
			vsync = 1'b1;
			repeat (12) @(negedge clk);
			vsync = 1'b0;
			repeat (30) @(negedge clk);
		end
		repeat (8) @(negedge clk);   // let the last tick propagate the 2-FF
	end
endtask

// wait (bounded) for the doorbell to reach `lvl`; returns cycles waited
integer waited;
task wait_doorbell;
	input lvl;
	input integer maxcyc;
	begin
		waited = 0;
		while (doorbell !== lvl && waited < maxcyc) begin
			waited = waited + 1;
			@(negedge clk);
		end
		check(doorbell === lvl, "doorbell did not reach expected level in time");
	end
endtask

// --------------------------------------------------------------- the tests
integer i, quick, stride, g0, g1, t_rise;
reg [31:0] sweep_exp;

initial begin
	if ($test$plusargs("quick")) quick = 1; else quick = 0;

	$display("== mister_doorbell_tb ==");

	// ---------------- T1: reset state (and reads complete UNDER reset) ----
	repeat (5) @(negedge clk);
	check(doorbell === 1'b0, "T1: doorbell must be LOW during reset");
	axi_rd(A_CAUSE);
	chk_eq(rd_data, 32'h0, "T1: CAUSE must read 0 while reset held (s5.4)");
	axi_rd(A_ID);
	chk_eq(rd_data, ID_MAGIC, "T1: ID must decode under reset (bus reset-independent)");
	axi_rd(21'h1FFFFC);
	chk_eq(rd_data, DFLT, "T1: top-of-window default data under reset");
	check(doorbell === 1'b0, "T1: doorbell still LOW during reset");

	@(negedge clk) reset = 1'b0;
	repeat (5) @(negedge clk);
	check(doorbell === 1'b0, "T1: doorbell LOW after reset release");
	axi_rd(A_CAUSE);  chk_eq(rd_data, 32'h0, "T1: CAUSE==0 after reset (zero iff idle)");
	axi_rd(A_GEN);    chk_eq(rd_data, 32'h0, "T1: GEN==0 at power-up (no raise yet)");
	// TSTAMP is re-based to CYCLES at reset (never zeroed against a
	// free-running CYCLES), so the host's (CYCLES - TSTAMP) raise age is
	// "time since reset" and not a garbage figure.
	axi_rd(A_TSTAMP); t_rise = rd_data;
	axi_rd(A_CYCLES);
	check(t_rise != 0,  "T1: TSTAMP re-based at reset, not zeroed");
	check(rd_data > t_rise, "T1: CYCLES ahead of the re-based TSTAMP");
	axi_rd(A_FRAMES); chk_eq(rd_data, 32'h0, "T1: FRAMES==0 after reset (trigger off)");
	axi_rd(A_CTRL);   chk_eq(rd_data, 32'h0, "T1: CTRL==0 after reset");

	// ---------------- T5 (early, while state is known-zero): H-1 sweep ----
	// every word offset of the whole 2 MB answers; unclaimed data is DFLT.
	$display("T5: full-window sweep (%0s)...", quick ? "1/64 sample" : "all 524288 words");
	stride = quick ? 256 : 4;
	for (i = 0; i < 2097152; i = i + stride) begin
		axi_rd(i[20:0]);
		case (i[20:0])
			A_CAUSE:  sweep_exp = 32'h0;
			A_RAISE:  sweep_exp = 32'h0;
			A_GEN:    sweep_exp = 32'h0;
			A_TSTAMP: sweep_exp = rd_data;   // re-based at reset: any value legal
			A_CYCLES: sweep_exp = rd_data;   // free-running: any value legal
			A_FRAMES: sweep_exp = 32'h0;
			A_CTRL:   sweep_exp = 32'h0;
			A_ID:     sweep_exp = ID_MAGIC;
			default:  sweep_exp = DFLT;
		endcase
		if (rd_data !== sweep_exp) begin
			errors = errors + 1;
			$display("FAIL: sweep @%05x got %08x exp %08x", i, rd_data, sweep_exp);
		end
	end
	checks = checks + 1;
	$display("T5: sweep done (%0d words)", 2097152/stride);

	// burst shapes across / inside the claimed page
	axi_rd_burst(21'h000FF8, 4'd3, 3'd2, 2'b01);       // INCR into the page
	chk_eq(rbuf[0], DFLT,     "T5: INCR beat0 (unclaimed)");
	chk_eq(rbuf[1], DFLT,     "T5: INCR beat1 (unclaimed)");
	chk_eq(rbuf[2], 32'h0,    "T5: INCR beat2 == CAUSE");
	chk_eq(rbuf[3], 32'h0,    "T5: INCR beat3 == RAISE");
	axi_rd(A_TSTAMP); t_rise = rd_data;                // stable until the next raise
	axi_rd_burst(A_GEN, 4'd3, 3'd2, 2'b10);            // WRAP inside the page
	chk_eq(rbuf[0], 32'h0,    "T5: WRAP beat0 == GEN");
	chk_eq(rbuf[1], t_rise,   "T5: WRAP beat1 == TSTAMP");
	chk_eq(rbuf[2], 32'h0,    "T5: WRAP beat2 == CAUSE (wrapped)");
	chk_eq(rbuf[3], 32'h0,    "T5: WRAP beat3 == RAISE");
	axi_rd_burst(A_ID, 4'd2, 3'd2, 2'b00);             // FIXED: same word x3
	chk_eq(rbuf[0], ID_MAGIC, "T5: FIXED beat0 == ID");
	chk_eq(rbuf[2], ID_MAGIC, "T5: FIXED beat2 == ID");
	axi_rd_burst(A_ID, 4'd3, 3'd0, 2'b01);             // byte-size INCR beats
	chk_eq(rbuf[0], ID_MAGIC, "T5: size=0 beat0 word data");
	chk_eq(rbuf[3], ID_MAGIC, "T5: size=0 beat3 word data");
	axi_rd_burst(21'h100000, 4'd3, 3'd2, 2'b11);       // reserved burst code:
	chk_eq(rbuf[3], DFLT,     "T5: reserved burst answered (upper MB)");
	// writes to unclaimed offsets must be answered too (BRESP checked inside)
	axi_wr(21'h000000, 32'h12345678);
	axi_wr(21'h1FFFFC, 32'h87654321);
	axi_wr(21'h0FFFF0, 32'h0BADF00D);
	axi_rd(21'h0FFFF0);
	chk_eq(rd_data, DFLT, "T5: unclaimed offset ignores writes, answers DFLT");

	// ---------------- T2: register write / readback ------------------------
	axi_wr(A_FRAMES, 32'h00050000 | 32'h0007);         // fcount=5, div=7
	axi_rd(A_FRAMES);
	chk_eq(rd_data, 32'h00050007, "T2: FRAMES readback (fcount|div)");
	axi_wr_strb(A_FRAMES, 32'h0000_0002, 4'b0001);     // BE: div low byte only
	axi_rd(A_FRAMES);
	chk_eq(rd_data, 32'h00050002, "T2: FRAMES byte-enable granularity");
	axi_wr(A_FRAMES, 32'h0);                           // trigger back off
	axi_wr(A_CTRL, 32'h1);
	axi_rd(A_CTRL);
	chk_eq(rd_data, 32'h1, "T2: CTRL readback");
	axi_wr(A_CTRL, 32'h0);
	axi_rd(A_CTRL);
	chk_eq(rd_data, 32'h0, "T2: CTRL clears");

	// ---------------- T3: raise/ack, level-until-ack -----------------------
	axi_wr(A_RAISE, {16'd20, 16'hB00B});               // N=20, payload B00B
	axi_rd(A_RAISE);
	check(rd_data[31] === 1'b1, "T3: RAISE readback shows armed");
	wait_doorbell(1'b1, 100);
	axi_rd(A_GEN);
	chk_eq(rd_data, 32'd1, "T3: GEN==1 after first raise");
	// level-until-ack: hold the line across a long RREADY stall; the clear
	// side effect must NOT fire before the accepted beat
	repeat (50) @(negedge clk);
	check(doorbell === 1'b1, "T3: line holds while unacked (LEVEL_HIGH)");
	axi_rd_stall(A_CAUSE, 30);                         // RVALID stalls 30 cyc
	check(stall_db === 1'b1, "T3: line still HIGH mid-stall (clear only on accepted beat)");
	chk_eq(rd_data, {12'd0, 4'b0001, 16'hB00B}, "T3: CAUSE = one-hot BLK tag | payload");
	wait_doorbell(1'b0, 2);
	check(waited <= 2, "T3: deassert within one read round-trip of the clear");
	axi_rd(A_CAUSE);
	chk_eq(rd_data, 32'h0, "T3: CAUSE reads exactly 0 after clearing read");
	axi_rd(A_TSTAMP); t_rise = rd_data;
	check(t_rise != 0, "T3: TSTAMP latched at assert");
	axi_rd(A_CYCLES);
	check(rd_data > t_rise, "T3: CYCLES has advanced past TSTAMP");

	// raise delay accuracy: N=40 -> assert ~40 cycles after the accepted W
	// beat; axi_wr returns ~3 cycles after that beat, so the line must still
	// be low on return and rise ~35+ cycles later.
	axi_wr(A_RAISE, {16'd40, 16'h1111});
	check(doorbell === 1'b0, "T3: delayed raise still pending at write return");
	wait_doorbell(1'b1, 60);
	check(waited >= 30, "T3: delayed raise did not fire early");
	axi_rd(A_CAUSE);
	chk_eq(rd_data, {12'd0, 4'b0001, 16'h1111}, "T3: delayed raise payload");
	wait_doorbell(1'b0, 2);

	// ---------------- T4: no-loss under concurrent raise (value kind) ------
	axi_wr(A_RAISE, {16'd0, 16'hAAAA});                // fire ~immediately
	wait_doorbell(1'b1, 20);
	// start a CAUSE read but stall RREADY; while stalled, land a second raise
	// through the (independent) write channel: it arrives after the fetch
	// snapshot and before the accepted beat.
	fork
		begin
			axi_rd_stall(A_CAUSE, 40);                 // snapshot then stall
		end
		begin
			repeat (8) @(negedge clk);                 // past AR-accept+fetch
			axi_wr(A_RAISE, {16'd0, 16'hBBBB});        // concurrent raise
		end
	join
	chk_eq(rd_data, {12'd0, 4'b0001, 16'hAAAA}, "T4: stalled read returns OLD snapshot");
	repeat (2) @(negedge clk);
	check(doorbell === 1'b1, "T4: line STAYS asserted (clear suppressed, no loss)");
	axi_rd(A_CAUSE);
	chk_eq(rd_data, {12'd0, 4'b0001, 16'hBBBB}, "T4: next read = NEW complete value");
	wait_doorbell(1'b0, 2);
	axi_rd(A_CAUSE);
	chk_eq(rd_data, 32'h0, "T4: idle again after draining the survivor");
	axi_rd(A_GEN);
	chk_eq(rd_data, 32'd4, "T4: GEN counted every raise (2+1+1)");

	// ---------------- T6: frame-trigger cadence ----------------------------
	axi_rd(A_GEN); g0 = rd_data;
	pulse_frames(5);                                   // div==0: must not fire
	axi_rd(A_GEN);
	chk_eq(rd_data, g0, "T6: div=0 (default off) never raises");
	check(doorbell === 1'b0, "T6: line idle with trigger off");
	axi_wr(A_FRAMES, 32'h0000_0003);                   // fcount=0, div=3
	pulse_frames(9);                                   // fires at ticks 3,6,9
	axi_rd(A_GEN); g1 = rd_data;
	chk_eq(g1 - g0, 32'd3, "T6: div=3 raises exactly every 3rd frame");
	check(doorbell === 1'b1, "T6: line pending after frame raises");
	axi_rd(A_CAUSE);
	chk_eq(rd_data, {12'd0, 4'b0001, 16'd8}, "T6: payload = fcount at last fire");
	wait_doorbell(1'b0, 2);
	axi_rd(A_FRAMES);
	chk_eq(rd_data, 32'h0009_0003, "T6: FRAMES counted 9 vsyncs");
	axi_wr(A_FRAMES, 32'h0);                           // off again

	// ---------------- T7: ack-paced loopback (GO-2(a)) ---------------------
	axi_wr(A_CTRL, 32'h1);                             // ACK_PACED
	axi_rd(A_GEN); g0 = rd_data;
	axi_wr(A_RAISE, {16'd0, 16'h0001});                // raise #1 fires
	wait_doorbell(1'b1, 20);
	axi_wr(A_RAISE, {16'd0, 16'h0002});                // raise #2 must DEFER
	repeat (30) @(negedge clk);
	axi_rd(A_GEN);
	chk_eq(rd_data, g0 + 32'd1, "T7: second raise deferred while pending");
	axi_rd(A_CAUSE);                                   // drain #1
	chk_eq(rd_data, {12'd0, 4'b0001, 16'h0001}, "T7: drain returns raise #1");
	wait_doorbell(1'b1, 10);                           // deferred #2 released
	axi_rd(A_GEN);
	chk_eq(rd_data, g0 + 32'd2, "T7: deferred raise fired after the drain");
	axi_rd(A_CAUSE);                                   // drain #2
	chk_eq(rd_data, {12'd0, 4'b0001, 16'h0002}, "T7: drain returns raise #2");
	wait_doorbell(1'b0, 2);
	axi_rd(A_GEN);
	chk_eq(rd_data, g0 + 32'd2, "T7: raises == drains (1:1 by construction)");
	axi_wr(A_CTRL, 32'h0);

	// ---------------- T8: storm modes (GO-4) -------------------------------
	axi_rd(A_GEN); g0 = rd_data;
	axi_wr(A_CTRL, 32'h4);                             // STORM_AUTO, div=50
	repeat (500) @(negedge clk);
	axi_wr(A_CTRL, 32'h0);
	axi_rd(A_GEN); g1 = rd_data;
	check(g1 - g0 >= 8,  "T8: auto-storm raised at ~1/STORM_DIV cadence");
	check(g1 - g0 <= 13, "T8: auto-storm cadence bounded");
	axi_rd(A_CAUSE);                                   // drain the leftovers
	wait_doorbell(1'b0, 4);
	axi_wr(A_CTRL, 32'h2);                             // STORM_WEDGE
	repeat (5) @(negedge clk);
	check(doorbell === 1'b1, "T8: wedge holds the line high");
	axi_rd(A_CAUSE);
	chk_eq(rd_data, 32'h0, "T8: wedge is line-only (CAUSE stays 0: the deliberate GO-4 violation)");
	repeat (5) @(negedge clk);
	check(doorbell === 1'b1, "T8: wedge survives the CAUSE read");
	axi_wr(A_CTRL, 32'h0);
	wait_doorbell(1'b0, 4);

	// ---------------- T10: destructive-read discipline ---------------------
	// Read-to-clear is defined on the host's 32-bit cause read.  A sub-word
	// read, an unaligned read, or a burst beat that merely steps through
	// 0x1000 must return data (H-1) but commit NOTHING: otherwise one stray
	// diagnostic sweep of the window is an event-loss primitive, and a
	// sub-word one is unrecoverable (it clears the whole word while
	// returning a lane of it).
	axi_wr(A_RAISE, {16'd0, 16'hD1D1});
	wait_doorbell(1'b1, 20);
	axi_rd_size(21'h001003, 3'd0);                     // BYTE read of CAUSE+3
	repeat (3) @(negedge clk);
	check(doorbell === 1'b1, "T10: byte read of CAUSE must NOT clear the event");
	axi_rd_size(21'h001002, 3'd1);                     // HALFWORD read of CAUSE+2
	repeat (3) @(negedge clk);
	check(doorbell === 1'b1, "T10: halfword read of CAUSE must NOT clear");
	axi_rd_size(21'h001002, 3'd2);                     // word size, UNALIGNED
	repeat (3) @(negedge clk);
	check(doorbell === 1'b1, "T10: unaligned word read of CAUSE must NOT clear");
	axi_rd_burst(21'h000FF8, 4'd3, 3'd2, 2'b01);       // INCR burst INTO the page
	chk_eq(rbuf[2], {12'd0, 4'b0001, 16'hD1D1},
	       "T10: burst beat still returns the live cause word");
	repeat (3) @(negedge clk);
	check(doorbell === 1'b1, "T10: burst crossing CAUSE must NOT clear the event");
	axi_rd(A_CAUSE);                                   // the word-exact read DOES
	chk_eq(rd_data, {12'd0, 4'b0001, 16'hD1D1},
	       "T10: payload intact after the non-destructive reads");
	wait_doorbell(1'b0, 2);
	check(waited <= 2, "T10: word-exact read still clears normally");

	// ---------------- T11: deferrals are one deep PER SOURCE ---------------
	// Two sources deferred at once must consume TWO generations, not one:
	// a manual raise must not silently swallow the frame cadence G-F4 is
	// measuring.  Priority is manual > frame > storm; the unserviced source
	// stays deferred and takes its own generation on the next drain.
	axi_wr(A_CTRL, 32'h1);                             // ACK_PACED
	axi_wr(A_FRAMES, 32'h0000_0001);                   // fcount=0, div=1
	axi_rd(A_GEN); g0 = rd_data;
	axi_wr(A_RAISE, {16'd0, 16'h7001});                // manual #1 fires
	wait_doorbell(1'b1, 20);
	pulse_frames(2);                                   // both coalesce: ONE deferred frame
	axi_wr(A_RAISE, {16'd0, 16'h7002});                // manual #2 defers
	repeat (20) @(negedge clk);
	axi_rd(A_GEN);
	chk_eq(rd_data, g0 + 32'd1, "T11: nothing else fired while pending");
	axi_rd(A_CAUSE);
	chk_eq(rd_data, {12'd0, 4'b0001, 16'h7001}, "T11: drain 1 = manual #1");
	wait_doorbell(1'b1, 10);
	axi_rd(A_CAUSE);
	chk_eq(rd_data, {12'd0, 4'b0001, 16'h7002}, "T11: drain 2 = manual #2 (priority)");
	wait_doorbell(1'b1, 10);
	axi_rd(A_CAUSE);
	chk_eq(rd_data, {12'd0, 4'b0001, 16'd2},
	       "T11: drain 3 = the frame raise, NOT swallowed (payload = fcount at fire)");
	wait_doorbell(1'b0, 2);
	axi_rd(A_GEN);
	chk_eq(rd_data, g0 + 32'd3, "T11: 1 manual + 2 frames + 1 manual == 3 generations");
	axi_wr(A_FRAMES, 32'h0);
	axi_wr(A_CTRL, 32'h0);

	// ---------------- T9: force-clear; reset drops the line ----------------
	axi_wr(A_RAISE, {16'd0, 16'hF0F0});
	wait_doorbell(1'b1, 20);
	axi_wr(A_CAUSE, 32'h0);                            // force-clear
	wait_doorbell(1'b0, 4);
	axi_rd(A_CAUSE);
	chk_eq(rd_data, 32'h0, "T9: force-clear empties the cause word");
	axi_rd(A_GEN); g0 = rd_data;
	axi_wr(A_RAISE, {16'd0, 16'h0F0F});
	wait_doorbell(1'b1, 20);
	@(negedge clk) reset = 1'b1;                       // async assert, mid-cycle
	// `reset' is sysmem's reset_out: combinational over terms generated in
	// the FPGA_CLK2_50 and HPS domains, i.e. asynchronous to this clock.  It
	// MUST be 2-FF synchronized before use (sysmem.sv does exactly this for
	// the same signal on this same clock).  Simulation cannot show
	// metastability, but it can pin the synchronizer's existence: a raw
	// sample would clear state on the very next edge.
	@(negedge clk);
	check(doorbell === 1'b1, "T9: reset is NOT sampled raw (1st sync stage)");
	@(negedge clk);
	check(doorbell === 1'b1, "T9: reset is 2-FF synchronized (2nd sync stage)");
	repeat (4) @(negedge clk);
	check(doorbell === 1'b0, "T9: reset drops the line (through the 2-FF sync)");
	axi_rd(A_CAUSE);
	chk_eq(rd_data, 32'h0, "T9: CAUSE zero under post-event reset");
	@(negedge clk) reset = 1'b0;
	repeat (6) @(negedge clk);
	// GEN is the GO-2(b) free-running compare and core reset pulses on every
	// OSD action: a counter that restarts at 0 makes "reset happened" and "no
	// raises since the last poll" indistinguishable, i.e. a false pass.
	axi_rd(A_GEN);
	chk_eq(rd_data, g0 + 32'd1, "T9: GEN is monotonic ACROSS reset (not cleared)");
	check(doorbell === 1'b0, "T9: line stays low after reset release");
	// TSTAMP is re-based at reset, so the (CYCLES - TSTAMP) raise age reads
	// "time since reset" rather than a garbage figure against free-running
	// CYCLES.  (t_rise/i reused as scratch.)
	axi_rd(A_TSTAMP); t_rise = rd_data;
	axi_rd(A_CYCLES); i      = rd_data;
	check(i > t_rise,        "T9: CYCLES still ahead of TSTAMP after reset");
	check((i - t_rise) < 500, "T9: post-reset raise age is sane, not CYCLES-vs-zero");
	// and the block still works after the reset
	axi_wr(A_RAISE, {16'd0, 16'h9A9A});
	wait_doorbell(1'b1, 20);
	axi_rd(A_CAUSE);
	chk_eq(rd_data, {12'd0, 4'b0001, 16'h9A9A}, "T9: raises resume after reset");
	axi_rd(A_GEN);
	chk_eq(rd_data, g0 + 32'd2, "T9: GEN continued from its pre-reset value");
	wait_doorbell(1'b0, 2);

	// ------------------------------------------------------------- verdict
	if (errors == 0) $display("TB: PASS (%0d checks)", checks);
	else             $display("TB: FAIL (%0d of %0d checks)", errors, checks);
	$finish;
end

// global watchdog: the whole run must terminate
initial begin
	#200_000_000;   // 200 ms sim time >> full-sweep budget
	$display("FATAL: global watchdog expired");
	$display("TB: FAIL (global watchdog)");
	$finish;
end

endmodule
