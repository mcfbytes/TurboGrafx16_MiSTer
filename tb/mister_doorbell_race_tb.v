//============================================================================
//  tb/mister_doorbell_race_tb.v  --  ADVERSARIAL: the ack-during-raise race
//
//  Independent-verification testbench (not the author's).  The shipped
//  tb/mister_doorbell_tb.v T4 exercises a raise that lands STRICTLY BETWEEN
//  the CAUSE fetch and the accepted R beat -- i.e. the path guarded by the
//  generation compare (gen != snap_gen).  It never exercises the harder case:
//  an acknowledge and a raise resolving IN THE SAME CLOCK CYCLE, where the
//  generation compare says "clear" and the ONLY thing that saves the event is
//  the intra-always-block statement order (the `fire' block placed last).
//
//  Three contended cycles are raced here:
//
//    RACE-A  the CAUSE force-clear WRITE (0x1000 W) lands on the same posedge
//            as `fire'.
//    RACE-B  the accepted R beat of a clearing read (rd_cause_ack) lands on
//            the same posedge as `fire', with gen == snap_gen so the clear is
//            armed and only the next-state expression suppresses it.
//    RACE-C  a RAISE write (0x1004 W) lands on the same posedge as a
//            scheduled `fire': the write must win, or the host's next
//            scheduled wake is silently cancelled.
//
//  The tie-breaks now live in the pending/payload/raise_armed next-state
//  expressions (clr_cause, svc_*), not in statement order -- these tests are
//  what keeps them there.
//
//  SPEC RULING for both (wavep-doorbell-spec-draft.md s1, "Read semantics"):
//    * no-loss: "a raise concurrent with the clearing read MUST NOT be lost --
//      the core either includes it in the returned snapshot, or leaves the
//      line asserted with the event still pending for the next read."
//    * coalescing, value kind (BLK is value kind): "Multiple pending events of
//      one class coalesce into the current cause word by construction -- that
//      is the level design's no-loss property, not an error.  For value
//      payloads, 'coalesce' means the newest complete value survives, never a
//      merge of two values."
//    * level: "While the cause word is nonzero the core MUST hold the doorbell
//      line asserted."
//  => The RAISE WINS.  After the contended cycle the line must be HIGH, the
//  cause word must read the NEW payload COMPLETE (never 0, never a merge of
//  old and new), and exactly one generation must have been consumed.  A clear
//  that wins the tie is an event loss with a deasserted line -- the deaf-line
//  terminal state (N4 class), invisible to the host until the next raise.
//
//  Alignment method: the contended cycle cannot be hit by construction from
//  the bus side, so each race is SWEPT over an offset `d' and an in-DUT probe
//  (dut.wr_cause & dut.fire / dut.rd_cause_ack & dut.fire) records which trial
//  actually collided.  The run FAILS if no trial collides -- a sweep that
//  never lands on the contended cycle would make the test vacuous.
//
//  Run (Icarus):
//    iverilog -g2012 -s mister_doorbell_race_tb -o race.vvp \
//        sys/hps_lw_bridge.sv sys/mister_doorbell.v tb/mister_doorbell_race_tb.v
//    vvp race.vvp
//============================================================================

`timescale 1ns/1ps

module mister_doorbell_race_tb;

reg clk = 1'b0;
always #5 clk = ~clk;                    // 100 MHz == clk_100m

reg reset = 1'b1;
reg vsync = 1'b0;

// --------------------------------------------------------------- AXI3 master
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

mister_doorbell dut
(
	.clk(clk), .reset(reset),
	.lw_raddr(lw_raddr), .lw_ren(lw_ren), .lw_rd_ack(lw_rd_ack),
	.lw_rd_word(lw_rd_word), .lw_rdata(lw_rdata),
	.lw_waddr(lw_waddr), .lw_write(lw_write), .lw_wdata(lw_wdata),
	.lw_be(lw_be),
	.vsync(vsync), .doorbell(doorbell)
);

localparam [20:0] A_CAUSE = 21'h001000;
localparam [20:0] A_RAISE = 21'h001004;
localparam [20:0] A_GEN   = 21'h001008;
localparam [20:0] A_CTRL  = 21'h001018;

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

integer wd;
`define WATCHDOG(cond, what) \
	wd = 0; \
	while (cond) begin \
		wd = wd + 1; \
		if (wd > 1000) begin \
			$display("FATAL @%0t: bus hung waiting for %0s", $time, what); \
			$display("RACE-TB: FAIL (bus hang)"); \
			$finish; \
		end \
		@(negedge clk); \
	end

// ------------------------------------------------------------- collision probe
// The whole point of the test: record whether the ack and the raise actually
// resolved on the SAME posedge inside the DUT.
reg trial_hit_w = 1'b0;
reg trial_hit_r = 1'b0;
reg trial_hit_c = 1'b0;
always @(posedge clk) begin
	if (dut.wr_cause     && dut.fire) trial_hit_w <= 1'b1;
	if (dut.rd_cause_ack && dut.fire) trial_hit_r <= 1'b1;
	if (dut.wr_raise     && dut.fire) trial_hit_c <= 1'b1;
end

// --------------------------------------------------------------- bus tasks
reg [31:0] rd_data;

task axi_rd;
	input [20:0] addr;
	begin
		@(negedge clk);
		araddr = addr; arlen = 4'd0; arsize = 3'd2; arburst = 2'b01;
		arid = arid + 12'd1; arvalid = 1'b1;
		`WATCHDOG(!arready, "ARREADY")
		@(posedge clk); #1 arvalid = 1'b0;
		@(negedge clk);
		`WATCHDOG(!rvalid, "RVALID")
		rready = 1'b1;
		rd_data = rdata;
		@(posedge clk); #1 rready = 1'b0;
	end
endtask

// clearing read whose ACCEPTED R BEAT is deferred by exactly `d' cycles after
// RVALID first appears -- this is the knob that walks the accepted beat across
// the raise cycle for RACE-B.
task axi_rd_ack_at;
	input [20:0] addr;
	input integer d;
	integer s;
	begin
		@(negedge clk);
		araddr = addr; arlen = 4'd0; arsize = 3'd2; arburst = 2'b01;
		arid = arid + 12'd1; arvalid = 1'b1;
		`WATCHDOG(!arready, "ARREADY")
		@(posedge clk); #1 arvalid = 1'b0;
		@(negedge clk);
		`WATCHDOG(!rvalid, "RVALID")
		for (s = 0; s < d; s = s + 1) @(negedge clk);
		rready = 1'b1;
		rd_data = rdata;
		@(posedge clk); #1 rready = 1'b0;
	end
endtask

task axi_wr;
	input [20:0] addr;
	input [31:0] data;
	begin
		@(negedge clk);
		awaddr = addr; awlen = 4'd0; awsize = 3'd2; awburst = 2'b01;
		awid = awid + 12'd1; awvalid = 1'b1;
		`WATCHDOG(!awready, "AWREADY")
		@(posedge clk); #1 awvalid = 1'b0;
		@(negedge clk);
		wdata_r = data; wstrb_r = 4'hF; wlast_r = 1'b1; wvalid_r = 1'b1;
		`WATCHDOG(!wready, "WREADY")
		@(posedge clk); #1 wvalid_r = 1'b0; wlast_r = 1'b0;
		@(negedge clk);
		`WATCHDOG(!bvalid, "BVALID")
		@(posedge clk); #1;
	end
endtask

// park the block in a known idle state: no armed raise, nothing pending
task quiesce;
	begin
		repeat (120) @(negedge clk);   // let any armed countdown expire
		axi_wr(A_CAUSE, 32'h0);        // force-clear whatever fired
		repeat (4) @(negedge clk);
		check(doorbell === 1'b0, "quiesce: block must be idle between trials");
	end
endtask

// --------------------------------------------------------------------- tests
integer d, hits_w, hits_r, hits_c, g0, w2;

initial begin
	hits_w = 0;
	hits_r = 0;
	hits_c = 0;
	$display("== mister_doorbell_race_tb : ack-during-raise ==");

	repeat (4) @(negedge clk);
	@(negedge clk) reset = 1'b0;
	repeat (4) @(negedge clk);
	axi_wr(A_CTRL, 32'h0);            // no ack-pacing, no storm: pure race

	// -------------------------------------------------------------- RACE-A
	// CAUSE force-clear write vs. a raise resolving on the same posedge.
	for (d = 0; d < 60; d = d + 1) begin
		quiesce;
		axi_rd(A_GEN); g0 = rd_data;
		trial_hit_w = 1'b0;
		axi_wr(A_RAISE, {16'd40, 16'hC0DE});   // fires 41 cyc after the W beat
		repeat (d) @(negedge clk);
		axi_wr(A_CAUSE, 32'h0);                // <- the ack, swept across it
		repeat (4) @(negedge clk);
		if (trial_hit_w) begin
			hits_w = hits_w + 1;
			check(doorbell === 1'b1,
			      "RACE-A: same-cycle raise must WIN the force-clear (line high)");
			axi_rd(A_CAUSE);
			chk_eq(rd_data, {12'd0, 4'b0001, 16'hC0DE},
			       "RACE-A: cause holds the NEW complete value (no merge, no zero)");
			axi_rd(A_GEN);
			chk_eq(rd_data, g0 + 32'd1,
			       "RACE-A: exactly one generation consumed by the contended raise");
		end
	end
	check(hits_w > 0, "RACE-A: sweep never hit the contended cycle (test vacuous)");
	$display("RACE-A: %0d contended-cycle trials", hits_w);

	// -------------------------------------------------------------- RACE-B
	// Accepted R beat of a clearing read vs. a raise on the same posedge.
	// gen == snap_gen at that instant, so the whole-word clear IS armed and
	// only the statement order in mister_doorbell.v prevents the loss.
	for (d = 0; d < 70; d = d + 1) begin
		quiesce;
		axi_rd(A_GEN); g0 = rd_data;
		axi_wr(A_RAISE, {16'd0, 16'hA1A1});    // event #1: the one being drained
		repeat (6) @(negedge clk);
		check(doorbell === 1'b1, "RACE-B setup: event #1 pending");
		trial_hit_r = 1'b0;
		axi_wr(A_RAISE, {16'd40, 16'hB2B2});   // event #2 fires 41 cyc later
		axi_rd_ack_at(A_CAUSE, d);             // <- accepted beat swept across it
		if (trial_hit_r) begin
			hits_r = hits_r + 1;
			chk_eq(rd_data, {12'd0, 4'b0001, 16'hA1A1},
			       "RACE-B: the accepted beat returns the OLD complete word");
			repeat (2) @(negedge clk);
			check(doorbell === 1'b1,
			      "RACE-B: same-cycle raise must NOT be swallowed by the clear");
			axi_rd(A_CAUSE);
			chk_eq(rd_data, {12'd0, 4'b0001, 16'hB2B2},
			       "RACE-B: next read returns the NEW complete value");
			repeat (2) @(negedge clk);
			check(doorbell === 1'b0, "RACE-B: line low once both events are drained");
			axi_rd(A_GEN);
			chk_eq(rd_data, g0 + 32'd2, "RACE-B: both raises counted, none merged");
		end
	end
	check(hits_r > 0, "RACE-B: sweep never hit the contended cycle (test vacuous)");
	$display("RACE-B: %0d contended-cycle trials", hits_r);

	// -------------------------------------------------------------- RACE-C
	// A RAISE write landing on the same posedge as a scheduled fire.  The
	// write must WIN: the fire consumes the OLD payload, and the raise armed
	// by that same write survives to fire later.  If the fire's disarm beats
	// the write instead, the host's next scheduled wake never happens -- on an
	// ack-paced loopback leg that presents as a stalled run, i.e. a false
	// NO-GO on GO-2(a), and nothing else in tree can see it.
	for (d = 0; d < 60; d = d + 1) begin
		quiesce;
		axi_rd(A_GEN); g0 = rd_data;
		trial_hit_c = 1'b0;
		axi_wr(A_RAISE, {16'd40, 16'hC1C1});   // fires 41 cyc after the W beat
		repeat (d) @(negedge clk);
		axi_wr(A_RAISE, {16'd20, 16'hD2D2});   // <- the re-arm, swept across it
		if (trial_hit_c) begin
			hits_c = hits_c + 1;
			repeat (2) @(negedge clk);
			check(doorbell === 1'b1, "RACE-C: the contended raise still fired");
			axi_rd(A_CAUSE);
			chk_eq(rd_data, {12'd0, 4'b0001, 16'hC1C1},
			       "RACE-C: the fired cause carries the OLD payload");
			w2 = 0;
			while (doorbell !== 1'b1 && w2 < 80) begin w2 = w2 + 1; @(negedge clk); end
			check(doorbell === 1'b1,
			      "RACE-C: a re-arm written in the fire cycle is NOT cancelled");
			axi_rd(A_CAUSE);
			chk_eq(rd_data, {12'd0, 4'b0001, 16'hD2D2},
			       "RACE-C: the re-armed raise carries the NEW payload");
			axi_rd(A_GEN);
			chk_eq(rd_data, g0 + 32'd2, "RACE-C: both raises counted");
		end
	end
	check(hits_c > 0, "RACE-C: sweep never hit the contended cycle (test vacuous)");
	$display("RACE-C: %0d contended-cycle trials", hits_c);

	if (errors == 0) $display("RACE-TB: PASS (%0d checks, %0d+%0d+%0d collisions)",
	                          checks, hits_w, hits_r, hits_c);
	else             $display("RACE-TB: FAIL (%0d of %0d checks)", errors, checks);
	$finish;
end

initial begin
	#20_000_000;
	$display("FATAL: global watchdog expired");
	$display("RACE-TB: FAIL (global watchdog)");
	$finish;
end

endmodule
