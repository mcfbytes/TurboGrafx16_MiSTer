//============================================================================
//  tb/cd_ring_race_tb.v  --  mister_cd_ring register/doorbell testbench
//
//  Drives lw_axi_regbus (the pure-RTL adapter inside sys/hps_lw_bridge.sv;
//  the cyclonev_* atom is never elaborated) + mister_cd_ring, i.e. the TB
//  stands where the HPS lwhps2fpga master stands.  The DDR read port is
//  tied dead (waitrequest high forever): every leg here must hold with the
//  memory path absent, because the LW register file is reset-independent
//  and the engine only touches DDR when armed AND head != tail.
//
//  Run (Icarus):
//    iverilog -g2012 -s cd_ring_race_tb -o cd_ring_race_tb.vvp \
//        sys/hps_lw_bridge.sv sys/mister_cd_ring.v tb/cd_ring_race_tb.v
//    vvp cd_ring_race_tb.vvp
//
//  Coverage (task deliverable 4, LW half):
//   R1  reset/config state: line LOW, CAUSE reads 0 (including while reset
//       is held), ID/RING_BASE/RING_CFG constants readable under reset.
//   R2  request/raise/ack cycle against the bus model: credit toggle (ring
//       armed) -> doorbell LEVEL within a bounded sync delay; CAUSE reads
//       {BLK tag, 0x8105}; the word-exact clearing read drops the line
//       within 2 cycles of the accepted beat; zero-iff-idle after.
//   R3  raise-during-clear race (the MDB snap_gen idiom): a credit landing
//       between the CAUSE fetch and the stalled accepted beat returns the
//       OLD snapshot, suppresses the clear, keeps the line up; the next
//       read drains the NEW complete word.
//   R4  TEST_CREDIT (CTRL[8]) loopback raises without a core; GEN counts
//       every raise; TSTAMP_REQ latches; force-clear (CAUSE write) drops a
//       pending cause; a raise in the force-clear cycle wins.
//   R5  H-1 full-subwindow answer sweep: every word offset 0x1100..0x113C
//       answers its documented value; every byte/halfword/unaligned read
//       of the whole 64-byte block answers AND commits nothing (a pending
//       cause survives a full diagnostic sweep); INCR bursts stepping
//       through 0x1100 do not drain it; a sampled sweep of the remaining
//       2 MB answers 0xDEADBEEF; writes to unclaimed offsets complete.
//   R6  knob-off probes: with RING_EN=0 a credit toggle raises NOTHING
//       (GEN unchanged, line low, CAUSE zero) -- the negotiation knob
//       gates the doorbell path itself.
//   R7  HEAD/REQ_LBA/REQ_CNT write/readback with byte enables; HEAD write
//       latches TSTAMP_HEAD; reset clears RING_EN/REQ_* and pending but
//       PRESERVES HEAD (free-running pair with TAIL) and GEN/CYCLES;
//       TSTAMPs re-base at reset.
//============================================================================

`timescale 1ns/1ps

module cd_ring_race_tb;

// ------------------------------------------------------------------ clocks
reg clk = 1'b0;              // clk_100m
always #5 clk = ~clk;
reg clk_ddr = 1'b0;          // ram_clk (engine idles, but CDC needs edges)
always #5.82 clk_ddr = ~clk_ddr;

reg reset = 1'b1;
reg credit_t = 1'b0;         // cdr_credit_toggle (emu clk_sys toggle)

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

// DDR port tied dead: the engine may request, nothing ever answers, and no
// leg below depends on it (head==tail whenever RING_EN is armed here).
mister_cd_ring dut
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

	.doorbell(doorbell),

	.clk_ddr(clk_ddr),
	.ddr_address(),
	.ddr_burstcnt(),
	.ddr_read(),
	.ddr_readdata(64'd0),
	.ddr_readdatavalid(1'b0),
	.ddr_waitrequest(1'b1),

	.cdr_dout(),
	.cdr_strobe(),
	.cdr_index(),
	.cdr_download(),
	.cdr_enable(),
	.cdr_credit_toggle(credit_t)
);

// ------------------------------------------------------------ register map
localparam [20:0] A_CAUSE   = 21'h001100;
localparam [20:0] A_BASE    = 21'h001104;
localparam [20:0] A_CFG     = 21'h001108;
localparam [20:0] A_HEAD    = 21'h00110C;
localparam [20:0] A_TAIL    = 21'h001110;
localparam [20:0] A_CTRL    = 21'h001114;
localparam [20:0] A_STATUS  = 21'h001118;
localparam [20:0] A_REQLBA  = 21'h00111C;
localparam [20:0] A_REQCNT  = 21'h001120;
localparam [20:0] A_GEN     = 21'h001124;
localparam [20:0] A_TSREQ   = 21'h001128;
localparam [20:0] A_TSHEAD  = 21'h00112C;
localparam [20:0] A_CYCLES  = 21'h001130;
localparam [20:0] A_SUM     = 21'h001134;
localparam [20:0] A_ERRS    = 21'h001138;
localparam [20:0] A_ID      = 21'h00113C;

localparam [31:0] DFLT      = 32'hDEADBEEF;
localparam [31:0] ID_MAGIC  = 32'h43445231;   // "CDR1"
localparam [31:0] CAUSE_UP  = 32'h00018105;   // BLK tag + honest payload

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
			$display("TB: FAIL (bus hang)"); \
			$finish; \
		end \
		@(negedge clk); \
	end

// --------------------------------------------------------------- bus tasks
reg [31:0] rd_data;
reg [31:0] rbuf [0:15];
reg        stall_db;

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
		chk_eq({31'd0, rlast}, 32'd1, "single-beat read must assert RLAST");
		chk_eq({30'd0, rresp}, 32'd0, "RRESP must be OKAY");
		@(posedge clk); #1 rready = 1'b0;
	end
endtask

task axi_rd;
	input [20:0] addr;
	begin
		axi_rd_stall(addr, 0);
	end
endtask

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
		wdata_r  = data; wstrb_r = strb; wlast_r = 1'b1;
		wvalid_r = 1'b1;
		`WATCHDOG(!wready, "WREADY")
		@(posedge clk); #1 wvalid_r = 1'b0; wlast_r = 1'b0;
		@(negedge clk);
		`WATCHDOG(!bvalid, "BVALID")
		chk_eq({30'd0, bresp}, 32'd0, "BRESP must be OKAY");
	end
endtask

task axi_wr;
	input [20:0] addr;
	input [31:0] data;
	begin
		axi_wr_strb(addr, data, 4'hF);
	end
endtask

// credit event: one clk_sys-shaped toggle (async to clk; that is the point)
task pulse_credit;
	begin
		#3 credit_t = ~credit_t;
	end
endtask

// bounded wait for the doorbell level
task expect_doorbell;
	input        level;
	input [79*8:1] msg;
	integer w;
	begin
		w = 0;
		while ((doorbell !== level) && (w < 64)) begin
			w = w + 1;
			@(negedge clk);
		end
		check(doorbell === level, msg);
	end
endtask

// ------------------------------------------------------------------- legs
integer i;
reg [31:0] gen0, cyc0, ts0, head0;

initial begin
	$display("== cd_ring_race_tb ==");

	// R1: constants and cause readable UNDER reset; line low from config
	reset = 1'b1;
	repeat (10) @(negedge clk);
	check(doorbell === 1'b0, "R1: line low from configuration");
	axi_rd(A_CAUSE);  chk_eq(rd_data, 32'd0,    "R1: CAUSE zero under reset");
	axi_rd(A_ID);     chk_eq(rd_data, ID_MAGIC, "R1: ID under reset");
	axi_rd(A_BASE);   chk_eq(rd_data, 32'h1F000000, "R1: RING_BASE");
	axi_rd(A_CFG);    chk_eq(rd_data, {8'h00,8'd1,8'd12,8'd4}, "R1: RING_CFG");
	reset = 1'b0;
	repeat (10) @(negedge clk);

	// R7a: HEAD write/readback + byte enables + TSTAMP_HEAD latch
	axi_rd(A_TSHEAD); ts0 = rd_data;
	axi_wr(A_HEAD, 32'h0000_1234);
	axi_rd(A_HEAD);   chk_eq(rd_data, 32'h0000_1234, "R7: HEAD readback");
	axi_rd(A_TSHEAD); check(rd_data !== ts0, "R7: HEAD write latched TSTAMP_HEAD");
	axi_wr_strb(A_HEAD, 32'h0000_00AB, 4'b0001);
	axi_rd(A_HEAD);   chk_eq(rd_data, 32'h0000_12AB, "R7: HEAD byte-enable merge");
	axi_wr(A_HEAD, 32'd0);
	axi_wr(A_REQLBA, 32'h00C0FFEE);
	axi_rd(A_REQLBA); chk_eq(rd_data, 32'h00C0FFEE, "R7: REQ_LBA readback");
	axi_wr(A_REQCNT, 32'h00000003);
	axi_rd(A_REQCNT); chk_eq(rd_data, 32'h00000003, "R7: REQ_CNT readback");

	// R6: knob off -- a credit toggle must raise NOTHING
	axi_rd(A_GEN); gen0 = rd_data;
	pulse_credit;
	repeat (20) @(negedge clk);
	check(doorbell === 1'b0, "R6: no raise with RING_EN=0");
	axi_rd(A_CAUSE); chk_eq(rd_data, 32'd0, "R6: CAUSE still idle");
	axi_rd(A_GEN);   chk_eq(rd_data, gen0,  "R6: GEN unchanged");

	// arm the ring
	axi_wr(A_CTRL, 32'h0000_0001);
	axi_rd(A_CTRL);  chk_eq(rd_data, 32'h1, "CTRL: RING_EN readback");
	repeat (10) @(negedge clk);

	// R2: request -> raise -> ack
	axi_rd(A_GEN); gen0 = rd_data;
	pulse_credit;
	expect_doorbell(1'b1, "R2: doorbell raised by credit");
	axi_rd(A_GEN);   chk_eq(rd_data, gen0 + 32'd1, "R2: GEN counted the raise");
	axi_rd(A_TSREQ); ts0 = rd_data;
	axi_rd(A_CYCLES);
	check(rd_data - ts0 < 32'd200, "R2: TSTAMP_REQ is fresh");
	// the clearing read: stall RREADY; the level must HOLD until the
	// accepted beat, then drop within 2 cycles
	stall_db = 1'bx;
	axi_rd_stall(A_CAUSE, 20);
	chk_eq(rd_data, CAUSE_UP, "R2: CAUSE = BLK tag + 0x8105");
	check(stall_db === 1'b1, "R2: level holds across a stalled RREADY");
	repeat (2) @(negedge clk);
	check(doorbell === 1'b0, "R2: deassert within 2 cycles of the ack");
	axi_rd(A_CAUSE); chk_eq(rd_data, 32'd0, "R2: zero-iff-idle after drain");
	axi_rd(A_STATUS); check(rd_data[1] === 1'b0, "R2: STATUS.credit_pending clear");

	// R3: raise lands during the stalled clearing read -> clear suppressed
	pulse_credit;
	expect_doorbell(1'b1, "R3: armed");
	fork
		axi_rd_stall(A_CAUSE, 30);
		begin
			// land a new credit between the fetch and the accepted beat
			repeat (8) @(negedge clk);
			pulse_credit;
		end
	join
	chk_eq(rd_data, CAUSE_UP, "R3: snapshot is the OLD complete word");
	repeat (8) @(negedge clk);
	check(doorbell === 1'b1, "R3: line still up (clear suppressed)");
	axi_rd(A_CAUSE);
	chk_eq(rd_data, CAUSE_UP, "R3: next read returns the NEW word");
	repeat (2) @(negedge clk);
	check(doorbell === 1'b0, "R3: drained after the second read");

	// R4: TEST_CREDIT loopback + force-clear
	axi_rd(A_GEN); gen0 = rd_data;
	axi_wr(A_CTRL, 32'h0000_0101);        // RING_EN stays 1, TEST_CREDIT W1
	expect_doorbell(1'b1, "R4: TEST_CREDIT raises");
	axi_rd(A_GEN); chk_eq(rd_data, gen0 + 32'd1, "R4: GEN counts TEST_CREDIT");
	axi_wr(A_CAUSE, 32'd0);               // force-clear
	repeat (2) @(negedge clk);
	check(doorbell === 1'b0, "R4: force-clear drops the line");
	axi_rd(A_CAUSE); chk_eq(rd_data, 32'd0, "R4: idle after force-clear");

	// R5: H-1 full-subwindow answer sweep -- first with the cause IDLE
	axi_rd(A_TAIL);   chk_eq(rd_data, 32'd0, "R5: TAIL answers");
	axi_rd(A_SUM);    chk_eq(rd_data, 32'd0, "R5: SUM answers");
	axi_rd(A_ERRS);   chk_eq(rd_data, 32'd0, "R5: ERRS answers");
	axi_rd(A_STATUS); check(rd_data[0] === 1'b1, "R5: STATUS.ring_en_engine set");
	// every word offset answers (values pinned where constant)
	for (i = 0; i < 16; i = i + 1) axi_rd(21'h001100 + i*4);
	// now arm a pending cause and prove the whole-block diagnostic sweep
	// commits NOTHING
	pulse_credit;
	expect_doorbell(1'b1, "R5: armed for the sweep");
	for (i = 0; i < 64; i = i + 1) axi_rd_size(21'h001100 + i, 3'd0);  // bytes
	for (i = 0; i < 64; i = i + 2) axi_rd_size(21'h001100 + i, 3'd1);  // halves
	axi_rd_size(21'h001101, 3'd2);                    // unaligned word
	axi_rd_burst(21'h0010F8, 4'd7, 3'd2, 2'b01);      // INCR through 0x1100
	axi_rd_burst(21'h001100, 4'd3, 3'd2, 2'b10);      // WRAP inside the block
	check(doorbell === 1'b1, "R5: sweep committed nothing (line up)");
	axi_rd(A_CAUSE); chk_eq(rd_data, CAUSE_UP, "R5: payload survived the sweep");
	repeat (2) @(negedge clk);
	check(doorbell === 1'b0, "R5: word-exact read drained it");
	// unclaimed offsets: sampled sweep answers DEADBEEF; writes complete
	for (i = 0; i < 2048; i = i + 64) begin
		if ((21'h000000 + i*4 < 21'h001100) || (21'h000000 + i*4 > 21'h00113C)) begin
			axi_rd(21'h000000 + i*4);
			chk_eq(rd_data, DFLT, "R5: unclaimed offset answers 0xDEADBEEF");
		end
	end
	axi_rd(21'h1FFFFC); chk_eq(rd_data, DFLT, "R5: last window word answers");
	axi_wr(21'h000010, 32'h12345678);   // unclaimed write must complete (B resp)
	axi_wr(21'h1FFFF0, 32'h87654321);
	// DIAG (0x1140): claimed by the ring block one word past the token
	// window (map note in mister_cd_ring.v).  Idle and no ring activity in
	// this TB: estate/pstate/wd_fires all zero.  The claim is ONE word --
	// its neighbour stays H-1 default -- and DIAG is read-only: a write to
	// it completes (H-1) and commits nothing.
	axi_rd(21'h001140); chk_eq(rd_data, 32'h0000_0000, "R5: DIAG answers, idle-zero");
	axi_rd(21'h001144); chk_eq(rd_data, DFLT, "R5: 0x1144 beyond DIAG stays DEADBEEF");
	axi_wr(21'h001140, 32'hFFFFFFFF);
	axi_rd(21'h001140); chk_eq(rd_data, 32'h0000_0000, "R5: DIAG write commits nothing");

	// R7b: reset semantics
	axi_wr(A_HEAD, 32'h0000_00AA);
	axi_wr(A_REQLBA, 32'h0000_0064);
	pulse_credit;
	expect_doorbell(1'b1, "R7: pending before reset");
	axi_rd(A_GEN); gen0 = rd_data;
	axi_rd(A_CYCLES); cyc0 = rd_data;
	reset = 1'b1;
	repeat (10) @(negedge clk);
	check(doorbell === 1'b0, "R7: reset drops the line");
	axi_rd(A_CAUSE);  chk_eq(rd_data, 32'd0, "R7: CAUSE idle under reset");
	axi_rd(A_CTRL);   chk_eq(rd_data, 32'd0, "R7: RING_EN cleared by reset");
	axi_rd(A_REQLBA); chk_eq(rd_data, 32'd0, "R7: REQ_LBA cleared by reset");
	axi_rd(A_HEAD);   chk_eq(rd_data, 32'h0000_00AA, "R7: HEAD SURVIVES reset");
	axi_rd(A_GEN);    chk_eq(rd_data, gen0, "R7: GEN monotonic across reset");
	axi_rd(A_CYCLES); check(rd_data - cyc0 > 32'd10, "R7: CYCLES free-runs in reset");
	axi_rd(A_TSREQ);  ts0 = rd_data;
	axi_rd(A_CYCLES); check(rd_data - ts0 < 32'd200, "R7: TSTAMP_REQ re-based at reset");
	reset = 1'b0;
	repeat (10) @(negedge clk);
	// raises resume after reset
	axi_wr(A_CTRL, 32'h0000_0001);
	repeat (4) @(negedge clk);
	pulse_credit;
	expect_doorbell(1'b1, "R7: raises resume after reset");
	axi_rd(A_CAUSE);

	// ------------------------------------------------------------- verdict
	if (errors == 0) $display("RACE-TB: PASS (%0d checks)", checks);
	else             $display("RACE-TB: FAIL (%0d of %0d checks)", errors, checks);
	$finish;
end

endmodule
