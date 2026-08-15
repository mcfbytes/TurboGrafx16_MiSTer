//============================================================================
//  tb/cd_ring_reader_tb.v  --  full-chain ring consume testbench
//
//  The complete milestone-1 gateware chain, everything RTL that ships:
//
//    TB "ARM model" -> lw_axi_regbus -> mister_cd_ring -> mister_ddr_injector
//         |                                   |                 |
//         +--- slot writes into a behavioral  |                 +-- behavioral
//              DDR model (Avalon-MM slave, ---+                     Avalon DDR
//              random waitrequest/gaps)                             model
//                                             |
//                        cdr_* stream -> cdr_emu_tap -> behavioral
//                                                       deserializer model
//
//  The TB boundary is pinned at the replay stream / deserializer inputs
//  (study risk 8: the VHDL CD stack cannot be co-simulated with iverilog);
//  the deserializer model implements the semantics of the TurboGrafx16.sv
//  FSM (header word {DM,len}, word count) and captures every word for a
//  byte-exact compare against the published golden image.
//
//  A ddram.sv-shaped emu traffic generator (random single-beat reads and
//  writes with a shadow-checked data pattern) runs CONCURRENTLY through
//  the injector for the whole test: every emu read must return its shadow
//  value even while ring bursts stream -- the arbitration/routing proof.
//
//  Run (Icarus):
//    iverilog -g2012 -s cd_ring_reader_tb -o cd_ring_reader_tb.vvp \
//        sys/hps_lw_bridge.sv sys/mister_cd_ring.v \
//        sys/mister_ddr_injector.v tb/cd_ring_reader_tb.v
//    vvp cd_ring_reader_tb.vvp
//
//  Coverage (task deliverable 4, consume half):
//   C1  ring consume cycle: HEAD write -> header beat read at the slot
//       base (never the descriptor page), seq-vs-TAIL compare, <=32-beat
//       slot bursts, paced byte-exact replay, TAIL advance, SUM oracle.
//       All five legacy record shapes (2050 data / 2354 CDDA / 100
//       subcode / 12 status / 6 dirinfo) + slot-index wrap past 16
//       records + a 4-record backlog delivered by ONE HEAD write.
//   C2  request/raise/ack round trip against the bus model: CD_DATA_END
//       edge -> tap toggle -> doorbell level -> CAUSE drain (0x8105) ->
//       re-arm; TSTAMP_REQ/TSTAMP_HEAD deltas sane.
//   C3  REQ_LBA/REQ_CNT: ARM-seeded, fabric-stepped per data record.
//   C4  fault legs, all COUNTED and RECOVERED (never a hang): bad magic,
//       stale seq, bad length (odd / zero / oversize), response timeout
//       (dropped beats) -- ERRS increments, record skipped, TAIL advances,
//       next good record replays byte-exact.
//   C5  knob-off consume probes: RING_EN=0 with a published backlog ->
//       the fabric issues NO DDR read, TAIL holds, nothing reaches the
//       deserializer; re-arm -> backlog drains correctly (GO-3 posture:
//       the negotiation knob alone gates every ring behavior).
//   C6  emu non-interference: the shadow-checked emu stream stays correct
//       through all of the above (injector routing under contention).
//   C7  exp_beats accounting + E_DRAIN watchdog (wave-P review).
//       C7a is a MONITOR that runs for the whole run: every accepted burst
//       must credit cmd_cnt to exp_beats, on every cycle, INCLUDING a cycle
//       where a post-timeout straggler beat lands while exp_beats == 0.  The
//       earlier RTL nested that whole update under `exp_beats != 0' and threw
//       the credit away, starving the beat FIFO.  C7b injects the resulting
//       desync directly and asserts the ring RECOVERS -- err_tmo counts and
//       TAIL advances -- where it used to park in E_DRAIN forever with every
//       error counter reading zero.
//   C8  CDR-H1 reproduction hunt (M-SERIES SESSION 1): the cd-serve --bench
//       traffic pattern, driven at the AXI boundary exactly as the host
//       drives it -- per iteration one TAIL read (randomized RREADY stall),
//       the host-side modular ring-full predicate on a LOCAL head mirror,
//       then either a counted-and-skipped full-ring iteration (NO fabric
//       access but the TAIL read, like publish()'s early return) or a
//       back-to-back slot write + HEAD delivery store at bus speed; host
//       pauses between bursts.  EVERY iteration reads HEAD back (the read
//       the real bench never performs) and requires the exact written
//       mirror -- never 0, never stale -- while the reader FSM is hammered
//       through E_DATA/E_DRAIN by the backlog.  A stalled R beat must hold
//       RDATA stable for every stall cycle (the AXI hold rule the bridge's
//       rdata_q register implements).
//   C8b the E_DRAIN watchdog fired UNDER the bench load (the CDR-H1 prime
//       suspect), with a scoreboard on everything the watchdog is allowed
//       to touch: before the fire, snapshot head/ring_en/pending/req_lba/
//       req_cnt/gen; after recovery, all must be UNCHANGED, tail advanced
//       by exactly the one skipped record, err_tmo counted -- and HEAD
//       reads back the mirror on every poll across the fire.  A watchdog
//       that cleared more than the drain pipeline (replayer + beat FIFO)
//       fails this leg by construction.
//   C9  DIAG (0x1140) observability: E_DRAIN readable from the bus during
//       the C8b wedge, exact idle decode, wd_fires=1 after the one drain
//       fire, 0x1144 unclaimed (H-1), ID neighbor intact, SUM_CLR clears.
//   C9b wd_fires is the DRAIN watchdog's count ONLY: a forced header
//       response timeout (E_HDR_WT site) and a forced DATA-phase chunk
//       timeout (E_DATA site, delivered short per the truncation
//       contract) each step err_tmo but leave wd_fires at 0 (the
//       mutation-found gap: without this leg a wd_fires wired to every
//       timeout path survived the suite -- no other leg fires the
//       E_DATA site at all).
//   C10 adversarial re-check of the pass-2 retire path (independent review).
//       C10a the INDEX half of the OPEN-CDR-12 predicate.  C3 pins the
//            length half only: every record it publishes with len 2050 is
//            also index 2, so a fabric that dropped the index term and
//            retired on `hdr_len == 2050' ALONE passed the whole suite
//            (mutation P2, survivor).  The missing counterexample is a
//            NON-index-2 record of exactly the cooked-sector length.
//       C10b the predicate is on the WHOLE header index byte.  The host's
//            normative rule is `io_index == 2' over the full uint8_t
//            (cdring.h cd_record_is_data_class); the fabric compared
//            hdr_index[5:0], so a header index byte of 0x42 -- not index 2
//            by the rule that governs the ARM's own accounting -- stepped
//            REQ_LBA/REQ_CNT.  Replay is 6-bit by construction (cdr_index
//            is 6 bits, and the tap routes it), so the record still plays
//            byte-exact down the data path; only the credit pair is wrong.
//       C10c a retire must NOT survive a core reset.  The clk_ddr half has
//            no reset term ON PURPOSE, so a record already in E_DRAIN when
//            the core is reset still replays and still steps TAIL -- and
//            its retire toggle then crosses into a clk domain that reset
//            has just zeroed REQ_LBA/REQ_CNT in.  Pins that the stale
//            event is dropped, that HEAD survives while the request pair
//            does not, that head==tail keeps idle idle, and that the very
//            next record after re-arming steps exactly once.
//============================================================================

`timescale 1ns/1ps

module cd_ring_reader_tb;

// ------------------------------------------------------------------ clocks
reg clk = 1'b0;                     // clk_100m
always #5 clk = ~clk;
reg clk_ram = 1'b0;                 // 85.9 MHz-ish
always #5.82 clk_ram = ~clk_ram;
reg clk_sys = 1'b0;                 // exactly clk_ram/2 (same-PLL shape)
always @(posedge clk_ram) clk_sys = ~clk_sys;

reg reset = 1'b1;

// ------------------------------------------------------ geometry constants
localparam [28:0] RING_BEAT = 29'h07E00000;   // phys 0x3F00_0000 >> 3
localparam [28:0] EMU_BEAT  = 29'h06000000;   // phys 0x3000_0000 >> 3
localparam [15:0] MAGIC     = 16'hCD5A;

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

// -------------------------------------------------------------------- DUTs
wire [28:0] cdr_ddr_address;
wire  [7:0] cdr_ddr_burstcnt;
wire        cdr_ddr_read, cdr_ddr_rdv, cdr_ddr_wait;
wire [15:0] cdr_dout;
wire        cdr_strobe, cdr_download, cdr_enable, cdr_credit;
wire  [5:0] cdr_index;

// BEAT_TIMEOUT shrunk so the dropped-beat leg (C4) runs in microseconds
mister_cd_ring #(.BEAT_TIMEOUT(16'h03FF)) dut
(
	.clk(clk),
	.reset(reset),
	.lw_raddr(lw_raddr), .lw_ren(lw_ren), .lw_rd_ack(lw_rd_ack),
	.lw_rd_word(lw_rd_word), .lw_rdata(lw_rdata),
	.lw_waddr(lw_waddr), .lw_write(lw_write), .lw_wdata(lw_wdata),
	.lw_be(lw_be),
	.doorbell(doorbell),
	.clk_ddr(clk_ram),
	.ddr_address(cdr_ddr_address),
	.ddr_burstcnt(cdr_ddr_burstcnt),
	.ddr_read(cdr_ddr_read),
	.ddr_readdata(mem_readdata),
	.ddr_readdatavalid(cdr_ddr_rdv),
	.ddr_waitrequest(cdr_ddr_wait),
	.cdr_dout(cdr_dout),
	.cdr_strobe(cdr_strobe),
	.cdr_index(cdr_index),
	.cdr_download(cdr_download),
	.cdr_enable(cdr_enable),
	.cdr_credit_toggle(cdr_credit)
);

// emu master wires (the traffic generator below)
reg  [28:0] emu_address    = 29'd0;
reg   [7:0] emu_burstcount = 8'd1;
reg         emu_read       = 1'b0;
reg         emu_write      = 1'b0;
reg  [63:0] emu_writedata  = 64'd0;
reg   [7:0] emu_byteenable = 8'hFF;
wire        emu_waitrequest, emu_readdatavalid;
wire [63:0] emu_readdata;

wire [28:0] mem_address;
wire  [7:0] mem_burstcount;
wire        mem_read, mem_write;
wire [63:0] mem_writedata;
wire  [7:0] mem_byteenable;
reg         mem_waitrequest;
reg  [63:0] mem_readdata = 64'd0;
reg         mem_readdatavalid = 1'b0;

mister_ddr_injector injector
(
	.clk(clk_ram),
	.emu_address(emu_address), .emu_burstcount(emu_burstcount),
	.emu_read(emu_read), .emu_write(emu_write),
	.emu_writedata(emu_writedata), .emu_byteenable(emu_byteenable),
	.emu_waitrequest(emu_waitrequest),
	.emu_readdata(emu_readdata), .emu_readdatavalid(emu_readdatavalid),
	.ring_address(cdr_ddr_address), .ring_burstcnt(cdr_ddr_burstcnt),
	.ring_read(cdr_ddr_read), .ring_waitrequest(cdr_ddr_wait),
	.ring_readdatavalid(cdr_ddr_rdv),
	.mem_address(mem_address), .mem_burstcount(mem_burstcount),
	.mem_read(mem_read), .mem_write(mem_write),
	.mem_writedata(mem_writedata), .mem_byteenable(mem_byteenable),
	.mem_waitrequest(mem_waitrequest),
	.mem_readdata(mem_readdata), .mem_readdatavalid(mem_readdatavalid)
);

// emu-side tap + credit source
reg cd_dat_req = 1'b0;
wire        cdd_wr;
wire [15:0] cdd_dout;
wire        cdd_data_dl, cdd_audio_dl, cdd_sub_dl, ring_en_sys;

cdr_emu_tap tap
(
	.clk_sys(clk_sys),
	.clk_stream(clk_ram),
	.cdr_dout(cdr_dout), .cdr_strobe(cdr_strobe), .cdr_index(cdr_index),
	.cdr_download(cdr_download), .cdr_enable(cdr_enable),
	.cd_dat_req(cd_dat_req), .cdr_credit(cdr_credit),
	.ioctl_wr(1'b0), .ioctl_dout(16'd0),
	.cd_data_download(1'b0), .cd_audio_download(1'b0),
	.cd_subcode_download(1'b0),
	.cdd_wr(cdd_wr), .cdd_dout(cdd_dout),
	.cdd_data_dl(cdd_data_dl), .cdd_audio_dl(cdd_audio_dl),
	.cdd_sub_dl(cdd_sub_dl),
	.ring_en_sys(ring_en_sys)
);

// ------------------------------------------------------- behavioral DDR
reg [63:0] ddr_mem [0:16383];       // the 128 KiB ring window
reg [63:0] emu_mem [0:2047];        // a slice of the emu's 0x3000_0000 space

integer errors = 0;
integer checks = 0;

task check;
	input        cond;
	input [99*8:1] msg;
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
	input [99*8:1] msg;
	begin
		checks = checks + 1;
		if (got !== exp) begin
			errors = errors + 1;
			$display("FAIL @%0t: %0s (got %08x exp %08x)", $time, msg, got, exp);
		end
	end
endtask

// Avalon slave model: single outstanding read burst, random waitrequest,
// random inter-beat gaps.  Writes commit immediately when accepted.
// model_drop_beats (C4) DELAYS a ring read's response far past the
// engine's BEAT_TIMEOUT instead of swallowing it: on real hardware the
// f2sdram fabric always answers eventually, so the honest fault model is
// "response slower than the deadline" -- the engine must count the
// timeout and skip, and the straggler beats must drain harmlessly.
reg        model_drop_beats = 1'b0;
integer    m_beats = 0;               // beats left to stream
reg [28:0] m_addr;
integer    m_gap = 0;
reg        ring_read_seen = 1'b0;     // C5 monitor
integer    m_seed = 32'h5EED;

wire model_busy = (m_beats > 0);

always @(*) mem_waitrequest = model_busy | wr_hold;
reg wr_hold = 1'b0;

always @(posedge clk_ram) begin
	// random single-cycle command holdoff (~25%)
	wr_hold <= ($random(m_seed) & 3) == 0;

	mem_readdatavalid <= 1'b0;

	// stream pending read beats with random gaps
	if (m_beats > 0) begin
		if (m_gap > 0) m_gap <= m_gap - 1;
		else begin
			if (m_addr >= RING_BEAT && m_addr < RING_BEAT + 29'd16384)
				mem_readdata <= ddr_mem[m_addr - RING_BEAT];
			else if (m_addr >= EMU_BEAT && m_addr < EMU_BEAT + 29'd2048)
				mem_readdata <= emu_mem[m_addr - EMU_BEAT];
			else
				mem_readdata <= {2{{~m_addr, 3'b101}}};
			mem_readdatavalid <= 1'b1;
			m_addr  <= m_addr + 29'd1;
			m_beats <= m_beats - 1;
			m_gap   <= $random(m_seed) & 3;
		end
	end

	// command accept
	if (!mem_waitrequest) begin
		if (mem_read) begin
			m_beats <= mem_burstcount;
			m_addr  <= mem_address;
			// the delay leg stalls RING responses only, far past the
			// engine deadline; emu reads keep their normal latency
			if (model_drop_beats && mem_address >= RING_BEAT)
				m_gap <= 3000;
			else
				m_gap <= $random(m_seed) & 3;
			// invariants the design pins
			if (mem_address >= RING_BEAT && mem_address < RING_BEAT + 29'd512) begin
				errors = errors + 1;
				$display("FAIL @%0t: fabric read the DESCRIPTOR PAGE (beat %07x)",
				         $time, mem_address);
			end
			check(mem_burstcount <= 8'd32, "burst length capped at 32 beats");
			if (mem_address >= RING_BEAT) ring_read_seen = 1'b1;
		end
		else if (mem_write) begin
			if (mem_address >= EMU_BEAT && mem_address < EMU_BEAT + 29'd2048) begin
				if (mem_byteenable === 8'hFF)
					emu_mem[mem_address - EMU_BEAT] <= mem_writedata;
			end
			check(mem_address < RING_BEAT || mem_address >= RING_BEAT + 29'd16384,
			      "no fabric-side WRITE may reach the ring window");
		end
	end
end

// ------------------------------------------- C7a exp_beats credit monitor
// Runs for the whole simulation. One rule: an accepted burst is ALWAYS
// credited to exp_beats.  Sampled one clk_ddr edge after the accept, and
// skipped only on edges where a timeout path deliberately forced exp_beats
// to zero (err_tmo moves on exactly those edges) or where a leg is forcing
// the signal by hand.
reg  [8:0] c7_exp    = 9'd0;
reg        c7_acc    = 1'b0;
reg        c7_rdv    = 1'b0;
reg  [7:0] c7_cnt    = 8'd0;
reg  [7:0] c7_errtmo = 8'd0;
reg        c7_inject = 1'b0;      // C7b holds this high while forcing
integer    c7_credits  = 0;       // accepted bursts checked
integer    c7_coincide = 0;       // ...of those, straggler-on-accept cycles
reg  [8:0] c7_want;

always @(posedge clk_ram) begin
	if (!reset && c7_acc && !c7_inject && dut.err_tmo === c7_errtmo) begin
		// counted into c7_credits rather than `checks': this fires thousands
		// of times per run and one aggregate check at the end is the honest
		// unit of evidence
		c7_want = c7_exp - ((c7_rdv && c7_exp != 9'd0) ? 9'd1 : 9'd0)
		                 + {1'd0, c7_cnt};
		c7_credits = c7_credits + 1;
		if (c7_rdv && c7_exp == 9'd0) c7_coincide = c7_coincide + 1;
		if (dut.exp_beats !== c7_want) begin
			errors = errors + 1;
			$display("FAIL @%0t: C7a exp_beats credit lost (was %0d rdv=%b cnt=%0d -> got %0d exp %0d)",
			         $time, c7_exp, c7_rdv, c7_cnt, dut.exp_beats, c7_want);
		end
	end
	c7_exp    <= dut.exp_beats;
	c7_acc    <= dut.cmd_accept;
	c7_rdv    <= cdr_ddr_rdv;
	c7_cnt    <= dut.cmd_cnt;
	c7_errtmo <= dut.err_tmo;
end

// ----------------------------------------------- emu traffic generator (C6)
// ddram.sv shape: single-beat, single-outstanding, shadow-checked
reg [63:0] emu_shadow [0:2047];
integer    e_seed = 32'hE300;
integer    emu_reads_ok = 0;
reg        emu_run = 1'b0;
integer    ei;

initial begin
	for (ei = 0; ei < 2048; ei = ei + 1) begin
		emu_mem[ei]    = {ei[15:0], 16'hE500, ei[15:0], 16'h0001};
		emu_shadow[ei] = emu_mem[ei];
	end
end

// command handshake helper: the command is presented at a negedge; every
// negedge the (stable, NBA-driven) waitrequest is sampled, and the posedge
// after a low sample is the single accepting edge.  Deassert right after
// it so exactly one transfer is issued.
reg e_done;
task emu_wait_accept;
	input is_read;
	begin
		#1;                               // settle after the presenting edge
		e_done = 1'b0;
		while (!e_done) begin
			if (!emu_waitrequest) begin
				@(posedge clk_ram);       // the ONE accepting edge
				#1;
				if (is_read) emu_read = 1'b0; else emu_write = 1'b0;
				e_done = 1'b1;
			end
			else begin
				@(negedge clk_ram);
				#1;
			end
		end
	end
endtask

reg [10:0] e_idx;
reg [63:0] e_expect;
always begin
	@(negedge clk_ram);
	if (emu_run && (($random(e_seed) & 7) == 0)) begin
		e_idx = $random(e_seed) & 2047;
		if ($random(e_seed) & 1) begin
			// read + shadow check (single-outstanding, like ddram.sv)
			emu_address    = EMU_BEAT + {18'd0, e_idx};
			emu_burstcount = 8'd1;
			emu_read       = 1'b1;
			e_expect       = emu_shadow[e_idx];
			emu_wait_accept(1'b1);
			@(negedge clk_ram);
			while (!emu_readdatavalid) @(negedge clk_ram);
			checks = checks + 1;
			if (emu_readdata !== e_expect) begin
				errors = errors + 1;
				$display("FAIL @%0t: emu read routed wrong (got %016x exp %016x)",
				         $time, emu_readdata, e_expect);
			end
			else emu_reads_ok = emu_reads_ok + 1;
		end
		else begin
			// write + shadow update
			emu_address    = EMU_BEAT + {18'd0, e_idx};
			emu_burstcount = 8'd1;
			emu_writedata  = {$random(e_seed), $random(e_seed)};
			emu_byteenable = 8'hFF;
			emu_write      = 1'b1;
			emu_wait_accept(1'b0);
			emu_shadow[e_idx] = emu_writedata;
		end
	end
end

// ------------------------------------------- deserializer model (clk_sys)
// Captures every muxed word while a download select frames it; on the
// frame close the record is compared against the golden queue.
reg [15:0] rx_words [0:1199];
integer    rx_count = 0;
reg  [2:0] rx_sel   = 3'd0;
reg        rx_dl_d  = 1'b0;
integer    rx_records = 0;

// golden queue
reg [15:0] gold [0:63][0:1199];     // [record][word]
integer    gold_words [0:63];
reg  [2:0] gold_sel   [0:63];
integer    pub_n = 0;               // records published (good ones only)
integer    con_n = 0;               // records checked
reg        expect_truncated = 1'b0; // C7b arms this around its injection
integer    truncated_seen  = 0;

wire rx_dl_any = cdd_data_dl | cdd_audio_dl | cdd_sub_dl;
integer w;

always @(posedge clk_sys) begin
	if (cdd_wr && rx_dl_any) begin
		rx_words[rx_count] <= cdd_dout;
		rx_count <= rx_count + 1;
		rx_sel   <= {cdd_sub_dl, cdd_audio_dl, cdd_data_dl};
	end
	rx_dl_d <= rx_dl_any;
	if (rx_dl_d && !rx_dl_any && rx_count > 0) begin
		// frame closed: compare against the golden record
		checks = checks + 1;
		if (con_n >= pub_n) begin
			errors = errors + 1;
			$display("FAIL @%0t: unexpected record delivered (none pending)", $time);
		end
		else if (expect_truncated) begin
			// C7b only: the replayer was aborted mid-record ON PURPOSE. A
			// SHORT frame is the correct, visible outcome here -- the
			// alternative this leg exists to forbid is a ring that quietly
			// never delivers anything again.
			truncated_seen = truncated_seen + 1;
			check(rx_count < gold_words[con_n & 63],
			      "C7b: aborted record arrives SHORT, not silently complete");
			con_n = con_n + 1;
		end
		else begin
			if (rx_count !== gold_words[con_n & 63]) begin
				errors = errors + 1;
				$display("FAIL @%0t: record %0d word count %0d != %0d",
				         $time, con_n, rx_count, gold_words[con_n & 63]);
			end
			else begin
				for (w = 0; w < rx_count; w = w + 1) begin
					if (rx_words[w] !== gold[con_n & 63][w]) begin
						errors = errors + 1;
						$display("FAIL @%0t: record %0d word %0d: %04x != %04x",
						         $time, con_n, w, rx_words[w], gold[con_n & 63][w]);
					end
				end
			end
			if (rx_sel !== gold_sel[con_n & 63]) begin
				errors = errors + 1;
				$display("FAIL @%0t: record %0d framed on wrong select (%b exp %b)",
				         $time, con_n, rx_sel, gold_sel[con_n & 63]);
			end
			con_n = con_n + 1;
		end
		rx_records = rx_records + 1;
		rx_count <= 0;
	end
end

// ------------------------------------------------------------ LW bus tasks
localparam [20:0] A_CAUSE   = 21'h001100;
localparam [20:0] A_HEAD    = 21'h00110C;
localparam [20:0] A_TAIL    = 21'h001110;
localparam [20:0] A_CTRL    = 21'h001114;
localparam [20:0] A_STATUS  = 21'h001118;
localparam [20:0] A_REQLBA  = 21'h00111C;
localparam [20:0] A_REQCNT  = 21'h001120;
localparam [20:0] A_GEN     = 21'h001124;
localparam [20:0] A_TSREQ   = 21'h001128;
localparam [20:0] A_TSHEAD  = 21'h00112C;
localparam [20:0] A_SUM     = 21'h001134;
localparam [20:0] A_ERRS    = 21'h001138;
localparam [20:0] A_ID      = 21'h00113C;
localparam [20:0] A_DIAG    = 21'h001140;

integer wd;
`define WATCHDOG(cond, what) \
	wd = 0; \
	while (cond) begin \
		wd = wd + 1; \
		if (wd > 1000) begin \
			$display("FATAL @%0t: bus hung waiting for %0s", $time, what); \
			$display("READER-TB: FAIL (bus hang)"); \
			$finish; \
		end \
		@(negedge clk); \
	end

reg [31:0] rd_data;

task axi_rd;
	input [20:0] addr;
	begin
		@(negedge clk);
		araddr  = addr; arlen = 4'd0; arsize = 3'd2; arburst = 2'b01;
		arid    = arid + 12'd1;
		arvalid = 1'b1;
		`WATCHDOG(!arready, "ARREADY")
		@(posedge clk); #1 arvalid = 1'b0;
		@(negedge clk);
		`WATCHDOG(!rvalid, "RVALID")
		rready  = 1'b1;
		rd_data = rdata;
		@(posedge clk); #1 rready = 1'b0;
	end
endtask

// axi_rd with a deliberate RREADY stall: RVALID is left waiting `stall'
// cycles before the accepting handshake, and RDATA must hold BIT-EXACT for
// every one of them (AXI A3.2.1: transfer information must remain stable
// until the handshake).  This is the host-pause/backpressure shape of the
// --bench run: the A9 read is in flight, the response sits on the bus.
reg [31:0] rd_hold;
integer    rd_stall_i;
task axi_rd_stall;
	input [20:0] addr;
	input integer stall;
	begin
		@(negedge clk);
		araddr  = addr; arlen = 4'd0; arsize = 3'd2; arburst = 2'b01;
		arid    = arid + 12'd1;
		arvalid = 1'b1;
		`WATCHDOG(!arready, "ARREADY")
		@(posedge clk); #1 arvalid = 1'b0;
		@(negedge clk);
		`WATCHDOG(!rvalid, "RVALID")
		rd_hold = rdata;
		for (rd_stall_i = 0; rd_stall_i < stall; rd_stall_i = rd_stall_i + 1) begin
			@(negedge clk);
			checks = checks + 1;
			if (rdata !== rd_hold) begin
				errors = errors + 1;
				$display("FAIL @%0t: RDATA moved under a stalled RREADY (%08x -> %08x)",
				         $time, rd_hold, rdata);
			end
		end
		rready  = 1'b1;
		rd_data = rdata;
		@(posedge clk); #1 rready = 1'b0;
	end
endtask

task axi_wr;
	input [20:0] addr;
	input [31:0] data;
	begin
		@(negedge clk);
		awaddr  = addr; awlen = 4'd0; awsize = 3'd2; awburst = 2'b01;
		awid    = awid + 12'd1;
		awvalid = 1'b1;
		`WATCHDOG(!awready, "AWREADY")
		@(posedge clk); #1 awvalid = 1'b0;
		@(negedge clk);
		wdata_r  = data; wstrb_r = 4'hF; wlast_r = 1'b1;
		wvalid_r = 1'b1;
		`WATCHDOG(!wready, "WREADY")
		@(posedge clk); #1 wvalid_r = 1'b0; wlast_r = 1'b0;
		@(negedge clk);
		`WATCHDOG(!bvalid, "BVALID")
	end
endtask

// ------------------------------------------------------------- ARM model
integer   head_v = 0;               // producer index (mirror of HEAD)
integer   g_seed = 32'h60D1;
reg [31:0] sum_expect = 32'd0;

// write one record image into the slot for `head_v', build the golden copy;
// seq/magic/len come from the arguments so fault legs can lie
task write_slot;
	input  [5:0] index;
	input [15:0] len;        // image byte length as claimed in the header
	input [15:0] seq;
	input [15:0] magic;
	input [15:0] true_len;   // words actually generated = true_len/2
	input        push_gold;  // 0 for fault records (no replay expected)
	integer slot, nw, wi, bi;
	reg [15:0] wv;
	reg [63:0] beat;
	begin
		slot = head_v & 15;
		ddr_mem[(slot+1)*512] = {len, 8'h00, {2'b00, index}, seq, magic};
		nw = true_len / 2;
		beat = 64'd0;
		for (wi = 0; wi < nw; wi = wi + 1) begin
			wv = $random(g_seed);
			if (push_gold) begin
				gold[pub_n & 63][wi] = wv;
				sum_expect = sum_expect + wv[7:0] + wv[15:8];
			end
			beat[(wi % 4)*16 +: 16] = wv;
			if ((wi % 4) == 3) begin
				ddr_mem[(slot+1)*512 + 1 + wi/4] = beat;
				beat = 64'd0;
			end
		end
		if ((nw % 4) != 0) ddr_mem[(slot+1)*512 + 1 + nw/4] = beat;
		if (push_gold) begin
			gold_words[pub_n & 63] = nw;
			gold_sel[pub_n & 63]   = (index == 6'd2) ? 3'b001 :
			                         (index == 6'd3) ? 3'b010 : 3'b100;
			pub_n = pub_n + 1;
		end
	end
endtask

// publish one well-formed record and deliver it with the HEAD write
task publish;
	input [5:0]  index;
	input [15:0] len;
	begin
		write_slot(index, len, head_v[15:0], MAGIC, len, 1'b1);
		head_v = head_v + 1;
		axi_wr(A_HEAD, head_v & 32'h0000FFFF);
	end
endtask

// stage a record without the HEAD write (backlog legs)
task stage;
	input [5:0]  index;
	input [15:0] len;
	begin
		write_slot(index, len, head_v[15:0], MAGIC, len, 1'b1);
		head_v = head_v + 1;
	end
endtask

// bounded wait until TAIL catches up with head_v
task wait_drained;
	input integer bound;    // in 100-poll units
	integer p;
	begin
		p = 0;
		axi_rd(A_TAIL);
		while ((rd_data[15:0] !== head_v[15:0]) && (p < bound)) begin
			p = p + 1;
			repeat (100) @(negedge clk);
			axi_rd(A_TAIL);
		end
		chk_eq({16'd0, rd_data[15:0]}, head_v & 32'h0000FFFF,
		       "TAIL reached HEAD (record(s) drained)");
	end
endtask

// bounded wait until every published good record has been checked
task wait_consumed;
	input integer bound;
	integer p;
	begin
		p = 0;
		while ((con_n < pub_n) && (p < bound)) begin
			p = p + 1;
			repeat (100) @(negedge clk);
		end
		check(con_n == pub_n, "all published records replayed and checked");
	end
endtask

// ------------------------------------------------------------------- legs
integer i;
reg [31:0] v0, ts_req, ts_head;
integer    c7d_done = 0;
reg  [7:0] c7d_cnt  = 8'd0;

// C8 bench-model state (mirrors cd-serve --bench: hwpass/src/cdring.cpp)
localparam integer C8_REPS = 120;
integer    c8_skips     = 0;    // == run.ring_full_skips
integer    c8_published = 0;    // == run.sectors_served
integer    c8_polls     = 0;    // HEAD readback monitor samples
reg [15:0] c8_tail;
reg [15:0] c8_used;
integer    c8_j;
// C8b watchdog scoreboard (direct-peek snapshots, clk domain)
// C10 adversarial-leg scratch (independent pass-2 re-check)
integer    c10_slot;
reg [31:0] c10_lba, c10_cnt, c10_errs;
reg [15:0] c10_tail0;

reg [15:0] s_head;
reg [15:0] s_tail;
reg        s_ren, s_pend;
reg [31:0] s_reqlba, s_reqcnt, s_gen;
reg  [7:0] s_errtmo;
integer    s_trunc;
integer    c8b_armed = 0;
integer    c9_drain_seen = 0;
reg        c8b_trace = 1'b0;

// waveform evidence: +vcd dumps ONLY the C8b window (fire + recovery)
reg vcd_armed = 1'b0;
initial begin
	if ($test$plusargs("vcd")) begin
		$dumpfile("cdrh1_c8b.vcd");
		$dumpvars(0, cd_ring_reader_tb.dut);
		$dumpvars(0, cd_ring_reader_tb.adapter);
		$dumpoff;
		vcd_armed = 1'b1;
	end
end

// C8b estate transition trace: the waveform-level narrative in the log
always @(dut.estate) if (c8b_trace)
	$display("  C8b @%0t estate -> %0d (tmo=%0d err_tmo=%0d head=%04x tail=%04x pstate=%0d)",
	         $time, dut.estate, dut.tmo, dut.err_tmo, dut.head, dut.tail, dut.pstate);

initial begin
	$display("== cd_ring_reader_tb ==");
	for (i = 0; i < 16384; i = i + 1) ddr_mem[i] = 64'hBAD0BAD0BAD0BAD0;

	reset = 1'b1;
	repeat (20) @(negedge clk);
	reset = 1'b0;
	repeat (20) @(negedge clk);
	axi_rd(A_ID); chk_eq(rd_data, 32'h43445231, "ID answers CDR1");

	emu_run = 1'b1;                     // C6 runs from here to the end

	// arm the ring; clear the oracle
	axi_wr(A_CTRL, 32'h0000_0003);      // RING_EN + SUM_CLR
	repeat (40) @(negedge clk);

	// C1: one record of every legacy shape, in the legacy mix
	$display("C1: shape sweep (100/12/2050/2354/6)...");
	publish(6'd4, 16'd100);   wait_drained(200); wait_consumed(50);
	publish(6'd2, 16'd12);    wait_drained(200); wait_consumed(50);
	publish(6'd2, 16'd2050);  wait_drained(3000); wait_consumed(50);
	publish(6'd3, 16'd2354);  wait_drained(3000); wait_consumed(50);
	publish(6'd2, 16'd6);     wait_drained(200); wait_consumed(50);
	axi_rd(A_SUM);  chk_eq(rd_data, sum_expect, "C1: SUM oracle matches");
	axi_rd(A_ERRS); chk_eq(rd_data, 32'd0,      "C1: ERRS all zero");

	// C1: 4-record backlog behind ONE HEAD write, wrapping the slot index
	$display("C1: backlog + wrap...");
	stage(6'd3, 16'd100);
	stage(6'd4, 16'd100);
	stage(6'd2, 16'd12);
	stage(6'd3, 16'd2354);
	axi_wr(A_HEAD, head_v & 32'h0000FFFF);
	wait_drained(4000); wait_consumed(100);
	// keep publishing past 16 records total to wrap every slot
	for (i = 0; i < 9; i = i + 1) begin
		publish(6'd2, 16'd100);
	end
	wait_drained(2000); wait_consumed(200);
	axi_rd(A_SUM);  chk_eq(rd_data, sum_expect, "C1: SUM after wrap");
	axi_rd(A_ERRS); chk_eq(rd_data, 32'd0,      "C1: still no faults");

	// C2: request/raise/ack round trip
	$display("C2: credit round trip...");
	axi_rd(A_GEN); v0 = rd_data;
	@(negedge clk_sys); cd_dat_req = 1'b1;      // CD_DATA_END edge
	i = 0;
	while (doorbell !== 1'b1 && i < 200) begin i = i + 1; @(negedge clk); end
	check(doorbell === 1'b1, "C2: doorbell raised by CD_DATA_END");
	@(negedge clk_sys); cd_dat_req = 1'b0;
	axi_rd(A_GEN);   chk_eq(rd_data, v0 + 1, "C2: GEN counted");
	axi_rd(A_CAUSE); chk_eq(rd_data, 32'h00018105, "C2: honest BLK payload");
	repeat (2) @(negedge clk);
	check(doorbell === 1'b0, "C2: drained by the clearing read");
	// serve the credit like cd-serve would; timestamps must order
	axi_rd(A_TSREQ); ts_req = rd_data;
	publish(6'd2, 16'd2050);
	axi_rd(A_TSHEAD); ts_head = rd_data;
	check(ts_head - ts_req < 32'd100000, "C2: TSTAMP delta sane (<1ms)");
	wait_drained(3000); wait_consumed(100);

	// C3: REQ_LBA/REQ_CNT stepping -- OPEN-CDR-12 predicate: data-class is
	// index 2 AND byte_len 2050 (the cooked-sector image), the same rule the
	// host applies.  Index-2 records of OTHER lengths (the status-12 and
	// dirinfo-6 shapes ride index 2, and 2354 is the sharp CDDA-length
	// counterexample) replay byte-exact but must NOT step the request pair.
	$display("C3: REQ stepping...");
	axi_wr(A_REQLBA, 32'd1000);
	axi_wr(A_REQCNT, 32'd5);
	publish(6'd2, 16'd2050);     // data-class: steps
	publish(6'd3, 16'd100);      // non-data index: must NOT step
	publish(6'd2, 16'd12);       // index 2, status-shape length: must NOT step
	publish(6'd2, 16'd2354);     // index 2, CDDA-shape length: must NOT step
	publish(6'd2, 16'd2050);     // data-class again: steps
	wait_drained(8000); wait_consumed(200);
	axi_rd(A_REQLBA); chk_eq(rd_data, 32'd1002, "C3: REQ_LBA += data-class records ONLY");
	axi_rd(A_REQCNT); chk_eq(rd_data, 32'd3,    "C3: REQ_CNT -= data-class records ONLY");

	// C4: fault legs -- counted, skipped, recovered
	$display("C4: fault legs...");
	// bad magic
	write_slot(6'd2, 16'd100, head_v[15:0], 16'hBEEF, 16'd100, 1'b0);
	head_v = head_v + 1;
	axi_wr(A_HEAD, head_v & 32'h0000FFFF);
	wait_drained(2000);
	axi_rd(A_ERRS); chk_eq(rd_data, 32'h0000_0100, "C4: magic_bad counted");
	// stale seq
	write_slot(6'd2, 16'd100, head_v[15:0] + 16'd7, MAGIC, 16'd100, 1'b0);
	head_v = head_v + 1;
	axi_wr(A_HEAD, head_v & 32'h0000FFFF);
	wait_drained(2000);
	axi_rd(A_ERRS); chk_eq(rd_data, 32'h0000_0101, "C4: seq_mismatch counted");
	// bad lengths: odd, zero, oversize
	write_slot(6'd2, 16'd101, head_v[15:0], MAGIC, 16'd100, 1'b0);
	head_v = head_v + 1;
	write_slot(6'd2, 16'd0, head_v[15:0], MAGIC, 16'd0, 1'b0);
	head_v = head_v + 1;
	write_slot(6'd2, 16'd3000, head_v[15:0], MAGIC, 16'd100, 1'b0);
	head_v = head_v + 1;
	axi_wr(A_HEAD, head_v & 32'h0000FFFF);
	wait_drained(2000);
	axi_rd(A_ERRS); chk_eq(rd_data, 32'h0003_0101, "C4: len_bad counted x3");
	// response timeout: the header beat arrives far past the deadline
	model_drop_beats = 1'b1;
	write_slot(6'd2, 16'd100, head_v[15:0], MAGIC, 16'd100, 1'b0);
	head_v = head_v + 1;
	axi_wr(A_HEAD, head_v & 32'h0000FFFF);
	wait_drained(4000);
	model_drop_beats = 1'b0;
	axi_rd(A_ERRS); chk_eq(rd_data, 32'h0103_0101, "C4: hdr_timeout counted");
	// let the straggler beat drain through the injector (the engine must
	// drop it: exp_beats was forgotten at the timeout), then recover
	i = 0;
	while ((injector.pend_cnt != 9'd0) && (i < 8000)) begin
		i = i + 1;
		@(negedge clk_ram);
	end
	check(injector.pend_cnt == 9'd0, "C4: straggler beat drained (no wedge)");
	repeat (50) @(negedge clk_ram);
	// recovery: the very next good record replays byte-exact
	publish(6'd2, 16'd2050);
	wait_drained(3000); wait_consumed(100);
	axi_rd(A_ERRS); chk_eq(rd_data, 32'h0103_0101, "C4: no new faults after recovery");

	// C5: knob-off consume probes
	$display("C5: knob off...");
	axi_wr(A_CTRL, 32'h0000_0000);          // RING_EN = 0
	repeat (200) @(negedge clk);            // let both enables settle
	axi_rd(A_STATUS); check(rd_data[0] === 1'b0, "C5: engine enable dropped");
	ring_read_seen = 1'b0;
	stage(6'd2, 16'd100);                   // backlog while off
	axi_wr(A_HEAD, head_v & 32'h0000FFFF);
	repeat (4000) @(negedge clk_ram);
	check(ring_read_seen === 1'b0, "C5: NO ring DDR read while off");
	axi_rd(A_TAIL);
	chk_eq({16'd0, rd_data[15:0]}, (head_v - 1) & 32'h0000FFFF,
	       "C5: TAIL held while off");
	check(con_n == pub_n - 1, "C5: nothing reached the deserializer");
	// credit must not raise while off
	axi_rd(A_GEN); v0 = rd_data;
	@(negedge clk_sys); cd_dat_req = 1'b1;
	repeat (60) @(negedge clk);
	@(negedge clk_sys); cd_dat_req = 1'b0;
	check(doorbell === 1'b0, "C5: no raise while off");
	axi_rd(A_GEN); chk_eq(rd_data, v0, "C5: GEN unchanged while off");
	// re-arm: the backlog drains
	axi_wr(A_CTRL, 32'h0000_0001);
	wait_drained(2000); wait_consumed(100);
	axi_rd(A_ERRS); chk_eq(rd_data, 32'h0103_0101, "C5: clean drain after re-arm");

	// C6 verdict material
	repeat (2000) @(negedge clk_ram);       // let the emu stream run a tail
	$display("C6: emu shadow-checked reads through the injector: %0d ok",
	         emu_reads_ok);
	check(emu_reads_ok > 100, "C6: emu stream exercised (>100 checked reads)");

	// C7b: the E_DRAIN watchdog. Inject the beat-accounting desync directly
	// (the EFFECT the straggler-on-accept coincidence used to produce) and
	// require the ring to recover instead of parking forever. Before the fix
	// this leg hung: estate stuck at E_DRAIN, TAIL frozen, ERRS all zero.
	$display("C7b: E_DRAIN watchdog...");
	axi_wr(A_CTRL, 32'h0000_0003);          // clear the oracle + fault counters
	repeat (60) @(negedge clk);
	axi_rd(A_TAIL); v0 = rd_data & 32'h0000FFFF;
	expect_truncated = 1'b1;
	publish(6'd2, 16'd2050);
	// wait until the burst reader is mid-record with beats outstanding, then
	// erase one burst's worth of accounting
	i = 0;
	while ((dut.estate !== 4'd4 || dut.exp_beats === 9'd0) && i < 20000) begin
		i = i + 1; @(posedge clk_ram);
	end
	check(i < 20000, "C7b: reached E_DATA with beats outstanding");
	c7_inject = 1'b1;
	force dut.exp_beats = 9'd0;
	@(posedge clk_ram); @(posedge clk_ram);
	release dut.exp_beats;
	@(posedge clk_ram);
	c7_inject = 1'b0;
	// BEAT_TIMEOUT is 0x3FF here, so recovery must land well inside this wait
	i = 0;
	while (dut.estate !== 4'd0 && i < 200000) begin i = i + 1; @(posedge clk_ram); end
	check(dut.estate === 4'd0, "C7b: reader returned to E_IDLE (no E_DRAIN wedge)");
	check(dut.rp_busy === 1'b0, "C7b: replayer released");
	// TAIL and ERRS come back through the B->A snapshot bundle, which is only
	// recaptured when the channel is idle: poll, exactly as wait_drained does,
	// or a single read races a stale snapshot.
	wait_drained(2000);
	axi_rd(A_TAIL);
	chk_eq(rd_data & 32'h0000FFFF, v0 + 1, "C7b: TAIL advanced past the damaged record");
	i = 0;
	axi_rd(A_ERRS);
	while (rd_data[31:24] === 8'd0 && i < 200) begin
		i = i + 1; repeat (20) @(negedge clk); axi_rd(A_ERRS);
	end
	check(rd_data[31:24] !== 8'd0, "C7b: the wedge is COUNTED (err_tmo moved), never silent");
	check(truncated_seen == 1, "C7b: the damaged record was delivered short, then closed");
	expect_truncated = 1'b0;
	// and the ring still works afterwards
	axi_wr(A_CTRL, 32'h0000_0003);
	repeat (60) @(negedge clk);
	publish(6'd2, 16'd2050);
	wait_drained(6000); wait_consumed(200);
	axi_rd(A_ERRS); chk_eq(rd_data, 32'd0, "C7b: clean record after recovery");

	// C7d: the straggler-on-accept COINCIDENCE itself, driven directly rather
	// than waited for. On the exact cycle a burst command is accepted while
	// exp_beats == 0, a post-timeout straggler beat is presented. The old
	// accounting threw that burst's credit away here; the record must still
	// replay byte-exact, and the C7a monitor above must see the coincidence.
	$display("C7d: straggler-on-accept coincidence...");
	c7d_done = 0;
	i = 0;
	publish(6'd2, 16'd2050);
	while (!c7d_done && i < 400000) begin
		@(negedge clk_ram);
		i = i + 1;
		if (dut.estate === 4'd4 && dut.cmd_accept === 1'b1 && dut.exp_beats === 9'd0) begin
			c7d_cnt = dut.cmd_cnt;
			force cdr_ddr_rdv = 1'b1;      // the straggler
			@(posedge clk_ram);
			#1 release cdr_ddr_rdv;
			c7d_done = 1;
		end
	end
	check(c7d_done == 1, "C7d: the coincidence was actually driven");
	chk_eq({23'd0, dut.exp_beats}, {23'd0, c7d_cnt},
	       "C7d: the accepted burst was still CREDITED across the straggler");
	wait_drained(6000); wait_consumed(200);
	axi_rd(A_ERRS); chk_eq(rd_data, 32'd0, "C7d: record replayed byte-exact, no faults");

	// C7c: REQ_CNT is CLAMPED at zero. An exhausted credit counter must read
	// exhausted -- unclamped it wrapped to 0xFFFFFFFF and the host's tick-heal
	// fallback then dispatched phantom sectors on every quiet poll slice.
	$display("C7c: REQ_CNT clamp...");
	axi_wr(A_REQCNT, 32'd1);
	publish(6'd2, 16'd2050);   wait_drained(6000); wait_consumed(200);
	axi_rd(A_REQCNT); chk_eq(rd_data, 32'd0, "C7c: REQ_CNT reaches zero");
	publish(6'd2, 16'd2050);   wait_drained(6000); wait_consumed(200);
	axi_rd(A_REQCNT); chk_eq(rd_data, 32'd0, "C7c: REQ_CNT STAYS zero (no wrap to 0xFFFFFFFF)");
	publish(6'd2, 16'd2050);   wait_drained(6000); wait_consumed(200);
	axi_rd(A_REQCNT); chk_eq(rd_data, 32'd0, "C7c: still clamped after further retires");

	$display("C7a: accepted bursts credit-checked: %0d (straggler-on-accept cycles: %0d)",
	         c7_credits, c7_coincide);
	check(c7_credits > 50, "C7a: the credit monitor actually ran");

	// -------------------------------------------------------------- C8
	// CDR-H1 reproduction hunt: the cd-serve --bench traffic pattern.
	// Same per-iteration sequence as CdRingWriter::publish() + the bench
	// loop (greenfield/tools/hwpass): TAIL read first, host-side modular
	// ring-full predicate on the LOCAL head mirror, counted-and-skipped on
	// FULL (no slot write, no HEAD store -- the early return), otherwise
	// slot write + HEAD delivery store back-to-back at bus speed.  2050-byte
	// data-class records only, the bench record shape.  On TOP of the
	// pattern (the read the real bench never performs) HEAD is read back
	// every iteration and must be the exact written mirror.
	$display("C8: BENCH traffic pattern (CDR-H1 hunt: %0d reps at bus speed)...", C8_REPS);
	axi_wr(A_CTRL, 32'h0000_0003);          // re-arm + clear oracle/faults
	repeat (60) @(negedge clk);
	c8_skips = 0; c8_published = 0; c8_polls = 0;
	for (i = 0; i < C8_REPS; i = i + 1) begin
		// host pause between bursts (~30 us of nothing on the bus)
		if ((i % 24) == 23) repeat (3000) @(negedge clk);
		// one LW TAIL read -- publish() reads TAIL FIRST -- under a
		// randomized RREADY stall (0..7 cycles of held response)
		axi_rd_stall(A_TAIL, $random(g_seed) & 7);
		c8_tail = rd_data[15:0];
		c8_used = head_v[15:0] - c8_tail;   // cd_ring_used: modular uint16
		if (c8_used >= 16'd16) begin
			// cd_ring_full -> CdPublishState::RingFull: counted, skipped,
			// NOTHING ELSE TOUCHED (publish()'s early return does not write
			// the slot, does not write HEAD -- and does not read it either)
			c8_skips = c8_skips + 1;
		end
		else begin
			publish(6'd2, 16'd2050);        // slot write + HEAD store, no wait
			c8_published = c8_published + 1;
		end
		// the HEAD readback monitor: the register must hold the mirror
		// bit-exact through the hammering -- reader mid-burst, ring full,
		// stalls, pauses, all of it
		axi_rd_stall(A_HEAD, $random(g_seed) & 3);
		c8_polls = c8_polls + 1;
		if (rd_data !== (head_v & 32'h0000FFFF)) begin
			errors = errors + 1;
			$display("FAIL @%0t: C8 HEAD readback %08x != mirror %04x (CDR-H1 shape%0s)",
			         $time, rd_data, head_v[15:0],
			         (rd_data == 32'd0) ? " -- READS ZERO" : "");
		end
		checks = checks + 1;
	end
	check(c8_skips >= 10, "C8: ring-full actually happened (the bench condition)");
	check(c8_published >= 16, "C8: publishes actually outran the drain");
	$display("C8: %0d published, %0d counted-and-skipped, %0d HEAD readbacks all exact",
	         c8_published, c8_skips, c8_polls);

	// while the backlog is still draining: a burst of back-to-back HEAD
	// reads with the reader FSM mid-record (bus-speed hammering, no gaps)
	i = 0;
	while (dut.estate !== 4'd4 && i < 100000) begin i = i + 1; @(posedge clk_ram); end
	check(i < 100000, "C8: caught the reader in E_DATA for the hammer burst");
	for (c8_j = 0; c8_j < 8; c8_j = c8_j + 1) begin
		axi_rd(A_HEAD);
		chk_eq(rd_data, head_v & 32'h0000FFFF, "C8: HEAD exact under back-to-back reads");
	end

	// -------------------------------------------------------------- C8b
	// The prime CDR-H1 suspect, fired for real UNDER the bench load: force
	// the E_DRAIN starvation watchdog (the C7b injection) while the backlog
	// drains, and scoreboard everything the watchdog is allowed to touch.
	// The drain pipeline is the replayer + the beat FIFO + the skipped
	// record's tail step + err_tmo.  head/ring_en/pending/req_lba/req_cnt/
	// gen are NOT the drain pipeline and must come through bit-exact.
	$display("C8b: E_DRAIN watchdog under bench load...");
	c8b_armed = 0;
	i = 0;
	while (!c8b_armed && i < 400000) begin
		@(posedge clk_ram); i = i + 1;
		if (dut.estate === 4'd4 && dut.exp_beats !== 9'd0) begin
			// clean sample point, then re-verify and fire in ZERO sim time so
			// no clock edge can move the FSM between the check and the force
			@(negedge clk);
			if (dut.estate === 4'd4 && dut.exp_beats !== 9'd0) begin
				s_head   = dut.head;    s_tail   = dut.tail;
				s_ren    = dut.ring_en; s_pend   = dut.pending;
				s_reqlba = dut.req_lba; s_reqcnt = dut.req_cnt;
				s_gen    = dut.gen;     s_errtmo = dut.err_tmo;
				s_trunc  = truncated_seen;
				expect_truncated = 1'b1;
				c8b_trace = 1'b1;
				if (vcd_armed) $dumpon;
				$display("  C8b @%0t INJECT: erase exp_beats=%0d (head=%04x tail=%04x ring_en=%b)",
				         $time, dut.exp_beats, s_head, s_tail, s_ren);
				c7_inject = 1'b1;
				force dut.exp_beats = 9'd0;
				c8b_armed = 1;
			end
		end
	end
	check(c8b_armed == 1, "C8b: reached E_DATA with beats outstanding");
	@(posedge clk_ram); @(posedge clk_ram);
	release dut.exp_beats;
	@(posedge clk_ram);
	c7_inject = 1'b0;
	// poll HEAD the whole way through the fire and the recovery: every read
	// must return the pre-fire mirror (no HEAD write is issued in between).
	// Recovery is detected on the SKIP's tail step -- monotonic, unmissable --
	// not on E_IDLE, which the next backlog record vacates within a cycle.
	// DIAG is polled alongside: the wedge must be VISIBLE from the ARM while
	// it is happening (the CDR-H1 lesson) -- estate == E_DRAIN must show.
	c9_drain_seen = 0;
	i = 0;
	while (dut.tail !== (s_tail + 16'd1) && i < 3000) begin
		i = i + 1;
		axi_rd_stall(A_HEAD, i & 3);
		chk_eq(rd_data, {16'd0, s_head}, "C8b: HEAD exact across the watchdog fire");
		axi_rd(A_DIAG);
		if (rd_data[3:0] === 4'd5) c9_drain_seen = c9_drain_seen + 1;
	end
	check(dut.tail === (s_tail + 16'd1), "C8b: watchdog skipped the damaged record");
	check(i > 0, "C8b: HEAD was actually polled across the fire");
	if (vcd_armed) $dumpoff;
	c8b_trace = 1'b0;
	// the scoreboard: the watchdog cleared the drain pipeline and NOTHING else
	@(negedge clk);
	chk_eq({16'd0, dut.head},  {16'd0, s_head},  "C8b: head UNTOUCHED by the watchdog");
	check(dut.ring_en === s_ren,      "C8b: ring_en untouched");
	check(dut.pending === s_pend,     "C8b: pending untouched");
	chk_eq(dut.req_lba, s_reqlba,     "C8b: req_lba unstepped (skip is not a retire)");
	chk_eq(dut.req_cnt, s_reqcnt,     "C8b: req_cnt unstepped (skip is not a retire)");
	chk_eq(dut.gen,     s_gen,        "C8b: gen untouched");
	check(dut.err_tmo === s_errtmo + 8'd1, "C8b: the fire is COUNTED in err_tmo");
	$display("  C8b @%0t RECOVERED: head=%04x tail=%04x err_tmo=%0d (was %0d)",
	         $time, dut.head, dut.tail, dut.err_tmo, s_errtmo);
	// let the short record close, then drain the rest of the bench backlog
	i = 0;
	while (truncated_seen == s_trunc && i < 20000) begin i = i + 1; @(negedge clk); end
	check(truncated_seen == s_trunc + 1, "C8b: damaged record delivered SHORT, then closed");
	expect_truncated = 1'b0;
	wait_drained(8000); wait_consumed(400);
	axi_rd(A_HEAD);
	chk_eq(rd_data, head_v & 32'h0000FFFF, "C8: HEAD exact after full drain");
	axi_rd(A_ERRS);
	chk_eq(rd_data, 32'h0100_0000, "C8: exactly the one injected timeout counted");

	// -------------------------------------------------------------- C9
	// DIAG observability (0x1140): the register the CDR-H1 investigation
	// did not have.  During the C8b wedge the poll loop above must have
	// SEEN the reader parked in E_DRAIN from the bus; here the settled
	// word decodes exactly -- estate idle, pstate idle, wd_fires counting
	// the one drain-watchdog fire and NOT the C4 header/data timeouts
	// (err_tmo aggregates those; wd_fires must not).
	$display("C9: DIAG observability (wedge seen from the bus %0d times)...", c9_drain_seen);
	check(c9_drain_seen > 0, "C9: E_DRAIN was READABLE from the ARM during the wedge");
	axi_rd(A_DIAG);
	chk_eq(rd_data, 32'h0000_0100, "C9: DIAG idle: estate 0, pstate 0, wd_fires 1");
	axi_rd(21'h001144);
	chk_eq(rd_data, 32'hDEADBEEF, "C9: 0x1144 stays unclaimed (H-1 default)");
	axi_rd(A_ID);
	chk_eq(rd_data, 32'h43445231, "C9: ID neighbor intact beside DIAG");

	// SUM_CLR clears the oracle and the fault counters
	axi_wr(A_CTRL, 32'h0000_0003);
	repeat (60) @(negedge clk);
	axi_rd(A_SUM);  chk_eq(rd_data, 32'd0, "SUM_CLR clears SUM");
	axi_rd(A_ERRS); chk_eq(rd_data, 32'd0, "SUM_CLR clears ERRS");
	axi_rd(A_DIAG); chk_eq(rd_data, 32'd0, "SUM_CLR clears wd_fires (C9)");

	// ------------------------------------------------------------- C9b
	// wd_fires counts the DRAIN watchdog ONLY.  A mutation that also
	// stepped wd_fires at the E_DATA beat-timeout site SURVIVED the
	// suite as first written: between the last SUM_CLR and the C9
	// decode check only the drain fire ever ran, so nothing pinned the
	// drain-only property against the other two err_tmo paths.  From
	// the just-cleared state: force a header response timeout (the C4
	// recipe) -- err_tmo must count it, wd_fires must NOT move, or the
	// register cannot tell a drain wedge from a dropped beat, which is
	// the whole reason DIAG exists.
	$display("C9b: wd_fires drain-only (non-drain timeout leaves it 0)...");
	model_drop_beats = 1'b1;
	write_slot(6'd2, 16'd100, head_v[15:0], MAGIC, 16'd100, 1'b0);
	head_v = head_v + 1;
	axi_wr(A_HEAD, head_v & 32'h0000FFFF);
	wait_drained(4000);
	model_drop_beats = 1'b0;
	axi_rd(A_ERRS);
	chk_eq(rd_data, 32'h0100_0000, "C9b: hdr_timeout counted in err_tmo");
	axi_rd(A_DIAG);
	chk_eq(rd_data, 32'd0, "C9b: wd_fires holds 0 -- the drain watchdog did not fire");
	// straggler drains through the injector; the next good record
	// replays clean and wd_fires still has not moved
	i = 0;
	while ((injector.pend_cnt != 9'd0) && (i < 8000)) begin
		i = i + 1;
		@(negedge clk_ram);
	end
	check(injector.pend_cnt == 9'd0, "C9b: straggler beat drained (no wedge)");
	repeat (50) @(negedge clk_ram);

	// second half: the E_DATA-site timeout (the header times out at the
	// E_HDR_WT site; the surviving mutant lived at the DATA-phase site,
	// which no other leg ever fires).  Let the header phase complete
	// cleanly, then stall a DATA chunk past the deadline: the replayer
	// has already begun, so the abort delivers the record SHORT (the
	// C7b/C8b truncation contract) -- and wd_fires still must not move.
	s_trunc = truncated_seen;
	expect_truncated = 1'b1;
	publish(6'd2, 16'd2050);
	// arm the stall only after the FIRST data beat has landed in the beat
	// FIFO: chunk-1 is then already accepted (streams clean), so the 3000-
	// cycle stall deterministically hits chunk-2's acceptance -- by which
	// time the replayer has delivered chunk-1's words, so the abort is a
	// mid-record truncation, never a zero-word no-op that would leave the
	// golden queue misaligned
	i = 0;
	while ((dut.bf_count == 0) && (i < 40000)) begin i = i + 1; @(negedge clk_ram); end
	check(dut.bf_count != 0, "C9b: chunk-1 data beat landed (header phase clean)");
	model_drop_beats = 1'b1;
	wait_drained(8000);
	model_drop_beats = 1'b0;
	i = 0;
	while (truncated_seen == s_trunc && i < 20000) begin i = i + 1; @(negedge clk); end
	check(truncated_seen == s_trunc + 1, "C9b: aborted record delivered short, then closed");
	expect_truncated = 1'b0;
	axi_rd(A_ERRS);
	chk_eq(rd_data, 32'h0200_0000, "C9b: data-phase timeout counted in err_tmo");
	axi_rd(A_DIAG);
	chk_eq(rd_data, 32'd0, "C9b: wd_fires holds 0 across BOTH non-drain timeout sites");
	i = 0;
	while ((injector.pend_cnt != 9'd0) && (i < 30000)) begin
		i = i + 1;
		@(negedge clk_ram);
	end
	check(injector.pend_cnt == 9'd0, "C9b: data-phase stragglers drained (no wedge)");
	repeat (50) @(negedge clk_ram);

	// recovery: the very next good record replays byte-exact and the
	// diagnostic word still reads clean
	publish(6'd2, 16'd2050);
	wait_drained(3000); wait_consumed(100);
	axi_rd(A_DIAG);
	chk_eq(rd_data, 32'd0, "C9b: wd_fires still 0 after recovery");

	// ------------------------------------------------------------- C10a
	// The INDEX half of the OPEN-CDR-12 predicate.  C3's counterexamples are
	// all index 2 (len 12, len 2354), so they pin the LENGTH term only: drop
	// the index term from the fabric and C3 still passes.  The sharp shape is
	// the other diagonal -- a record that is NOT index 2 but IS exactly the
	// cooked-sector length.  index 3 rides the CDDA path, and a 2050-byte
	// audio burst is a legal frame there; it must replay byte-exact down the
	// audio select and leave the request pair alone.
	$display("C10a: predicate index term (non-index-2 at the sector length)...");
	axi_wr(A_REQLBA, 32'h0000_1400);
	axi_wr(A_REQCNT, 32'd6);
	repeat (20) @(negedge clk);
	publish(6'd2, 16'd2050);     // data-class: steps
	publish(6'd3, 16'd2050);     // NOT index 2, sector length: must NOT step
	publish(6'd4, 16'd2050);     // NOT index 2, sector length: must NOT step
	publish(6'd2, 16'd2050);     // data-class again: steps
	wait_drained(20000); wait_consumed(400);
	axi_rd(A_REQLBA);
	chk_eq(rd_data, 32'h0000_1402, "C10a: REQ_LBA stepped by the two index-2 records only");
	axi_rd(A_REQCNT);
	chk_eq(rd_data, 32'd4,         "C10a: REQ_CNT decremented twice, not four times");

	// ------------------------------------------------------------- C10b
	// The predicate is on the WHOLE header index byte.  hdr[39:32] is the
	// host's uint8_t io_index, and the host's normative data-class rule
	// (cdring.h cd_record_is_data_class) compares all eight bits.  A header
	// index byte of 0x42 has bit 6 set: it is not index 2 to the ARM, so the
	// ARM does not count it -- and the fabric must not either, or the two
	// ends disagree about what a served sector is, which is the exact class
	// of drift OPEN-CDR-12 exists to close.  Replay is unaffected: cdr_index
	// is 6 bits by construction and the tap still routes it to the data
	// select, so the record must arrive byte-exact.
	$display("C10b: predicate uses the FULL index byte (0x42 is not index 2)...");
	// seed the pair rather than inheriting it: a REQ_CNT left at zero by the
	// C7c clamp leg would make "does not decrement" pass for the wrong reason
	axi_wr(A_REQLBA, 32'h0000_1500);
	axi_wr(A_REQCNT, 32'd7);
	repeat (20) @(negedge clk);
	axi_rd(A_REQLBA); c10_lba  = rd_data;
	axi_rd(A_REQCNT); c10_cnt  = rd_data;
	axi_rd(A_ERRS);   c10_errs = rd_data;   // C9b's two timeouts still stand here
	write_slot(6'd2, 16'd2050, head_v[15:0], MAGIC, 16'd2050, 1'b1);
	c10_slot = head_v & 15;
	ddr_mem[(c10_slot + 1) * 512][39:32] = 8'h42;   // index byte, bit 6 set
	head_v = head_v + 1;
	axi_wr(A_HEAD, head_v & 32'h0000FFFF);
	wait_drained(8000); wait_consumed(200);
	axi_rd(A_REQLBA);
	chk_eq(rd_data, c10_lba, "C10b: index byte 0x42 does NOT step REQ_LBA");
	axi_rd(A_REQCNT);
	chk_eq(rd_data, c10_cnt, "C10b: index byte 0x42 does NOT decrement REQ_CNT");
	axi_rd(A_ERRS);
	chk_eq(rd_data, c10_errs, "C10b: ...and it is not a fault either -- it replayed clean");

	// ------------------------------------------------------------- C10c
	// A retire must not survive a core reset.  The clk_ddr half is
	// reset-independent by design, so a record already draining when the core
	// is reset finishes replaying and still steps TAIL; its retire toggle then
	// crosses into a clk domain where reset has just zeroed REQ_LBA/REQ_CNT.
	// If that event lands after the zeroing, the ARM's freshly reset credit
	// pair is stepped for a record from the previous session.
	$display("C10c: retire vs core reset...");
	axi_wr(A_REQLBA, 32'h0000_2000);
	axi_wr(A_REQCNT, 32'd9);
	repeat (20) @(negedge clk);
	publish(6'd2, 16'd2050);
	i = 0;
	while ((dut.estate !== 4'd5) && (i < 400000)) begin i = i + 1; @(posedge clk_ram); end
	check(i < 400000, "C10c: record reached E_DRAIN (replay in flight)");
	c10_tail0 = dut.tail;
	@(negedge clk); reset = 1'b1;
	i = 0;
	while ((dut.tail === c10_tail0) && (i < 400000)) begin i = i + 1; @(posedge clk_ram); end
	check(dut.tail === (c10_tail0 + 16'd1),
	      "C10c: the in-flight record still retired (clk_ddr half is reset-independent)");
	repeat (400) @(negedge clk);         // the rt CDC edge lands inside the reset
	@(negedge clk); reset = 1'b0;
	repeat (60) @(negedge clk);
	axi_rd(A_REQLBA);
	chk_eq(rd_data, 32'd0, "C10c: REQ_LBA is the reset default -- the stale retire was dropped");
	axi_rd(A_REQCNT);
	chk_eq(rd_data, 32'd0, "C10c: REQ_CNT is the reset default (clamp holds it at zero)");
	axi_rd(A_CTRL);
	check(rd_data[0] === 1'b0, "C10c: core reset dropped RING_EN (legacy fallback)");
	axi_rd(A_HEAD);
	chk_eq(rd_data & 32'h0000FFFF, head_v & 32'h0000FFFF,
	       "C10c: HEAD SURVIVES the reset (free-running pair, host-owned)");
	axi_rd(A_TAIL);
	chk_eq(rd_data & 32'h0000FFFF, head_v & 32'h0000FFFF,
	       "C10c: TAIL still paired with HEAD -- idle stays idle across reset");
	// re-arm and re-seed: accounting is exact again, from the ARM's numbers
	axi_wr(A_CTRL, 32'h0000_0001);
	axi_wr(A_REQLBA, 32'h0000_3000);
	axi_wr(A_REQCNT, 32'd4);
	repeat (40) @(negedge clk);
	publish(6'd2, 16'd2050);
	wait_drained(8000); wait_consumed(200);
	axi_rd(A_REQLBA);
	chk_eq(rd_data, 32'h0000_3001, "C10c: exactly one step after re-arm");
	axi_rd(A_REQCNT);
	chk_eq(rd_data, 32'd3,         "C10c: exactly one decrement after re-arm");

	if (errors == 0)
		$display("READER-TB: PASS (%0d checks, %0d records replayed byte-exact, %0d emu reads routed)",
		         checks, con_n, emu_reads_ok);
	else
		$display("READER-TB: FAIL (%0d of %0d checks)", errors, checks);
	$finish;
end

// global watchdog: nothing in this chain is allowed to hang
initial begin
	#80000000;  // 80 ms
	$display("FATAL: global watchdog expired");
	$display("READER-TB: FAIL (hang)");
	$finish;
end

endmodule
