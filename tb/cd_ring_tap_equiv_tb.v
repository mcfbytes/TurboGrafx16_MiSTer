//============================================================================
//  tb/cd_ring_tap_equiv_tb.v  --  cdr_emu_tap knob-off equivalence probes
//
//  The GO-3 obligation at the emu splice: while the ring is not negotiated
//  on, the five cdd_* deserializer inputs must be combinationally
//  IDENTICAL to the legacy hps_io signals -- cycle-for-cycle, bit-for-bit,
//  under arbitrary legacy traffic.  And the moment the ring IS on, legacy
//  noise must be fully isolated (only replayed ring words pass), the mode
//  must only flip at a download-idle boundary, and the credit toggle must
//  be gated by the negotiated mode in BOTH directions.
//
//  Run (Icarus):
//    iverilog -g2012 -s cd_ring_tap_equiv_tb -o cd_ring_tap_equiv_tb.vvp \
//        sys/mister_cd_ring.v tb/cd_ring_tap_equiv_tb.v
//    vvp cd_ring_tap_equiv_tb.vvp
//
//  Coverage:
//   E1  knob-off identity: 10^4 random legacy vectors (wr/dout/downloads
//       toggling arbitrarily), outputs sampled every clk_sys cycle ==
//       inputs, and cd_dat_req edges toggle NOTHING on cdr_credit.
//   E2  enable discipline: cdr_enable asserting MID-download does not flip
//       the mux until the download drops (boundary-only select).
//   E3  ring-on isolation: legacy noise does not reach cdd_* while a ring
//       record replays; the replayed words arrive intact and framed by the
//       correct index select; credit edges now toggle cdr_credit.
//   E4  knob back off: after disable at idle, identity holds again.
//============================================================================

`timescale 1ns/1ps

module cd_ring_tap_equiv_tb;

// clk_sys derived from clk_ram by /2, the real same-PLL relationship
reg clk_ram = 1'b0;
always #5.82 clk_ram = ~clk_ram;
reg clk_sys = 1'b0;
always @(posedge clk_ram) clk_sys = ~clk_sys;

// ring stream side (driven like mister_cd_ring's replayer: paced words)
reg [15:0] s_dout   = 16'd0;
reg        s_strobe = 1'b0;
reg  [5:0] s_index  = 6'd0;
reg        s_dl     = 1'b0;
reg        s_en     = 1'b0;

// legacy side
reg        l_wr   = 1'b0;
reg [15:0] l_dout = 16'd0;
reg        l_data = 1'b0, l_audio = 1'b0, l_sub = 1'b0;
reg        l_req  = 1'b0;      // cd_dat_req

wire        cdd_wr;
wire [15:0] cdd_dout;
wire        cdd_data_dl, cdd_audio_dl, cdd_sub_dl;
wire        ring_en_sys, cdr_credit;

cdr_emu_tap dut
(
	.clk_sys(clk_sys),

	.clk_stream(clk_ram),
	.cdr_dout(s_dout),
	.cdr_strobe(s_strobe),
	.cdr_index(s_index),
	.cdr_download(s_dl),
	.cdr_enable(s_en),

	.cd_dat_req(l_req),
	.cdr_credit(cdr_credit),

	.ioctl_wr(l_wr),
	.ioctl_dout(l_dout),
	.cd_data_download(l_data),
	.cd_audio_download(l_audio),
	.cd_subcode_download(l_sub),

	.cdd_wr(cdd_wr),
	.cdd_dout(cdd_dout),
	.cdd_data_dl(cdd_data_dl),
	.cdd_audio_dl(cdd_audio_dl),
	.cdd_sub_dl(cdd_sub_dl),

	.ring_en_sys(ring_en_sys)
);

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

// identity probe: sampled at the falling edge of every clk_sys cycle
task probe_identity;
	input [79*8:1] msg;
	begin
		checks = checks + 1;
		if ((cdd_wr       !== l_wr)    ||
		    (cdd_dout     !== l_dout)  ||
		    (cdd_data_dl  !== l_data)  ||
		    (cdd_audio_dl !== l_audio) ||
		    (cdd_sub_dl   !== l_sub)) begin
			errors = errors + 1;
			$display("FAIL @%0t: %0s", $time, msg);
		end
	end
endtask

// paced ring word (16 clk_ram apart, like the replayer)
task ring_word;
	input [15:0] w;
	begin
		@(negedge clk_ram);
		s_dout   = w;
		s_strobe = 1'b1;
		@(negedge clk_ram);
		s_strobe = 1'b0;
		repeat (15) @(negedge clk_ram);
	end
endtask

integer i;
integer got_words;
reg [15:0] got [0:15];
reg        credit0;

// ring-word capture (what the deserializer would consume in ring mode)
always @(posedge clk_sys) begin
	if (ring_en_sys && cdd_wr && (cdd_data_dl | cdd_audio_dl | cdd_sub_dl)) begin
		got[got_words[3:0]] <= cdd_dout;
		got_words <= got_words + 1;
	end
end

initial begin
	$display("== cd_ring_tap_equiv_tb ==");
	got_words = 0;

	// E1: knob-off identity under random legacy traffic
	repeat (20) @(negedge clk_sys);
	check(ring_en_sys === 1'b0, "E1: ring off at power-up");
	credit0 = cdr_credit;
	for (i = 0; i < 10000; i = i + 1) begin
		@(negedge clk_sys);
		l_wr    = $random;
		l_dout  = $random;
		l_data  = $random;
		l_audio = $random;
		l_sub   = $random;
		l_req   = $random;
		#1 probe_identity("E1: knob-off identity violated");
	end
	l_wr = 0; l_data = 0; l_audio = 0; l_sub = 0; l_req = 0;
	check(cdr_credit === credit0, "E1: credit toggle gated while off");

	// E2: enable mid-download must NOT flip the mux until idle
	@(negedge clk_sys);
	l_data = 1'b1;                       // a legacy download in flight
	repeat (4) @(negedge clk_sys);
	s_en = 1'b1;                         // ring negotiated on mid-transfer
	repeat (20) @(negedge clk_sys);
	check(ring_en_sys === 1'b0, "E2: select held during active download");
	#1 probe_identity("E2: identity holds during held select");
	l_data = 1'b0;                       // idle boundary
	repeat (10) @(negedge clk_sys);
	check(ring_en_sys === 1'b1, "E2: select flips at the idle boundary");

	// E3: ring-on isolation + intact replay
	// legacy noise must not reach cdd_* now
	l_wr = 1'b1; l_dout = 16'hDEAD; l_data = 1'b1;
	repeat (10) @(negedge clk_sys);
	check(cdd_wr === 1'b0,      "E3: legacy wr isolated in ring mode");
	check(cdd_data_dl === 1'b0, "E3: legacy download isolated in ring mode");
	l_wr = 1'b0; l_data = 1'b0;
	// frame a 4-word record at index 3 (CDDA), replayer-shaped
	got_words = 0;
	@(negedge clk_ram); s_index = 6'd3;
	repeat (8) @(negedge clk_ram);
	s_dl = 1'b1;
	repeat (64) @(negedge clk_ram);
	ring_word(16'h8801);
	ring_word(16'h1111);
	ring_word(16'h2222);
	ring_word(16'h3333);
	repeat (256) @(negedge clk_ram);
	s_dl = 1'b0;
	repeat (32) @(negedge clk_sys);
	check(got_words == 4, "E3: all 4 ring words delivered exactly once");
	check(got[0] === 16'h8801 && got[1] === 16'h1111 &&
	      got[2] === 16'h2222 && got[3] === 16'h3333,
	      "E3: ring words byte-exact in order");
	// the index select framed them as CDDA
	// (checked live: sample during the next record)
	got_words = 0;
	@(negedge clk_ram); s_index = 6'd2;
	repeat (8) @(negedge clk_ram);
	s_dl = 1'b1;
	repeat (64) @(negedge clk_ram);
	@(negedge clk_sys);
	check(cdd_data_dl === 1'b1 && cdd_audio_dl === 1'b0 && cdd_sub_dl === 1'b0,
	      "E3: index 2 selects the data download line");
	ring_word(16'hAAAA);
	repeat (256) @(negedge clk_ram);
	s_dl = 1'b0;
	repeat (32) @(negedge clk_sys);
	check(got_words == 1, "E3: second record delivered");
	// credit passes in ring mode
	credit0 = cdr_credit;
	@(negedge clk_sys); l_req = 1'b1;
	repeat (4) @(negedge clk_sys); l_req = 1'b0;
	repeat (4) @(negedge clk_sys);
	check(cdr_credit !== credit0, "E3: credit toggles in ring mode");

	// E4: knob back off at idle -> identity returns
	s_en = 1'b0;
	repeat (10) @(negedge clk_sys);
	check(ring_en_sys === 1'b0, "E4: disabled at idle boundary");
	for (i = 0; i < 2000; i = i + 1) begin
		@(negedge clk_sys);
		l_wr    = $random;
		l_dout  = $random;
		l_data  = $random;
		l_audio = $random;
		l_sub   = $random;
		#1 probe_identity("E4: identity violated after re-disable");
	end

	if (errors == 0) $display("TAP-EQUIV-TB: PASS (%0d checks)", checks);
	else             $display("TAP-EQUIV-TB: FAIL (%0d of %0d checks)", errors, checks);
	$finish;
end

endmodule
