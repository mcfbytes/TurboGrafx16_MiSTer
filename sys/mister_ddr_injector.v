//============================================================================
//  mister_ddr_injector.v  --  2-way Avalon-MM burst arbiter (Wave-P
//  milestone 1), sited in sys_top.v BETWEEN the emu DDRAM_* port wires and
//  sysmem ram1.  It lets the CD ring reader (mister_cd_ring) share the
//  core's single f2sdram master without editing ddram.sv or the emu's
//  ROM-fetch path (all three sysmem f2sdram masters are taken; the study
//  and design pinned this siting -- design section 5.2).
//
//  Policy:
//   * The emu has STRICT priority: its commands pass combinationally
//     whenever no ring command occupies the bus.  The ring issues only in
//     gaps -- emu command lines idle THIS cycle and nothing outstanding.
//   * The ring reads in bursts of up to 32 beats (256 B, ~0.37 us of port
//     occupancy at 85.9 MHz).  Worst-case added latency for an emu access
//     is one ring burst; ddram.sv's cache + ce_rom pacing absorb it
//     (measured, not assumed: measurement M-6).
//   * One read outstanding in the pipe, ever (both upstream masters are
//     single-outstanding by construction -- ddram.sv is burst-1; the ring
//     reader waits for its burst to finish).  DOUT_READY routing is a
//     1-bit owner tag; an emu read that would overlap a pending ring burst
//     is simply held with waitrequest until the beats return.
//   * Once a ring command is presented it is HELD until accepted -- the
//     command mux never switches under an asserted waitrequest, so the
//     slave never sees a command mutate mid-handshake.
//   * Writes are emu-only (the ring never writes) and pass whenever the
//     command bus is free; they do not disturb read-return routing.
//
//  No reset: like the pilot bus blocks this uses initializers only, so its
//  state can never be wedged by the reset controller and macro-on behavior
//  is reset-independent.  Macro-off (MISTER_CD_RING undefined) this module
//  is not instantiated and the port wires revert to the stock continuous
//  assignments -- GO-3 by construction.
//============================================================================

module mister_ddr_injector
(
	input             clk,             // ram_clk (emu clk_ram)

	// emu-facing slave (the DDRAM_* port group of the emu instance)
	input      [28:0] emu_address,
	input       [7:0] emu_burstcount,
	input             emu_read,
	input             emu_write,
	input      [63:0] emu_writedata,
	input       [7:0] emu_byteenable,
	output            emu_waitrequest,
	output     [63:0] emu_readdata,
	output            emu_readdatavalid,

	// ring-reader-facing slave (mister_cd_ring's DDR read master)
	input      [28:0] ring_address,
	input       [7:0] ring_burstcnt,
	input             ring_read,
	output            ring_waitrequest,
	output            ring_readdatavalid,
	// (read data rides the shared mem_readdata bus)

	// memory-facing master (sysmem ram1)
	output     [28:0] mem_address,
	output      [7:0] mem_burstcount,
	output            mem_read,
	output            mem_write,
	output     [63:0] mem_writedata,
	output      [7:0] mem_byteenable,
	input             mem_waitrequest,
	input      [63:0] mem_readdata,
	input             mem_readdatavalid
);

localparam OWNER_EMU  = 1'b0;
localparam OWNER_RING = 1'b1;

reg       ring_cmd_active = 1'b0;   // ring command occupies the command bus
reg       pend_owner      = OWNER_EMU;
reg [8:0] pend_cnt        = 9'd0;   // read beats not yet returned

wire pend_idle = (pend_cnt == 9'd0);
wire emu_cmd   = emu_read | emu_write;

// emu read is held off while ring beats are outstanding (owner routing is
// a single tag, so reads never interleave across owners)
wire emu_rd_blocked = emu_read & ~pend_idle & (pend_owner == OWNER_RING);

// ring grant: only into a true gap, one burst at a time
wire ring_grant = ring_read & ~emu_cmd & ~ring_cmd_active & pend_idle;

// command mux (held stable while waitrequested by construction:
// ring_cmd_active only clears on accept; emu holds its own command)
assign mem_address    = ring_cmd_active ? ring_address  : emu_address;
assign mem_burstcount = ring_cmd_active ? ring_burstcnt : emu_burstcount;
assign mem_read       = ring_cmd_active ? 1'b1          : (emu_read & ~emu_rd_blocked);
assign mem_write      = ring_cmd_active ? 1'b0          : emu_write;
assign mem_writedata  = emu_writedata;
assign mem_byteenable = ring_cmd_active ? 8'hFF         : emu_byteenable;

assign emu_waitrequest  = ring_cmd_active | emu_rd_blocked | mem_waitrequest;
assign ring_waitrequest = ~(ring_cmd_active & ~mem_waitrequest);

// read-return routing by the single owner tag
assign emu_readdata       = mem_readdata;
assign emu_readdatavalid  = mem_readdatavalid & (pend_owner == OWNER_EMU);
assign ring_readdatavalid = mem_readdatavalid & (pend_owner == OWNER_RING);

wire mem_rd_accept = mem_read & ~mem_waitrequest;

always @(posedge clk) begin
	if (!ring_cmd_active) ring_cmd_active <= ring_grant;
	else if (!mem_waitrequest) ring_cmd_active <= 1'b0;

	if (mem_rd_accept) begin
		pend_owner <= ring_cmd_active ? OWNER_RING : OWNER_EMU;
		pend_cnt   <= {1'b0, mem_burstcount}
		              - (mem_readdatavalid ? 9'd1 : 9'd0)
		              + (pend_idle ? 9'd0 : pend_cnt);
	end
	else if (mem_readdatavalid && !pend_idle) pend_cnt <= pend_cnt - 9'd1;
end

endmodule
