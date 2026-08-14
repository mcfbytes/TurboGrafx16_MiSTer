derive_pll_clocks
derive_clock_uncertainty

set_multicycle_path -from {emu|sdram|*} -to [get_clocks {*|pll|pll_inst|altera_pll_i|*[1].*|divclk}] -start -setup 2
set_multicycle_path -from {emu|sdram|*} -to [get_clocks {*|pll|pll_inst|altera_pll_i|*[1].*|divclk}] -start -hold 1
set_multicycle_path -from {emu|ddram|*} -to [get_clocks {*|pll|pll_inst|altera_pll_i|*[1].*|divclk}] -start -setup 2
set_multicycle_path -from {emu|ddram|*} -to [get_clocks {*|pll|pll_inst|altera_pll_i|*[1].*|divclk}] -start -hold 1

# --- Wave-P CD-over-AXI ring (MISTER_CD_RING) CDC posture -------------------
# New crossings introduced by sys/mister_cd_ring.v / cdr_emu_tap:
#  * clk_100m (h2f_user0_clk) <-> clk_ram and <-> clk_sys: already CUT by
#    sys_top.sdc's -exclusive clock groups (h2f_user0_clk sits in its own
#    group).  Every such crossing is a single-bit toggle/level through
#    attributed 2-FF synchronizers, or a multi-bit bundle under a
#    toggle-handshake capture (value registered and stable while the
#    handshake transits) -- no constraint is required or possible across
#    -exclusive groups; SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS
#    protects the chains from retiming/duplication.
#  * clk_ram -> clk_sys (the cdr_async_fifo word stream and framing bits):
#    both clocks are divclks of the SAME core PLL and share one exclusive
#    group, so these paths are timed normally at the derived relationship.
#  * mister_ddr_injector is single-clock on ram_clk; the emu|ddram
#    multicycle exceptions above keep their anchor cells because ddram.sv
#    is not edited.  Injector timing closure on the real fitter is
#    OPEN-CDR-4 -- check the fitter report before the first program.
# ----------------------------------------------------------------------------

set_multicycle_path -from {emu|psg_filter|*} -setup 3
set_multicycle_path -from {emu|psg_filter|*} -hold 2
set_multicycle_path -from {emu|adpcm_filter|*} -setup 3
set_multicycle_path -from {emu|adpcm_filter|*} -hold 2

set_false_path -from {emu|use_sdr}
