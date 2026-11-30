derive_pll_clocks
derive_clock_uncertainty

# core specific constraints

# None. The V35 (rtl/V35) takes a clock enable that can be high on consecutive clk_sys clocks
# (the catch-up after a ROM stall, rtl/m72.v), so it is timed single-cycle, as on M90.
