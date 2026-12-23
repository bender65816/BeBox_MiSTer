derive_pll_clocks
derive_clock_uncertainty

# Core PLL domains (clk_cpu, clk_sys, clk_ddr, clk_vid) are asynchronous to
# all MiSTer framework clocks (pll_hdmi, pll_audio, spi_sck, hdmi_sck,
# h2f_user0_clk, FPGA_CLK*_50) and to each other. Single-group -asynchronous
# decouples each domain from every other clock in the design (including spi_sck).
set_clock_groups -asynchronous -group [get_clocks {emu|u_pll_cpu|u_pll_cpu|*|divclk}]
set_clock_groups -asynchronous -group [get_clocks {emu|pll|*[0].*|divclk}]
set_clock_groups -asynchronous -group [get_clocks {emu|pll|*[1].*|divclk}]
set_clock_groups -asynchronous -group [get_clocks {emu|pllv|*|divclk}]

set_false_path -to [get_keepers {*_meta*}]

# Tighten pll_hdmi (148.5 MHz 1080p60 / 185.2 MHz 1440p60 ascal) and clk_cpu
# (92.31 MHz nominal -> 100-133 MHz Turbo headroom) setup targets during Fitter.
if {[info exists ::TimeQuestInfo(nameofexecutable)] && $::TimeQuestInfo(nameofexecutable) eq "quartus_fit"} {
    set_clock_uncertainty -add -setup 1.050 -from [get_clocks {pll_hdmi|pll_hdmi_inst|altera_pll_i|*[0].*|divclk}] -to [get_clocks {pll_hdmi|pll_hdmi_inst|altera_pll_i|*[0].*|divclk}]
    set_clock_uncertainty -add -setup 0.200 -from [get_clocks {emu|u_pll_cpu|u_pll_cpu|*|divclk}] -to [get_clocks {emu|u_pll_cpu|u_pll_cpu|*|divclk}]
}
