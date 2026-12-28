# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
VERILATOR ?= verilator
VFLAGS    := -Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME --cc --exe --build -j 0 -O3 -CFLAGS "-O3 -march=native" --x-assign fast --x-initial fast

RTL_DIR   := ../rtl
BUILD_DIR := build

CPU_RTL := \
	$(RTL_DIR)/cpu/ppc603e_pkg.sv \
	$(RTL_DIR)/cpu/ppc603e_alu.sv \
	$(RTL_DIR)/cpu/ppc603e_mmu.sv \
	$(RTL_DIR)/cpu/ppc603e_fpu.sv \
	$(RTL_DIR)/cpu/ppc603e_caches.sv \
	$(RTL_DIR)/cpu/ppc603e_core.sv

CLUSTER_RTL := \
	$(CPU_RTL) \
	$(RTL_DIR)/chipset/shared_fpu_arb.sv \
	$(RTL_DIR)/chipset/bebox_glue.sv \
	$(RTL_DIR)/chipset/flash_29f016.sv \
	$(RTL_DIR)/chipset/coherent_l2_cache.sv \
	$(RTL_DIR)/chipset/mpc105_eagle.sv \
	$(RTL_DIR)/chipset/bebox_cpu_cluster.sv

.PHONY: all clean cpu_tests bench_tests golden_trace smp_tests rom_nub_test audio_tests io_tests net_tests cdc_tests torture_tests full_sim

all: cpu_tests bench_tests smp_tests audio_tests io_tests net_tests

$(BUILD_DIR)/tb_ppc603e: $(CPU_RTL) tb_ppc603e.cpp
	@mkdir -p $(BUILD_DIR)
	$(VERILATOR) $(VFLAGS) --Mdir $(BUILD_DIR)/obj_cpu --top-module ppc603e_core $(CPU_RTL) tb_ppc603e.cpp -o $(abspath $(BUILD_DIR)/tb_ppc603e)

$(BUILD_DIR)/test_ppc603e.bin: tests/ppc603e_rom.ld tests/test_ppc603e.S tests/test_ppc603e_c.c
	@mkdir -p $(BUILD_DIR)
	./tools/build_ppc_test.py tests/ppc603e_rom.ld tests/test_ppc603e.S tests/test_ppc603e_c.c -o $(BUILD_DIR)/test_ppc603e.bin

cpu_tests: $(BUILD_DIR)/tb_ppc603e $(BUILD_DIR)/test_ppc603e.bin
	$(BUILD_DIR)/tb_ppc603e $(BUILD_DIR)/test_ppc603e.bin

$(BUILD_DIR)/test_ppc603e_bench.bin: tests/ppc603e_rom.ld tests/bench_start.S tests/test_ppc603e_bench.c
	@mkdir -p $(BUILD_DIR)
	./tools/build_ppc_test.py tests/ppc603e_rom.ld tests/bench_start.S tests/test_ppc603e_bench.c -o $(BUILD_DIR)/test_ppc603e_bench.bin

bench_tests: $(BUILD_DIR)/tb_ppc603e $(BUILD_DIR)/test_ppc603e_bench.bin
	$(BUILD_DIR)/tb_ppc603e $(BUILD_DIR)/test_ppc603e_bench.bin 5000000

GOLDEN_TRACE ?= $(BUILD_DIR)/test_ppc603e.golden

golden_trace: $(BUILD_DIR)/tb_ppc603e $(BUILD_DIR)/test_ppc603e.bin
	PPC_DUMP_TRACE=$(GOLDEN_TRACE) $(BUILD_DIR)/tb_ppc603e $(BUILD_DIR)/test_ppc603e.bin
	PPC_VERIFY_TRACE=$(GOLDEN_TRACE) $(BUILD_DIR)/tb_ppc603e $(BUILD_DIR)/test_ppc603e.bin

$(BUILD_DIR)/tb_phase2_smp: $(CLUSTER_RTL) tb_phase2_smp.cpp
	@mkdir -p $(BUILD_DIR)
	$(VERILATOR) $(VFLAGS) --Mdir $(BUILD_DIR)/obj_smp --top-module bebox_cpu_cluster $(CLUSTER_RTL) tb_phase2_smp.cpp -o $(abspath $(BUILD_DIR)/tb_phase2_smp)

$(BUILD_DIR)/test_smp_dual.bin: tests/ppc603e_rom.ld tests/test_smp_dual.S
	@mkdir -p $(BUILD_DIR)
	./tools/build_ppc_test.py tests/ppc603e_rom.ld tests/test_smp_dual.S -o $(BUILD_DIR)/test_smp_dual.bin

smp_tests: $(BUILD_DIR)/tb_phase2_smp $(BUILD_DIR)/test_smp_dual.bin
	$(BUILD_DIR)/tb_phase2_smp $(BUILD_DIR)/test_smp_dual.bin

rom_nub_test: $(BUILD_DIR)/tb_phase2_smp
	BEBOX_SKIP_MEMTEST=1 $(BUILD_DIR)/tb_phase2_smp ../roms/bootnub.rom ../roms/r3.rom 12000000

clean:
	rm -rf obj_dir $(BUILD_DIR)

FULL_RTL := \
	$(CLUSTER_RTL) \
	$(RTL_DIR)/chipset/bebox_cdc_bridges.sv \
	$(RTL_DIR)/chipset/blinkenlights_hud.sv \
	$(RTL_DIR)/chipset/bebox_enet_bridge.sv \
	$(RTL_DIR)/pci/pci_fabric.sv \
	$(RTL_DIR)/pci/i82378zb_sio.sv \
	$(RTL_DIR)/pci/scsi_cdda_engine.sv \
	$(RTL_DIR)/pci/ncr53c810_scsi.sv \
	$(RTL_DIR)/pci/clgd5434_pci_svga.sv \
	$(RTL_DIR)/pci/dec21040_tulip.sv \
	$(RTL_DIR)/isa/uart_16550.sv \
	$(RTL_DIR)/isa/i82091aa_superio.sv \
	$(RTL_DIR)/isa/kbdc_8042.sv \
	$(RTL_DIR)/isa/rtc_bq3285.sv \
	$(RTL_DIR)/isa/cs4231a_tables.sv \
	$(RTL_DIR)/isa/cs4231a_wss.sv \
	$(RTL_DIR)/isa/bebox_audio_io.sv \
	$(RTL_DIR)/isa/tl16c554_quad_uart.sv \
	$(RTL_DIR)/isa/bebox_geekport.sv \
	$(RTL_DIR)/bebox_top.sv

AUDIO_RTL := \
	$(RTL_DIR)/isa/cs4231a_tables.sv \
	$(RTL_DIR)/isa/cs4231a_wss.sv \
	$(RTL_DIR)/isa/bebox_audio_io.sv \
	tb_audio_harness.sv

$(BUILD_DIR)/tb_cs4231a_audio: $(AUDIO_RTL) tb_cs4231a_audio.cpp
	@mkdir -p $(BUILD_DIR)
	$(VERILATOR) $(VFLAGS) --Mdir $(BUILD_DIR)/obj_audio --top-module tb_audio_harness $(AUDIO_RTL) tb_cs4231a_audio.cpp -o $(abspath $(BUILD_DIR)/tb_cs4231a_audio)

audio_tests: $(BUILD_DIR)/tb_cs4231a_audio
	$(BUILD_DIR)/tb_cs4231a_audio

SIM_CLK_HZ ?= 33333333

$(BUILD_DIR)/tb_bebox_full: $(FULL_RTL) tb_bebox_full.cpp
	@mkdir -p $(BUILD_DIR)
	$(VERILATOR) $(VFLAGS) -GCLK_SYS_HZ=$(SIM_CLK_HZ) -GNVRAM_AUTOSAVE_CYC=4096 --Mdir $(BUILD_DIR)/obj_full --top-module bebox_top $(FULL_RTL) tb_bebox_full.cpp -o $(abspath $(BUILD_DIR)/tb_bebox_full)

$(BUILD_DIR)/test_bebox_io.bin: tests/ppc603e_rom.ld tests/test_bebox_io.c
	@mkdir -p $(BUILD_DIR)
	./tools/build_ppc_test.py tests/ppc603e_rom.ld tests/test_bebox_io.c -o $(BUILD_DIR)/test_bebox_io.bin
	@test $$(wc -c < $(BUILD_DIR)/test_bebox_io.bin) -le 16384 || (echo "ERROR: test_bebox_io.bin exceeds 16384-byte Boot Nub RAM" >&2; exit 1)

io_tests: $(BUILD_DIR)/tb_bebox_full $(BUILD_DIR)/test_bebox_io.bin
	BEBOX_IO_SELFTEST=1 $(BUILD_DIR)/tb_bebox_full $(BUILD_DIR)/test_bebox_io.bin $(BUILD_DIR)/test_bebox_io.bin 6000000 $(BUILD_DIR)/bebox_io_test.ppm

$(BUILD_DIR)/tb_bebox_net: $(FULL_RTL) tb_bebox_net.cpp
	@mkdir -p $(BUILD_DIR)
	$(VERILATOR) $(VFLAGS) -GCLK_SYS_HZ=$(SIM_CLK_HZ) --Mdir $(BUILD_DIR)/obj_net --top-module bebox_top $(FULL_RTL) tb_bebox_net.cpp -o $(abspath $(BUILD_DIR)/tb_bebox_net)

$(BUILD_DIR)/test_bebox_net.bin: tests/ppc603e_rom.ld tests/test_bebox_net.c
	@mkdir -p $(BUILD_DIR)
	./tools/build_ppc_test.py tests/ppc603e_rom.ld tests/test_bebox_net.c -o $(BUILD_DIR)/test_bebox_net.bin

net_tests: $(BUILD_DIR)/tb_bebox_net $(BUILD_DIR)/test_bebox_net.bin
	$(BUILD_DIR)/tb_bebox_net $(BUILD_DIR)/test_bebox_net.bin 6000000

CDC_RTL := \
	$(RTL_DIR)/chipset/bebox_cdc_bridges.sv \
	$(RTL_DIR)/isa/rtc_bq3285.sv \
	tb_multiclock_cdc_top.sv

$(BUILD_DIR)/tb_multiclock_cdc: $(CDC_RTL) tb_multiclock_cdc.cpp
	@mkdir -p $(BUILD_DIR)
	$(VERILATOR) $(VFLAGS) --Mdir $(BUILD_DIR)/obj_cdc --top-module tb_multiclock_cdc_top $(CDC_RTL) tb_multiclock_cdc.cpp -o $(abspath $(BUILD_DIR)/tb_multiclock_cdc)

cdc_tests: $(BUILD_DIR)/tb_multiclock_cdc
	$(BUILD_DIR)/tb_multiclock_cdc

$(BUILD_DIR)/test_ppc603e_torture.bin: tests/ppc603e_rom.ld tests/test_ppc603e_torture.S tests/test_ppc603e_torture_c.c
	@mkdir -p $(BUILD_DIR)
	./tools/build_ppc_test.py tests/ppc603e_rom.ld tests/test_ppc603e_torture.S tests/test_ppc603e_torture_c.c -o $(BUILD_DIR)/test_ppc603e_torture.bin

$(BUILD_DIR)/test_smp_sbuf_torture.bin: tests/ppc603e_rom.ld tests/test_smp_sbuf_torture.S
	@mkdir -p $(BUILD_DIR)
	./tools/build_ppc_test.py tests/ppc603e_rom.ld tests/test_smp_sbuf_torture.S -o $(BUILD_DIR)/test_smp_sbuf_torture.bin

torture_tests: $(BUILD_DIR)/tb_ppc603e $(BUILD_DIR)/test_ppc603e_torture.bin $(BUILD_DIR)/tb_phase2_smp $(BUILD_DIR)/test_smp_sbuf_torture.bin
	$(BUILD_DIR)/tb_ppc603e $(BUILD_DIR)/test_ppc603e_torture.bin 5000000
	$(BUILD_DIR)/tb_phase2_smp $(BUILD_DIR)/test_smp_sbuf_torture.bin - 5000000

full_sim: $(BUILD_DIR)/tb_bebox_full
	$(BUILD_DIR)/tb_bebox_full ../roms/bootnub.rom ../roms/r3.rom 75000000 $(BUILD_DIR)/bebox_r3_boot.ppm
