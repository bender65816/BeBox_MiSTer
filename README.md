# BeBox_MiSTer

BeBox Dual603-66 / Dual603-133 workstation core for MiSTer FPGA (DE10-Nano).

Founded in 1990 by former Apple executives Jean-Louis Gassée and Steve Sakoman, Be Inc. introduced the [BeBox](https://en.wikipedia.org/wiki/BeBox) in October 1995 as a dual-processor PowerPC workstation purpose-built for its symmetric-multiprocessing, media-centric operating system, BeOS. The original Dual603-66 paired two 66 MHz Motorola PowerPC 603 processors with PCI and ISA expansion slots, Fast SCSI-2, 16-bit stereo audio, four serial ports, dual MIDI ports, an analog/digital GeekPort for hardware experimentation, and twin vertical 16-LED CPU activity meters ("Blinkenlights") embedded in the front bezel, followed in August 1996 by the faster 133 MHz PowerPC 603e-based Dual603-133. Fewer than 2,000 units — roughly 1,000 Dual603-66 and 800 Dual603-133 systems — shipped before Be halted hardware production in January 1997 to focus on BeOS software, making original BeBox workstations among the rarest personal computers of the 1990s.

This core recreates Be Inc.'s dual-processor PowerPC 603/603e workstation in SystemVerilog, booting the original BeBox Boot Nub and BeOS R3 PowerPC ROM straight into the multi-threaded BeOS R3 desktop. Everything runs on a stock DE10-Nano using onboard HPS DDR3 memory, so no external SDRAM module is needed.

![BeBox boot logo with dual-CPU Blinkenlights HUD](docs/bebox_boot.png)

![BeOS R3 desktop with apps folder open and Pulse running](docs/bebox_desktop.png)

## What Works

- **BeOS R3 to R5**: Runs the original BeBox Boot Nub and R3 Flash ROM, boots BeOS R3 through R5 (5.0.3) PowerPC from CD-ROM (including multi-track Intel/PPC hybrid .cue/.bin discs) or an installed hard disk image, and runs the graphical desktop (Tracker, Deskbar, Pulse, Terminal, Installer, preferences, and bundled applications).
- **Dual-CPU SMP**: Both PowerPC 603/603e processors run concurrently at a 4-corner timing-closed 92.3 MHz default with 64-bit IEEE-754 floating-point, MMUs, 4-way VIPT L1 caches with 64-bit coalescing store buffers, a shared 2-way set-associative 128 KB coherent on-chip L2 cache, and inter-processor interrupts. System load distributes across both CPUs in BeOS Pulse, and the OSD CPU Clock option switches live and glitch-free between 92.3 MHz, 66.7 MHz, 100 MHz (Turbo), 120 MHz (Turbo), and 133.3 MHz (Turbo).
- **No SDRAM required**: Uses the DE10-Nano's onboard HPS DDR3 for main RAM (16 MB to 256 MB), 4 MB video memory, 2 MB Flash ROM, and the 64 KB Ethernet packet ring.
- **PCI Ethernet**: DECchip 21040 ("Tulip") 32-bit PCI Bus-Master controller in PCI Slot 2 with scatter-gather descriptor rings, 192-byte Perfect and 512-bit CRC-32 Hash multicast filtering, station ID ROM, and DDR3 host bridging (Shared eth0, Dedicated eth1, MACVLAN, and TAP modes) for DHCP, DNS, FTP, Telnet, PoorMan HTTP serving, and NetPositive web browsing.
- **Serial, PPP, and MIDI**: Full 16550A TX/RX UARTs with 16-byte FIFOs and hardware RTS/CTS/DTR/DSR/DCD flow control up to 460800 baud, supporting BeOS PPP dial-up networking, AT virtual modem (midilink), COM4 (19200 8N1, F1 at boot) interactive kernel debugger, and bidirectional MIDI 1 / MIDI 2 I/O.
- **Accelerated SVGA video**: Cirrus Logic CL-GD5434 PCI SVGA output over HDMI and analog VGA in 8-bit, 15/16-bit, and 32-bit color up to 1280x1024 (including 60 Hz 1024x768 via a 75 MHz pixel clock and direct 100 MHz DDR3 scanout DMA), paired with a 512-byte burst 2D BitBLT engine (with 64-bit fast paths for 8x8 monochrome and color pattern fills, byte-masked transparent glyph color expansion, and binary RMW ROPs), 1-cycle DDR3 VRAM write streaming, a 2 KB 64-bit PCI framebuffer write-combining FIFO, a 256-byte (4 x 64-byte) burst-prefetched framebuffer read cache, and a hardware mouse cursor.
- **Blinkenlights HUD**: Recreates the dual 16-LED vertical CPU activity meters from the BeBox front bezel as an optional translucent on-screen overlay (Top-Right, Bottom-Right, Left, or Off), plus disk activity indication.
- **Storage controllers**:
  - SCSI CD-ROM (ID 3) supporting .iso, .cue/.bin, and .chd disc images with 4 KB multi-block burst reads, 32-bit coalesced SCRIPTS DMA, hardware multi-session PowerPC BFS auto-discovery for hybrid discs, hot-mount, and software eject.
  - SCSI Hard Disk (ID 0) supporting read/write .vhd and .img disk images with 4 KB multi-block burst reads, 32-bit coalesced SCRIPTS DMA, DriveSetup partitioning, and installing BeOS from CD.
  - Primary IDE Master hard disk (.vhd, .img) and 3.5-inch 1.44 MB floppy drive (.img, .ima, .flp).
  - Mounted media remain attached across warm reboots and OSD resets for multi-step OS installations.
- **16-bit stereo audio and CD-DA**:
  - Crystal CS4231A codec (ISA 0x82C-0x833, DMA 6 playback, DMA 7 capture) with 64-byte FIFOs, 8/16-bit PCM, G.711 u-Law/A-Law, 4-bit IMA ADPCM, 16-bit programmable timer, 1.5 dB stereo mixer, BeBox XCTL0/1 internal speaker digital potentiometer, and 24.576 MHz fractional linear resampling over HDMI, SPDIF, and analog output.
  - Internal post-mix and digital loopback recording, optional MiSTer LTC2308 ADC Line-In / Mic-In capture, and filtered 8254 PIT2 PC speaker mixing.
  - SCSI CD-ROM Redbook CD-DA playback and 2352-byte Digital Audio Extraction routed through the CS4231A AUX1 stereo input.
- **RTC and persistent NVRAM**: Benchmarq bq3285 real-time clock seeded from MiSTer's host clock during core startup and preserved across warm resets in both BCD and binary modes, with all 128 bytes of CMOS RAM and alarm state backed by `/media/fat/saves/BeBox/nvram.sav`. Guest CMOS changes — such as picking a boot disk in BeOS Boot preferences — flush to the SD card automatically one second after writes settle, or immediately via the OSD.
- **Input and GeekPort**: PS/2 keyboard and 3-button mouse over USB, plus up to four USB gamepads or analog sticks mapped to the BeBox GeekPort A/D joystick channels.

## Current Limitations

- **Flash ROM write-back**: CMOS NVRAM settings persist across power cycles in `/media/fat/saves/BeBox/nvram.sav`, whereas in-system writes to the 2 MB main Flash ROM stay in DDR3 across warm reboots for the active session so `boot.rom` on the SD card is never modified in place.
- **Additional SCSI IDs**: SCSI Disk ID 0 and SCSI CD-ROM ID 3 are implemented; extra SCSI target IDs are not implemented yet.
- **Physical expansion pins**: GeekPort digital/DAC I/O, the LPT1 parallel port, and the onboard infrared port are modeled at the register level without physical GPIO pin breakout.
- **Clock speed and FPU sharing**: Static 4-corner TimeQuest timing across Cyclone V's full -40 C to 100 C industrial range closes at 92.31 MHz (faster than an original 66 MHz Dual603-66, and roughly 69% of a 133.3 MHz Dual603-133), while 100 MHz, 120 MHz, and 133.3 MHz are provided as live OSD Turbo presets for room-temperature operation. Each core uses a 7-stage in-order scalar pipeline and shares a single pipelined 64-bit IEEE-754 FPU so the full dual-CPU workstation fits on Cyclone V SE.

## Upcoming Features

- **100+ MHz 4-corner timing closure**: Split the remaining 1-cycle L1 D-cache load-alignment path so 100+ MHz closes across all four Slow/Fast corners without Turbo margin caveats.
- **In-system Flash persistence**: Optionally persist guest Flash ROM updates across power cycles alongside CMOS NVRAM.
- **Broader guest OS coverage**: Validate and fix hardware edge cases across BeOS DR8, R4, and R4.5 PowerPC, Linux/PPC, and NetBSD/bebox.
- **Secondary SCSI targets**: Add additional SCSI hard disk IDs alongside ID 0 and ID 3.

## Quick Start

1. **Copy the core**:
   Place `BeBox_YYYYMMDD.rbf` from `releases/` into `/media/fat/_Computer/`.
2. **Prepare the Boot ROM**:
   Create `/media/fat/games/BeBox/` on your SD card. Concatenate your 16 KB BeBox Boot Nub (`bootnub.rom`, 16,384 bytes) followed immediately by your main BeBox Flash ROM (`r3.rom`) into `boot.rom`:
   ```sh
   cat bootnub.rom r3.rom > boot.rom
   ```
   Copy `boot.rom` to `/media/fat/games/BeBox/boot.rom`, where MiSTer loads it automatically at startup.
3. **Mount media and boot**:
   - Place your BeOS R3 PowerPC CD image (.iso, .cue/.bin, or .chd) and an optional .vhd or .img hard disk image in `/media/fat/games/BeBox/`.
   - Launch BeBox from the Computer menu, open the OSD (F12), and mount the CD image on SCSI CD-ROM (ID 3) (and optionally a hard disk image on SCSI Disk (ID 0)).
   - Select Reset BeBox in the OSD if the Boot ROM menu appeared before mounting media, then select the boot volume on screen.
4. **NVRAM saves**:
   CMOS settings are stored in `/media/fat/saves/BeBox/nvram.sav`. On a MiSTer build with BeBox save support, that 512-byte file is created and mounted automatically on first launch (and initialized to factory defaults while holding the CPUs in reset until loading finishes). On an older stock MiSTer binary without the auto-mount hook, create a 512-byte .sav file in `/media/fat/saves/BeBox/` and select it once under RTC NVRAM in the OSD.

## BeOS Operating Notes

- **Hybrid R4.5 and R5 CDs**: Multi-platform BeOS R4.5 and BeOS 5 (5.0.3) Intel/PowerPC .cue/.bin releases store three Mode 1 sessions in one disc image — Track 1 for ISO9660/HFS utilities, Track 2 for x86 BFS, and Track 3 for the big-endian PowerPC BFS boot volume. On a MiSTer binary with multi-track data CUE support, mounting either the .cue or .bin file on SCSI CD-ROM (ID 3) exposes all three sessions directly (even when the .cue file contains a host directory prefix or a 00:02:00 Track 1 pregap) and boots `/dev/disk/scsi/030/2_0` automatically. Even on an older stock MiSTer binary whose raw .bin mounter only reports a single track, the core's CD-ROM engine chains across the ISO9660 Primary Volume Descriptor and x86 BFS superblock in hardware when you mount the .bin file directly, synthesizing the multi-session TOC so `/dev/disk/scsi/030/2_0` still mounts and boots without extracting an .iso.
- **Boot preferences and NVRAM**: When the BeOS Installer finishes — or whenever you switch between SCSI and IDE targets in Deskbar -> Preferences -> Boot — BeOS writes the target bus, device ID, and CMOS checksum to the bq3285 RTC. The core coalesces those port 0x70/0x71 writes and flushes them to `/media/fat/saves/BeBox/nvram.sav` after one second of idle bus time (or right away if you trigger Save RTC NVRAM in the OSD), so your chosen boot volume survives full cold reloads and power cycles. Just like real BeBox firmware, the R3 Boot ROM still probes mounted bootable removable media (floppy or CD-ROM) ahead of the CMOS-selected fixed disk, so eject or unmount the install CD after installing BeOS, or hold Spacebar during boot to open the Be Boot Loader volume picker.
- **Boot chime**: Original BeBox hardware and BeOS R3 PowerPC have no POST chime or startup sound, and booting from the install CD into the Installer does not start the BeOS audio server.
- **Audio playback**: BeOS R3's bundled PlaySound app has no file-open dialog; launching it directly from Deskbar -> Applications with no argument just plays a short system beep and quits. To play audio, double-click a .wav or .aiff file, drag it onto PlaySound, or pass a path from Terminal. BeOS R3 also sets the DAC slider in Deskbar -> Preferences -> Sound to 75% by default (-22.5 dB on the CS4231A), so push that slider to the top if you want 0 dB full-scale output. Note that the third-party SoundPlay 2.3 beta demo included on the BeOS R3 CD checks the RTC year against a January 1, 1999 expiration date.
- **HDMI sync stability**: If your global `MiSTer.ini` enables synchronous low-latency frame-locking (vsync_adjust=2), add a [BeBox*] section with vsync_adjust=0 in `/media/fat/MiSTer.ini` so the HDMI scaler triple-buffers cleanly across boot and SVGA mode switches without causing monitor resync dropouts.

## OSD Options

| Option | Values | Notes |
| --- | --- | --- |
| SCSI Disk (ID 0) | .vhd, .img | NCR 53C810 SCSI ID 0 read/write hard disk |
| SCSI CD-ROM (ID 3) | .iso, .cue, .bin, .chd | NCR 53C810 SCSI ID 3 bootable CD-ROM |
| IDE Master Disk | .vhd, .img | Primary IDE master hard disk |
| Floppy Disk (1.44M) | .img, .ima, .flp | 3.5-inch 1.44 MB HD floppy drive |
| Load Boot Main ROM | .rom, .image, .bin | Manually load main Flash ROM (0xFFF04000+) |
| Load Boot Nub (16K) | .rom, .bin | Manually load 16 KB Boot Nub (0xFFF00000) |
| RTC NVRAM | .sav | Persistent 128-byte CMOS NVRAM image (/media/fat/saves/BeBox/nvram.sav) |
| Model | Dual603e-133, Dual603-66 | PowerPC processor version (603e vs 603) |
| CPU Clock | 92.3 MHz, 66.7 MHz, 100 MHz (Turbo), 120 MHz (Turbo), 133.3 MHz (Turbo) | Live glitch-free fPLL CPU clock (92.3 MHz default) |
| Memory | 32MB, 64MB, 128MB, 256MB, 16MB | Installed RAM size in HPS DDR3 |
| Blinkenlights HUD | Top-Right, Bottom-Right, Left, Off | Front-panel dual-CPU LED bargraph overlay |
| Aspect Ratio | Original, Full Screen, [ARC1], [ARC2] | 4:3 default or custom display aspect ratio |
| Audio Out | Stereo Line-Out, Line + BeBox Spkr, BeBox Mono Spkr | Stereo line output vs internal mono speaker |
| Audio In | Internal Loopback, MiSTer ADC Line, MiSTer ADC Mic | Post-mix loopback or LTC2308 ADC capture |
| CD Audio Mix | CS4231A AUX1, Direct Mix | Route Redbook CD-DA via AUX1 or direct 0 dB mix |
| Stereo Mix | None, 25%, 50%, 100% (Mono) | Stereo crossfeed setting |
| UART Routing | COM4 (Debug), COM1 (PPP/Modem), MIDI 1, MIDI 2 | Hold F1 during BeOS boot for COM4 serial log |
| PCI Slot 2 NIC | DEC 21040, Disabled | Toggle PCI Slot 2 DECchip 21040 presence |
| Ethernet Link | Shared (eth0), Off, Dedicated (eth1), MACVLAN, TAP | Host Linux Ethernet bridge mode |
| Reset BeBox | Trigger | Warm-resets the system while keeping drives mounted |
| Save RTC NVRAM | Trigger | Immediately writes CMOS NVRAM to the mounted /media/fat/saves/BeBox/ image |

## Hardware Architecture

- **Multi-clock topology**: Decouples the dual-CPU cluster clock (92.31 MHz default; live Intel AN-661 fPLL dynamic reconfiguration across 92.31, 66.67, 100.0, 120.0, and 133.33 MHz after pausing both CPUs and draining posted writes, DMA snoops, and DDR3 bursts) from the 33.333 MHz PCI/ISA bus (with an invariant 8.25 MHz PowerPC Timebase, 0-ppm fractional NCOs for the 1.193182 MHz PIT and 32.768 kHz RTC, a 2 KB 64-bit PCI framebuffer write-combining FIFO, and a 256-byte 4 x 64-byte dual-clock burst-prefetched framebuffer read cache), the 75.0 MHz SVGA pixel clock, and the 100.0 MHz 64-bit HPS DDR3 arbiter via asynchronous Gray-pointer FIFOs and ordered toggle bridges (`BeBox.sv`, `rtl/pll_cpu_ctrl.sv`, `rtl/chipset/bebox_cdc_bridges.sv`).
- **Dual PowerPC 603/603e SMP cluster**: Two 32-bit 7-stage scalar integer cores with MSR, SRR0/1, HID0/1, IABR, DEC, TB, SPRG0-3, shadow TGPR0-3 for software TLB-miss handlers, 128-entry address-space-tagged zero-bubble BTBs, coherent lwarx/stwcx. reservation snooping, a shared pipelined 64-bit IEEE-754 FPU, per-core MMUs (4 IBATs, 4 DBATs, 16 segment registers, 64-entry 2-way ITLB/DTLB, and 0x1000/0x1100/0x1200 miss vectors), per-core 16 KB 4-way VIPT L1 I-caches and write-through D-caches with 4-entry 64-bit coalescing store buffers, store-to-load doubleword forwarding, and zero-read dcbz line allocation, and a shared 4-quadrant 2-way set-associative 128 KB coherent on-chip M10K write-back L2 cache with early speculative bank-decode lookup, 1-cycle same-line write-hit bursting, and a 4-beat dirty victim buffer (`rtl/cpu/`, `rtl/chipset/`).
- **Motherboard chipset and BeBox glue**: Motorola MPC105 ("Eagle", 1057:0001) Address Map A host bridge, BeBox interrupt/SMI/reset controller at 0x7FFFF0F0-0x7FFFF4F0, dual 16-LED Blinkenlights register at ISA 0x0C00, 16 KB Boot Nub at 0xFFF00000, and 2 MB MBM29F016A Flash ROM at 0xFFF04000-0xFFFFFFFF.
- **PCI Bus 0 devices**: Intel 82378ZB SIO bridge (00:0b.0, dual 8259A PICs, 7-channel 8237A DMA, 8254 PIT), NCR 53C810 Fast-SCSI-2 SCRIPTS DMA processor with 32-bit read/write DMA coalescing, 4 KB multi-block bursts, and hardware multi-session CD-ROM chaining (00:0c.0), Cirrus Logic CL-GD5434 4 MB SVGA + 512-byte burst 2D BitBLT accelerator with direct 100 MHz DDR3 scanline DMA (00:0d.0), and DECchip 21040 Ethernet controller (00:0e.0) (`rtl/pci/`).
- **ISA and I/O board peripherals**: Intel 82091AA Super I/O (82077AA floppy, primary IDE, COM1/COM2 16550A UARTs, LPT1), 8042 PS/2 keyboard and mouse controller, Benchmarq bq3285 RTC with reset-free M10K CMOS NVRAM and virtual SD slot 4 persistence, Crystal CS4231A Mode 1/2 stereo codec + 24.576 MHz resampler, TI TL16C554 quad UART (COM3/COM4 and MIDI1/MIDI2), and BeBox GeekPort (MAX186 SPI ADC, MAX505 quad DAC, and digital I/O) (`rtl/isa/`, `rtl/bebox_top.sv`).

## Accuracy, Tradeoffs, and FPGA Fit

### Hardware Accuracy vs. Simplifications

- **Register and bus fidelity**: I built the core directly from Motorola (MPC603e, MPC105), Be Inc. (BeBox Hardware Reference), Intel (82378ZB, 82091AA), Symbios/NCR (53C810), Cirrus Logic (CL-GD5434), DEC (21040), Crystal (CS4231A), and Benchmarq (bq3285) documentation. Hardware behaviors relied upon by the BeBox Boot Nub and BeOS R3 SMP kernel — including MPC105 Address Map A, PICR1 CPU ID reporting, HID1 PLL strapping, TGPR0-3 TLB-miss register banking, IABR per-thread kernel scratch usage, page-crossing update-load/store fault rollback, cross-CPU multi-beat cache-fill and lwarx/stwcx. snoop cancellation, per-CPU interrupt masks and 0x1400 SMI IPIs, NCR 53C810 INTFLY/SIGP SCRIPTS concurrency, and the BeBox XCTL0/1 speaker potentiometer — follow original hardware behavior.
- **Cyclone V design tradeoffs**:
  - Real MPC603e silicon is dual-issue superscalar with rename buffers and a dedicated FPU per core. To fit two full CPUs, MMUs, 64 KB total L1, 128 KB coherent L2, PCI/ISA bridges, SCSI, SVGA BitBLT, Ethernet, and CS4231A audio inside 41,910 ALMs, each CPU uses a 7-stage in-order scalar VIPT pipeline (1.297 CPI on Dhrystone) and arbitrates a shared pipelined 64-bit IEEE-754 FPU.
  - Main DRAM, 4 MB SVGA VRAM, 2 MB Flash, and the 64 KB Ethernet ring share the DE10-Nano's 64-bit 100 MHz HPS DDR3 bus rather than separate SIMM and EDO VRAM buses, with the 128 KB on-chip L2 absorbing most SMP memory traffic on-die.
  - Nominal 92.31 MHz operation closes static timing across all four industrial Slow/Fast temperature corners (-40 C and 100 C), whereas the 100, 120, and 133.3 MHz Turbo presets rely on typical room-temperature margin.
  - Physical GeekPort/LPT1/IR pins, extra SCSI IDs beyond 0 and 3, and SD write-back of in-system Flash ROM updates are stubbed at the register level.

### Cyclone V Resource Utilization (5CSEBA6U23I7, Seed 15)

| Resource | Used | Available | Utilization |
| --- | --- | --- | --- |
| Logic Utilization (ALMs) | 39,649 | 41,910 | 95% |
| Total Registers | 41,077 | — | — |
| Block Memory (M10K Blocks) | 473 | 553 | 86% |
| Block Memory Bits | 2,774,740 | 5,662,720 | 49% |
| DSP Blocks | 35 | 112 | 31% |
| Fractional PLLs | 4 | 6 | 67% |

### TimeQuest 4-Corner Timing Summary (0.000 ns TNS)

| Clock Domain | Frequency | Role | Worst Setup Slack | Worst Hold Slack | TNS |
| --- | --- | --- | --- | --- | --- |
| clk_cpu | 92.308 MHz | Dual PPC603e SMP cluster and 2-way 128 KB L2 | +0.095 ns (Slow 100C) | +0.104 ns (Fast -40C) | 0.000 ns |
| pll_hdmi | 148.500 MHz | HDMI scaler (ascal, 24 MB triple buffer) | +0.021 ns (Slow -40C) | +0.120 ns (Fast -40C) | 0.000 ns |
| clk_ddr | 100.000 MHz | 64-bit HPS DDR3 multi-master arbiter | +1.005 ns (Slow -40C) | +0.148 ns (Fast -40C) | 0.000 ns |
| h2f_user0_clk | 100.000 MHz | HPS sysmem interface | +2.098 ns (Slow 100C) | +0.165 ns (Fast -40C) | 0.000 ns |
| clk_vid | 75.000 MHz | CL-GD5434 SVGA pixel engine and HUD | +2.571 ns (Slow -40C) | +0.080 ns (Fast -40C) | 0.000 ns |
| clk_sys | 33.333 MHz | PCI Bus 0, ISA, SCSI, Ethernet, CS4231A | +6.508 ns (Slow 100C) | +0.116 ns (Fast -40C) | 0.000 ns |
| pll_audio | 24.576 MHz | CS4231A linear resampler, I2S, SPDIF | +13.284 ns (Slow -40C) | +0.123 ns (Fast -40C) | 0.000 ns |

Worst 4-corner Recovery slack is +3.690 ns, Removal slack is +0.473 ns, and Minimum Pulse Width slack is +0.416 ns (0.000 ns TNS across all corners and analyses).

## Building and Simulation

### Quartus Prime 17.0.2

```sh
quartus_sh --flow compile BeBox
./scripts/check_timing.sh          # Verify 4-corner TimeQuest timing closure
./release.sh                       # Stage timing-verified RBF into releases/
```

### Verilator Testbenches

```sh
make -C sim all                    # CPU, benchmark, SMP, audio, I/O, and Ethernet suites
make -C sim cdc_tests              # Multi-clock CDC and live fPLL speed-switch sweeps
make -C sim torture_tests          # Architectural corner cases and golden trace lockstep
make -C sim audio_tests            # CS4231A codec, mixer, and 24.576 MHz resampler suite
make -C sim io_tests               # Full-system SCSI, CD-DA, FDC, IDE, SVGA, NVRAM, and DMA tests
make -C sim net_tests              # DEC 21040 Tulip, DDR3 ring bridge, and 16550A PPP tests
make -C sim full_sim               # Full-system bootnub.rom + r3.rom boot simulation
```

## License and Third-Party Notices

- **Core RTL, simulation, and scripts**: `BeBox.sv`, `rtl/`, `sim/`, `scripts/`, and `release.sh` are Copyright (c) 2026 bender and licensed under the GNU General Public License v3.0 or later (GPL-3.0-or-later) — see [LICENSE](LICENSE) and [CONTRIBUTING.md](CONTRIBUTING.md).
- **MiSTer framework**: Files in `sys/` are derived from [MiSTer-devel/Template_MiSTer](https://github.com/MiSTer-devel/Template_MiSTer); copyright Alexey Melnikov (Sorgelig), Till Harbaum, TEMLIB, Ludvig Strigeus, Mike Simone, Grabulosaure, Kitrinx, bellwood420, and contributors under GPL-2.0-or-later, GPL-3.0-or-later, LGPL-3.0-or-later, and permissive terms as stated in individual file headers. Intel / Altera MegaWizard-generated PLL reconfiguration wrappers remain subject to Intel / Altera PLD target-device license terms.
- **No firmware or OS media**: This repository contains zero Be Inc. ROMs, VGA BIOS binaries, or BeOS software. Users must supply their own legally obtained firmware and operating system media.

## Trademarks

BeBox_MiSTer is an independent, unofficial open-source hardware recreation for the MiSTer FPGA platform and is not affiliated with, endorsed by, or sponsored by Be Inc., PalmSource, Access Co., Ltd., Motorola / NXP, IBM, Intel, Digital Equipment Corporation / HP, Cirrus Logic, or NCR / Symbios Logic. Be, BeBox, BeOS, PowerPC, and other product names are trademarks or registered trademarks of their respective owners and are used solely for nominative hardware identification.
