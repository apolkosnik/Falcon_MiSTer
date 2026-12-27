# Falcon_MiSTer

Atari Falcon030 core for MiSTer (DE10-Nano).

- CPU: the MC68030 (caches, PMMU) of
  [MacIIfx_MiSTer](https://github.com/apolkosnik/MacIIfx_MiSTer) by bender65816,
  in `rtl/cpu/mc68030`, and its MC68882 in `rtl/fpu/mc68882` (`docs/MC68030.md`).
  The [AP68030](https://github.com/apolkosnik/AP68030) they replaced is still in
  `rtl/AP68030`; the ap040/ap060 variants use
  [AP68040](https://github.com/apolkosnik/AP68040) (`rtl/AP68040`) and
  [AP68060](https://github.com/apolkosnik/AP68060) (`rtl/AP68060`).  The
  three AP cores are copied in (their `rtl/`, LICENSE and README), not
  submodules: AP68030 at 31a229e (main), AP68040 at e238c62 and AP68060 at
  cb171a4 (branch icsnoop: main with the instruction-cache self-snoop).  Their tests live in their own repositories.
- Chipset: written for this core, with the
  [Hatari](https://hatari.tuxfamily.org/) emulator as the behavioural
  reference for every device (each module header names the Hatari functions it
  follows and lists its deviations).
- Platform: the MiSTer template (`sys/`).

Status: tested on hardware. In full-system simulation (Verilator, the real
RTL, EmuTOS 1.4) the machine boots to the GEM desktop from floppy, IDE and
SCSI disks, with keyboard and mouse input, matching Hatari's boot frame by
frame.  With the AP68030 the complete core fits (92% of the logic) and meets
timing at 32 MHz; with the MC68030 and MC68882 it has been simulated only, not
built with Quartus or run on a MiSTer (`docs/MC68030.md`).

## What is in the FPGA

| Part | Module | Notes |
|------|--------|-------|
| 68030 | `rtl/cpu/mc68030` | 32 MHz core clock (twice a stock Falcon) |
| 68882 FPU | `rtl/fpu/mc68882` | FalconFPU and TT030: in the FPGA, on the 68030's coprocessor interface |
| 68882 FPU on the ARM (AP68030 builds) | `falcon_fpu_bridge`, `tools/falcon_fpu` | the coprocessor interface in the FPGA, the arithmetic on the ARM (Hatari's 68882 emulation): `docs/FPU_ARM.md` |
| Bus, decode, interrupts | `falcon_system`, `falcon_cpubus` | Falcon 24-bit map, Hatari's bus-error rules incl. STE-compatible bus mode |
| ST-RAM, ROM | `falcon_memarb` | 4 or 14 MB in the HPS DDR3 (no SDRAM board needed) |
| COMBEL | `falcon_combel` | $FF8001/6/7, DIP switches, Jaguar pads |
| Videl | `falcon_videl` | all ST/Falcon modes, VGA and RGB/TV timing from the registers, both palettes |
| DSP56001 | `rtl/falcon/dsp` | 16 MIPS, 32K words, host port, SSI; matches Hatari instruction by instruction and cycle by cycle |
| DMA sound, crossbar, codec | `falcon_crossbar` | play/record, multi-track, DSP links incl. handshake mode |
| Printer port | `falcon_lpt`, `tools/falcon_lpt` | output side: each strobed byte to a program on the ARM, which prints it (USB, network) or files it |
| ACSI laser printer (TT030) | `falcon_slm`, `tools/falcon_slm` | an Atari SLM804 at ACSI ID 7 behind the ST DMA chip: each page to a program on the ARM, which prints it (CUPS, PCL) or files it |
| YM2149 | `falcon_psg` | Hatari's volume table |
| Audio input | `falcon_audio_adc` | MiSTer ADC channels 0/1 to the Falcon microphone inputs |
| MFP 68901 | `falcon_mfp*` | timers, interrupts, USART (MiSTer UART) |
| SCC 85C30 | `rtl/scc/*` | asynchronous modes, interrupts; channel B (the serial port) on the MiSTer UART |
| ACIAs + IKBD | `falcon_acia`, `falcon_ikbd*` | PS/2 keyboard and mouse, joysticks, MIDI on the UART |
| Blitter | `falcon_blitter` | matches Hatari's blitter.c |
| NVRAM/RTC | `falcon_nvram`, `falcon_nvram_store` | MiSTer clock and automatic NVRAM persistence with Falcon Main |
| Floppy | `falcon_fdc` | ST DMA chip + WD1772, `.ST` images, two drives |
| IDE | `falcon_ide` | master and slave |
| SCSI | `falcon_scsi` | NCR 5380 behind the DMA chip, IDs 0/1 disks, ID 2 CD-ROM |

## Using it

1. Copy `releases/Falcon_<date>.rbf` to `_Computer/` on the SD card.  (The cores
   in `releases/` were built with the AP68030; there is none with the MC68030
   yet, see Building.)
2. TOS: put a 512 KB TOS 4.0x or EmuTOS image in `games/Falcon/boot.rom`
   (loaded at every start), or load one from the OSD ("Load TOS").  EmuTOS
   (`etos512*.img`) is free and boots from IDE and SCSI without a driver.
3. Disks from the OSD: floppy A/B (`.ST`), IDE master/slave and SCSI 0/1
   (`.vhd`, `.img`, `.hdf`), SCSI 2 CD-ROM (`.iso`, `.cue`/`.bin`).
4. Monitor: OSD "Monitor" (VGA, RGB, TV, mono) is what TOS sees in $FF8006.

### Main_MiSTer

SCSI target responses (INQUIRY, READ CAPACITY, MODE SENSE, CD-ROM TOC) are
built on the ARM by a Falcon module in Main_MiSTer (`support/falcon`, branch
`falcon`), using the block "window" protocol of the NeXT-Color core.  With a
stock Main, SCSI hard disks still work from built-in default responses; the
CD-ROM needs the Falcon Main (`releases/MiSTer_falcon`).  Floppy and IDE work
with any Main.

### 68882 FPU

`FalconFPU.qpf` and `TT030.qpf` have the 68882 in the FPGA: nothing to install.
The rest of this section is for cores built with the AP68030, as those in
`releases/`, where the ARM is the FPU: the core answers the 68030's coprocessor
interface and the program `falcon_fpu` executes the instructions on the ARM
(Hatari's 68882 emulation; design and measurements in `docs/FPU_ARM.md`).
Main starts it with the core and stops it before another core is loaded:

1. Use a core with the bridge, as `releases/Falcon-fpu_20261008.rbf` (it also
   has the NVRAM store below).
2. Copy `releases/falcon_fpu` to `/media/fat/` and make it executable.
3. Use `releases/MiSTer_falcon_fpu.bin` as Main: the configuration-menu Main
   below plus the FPU service (`extra/falcon_fpu_main.patch`, on top of
   `extra/falcon_config_main.patch`).  Copy it as `/media/fat/MiSTer`, or as
   `/media/fat/MiSTer_falcon` with `main=MiSTer_falcon` in the `[Falcon]`
   section of `MiSTer.ini`; `falcon_fpu` must sit in the same directory.

TOS then reports a 68881/68882.  Without `falcon_fpu` (or with another Main)
the core has no FPU, as before.  `/tmp/falcon_fpu.log` holds its messages.
Test programs for the machine: `tools/fputest` (FPUTEST.TOS checks results,
FPUBENCH.TOS measures speed).

### Printer port

Bytes the machine prints (PSG port B, /STROBE on port A bit 5, BUSY on MFP
GPIP0) go to the program `tools/falcon_lpt` on the MiSTer's Linux side.  Build
it with `tools/falcon_lpt/build.sh`, copy `falcon_lpt` to `/media/fat/` and
start it while the core runs:

    /media/fat/falcon_lpt &                     # a file a print job in /media/fat/printer
    /media/fat/falcon_lpt -n 192.168.1.50 &     # a network printer's raw port (9100)
    /media/fat/falcon_lpt -i ipp://192.168.1.60:631/printers/laser &   # a CUPS queue

With a USB printer or a USB-to-parallel cable plugged into the MiSTer the
bytes go there instead, and the printer's own paper-out, off-line and error
lines hold BUSY.  The bytes are passed on as they are: the printer has to
understand what the Atari program sends.  A CUPS queue (`-i`, an IPv4 address)
gets each job whole once it has ended: PostScript and plain text CUPS prints
on any printer; anything else (ESC/P, PCL) it passes on as it is.  Without the program the machine sees
a printer that is switched off, as before.  Output only: nothing is read back
through the port.  Bench: `tb/lpt/run.sh`; `tb/lpt/lpttest.s` prints a known
text through the BIOS.

### Laser printer (TT030)

The TT030 has an Atari SLM804 laser printer on its ACSI port, at ID 7, while the
program `tools/falcon_slm` runs on the MiSTer's Linux side; without it the port
is empty.  The SLM has no memory of its own: the machine draws the page (Atari's
`SLM.SYS` under GDOS, or Calamus's SLM804 driver, at 300 dpi) and the printer
takes it by DMA as the paper moves.  Build the program with `tools/falcon_slm/build.sh`, copy `falcon_slm` to
`/media/fat/` and start it before the core:

    /media/fat/falcon_slm -o /media/fat/printer &                        # a .pbm image a page
    /media/fat/falcon_slm -i ipp://192.168.1.60:631/printers/laser &     # a CUPS queue, as a PDF
    /media/fat/falcon_slm -n 192.168.1.50 &                              # a PCL printer's raw port (9100)

`-p WIDTHxLINES` sets the page the printer reports (2400x3300, 8 x 11 inches);
the driver draws what it is told.  Other ACSI IDs stay empty: hard disks are on
the SCSI port.  Bench: `tb/slm/run.sh`.

### Configuration menu

`releases/MiSTer_falcon_config.bin` adds an Atari ST style main menu for Falcon:

- **Modify config** opens the Falcon settings editor, including TOS, cartridge,
  disks, monitor, ST-RAM, aspect ratio and UART. **Back** returns to the main menu.
- **Save config** stores the current setup in startup slot **0** or slots **1-8**.
- **Load config** restores a saved setup and cold boots with its ROMs and disks.

Profiles are stored in `config/FALCON0.CFG` through `config/FALCON8.CFG`. They
remember the core options, joystick swap, TOS/cartridge paths and all seven disk
slots, including empty drives. Images remain separate files. Slot 0 loads when
the core starts; without a usable slot 0, the usual `boot.rom`/`boot.vhd` startup
continues. Missing or unreadable listed images are rejected before changing the
machine. Later transfer or mount failures are reported; another profile can be
loaded to recover. Saving a config reports success only after the file is saved.

NVRAM remains separate and saves automatically. Loading a profile preserves the
guest's current NVRAM; it does not reset it or reload an older NVRAM file. Use
**Reset NVRAM** to initialize defaults for a different monitor when needed.

The menu and profiles require only the updated Main. Copy the binary to the SD
card as `MiSTer` (keeping a backup of the previous Main), then restart MiSTer.
`extra/falcon_config_main.patch` contains the cumulative Main source changes,
including NVRAM persistence, against Falcon Main commit
`3138b365183cc1de6728ecddc7ec61104267d341`. Apply it to that base instead of also
applying `falcon_nvram_main.patch`. The host regression in the patched Main is
`tests/falcon_config/run.sh`; it tests the production profile module and Falcon
menu cases with file/HPS/OSD adapters and address/undefined-behavior sanitizers.
Hardware testing is still pending.

### NVRAM

NVRAM persistence requires a core built with `falcon_nvram_store` and the matching
Falcon Main (`releases/MiSTer_falcon_config.bin`, or the earlier
`releases/MiSTer_falcon_nvram.bin`). For persistence without the new configuration
menu, use `extra/falcon_nvram_main.patch`. Earlier core binaries do not contain
the persistence controller.

The 50-byte image is restored from `saves/Falcon/falcon.nvram` before TOS loads.
Guest changes are saved automatically after one second without NVRAM writes.
Allow that interval before switching cores or removing power. The file has the
same byte layout as Hatari's `hatari.nvram`; it excludes the running clock.
Failed saves preserve the previous file and retry after five seconds. A save
acknowledgement does not discard changes made while the save was in progress.

Normal resets, cold resets and OSD monitor changes preserve NVRAM. To discard
settings, select **Reset NVRAM** in the OSD; this restores defaults for the
currently selected monitor and saves them. If changing monitor type leaves a
saved video mode unusable, this action restores the appropriate default mode.
A missing file starts with defaults, which are then saved automatically.

Keyboard mappings are unchanged by the persistence update. See
[the Atari ST comparison](docs/keymap-comparison.txt) for the special-key
mapping differences and MiSTer interception behavior.

### Audio input

The MiSTer ADC input feeds the Falcon's left and right microphone channels
(ADC channel 0 = left, channel 1 = right, as in the
[MiSTer ADC test core](https://github.com/MiSTer-devel/ADCTest_MiSTer)). Stereo
requires an adapter wired for both channels; a channel-0-only adapter supplies
the left input. Falcon software selects microphone versus PSG through
`$FF8938` and routes it to recording, the DSP, or audio output through the
existing crossbar controls. There is no additional OSD switch.

Capture uses 12-bit ADC samples at 96 kHz per channel, removes DC offset,
and supplies signed 16-bit samples. Startup and reset reacquire the offset
before enabling samples. The crossbar uses the latest sample at its selected
rate; a rate-dependent recording anti-alias filter is not implemented.
`tb/audio_in/run.sh` tests the serial ADC timing and the path into DMA, DSP
receive and audio output. Physical audio input has not yet been tested.

## Building

```
git clone <this repo>
./scripts/build.sh              # Falcon.qpf, the MC68030; prints TIMING MET / FAILED
./scripts/build.sh FalconFPU    # FalconFPU.qpf, the MC68030 with the MC68882
./scripts/build.sh Falcon040    # Falcon040.qpf, the AP68040
./scripts/build.sh Falcon060    # Falcon060.qpf, the AP68060
./scripts/build.sh TT030        # TT030.qpf, the Atari TT030 (MC68030, MC68882, no DSP)
QUARTUS=/path/to/intelFPGA_lite/17.0/quartus ./scripts/build.sh   # another install
```

There is one Quartus project per processor, each with the DSP56001 and the
whole chipset: `Falcon.qpf`, `FalconFPU.qpf` (the MC68030 with the MC68882),
`Falcon040.qpf`, `Falcon060.qpf`; and
`TT030.qpf`, an Atari TT030 from the same source (the MC68030 with the
MC68882, no DSP or IDE).  The `.qsf` files source `Falcon_common.tcl` (device, pins, the MiSTer framework,
fitter options) and `files.qip` (the chipset), each adds its processor
(`files_mc68030.qip`, `files_mc68882.qip`, `files_030.qip`, `files_040.qip`, `files_060.qip`) and sets its own
optimization settings and seed.  The result is `output_files/<project>.rbf`,
the log `output_files/<project>.build.log`.  The projects share `db/` and
`output_files/`: build one at a time in one checkout.

`scripts/build.sh` runs the Quartus stages separately because Quartus 17.0's
fitter can crash while exiting on newer Linux after a complete fit.  The
project requires Quartus 17.0 (`/opt/intelFPGA_lite/17.0` by default,
`QUARTUS` for another install).  The script deletes `db/` and
`incremental_db/` when they were written by another Quartus version or
edition (which Quartus refuses to open), and leaves the project's `.qsf` as
it was: Quartus rewrites the project file when it closes it, including the
`FALCON_BRINGUP` macros `files.qip` adds.  `FALCON_BRINGUP` still removes
devices for bring-up builds (`NO_IDE`, `NO_FDC`, `NO_DSP`, ...).

The ap060 variant puts the [AP68060](https://github.com/apolkosnik/AP68060)
(a pipelined 68060) in place of the 68030, on its own bus bridge
(`rtl/falcon/falcon_cpubus060.sv`, the synchronous 68060 bus with
invalidate-only snooping of the DMA writes).  The processor runs at 50 MHz
with its bus at the same speed (BCLK = CLK) in every OSD CPU mode (no
Falcon timing, no `$FFF000` counters); its transfers to the Falcon's memory
and I/O cross to the 32 MHz system clock.  It has the 060's own FPU, so it
is built without the FPU service; with the DSP it fills 99 % of the
device (`Falcon060.qsf` has the area settings it needs, and
`scripts/build.sh` runs the fitter in HIGH PERFORMANCE EFFORT), without it
86 %:

```
./scripts/build.sh Falcon060                         # everything
FALCON_BRINGUP=NO_DSP ./scripts/build.sh Falcon060   # without the DSP
```

Its OSD has a Fast RAM option (CT60 mode, `docs/CT60_MODE.md`): 64, 128 or
240 MB of TT-RAM at `$01000000` on a 32-bit address bus, as on a CT60,
answered on the 060 bus at 50 MHz from its own line buffers and cache
(`ap060_fastram`) in front of DDR3; EmuTOS finds it and reports it as
Alt-RAM.  A size change
takes effect after a cold reset.

The ap040 variant puts the
[AP68040](https://github.com/apolkosnik/AP68040) (a pipelined 68040)
there instead, on `rtl/falcon/falcon_cpubus040.sv`: the
ap060's bridge for the 68040's bus (byte lanes from SIZ and A1:A0, DMA
writes snooped as SC = 10 long-word writes, each ended with TA once the
processor negates MI, a tenure ended by negating BB).  Everything else is
the ap060's: the 50 MHz processor clock, CT60 Fast RAM through
`ap060_fastram` (from `rtl/AP68060`), the DDR3 port and the OSD.
The 68040's FPU is its hardware subset as well (unimplemented instructions
trap for an FPSP).

```
./scripts/build.sh Falcon040                         # everything
FALCON_BRINGUP=NO_DSP ./scripts/build.sh Falcon040   # without the DSP
```

## Simulation

- Unit benches: `tb/<module>/run.sh` (Verilator; most compare against Hatari's
  own C code compiled into the bench).
- Persistence: `MAIN=/path/to/Main_MiSTer_falcon tb/nvram_store/run.sh` links
  the production Main save/load implementation to the real `hps_io`, NVRAM
  and persistence-controller RTL, using temporary files for storage.
- The MC68030 and MC68882: `tb/mc68030/run.sh`, `tb/mc68030/system.sh`.
- Full system: `tb/system/build.sh` (`BRINGUP="MC68030 MC68882" OBJ=obj_mc` for
  the Falcon and TT030 projects' processor and FPU; `BRINGUP="CPU060" OBJ=obj_060` for the
  ap060 variant, `BRINGUP="CPU040" OBJ=obj_040` for the ap040; add `NO_DSP`
  to leave the DSP out), then
  `tb/system/obj_dir/Vtb_top +rom=<emutos.hex> --ms 25000 --ide0 disk.img --frames out`
  (see the header of `tb/system/sim_main.cpp`; `rom2hex64.py` converts a ROM).

## Not yet done

- The MC68030 and MC68882: no Quartus build and no run on a MiSTer yet.  They
  are larger than the AP68030 and the ARM bridge, so `FalconFPU.qpf` may not fit
  with the DSP (`FALCON_BRINGUP=NO_DSP` leaves it out).  At 16 MHz their
  instruction prefetch is not Hatari's, so the clock counts of
  `docs/CPU_TIMING.md` are the AP68030's (`docs/MC68030.md`).
- The Falcon 16 MHz CPU setting keeps Hatari's Falcon time, but its real
  time on the board is not measured yet; 32 MHz turbo is the default
  (docs/CPU_TIMING.md).
- SCC: synchronous modes and the LAN port (channel A has no line);
  the Centronics port's input side (the output side: Printer port above),
  `.MSA`/`.STX` floppy images.
- Microphone input (see Audio input) is tested only in simulation, not yet
  with a physical source on the MiSTer's ADC.
- TT030: the Nova ET4000 VME card (OSD "VME card", `rtl/vme/vme_et4000.sv`)
  is tested in simulation, where EmuTOS's own driver brings up its 640x480
  mono desktop; the Nova and NVDI drivers' 256 colour and HiColor modes only
  in its unit bench (`tb/et4000`), not yet with the drivers themselves.

## License

The MC68030 and MC68882 (`rtl/cpu/mc68030`, `rtl/fpu/mc68882`, `tools/ucode`) are
GPL-3.0-or-later, so cores built with them (Falcon, FalconFPU, TT030) are under
the GPL version 3.  The AP cores have their own LICENSE files, and other files
state theirs in their headers.
