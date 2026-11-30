# Guide for reviewers

Each claim of this entry, the evidence behind it, where to see it, and the
command that repeats it. Evidence levels: *RTL simulation*, *gate level*
(the routed netlist), *P&R* (sign-off of the layout), *formal* (a proof),
*FPGA* (none yet: the board prototype is built but has not run).

Setup for the commands: Linux, Python 3.11+, `pip install -r test/requirements.txt`,
Icarus Verilog 12 (13 for gate level), a RISC-V GCC with the `rv32ec`
multilib (or none: the tests then load the committed images in
`test/firmware/`), `sigrok-cli` for the outside judge, SymbiYosys with
`yosys-abc` for the proofs.

## The chip is programmed in plain C with a stock compiler

| Claim | Evidence | Repeat |
|---|---|---|
| Firmware is ordinary C (`sw/`), built by stock GCC; `protocol.h` is the whole interface | every test builds its program from source; the GitHub test workflow installs xPack GCC 15.2 and nothing else | `make -C sw` |
| No custom assembler or compiler | `sw/Makefile` calls `riscv-none-elf-gcc -march=rv32ec -mabi=ilp32e` | read `sw/Makefile` |
| Programs fit 14 KB of SRAM; the largest single-protocol program is a few KB | sizes in [programming.md](programming.md) | `make -C sw && riscv-none-elf-size sw/build/*.elf` |

## Protocols

| Claim | Evidence | Repeat |
|---|---|---|
| About 60 protocols run as C firmware on the RTL | [protocols.md](protocols.md): one row per protocol with its program, size, hardware help and test | `make -C test` (default list, Icarus) and `make -C test SIM=verilator EXTENDED=yes` (all) |
| Each is judged by an independent model written from the protocol's specification | `test/lib/*.py`, one model per family; the test passes only if the model and the firmware both report success | as above |
| The models catch broken firmware | mutation checks: deliberate bugs in the firmware, each must fail its test ([verification.md](verification.md)) | `python3 test/mutation.py` |
| A second, outside judge agrees: sigrok's decoders read the same pin traces | 67 of 67 scenarios, each with negative controls ([sigrok.md](sigrok.md)); GitHub job `sigrok` on every push | `test/sigrok.sh` (`EXTENDED=yes` for all) |
| Several protocols at once | `test_quad` (four UARTs), `test_mixed` (CAN, SPI, UART, I2C), `test_queue` (eight jobs swapped by the host), `test_can_gateway`, `test_stress4` | `make -C test COCOTB_TEST_MODULES=test_mixed` |
| Both roles where a protocol has two | controller and target rows in [protocols.md](protocols.md) (UART, SPI, I2C, 1-Wire, PS/2, LIN, Modbus, HDLC, USB device and host, ...) | per test |

## The host side

| Claim | Evidence | Repeat |
|---|---|---|
| The demo board's RP2350 can load and run programs | `tools/polyglot_host.py` (MicroPython) drives the RTL unchanged in `test_host_lib` *(RTL simulation)*; not yet run on the board | `make -C test COCOTB_TEST_MODULES=test_host_lib` |
| Unmodified OpenOCD uses the chip as a JTAG adapter | `test_openocd` *(RTL simulation)*: OpenOCD 0.12 over remote_bitbang -> `tools/polyglot_rbb.py` -> host port -> `sw/examples/rbb` (C) -> a two-TAP chain model; OpenOCD checks both IDCODEs and IR captures, reads and writes data registers; sigrok reads the same scans ([verification.md](verification.md#outside-software-openocd-drives-the-chip)) | `make -C test COCOTB_TEST_MODULES=test_openocd` (needs `openocd`) |

## Flexibility: protocols the chip was not designed for

| Claim | Evidence | Repeat |
|---|---|---|
| The RTL is frozen before the held-out round | tag `rtl-freeze`; `src/` equals the signed-off commit 5dab087 | `git diff 5dab087 rtl-freeze -- src/` (empty) |
| Eight protocols are chosen by a public random value from a pool fixed before the draw | [heldout/](heldout/README.md): pool, rules and predictions committed before the freeze; drand quicknet round 34408612 | `python3 docs/heldout/draw.py --fetch` |
| Results: 8 of 8 pass, no RTL change; models written before the firmware | [heldout/RESULTS.md](heldout/RESULTS.md), `test/test_{pdi,em4305,iec,microwire,sda2506,stepper,swim,tdm}.py` | `make -C test COCOTB_TEST_MODULES=test_pdi` (and so on; the slow ones with `SIM=verilator`) |

## Hardware support in the chip

| Claim | Evidence | Repeat |
|---|---|---|
| Timed GPIO: a scheduled pin change lands on its exact cycle; a late one sets LATE | *RTL simulation* `test_tgpio`; *formal, 80 cycles from reset* `formal/tgpio_check.v` (P1-P4) | `make -C test COCOTB_TEST_MODULES=test_tgpio`; `python3 formal/run.py tgpio_bmc` |
| FIFOs keep order, never lose or invent a word | *formal* `formal/fifo_check.v` against a reference queue, unbounded | `python3 formal/run.py fifo` |
| DMA rings stay inside their bounds, keep order, never overwrite unread words, move the right data | *formal, 24 cycles from reset* `formal/dma_check.v` (R1-R5) | `python3 formal/run.py dma_bmc` |
| The CPU, host and DMA see one coherent memory; no write is lost | *formal, unbounded* `formal/ahb_check.v` | `python3 formal/run.py ahb` |
| Every proof can fail and none is vacuous | each proof runs on deliberately broken RTL copies, which must fail, and on reachability checks of its scenarios (`formal/run.py`; CI job `formal`) | `python3 formal/run.py` |
| Wire Engine features (line codes, stuffing, CRC, CAN FD unit, biphase, auto-reply) | header of `src/pg_wire.v`; tests per protocol | as above |

## Physical design

| Claim | Evidence | Repeat |
|---|---|---|
| 8x4 tiles, IHP SG13CMOS5L, three SRAM macros (14 KB) | `info.yaml`, `src/config.json` | |
| LVS, DRC, antenna clean; timing met at 50 MHz (setup +2.64 ns slow corner, hold +0.039 ns fast corner); Tiny Tapeout precheck passes | *P&R*: official GitHub GDS workflow run [45401312970](https://github.com/Tyler913/polyglot-protocol-emulator-jane-street-asic-competition/actions/runs/45401312970) (gds, precheck, gl_test, viewer all pass) on 5dab087 = `rtl-freeze` RTL | `gh workflow run gds.yaml`, or locally `./tt/tt_tool.py --harden` (see [architecture.md](architecture.md)) |
| The routed netlist runs the firmware | *gate level*: the GDS workflow's `gl_test` (boot, four-engine and UART tests); locally 23 of 23 tests on the same layout, among them DMA, CAN FD, I3C, USB PD and S/PDIF, and a second batch of 49 tests in 26 more modules on the frozen RTL ([verification.md](verification.md)) | `make -C test GATES=yes COCOTB_TEST_MODULES=...` with the netlist from the GDS run |

## What is not shown

- No silicon and no FPGA run yet: the DFZU2EG board build exists (`fpga/`)
  but was made for an earlier revision and has not run on the board.
- The Hazard3 core is not re-verified here; it was verified with
  riscv-formal by its author and runs in the RP2350. Our tests cover its
  integration (fetch, loads and stores of every size through our fabric).
- sigrok's decoders judge content and framing; most of them judge timing
  only loosely. Timing is checked by our own models (bit grids, setup and
  hold, turnaround windows).
