# Formal checks

SymbiYosys checks of the blocks whose rules are easy to state and whose bugs
are hard to reach in simulation. Each checker is written from the block's
specification (the header comment of its RTL file), sees the block only
through its ports (Yosys has no hierarchical references; where an internal
signal helps a proof converge, the script ties it to a checker wire with
`connect -set` after `flatten`, and the checker asserts it too, so it is
proved, not assumed), and lets every input of the block be free: the solver
picks any register access, pin level, grant or data word in every cycle.

| Proof | Block | What is proved | Kind |
|---|---|---|---|
| `fifo.sby` | `pg_fifo` (every FIFO of the chip) | equal to a reference queue: order, level, full and empty, no lost or invented word, a push when full and a pop when empty are ignored | unbounded (abc pdr) |
| `ahb.sby` | bus fabric `pg_ahb` (CPU, host port, DMA, one SRAM port) | one coherent memory: every CPU, host and DMA read returns what the masters wrote, in order, every SRAM write is one master's request with its data and byte lanes (no lost, doubled or misdirected write, also when a host access stretches a CPU read); the host is held off only by a CPU store in that very cycle | unbounded (abc pdr) |
| `tgpio_bmc.sby` | timed GPIO in `pg_sysio` | P1 an event pushed 2..2^20 cycles before its time T changes its pins in the cycle NOW == T and not before; P2 such an event never sets LATE; P3 an event whose time has passed takes effect at once and sets LATE; P4 only the pins in its mask change; P0 NOW counts every cycle | bounded: every run of 80 cycles from reset |
| `dma_bmc.sby` | DMA channel in `pg_dma` | R1 SRAM accesses stay in [START, END); R2 the ring is worked in order with wrap; R3 no write into words C has not read (IO -> SRAM), no read of words C has not written (SRAM -> IO); R4 each word moves unchanged from source to destination; R5 IO accesses go to the configured register in the configured direction | bounded: every run of 24 cycles from reset |

What the checks found: the header of `pg_ahb.v` says every host byte is
served within two cycles; that holds unless the CPU stores in consecutive
cycles (a pending CPU store goes first), so the host waits one cycle per
back-to-back store. The host port has at least 64 cycles per byte (SCK <=
clk/8), and compiled code does not store in 60 consecutive cycles, so no
byte is at risk; the comment is corrected in the documentation (the RTL is
frozen). The timed-GPIO check made the minimum lead explicit: an event must
be pushed at least 2 cycles before its time.

Unbounded versions of the timed GPIO and DMA checks (`tgpio.sby`, `dma.sby`,
abc pdr) did not converge within hours on our machine; the bounded runs
cover every input sequence up to their depth, which includes configuring
a channel or queueing an event, the event taking effect, and a DMA ring
wrapping.

## Each proof can fail, and is not vacuous

`run.py` runs every proof on the RTL in `src/` (it must pass) and on
mutants: copies of the RTL with one deliberate bug each (they must fail).
A proof that passed on a mutant would be blind to that bug. It also runs
reachability checks: each scenario a checker talks about (a late event
whose LATE is then read, a ring that wraps, a host read of byte lane 3, a
CPU read stretched by the host, ...) is turned into the assertion "this
never happens", which a bounded run must break. Properties whose
precondition could never hold would pass vacuously; these checks rule that
out. (One did: the first AHB checker's host assumptions contradicted each
other, so host reads could never complete; the "byte lane 0" mutant passed
and exposed it.)

```sh
python3 formal/run.py            # all proofs and their mutants
python3 formal/run.py fifo       # one proof
```

Tools: SymbiYosys with Yosys 0.5x or later and `yosys-abc` (ABC). The
Ubuntu 24.04 `yosys-abc` (ABC 1.01) does not know the `pdr -l` option that
recent SymbiYosys passes; a two-line wrapper that drops it is enough.
