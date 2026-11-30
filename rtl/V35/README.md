# V35 CPU

The V35 is **nuV35**, a pin-level model of the NEC uPD70337 (V35 with Software Guard) checked
against the real part with a corpus of bus-cycle tests captured from silicon.

- Source: https://github.com/wickerwaka/nuV35, commit `c9b18a2` (v35_top: clkout port).
- `rtl/v35/*` from there are copied here, as are `rtl/v35_sfr.sv` and `rtl/v35_refresh.sv`.
  The microcode sources are `microcode/urom/*.uasm`, copied to `urom/`; the generated
  `*.hex`/`*.svh` files are beside the RTL.
- Not copied: `v35_trace.sv` (a testbench trace hook), `v35_lint.vlt`, and the save state's
  `v35_ss_map.tsv` / `v35_ss_class.tsv` (inputs to nuV35's tools).
- `CORE_NOTES.md` is nuV35's `docs/core-README.md`: the core's design record and divergence
  list.

## Local changes

- `v35_top.sv`: a `UROM_DIR` parameter, passed to `v35_useq`, so the microcode hex files are
  found from this project's directories.
- `v35.sv` (new): the `V35` module `m90.sv` instantiates. It keeps the port list of the
  previous core and adapts the pins:
  - it rebuilds the 20-bit address from the multiplexed row/column pins;
  - it passes `ce` (X1's rising edge) and the interrupt, N/S and READY pins, and P1's levels
    (NMI, INTP0-2, INT, READY) for port reads;
  - it ties off the save state port (`ss_*`), which M90 does not use yet;
  - it connects the secure-mode opcode table load port;
  - it adds `n_bcyc`, low for the whole bus cycle (the /MREQ pin), for early decodes.

## Notes

- `ce` is X1's rising edge (16 MHz on M90). Holding it low freezes the core; `m90.sv` does this
  for ROM-cache misses.
- READY (pin P17) only inserts waits once the program sets PMC1 bit 7 and the WTC field to 3,
  as on the real part.
- **Wait states.** Each memory cycle takes the WTC field of its own address's block: fields 0-5
  are the 128K blocks 00000-BFFFF, field 6 is C0000-FFFFF and field 7 is I/O. A field of 3 is
  2 waits plus READY, once PMC1 bit 7 makes P17 READY.
  - The games write IDB, then PMC1 = 80h (P17 as READY), then WTC, then PRC = 0Ch. Between the
    PMC1 and WTC writes WTC is still its reset value, FFFFh, so every cycle (the code fetches
    included) waits for READY.
  - dynablst writes WTC = 7055h: 1 wait for 00000-7FFFF and I/O, none for 80000-BFFFF, READY for
    C0000-FFFFF. bbmanw writes 3000h: no waits except READY for C0000-FFFFF. That READY region
    holds the GA25 (D0000-DFFFF), the palette RAM (E0000-EFFFF) and ROM mirrors.
  - `m90.sv`: at /MREQ's fall the upper address bits (`n_bcyc`) mark a GA25 cycle, and READY is
    the GA25's `mem_ready` for it. The GA25 has a CPU slot every 16 of its clocks; it holds a
    cycle, read or write, until the second slot point after the cycle starts, as the board does
    (measured with the timing test ROM's padded writes). A read is served at its first slot. A
    write's /MSTB falls after READY's sample, so the GA25 latches its address and datum at the
    strobe and writes them at the next slot.
- **Not modelled:**
  - **Refresh cycles.** The core serves none (`CORE_NOTES.md`, "Refresh timing"). The M90 games
    all write RFM = 00h (refresh off) while booting, so this only matters for a program that
    leaves RFM at its reset value, FCh. On the board that costs about 23% of the CPU's speed.
  - **A few instructions' timing with PRC.RAMEN = 0.** The games all run PRC = 0Ch. With RAMEN
    clear the real V35 goes on with the microprogram while a data access runs, and the core
    models this. REP CMPBK (5 clocks an element long) and PREPARE at 1-2 waits or nesting
    level 1 and up still differ (`CORE_NOTES.md`).
- CLKOUT is P07's alternate function (PMC0 bit 7); the M90 games never select it.
- In simulation (no `SYNTHESIS` define) `v35_useq` also loads `v35_urom_b0..b2.hex`, a 96-bit
  reference copy of the microcode that the `+v35_chk` plusarg checks against. Verilator warns
  that these files are shorter than the array; that is harmless.
