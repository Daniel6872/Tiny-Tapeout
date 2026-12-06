## How it works

This chip turns **8 real time-domain samples** into **8 complex frequency bins** using a radix-2 decimation-in-time (DIT) FFT:

```
X[k] = sum over n=0..7 of  x[n] * e^(-j*2*pi*k*n/8)      (k = 0..7)
```

A fully unrolled FFT needs 12 butterflies (3 stages x 4). To fit one Tiny Tapeout tile, this design is **folded**: one shared butterfly unit is reused for all 12 butterflies, one per clock, and all intermediate values stay in a small register file (in-place computation).

### Data format

| Item | Format |
|---|---|
| Input sample | 7-bit signed (two's complement), taken from `ui_in[6:0]`. `ui_in[7]` is ignored. |
| Internal word | 14 bits = 7-bit real + 7-bit imaginary (each: 1 sign bit + 6 data bits, two's complement) |
| Loaded word | `{sample[6:0], 7'd0}`, so the imaginary part starts at 0 |
| Output | 8 complex bins, each sent as 2 bytes (real, then imaginary) |
| Scaling | Each stage divides by 2, so outputs are about **X[k] / 8**. After rounding and scaling, any component outside the signed 7-bit range [-64, 63] is clamped to that range, and the `overflow` flag is set |
| Rounding | Every rounding step (the W1/W3 products and the per-stage divide by 2) rounds to nearest with **ties toward positive infinity** (add half, then arithmetic shift right) |

### Block diagram

![System architecture: I/O wrapper, register file, butterfly unit and FSM controller](FFT_architecture.png)

A vector version of this diagram is in [FFT_architecture.pdf](FFT_architecture.pdf).

### Blocks

**FSM controller (`fft_controller`)**: A 4-bit step counter plus a 2-bit phase (`Phase_State`: 0 = load, 1 = compute, 2 = output) drive everything else. It generates the register-file addresses and write enables, picks the twiddle factor, and holds `Shift_Ctrl` at 1 (divide by 2) for all stages. The write enables are decoded from the phase, so `WE_load` and `WE_math` are never high together, and `Addr_A` never equals `Addr_B` during a math write. The decode reads a buffered copy of the state registers (see the Fanout buffering section below).

**Register file (`reg_file`)**: Eight 14-bit words, cleared by reset. It has two read ports, `Read_A` and `Read_B`, addressed by `Addr_A` and `Addr_B`, plus `D_out` (the word at `Addr_A`) for unloading. Writes are prioritized:
- Reset writes 0 to every word.
- `WE_load` writes `D_load` to `Addr_A`.
- `WE_math` writes `Write_A'` to `Addr_A` and `Write_B'` to `Addr_B`.

Each address is decoded once into a one-hot select. The write enables and read multiplexers use separate buffered copies of each select for the real and imaginary halves of the word, so no select drives more than 7 bits.

**Butterfly unit (`fft_butterfly`)**: A purely combinational block. It computes `W*B` for the selected twiddle, then `Write_A' = A + W*B` and `Write_B' = A - W*B`, each scaled and saturated to 7 bits per component. For W1 and W3, the 181/256 products are rounded (ties toward +infinity) **before** the butterfly add/subtract, and only then is the sum or difference divided by 2 (also rounded). It also raises an `overflow` output when any of those four components, after rounding and scaling, was outside [-64, 63] and had to be clamped. The 181/256 multiplier works on the 7 magnitude bits as an unsigned shift-and-add (`181*x = 4*(16*(3*x) - 3*x) + x`) and applies the sign bit as a single correction (`-128*181` when it is set), so the sign does not fan out across every adder bit. The multiplier reads its own buffered copy of `Read_B`, and the real and imaginary twiddle multiplexers each get their own copy of `Twiddle_Index`. The twiddles are selected by `Twiddle_Index`:

| Index | Twiddle | Implementation |
|---|---|---|
| 0 | W0 = 1 | pass-through |
| 1 | W1 = (1 - j)/sqrt(2) | shift-and-add multiply by 181/256 |
| 2 | W2 = -j | swap real and imaginary, negate |
| 3 | W3 = (-1 - j)/sqrt(2) | shift-and-add multiply by 181/256, with negation |

**I/O wrapper (`fft_io_wrapper`)**: Drives the pins from `Phase_State`.
- `uio[0]` (`is_valid_input`) is high throughout the load phase and `uio[1]` (`is_valid_output`) is high throughout the output phase.
- `uio[2]` (`overflow`) is the sticky overflow flag, gated so it only shows during the output phase.
- It forms `D_load` from `ui_in[6:0]`.
- During output it uses its own counter to send the real byte `{0, real[6:0]}` on even cycles and the imaginary byte `{1, imag[6:0]}` on odd cycles. `uo_out` is 0 outside the output phase.

The top module `tt_um_daniel6872_fft` ties these blocks together. The FSM takes its `is_valid_input` from `uio_out[0]`, so it loads a sample on every load cycle.

The top module also holds a **sticky overflow latch** (`overflow_latched`). It is cleared by reset and by every `WE_load`, and set when a `WE_math` write coincides with the butterfly's `overflow`. The latch drives the wrapper's `overflow_flag` input, so it covers every butterfly of the current frame.

### Fanout buffering

The flow limits each net to 10 loads and a 3 ns signal transition (slew). When a net drives more than 10 loads, the placement-stage repair splits it with whatever buffer is smallest, which in this library is often the weak `dlyb_1` delay cell. Once routed, those cells drive their loads too slowly and break the slew limit.

To avoid this, the RTL splits every high-fanout data and control net itself with a small `fanout_buf` module. Under the GF180 flow (`SCL_gf180mcu_fd_sc_mcu7t5v0` is defined), it instantiates one `gf180mcu_fd_sc_mcu7t5v0__buf_2` per bit. In simulation and other flows, it is a plain wire, so RTL behavior is unchanged. In the synthesized netlist from the GDS flow, nearly every net drives 9 loads or fewer. Three internal nets created by the synthesis tool's own logic optimization still exceed the 10-load limit (11, 13 and 15 loads), and the placement-stage repair buffers those. Clock-tree synthesis buffers the clock. Some slew and capacitance violations remain after routing (see the Electrical checks section).

### Operating sequence (36 cycles per frame)

| Cycles | Phase | `uio[0]` | `uio[1]` | What happens |
|---|---|---|---|---|
| 1-8 | Load | 1 | 0 | One sample per clock is written to the register file in bit-reversed order: x[0..7] go to addresses 0, 4, 2, 6, 1, 5, 3, 7 |
| 9-20 | Compute | 0 | 0 | One butterfly per clock, 3 stages x 4 butterflies. Each result is written back in the same clock edge. |
| 21-36 | Output | 0 | 1 | (`uio[2]` = overflow) 16 bytes: X[0] real, X[0] imag, X[1] real, ... X[7] imag |

After cycle 36 the FSM returns to the load phase. The next frame starts on the very next clock edge, with no idle gap.

Butterfly schedule as `(Addr_A, Addr_B, twiddle)`:

| Stage | Butterfly 0 | Butterfly 1 | Butterfly 2 | Butterfly 3 |
|---|---|---|---|---|
| 0 | (0,1,W0) | (2,3,W0) | (4,5,W0) | (6,7,W0) |
| 1 | (0,2,W0) | (1,3,W2) | (4,6,W0) | (5,7,W2) |
| 2 | (0,4,W0) | (1,5,W1) | (2,6,W2) | (3,7,W3) |

Bin X[k] ends up at register address k, so the output phase reads the addresses in natural order.

### Pin table

| Pin | Dir | Name | Description |
|---|---|---|---|
| `clk` | in | clk | Clock |
| `rst_n` | in | rst_n | Active-low reset, sampled on rising clock edges. It synchronously clears the register file, the FSM state (back to the start of the load phase), the output byte counter and the overflow latch, so hold it low for at least one clock edge. The FSM is in the load phase during reset, so it accepts a sample on the first rising edge after `rst_n` is released. |
| `ui_in[6:0]` | in | `sample_in[6:0]` | Signed 7-bit real input sample. Set it up before the rising edge that samples it and keep it stable through that edge until the required hold time has elapsed. |
| `ui_in[7]` | in | unused | Ignored |
| `uo_out[6:0]` | out | `result_out[6:0]` | Signed 7-bit real or imaginary value of the current output byte |
| `uo_out[7]` | out | `result_imag_flag` | 0 = real byte, 1 = imaginary byte |
| `uio[0]` | out | `load_valid` (`is_valid_input`) | High while the chip is accepting samples |
| `uio[1]` | out | `output_valid` (`is_valid_output`) | High while `uo_out` carries result bytes |
| `uio[2]` | out | `overflow` | High only during the 16 output cycles, and only if any butterfly result in this frame was clamped to [-64, 63] after rounding and scaling |
| `uio[7:3]` | in | unused | Not driven by the design (`uio_oe` = `0x07`) |

## How to test

### Simulation

From `test/`, run `make -B` for the RTL simulation. The cocotb tests in `test/test.py` do the following:
- Compare the `uo_out` and `uio_out` pins after every clock edge against a cycle-accurate Python model of the FFT.
- Check the FSM control signals against the expected butterfly schedule (RTL only).
- Check the fixed-point model against an ideal DFT/8, within 2 LSB.
- Run hand-checked frames (DC, impulse, Nyquist, full-scale -64, all-zero), edge cases and random frames, back to back.
- Check the 36-cycle frame timing and `uio_out` pattern over several frames.
- Apply reset at every position in a frame and check that the next frame is correct.
- Test the register file, butterfly, datapath, I/O wrapper and FSM controller individually (RTL only).

See [simulation waveform examples](test-results.md) for waveforms of a single frame, back-to-back frames, resets during compute and output, and overflow.

### Post-route timing

![Worst setup and hold slack across 9 GF180 timing corners at a 100 ns clock period.](timing-corners.svg)

All 9 corners met setup and hold. The smallest setup margin was **22.1596 ns** (slow, 125°C, 3.00 V, maximum wire RC); the smallest hold margin was **0.5040 ns** (fast, -40°C, 3.60 V, minimum wire RC). Within each group, only the wire resistance/capacitance model changes. Between groups, process, temperature, and voltage change together, so the difference cannot be attributed to temperature alone.

The design fits in one 1x1 tile (346.64 x 160.72 µm) at **75.5% utilization**, with no routing DRC, Magic DRC, LVS or antenna errors.

### Electrical checks

![Max-slew violation count and worst slew across 9 GF180 timing corners, against the 3 ns limit.](slew-violations.svg)

Maximum slew, capacitance, and fanout violations per corner group, listed as min / nominal / max wire RC:

| Corner group | Max-slew violations | Worst slew | Max-cap violations | Max-fanout violations |
|---|---|---|---|---|
| Fast / -40°C / 3.60 V | 0 / 0 / 0 | within 3 ns | 1 / 1 / 1 | 1 / 1 / 1 |
| Typical / 25°C / 3.30 V | 0 / 0 / 0 | within 3 ns | 1 / 1 / 1 | 1 / 1 / 1 |
| Slow / 125°C / 3.00 V | 440 / 537 / 598 | 5.25 ns | 1 / 1 / 1 | 1 / 1 / 1 |

These are not a clean electrical sign-off:
- **Slew:** the fast and typical corners have no slew violations. At the slow corner, violations are on 89 to 117 nets (depending on wire RC), and about 87% of them (77 to 103) are driven by weak single-drive (`*_1`) logic gates. The same nets meet the limit at the typical and fast corners, so it is the slow corner's weaker drive (125°C, 3.00 V) that pushes them over.
- **Max-cap and max-fanout:** the only violation in every corner is the clock-tree root buffer `clkbuf_0_clk`, which drives 16 leaf clock buffers (0.24 to 0.26 pF against a 0.2 pF limit). Clock-tree synthesis builds this, not the RTL.

Compared with the build before fanout buffering, slow-corner slew violations fell from 1,418 to 598, typical-corner slew violations fell from 152 to 0, and the smallest setup margin grew from 1.21 ns to 22.16 ns.

Source: [GDS build](https://github.com/Daniel6872/Tiny-Tapeout/actions/runs/47702722376), `GDS_logs` artifact, `runs/wokwi/55-openroad-stapostpnr/summary.rpt` and the per-corner `checks.rpt` files.

### On the chip

1. Reset the chip: hold `rst_n` low for at least one rising clock edge (a few is fine), then release it. The FSM is already in the load phase, so `uio[0]` is high and the chip accepts samples immediately.
2. Present x[0] early enough to meet setup time for the first rising clock edge after `rst_n` is released, and keep it stable through the edge until the required hold time has elapsed. For each of the next 7 rising edges, do the same for the next `ui_in[6:0]` value, in order up to x[7]. There is no handshake, so a sample must be present on every one of those 8 edges.
3. `uio[0]` falls. Wait 12 clocks while both flags are low and `uo_out` is 0.
4. `uio[1]` goes high after the final compute edge, and `uo_out` then presents the first byte (X[0] real). Since `uo_out` and `uio[1]` are combinational outputs with potentially different propagation delays, do not use the `uio[1]` rising transition as the capture edge. Instead, capture `uo_out` after the outputs have settled on each of the 16 falling clock edges while `uio[1]` is high. Bytes alternate real (`uo_out[7]` = 0) and imaginary (`uo_out[7]` = 1), starting with X[0]. Sign-extend `uo_out[6:0]` from bit 6.
   `uio[2]` (`overflow`) is high during these 16 clocks only if some butterfly result in this frame was clamped to [-64, 63] after rounding and scaling, which means the outputs may be clipped.
5. `uio[0]` goes high again immediately and the next frame begins.

Worked examples (inputs in decimal, bytes in hex):

| Input x[0..7] | Expected result | Output bytes |
|---|---|---|
| `32, 32, 32, 32, 32, 32, 32, 32` | X[0] = 32, every other bin = 0 | `20 80` then `00 80` seven times |
| `32, 0, 0, 0, 0, 0, 0, 0` | every bin = 4 + 0j | `04 80` eight times |

## Limitations

- Precision is 6 data bits plus sign per component, and each stage rounds. Outputs are within about 2 LSB of the ideal DFT/8.
- Results are scaled by 1/8, so small input signals lose resolution at the output.
- Input and output are streamed with no handshake. Extra idle clock cycles cannot be inserted: the frame advances only on rising clock edges, so you can pause by stopping the clock, but not by waiting between samples. A reset aborts the frame in progress.
- Total time per frame is 36 clock cycles. The wall-clock time depends on the clock you apply, for example 3.6 us at the 10 MHz set in `info.yaml`.

## External hardware

None required. A logic analyzer or microcontroller is the easiest way to drive `ui_in` once per clock and capture `uo_out`, `uio[0]` and `uio[1]`. With the Tiny Tapeout demo board you can also use the input switches (`ui_in`) and watch `uo_out` and the valid flags on the LEDs, but this needs a slow, manually stepped clock.
