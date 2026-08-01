# 8×8 Output-Stationary Systolic Array with Async FIFO CDC

A parameterized matrix multiplication accelerator in Verilog, targeting FPGA synthesis. Computes C = A × B for arbitrary-dimension signed INT8 matrices (multiples of 8, up to 256), producing INT32 results. Includes clock domain crossing between a host DMA clock and the accelerator clock via asynchronous FIFOs with gray-code pointers.

## File Structure

| File | Description |
|------|-------------|
| `sa_pe.v` | Single processing element — multiply-accumulate unit |
| `sa_array.v` | 8×8 PE grid with input skewing |
| `sa_top.v` | Tiling FSM controller with AXI-Stream interface |
| `afifo.v` | Asynchronous FIFO (gray-code pointers, 2-FF synchronizers) |
| `sa_system.v` | Top-level CDC wrapper connecting host and accelerator domains |
| `sa_tb.v` | Self-checking testbench, 5 test cases |

## Running the Tests

```bash
iverilog -o sa_sim sa_pe.v sa_array.v sa_top.v sa_tb.v && vvp sa_sim
```

Expected output: all 5 test cases PASS. Waveforms are dumped to `sa_tb.vcd` (viewable in GTKWave).

---

## Architecture

### Processing Element (sa_pe.v)

Each PE computes one element of an 8×8 output tile:

```
acc[i][j] += A[i][k] * B[k][j]   for each valid clock cycle k
```

A values pass rightward, B values pass downward. The accumulator stays fixed per tile (output-stationary). INT8 inputs, INT32 accumulator — max value 127² × 256 ≈ 4M, well within 32-bit range.

### 8×8 Array with Input Skewing (sa_array.v)

64 PEs arranged in an 8×8 grid. A[i][k] must reach PE(i,j) exactly when B[k][j] does. Input skewing achieves this by delaying row i of A by i cycles and column j of B by j cycles using shift register chains, so A[i][k] and B[k][j] always meet at PE(i,j) on cycle k+i+j.

After K streaming cycles, PE(7,7) finishes its last accumulation 14 cycles later (7 A-hops + 7 B-hops through the PE chain). The controller waits 14 cycles before reading accumulators.

### Tiling Controller (sa_top.v)

Handles arbitrary M×K × K×N matrix multiply by decomposing C into 8×8 tiles. For each tile:

```
LOAD_A → LOAD_B → CLEAR → STREAM (K cycles) → WAIT (14) → DRAIN → NEXT_TILE
```

K is never split — accumulators handle the full inner dimension in one pass. Only M and N are tiled; number of tiles = (M/8) × (N/8).

AXI-Stream valid/ready handshake provides natural backpressure on all three channels: a transfer occurs only on cycles where both valid and ready are high. If the host is slow during LOAD, the FSM stalls in that state; if the downstream consumer stalls during DRAIN, the FSM holds the current output word until it is accepted.

### Async FIFO (afifo.v)

Standard gray-code CDC FIFO (Cummings style):

- Pointers are ADDR_W+1 bits; the extra MSB is the wrap bit, distinguishing full from empty when addresses match.
- Binary pointers are gray-encoded on every increment (G = B ^ (B >> 1)), so only one bit changes per step — safe to synchronize.
- Each gray pointer crosses to the foreign domain through a two-FF synchronizer.
- **Full**: write gray pointer equals read gray pointer with top two bits inverted. **Empty**: read gray pointer equals synchronized write gray pointer.
- Show-ahead read mode: rd_data is combinational, valid whenever empty=0 — maps directly onto AXI-Stream.

### System Wrapper (sa_system.v)

Three async FIFOs bridge the two clock domains:

```
clk_sys:  DMA → [FIFO A] → clk_sa → sa_top → clk_sa → [FIFO C] → clk_sys :DMA
                [FIFO B] ↗
```

Single-cycle control pulses (start, done) cross domains via toggle synchronizers — a plain 2-FF sync would miss a pulse when the source clock is faster than the destination. cfg_M/K/N are stable well before start asserts, so they are latched in the accelerator domain on the synchronized start edge.

---

## Verification

Self-checking testbench: matrices are generated (identity or seeded xorshift PRNG), a software reference matmul computes the expected result, a concurrent monitor captures the output stream tile-by-tile, and the checker compares element-wise (using `!==` to catch undriven values). A 20 ms watchdog converts any handshake deadlock into a visible TIMEOUT.

| Test | Dimensions (M×K × K×N) | Output tiles | K |
|------|------------------------|--------------|---|
| TC1 | 8×8 × 8×8 (identity) | 1 | 8 |
| TC2 | 8×8 × 8×8 (random) | 1 | 8 |
| TC3 | 16×8 × 8×16 | 4 | 8 |
| TC4 | 8×16 × 16×8 | 1 | 16 |
| TC5 | 24×16 × 16×24 | 9 | 16 |

Each test adds one new stressor: sign handling (TC2), multi-tile navigation (TC3), K > 8 accumulation (TC4), and everything combined (TC5).

## Key Design Numbers

- **PEs**: 64 (8×8 grid), one INT8×INT8 MAC each
- **Pipeline latency**: K + 14 cycles per tile
- **Max matrix dimension**: 256 (parameterizable)
- **Accumulator width**: 32-bit signed (overflow-free for INT8 inputs up to K=256)
- **FIFO depth**: 2048 × 8-bit (A/B), 64 × 33-bit (C, tlast packed with data)
- **CDC**: gray-code async FIFOs + toggle synchronizers for control pulses
