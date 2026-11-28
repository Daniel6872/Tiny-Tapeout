# Simulation waveform examples

These GTKWave screenshots show representative results from the RTL simulation.

## Single frame

One complete frame passes through load, compute, and output. The output-valid signal goes high while the 16 result bytes are streamed on `uo_out`.

[![Single frame: input loading and the resulting output-byte stream](test-results/single-frame.png)](test-results/single-frame.png)

## Back-to-back frames

Consecutive frames run without an idle gap. Each frame produces its own 16-byte output stream, and the next frame begins immediately after the previous one finishes.

[![Back-to-back calculations showing consecutive output streams](test-results/back-to-back-calculations.png)](test-results/back-to-back-calculations.png)

## Reset during compute

Asserting reset during the compute phase aborts the in-progress frame and returns the design to its load phase. A later frame can then complete normally.

[![Reset asserted during the compute phase](test-results/reset-during-compute.png)](test-results/reset-during-compute.png)

## Reset during output

Asserting reset during the output phase interrupts the current byte stream. The incomplete frame is discarded, and the design returns to loading for a new frame.

[![Reset asserted during the output phase](test-results/reset-during-output.png)](test-results/reset-during-output.png)

## Overflow

This high-amplitude input causes at least one result component to saturate to the signed 7-bit range. The overflow indicator (`uio_out[2]`) is high during the output phase.

[![Overflow indicator asserted while result bytes are output](test-results/overflow.png)](test-results/overflow.png)
