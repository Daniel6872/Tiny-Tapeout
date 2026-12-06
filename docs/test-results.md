# Simulation waveform examples

These GTKWave screenshots show representative results from the RTL simulation. Each image is paired with the Cocotb test that exercises the behavior.

## Single frame

Captured by `test_manual_single_frame`. One complete frame passes through load, compute, and output. The output-valid signal goes high while the 16 result bytes are streamed on `uo_out`.

[![Single frame: input loading and the resulting output-byte stream](test-results/single-frame.png)](test-results/single-frame.png)

## Back-to-back frames

Captured by `test_continuous_streaming_timing`, which checks six seeded frames. Consecutive frames run without an idle gap. Each frame produces its own 16-byte output stream, and the next frame begins immediately after the previous one finishes.

[![Back-to-back calculations showing consecutive output streams](test-results/back-to-back-calculations.png)](test-results/back-to-back-calculations.png)

## Reset during compute

Captured by `test_reset_at_every_frame_position`. Asserting reset during the compute phase aborts the in-progress frame and returns the design to its load phase. The test also verifies that a later frame completes normally.

[![Reset asserted during the compute phase](test-results/reset-during-compute.png)](test-results/reset-during-compute.png)

## Reset during output

Captured by `test_reset_at_every_frame_position`. Asserting reset during the output phase interrupts the current byte stream. The incomplete frame is discarded, and the design returns to loading for a new frame.

[![Reset asserted during the output phase](test-results/reset-during-output.png)](test-results/reset-during-output.png)

## Overflow

Captured by `test_manual_overflow_single_frame`. This high-amplitude input causes at least one result component to saturate to the signed 7-bit range. The overflow indicator (`uio_out[2]`) is high during the output phase.

[![Overflow indicator asserted while result bytes are output](test-results/overflow.png)](test-results/overflow.png)
