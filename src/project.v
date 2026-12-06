`default_nettype none

// Splits a high-fanout net so each copy drives at most MAX_FANOUT_CONSTRAINT
// (10) loads. Otherwise the post-placement resizer splits it with weak dlyb_1
// delay cells, whose routed output slews exceed the 3 ns limit.
module fanout_buf #(
    parameter WIDTH = 1
) (
    input  wire [WIDTH-1:0] a,
    output wire [WIDTH-1:0] y
);
`ifdef SCL_gf180mcu_fd_sc_mcu7t5v0
    genvar i;
    generate
        for (i = 0; i < WIDTH; i = i + 1) begin : g_buf
            /* verilator lint_off PINMISSING */
            gf180mcu_fd_sc_mcu7t5v0__buf_2 buf_inst (.I(a[i]), .Z(y[i]));
            /* verilator lint_on PINMISSING */
        end
    endgenerate
`else
    assign y = a;
`endif
endmodule

module reg_file (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        we_load,
    input  wire        we_math,
    input  wire [2:0]  addr_a,
    input  wire [2:0]  addr_b,
    input  wire [13:0] d_load,
    input  wire [13:0] write_a_prime,
    input  wire [13:0] write_b_prime,
    output wire [13:0] read_a,
    output wire [13:0] read_b,
    output wire [13:0] d_out
);

    reg [13:0] mem [7:0];
    integer w;
    integer r;

    // Decode each address once. Reset writes zero through port A into every
    // word; port B wins a same-address math write, like the sequential
    // mem[addr_a] then mem[addr_b] assignments it replaces.
    wire        rst_sel_a_n;
    wire        rst_sel_b_n;
    wire        rst_data_re_n;
    wire        rst_data_im_n;
    wire        load_re;
    wire        load_im;
    wire        load_sel;
    wire        math_sel;
    wire [2:0]  addr_a_lo;
    wire [2:0]  addr_a_hi;
    wire [2:0]  addr_b_lo;
    wire [2:0]  addr_b_hi;
    fanout_buf #(.WIDTH(20)) ctrl_bufs (
        .a({{4{rst_n}}, we_load, we_load, we_load, we_math, addr_a, addr_a, addr_b, addr_b}),
        .y({rst_sel_a_n, rst_sel_b_n, rst_data_re_n, rst_data_im_n, load_re, load_im,
            load_sel, math_sel, addr_a_lo, addr_a_hi, addr_b_lo, addr_b_hi})
    );

    // Words 0-3 and 4-7 decode from separate address copies.
    wire [7:0]  dec_a = {(4'd1 << addr_a_hi[1:0]) & {4{addr_a_hi[2]}},
                         (4'd1 << addr_a_lo[1:0]) & {4{~addr_a_lo[2]}}};
    wire [7:0]  dec_b = {(4'd1 << addr_b_hi[1:0]) & {4{addr_b_hi[2]}},
                         (4'd1 << addr_b_lo[1:0]) & {4{~addr_b_lo[2]}}};
    wire [7:0]  sel_a = {8{~rst_sel_a_n}} | ({8{load_sel | math_sel}} & dec_a);
    wire [7:0]  sel_b = {8{rst_sel_b_n & ~load_sel & math_sel}} & dec_b;
    wire [13:0] data_a = {(load_re ? d_load[13:7] : write_a_prime[13:7]) & {7{rst_data_re_n}},
                          (load_im ? d_load[6:0] : write_a_prime[6:0]) & {7{rst_data_im_n}}};

    // Every one-hot select gets one buffered copy per 7-bit half (real/imag).
    wire [7:0] sel_a_re, sel_a_im, sel_b_re, sel_b_im;
    wire [7:0] rd_a_re, rd_a_im, rd_b_re, rd_b_im;
    fanout_buf #(.WIDTH(64)) select_bufs (
        .a({sel_a, sel_a, sel_b, sel_b, dec_a, dec_a, dec_b, dec_b}),
        .y({sel_a_re, sel_a_im, sel_b_re, sel_b_im, rd_a_re, rd_a_im, rd_b_re, rd_b_im})
    );

    always @(posedge clk) begin
        for (w = 0; w < 8; w = w + 1) begin
            if (sel_b_re[w])
                mem[w][13:7] <= write_b_prime[13:7];
            else if (sel_a_re[w])
                mem[w][13:7] <= data_a[13:7];
            if (sel_b_im[w])
                mem[w][6:0] <= write_b_prime[6:0];
            else if (sel_a_im[w])
                mem[w][6:0] <= data_a[6:0];
        end
    end

    reg [13:0] mux_a;
    reg [13:0] mux_b;

    always @(*) begin
        mux_a = 14'd0;
        mux_b = 14'd0;
        for (r = 0; r < 8; r = r + 1) begin
            mux_a = mux_a | {{7{rd_a_re[r]}} & mem[r][13:7], {7{rd_a_im[r]}} & mem[r][6:0]};
            mux_b = mux_b | {{7{rd_b_re[r]}} & mem[r][13:7], {7{rd_b_im[r]}} & mem[r][6:0]};
        end
    end

    assign read_a = mux_a;
    assign read_b = mux_b;
    assign d_out  = mux_a;

endmodule

module fft_butterfly (
    input  wire [13:0] read_a,
    input  wire [13:0] read_b,
    input  wire [1:0]  twiddle_index,
    input  wire [1:0]  shift_ctrl,
    output reg  [13:0] write_a_prime,
    output reg  [13:0] write_b_prime,
    output reg         overflow
);
    reg signed [8:0] a_real, a_imag;
    reg signed [7:0] b_real, b_imag;
    reg signed [7:0] twiddle_real, twiddle_imag;
    reg signed [7:0] scaled_sum_b, scaled_diff_b;

    // 1/sqrt(2) ~= 0.10110101 binary = 181/256 (eight fractional bits).
    // Round to nearest, ties toward +infinity. Pre-adds are in [-128, 127],
    // so the product magnitude is at most 23168 and fits in 16 signed bits.
    // With value = -128*s + u (u = value[6:0]), 181*value = 181*u - 23168*s.
    // The unsigned 181*u path avoids sign extension, so the sign bit only
    // gates one constant instead of fanning out across every adder bit.
    function signed [7:0] times_sqrt_half;
        input signed [7:0] value;
        reg [8:0]  triple;
        reg [12:0] times_45;
        reg [14:0] magnitude;
        /* verilator lint_off UNUSEDSIGNAL */
        reg [15:0] rounded_product;
        /* verilator lint_on UNUSEDSIGNAL */
        begin
            // 181*u = 4*(16*(3*u) - 3*u) + u: three add/subtract operations.
            triple = {2'b00, value[6:0]} + {1'b0, value[6:0], 1'b0};
            times_45 = {triple, 4'b0000} - {4'b0000, triple};
            magnitude = {times_45, 2'b00} + {8'd0, value[6:0]};
            rounded_product = {1'b0, magnitude} + 16'd128 - (value[7] ? 16'd23168 : 16'd0);
            times_sqrt_half = rounded_product[15:8];
        end
    endfunction

    // shift_ctrl selects division by 1, 2, 4, or 8. Use 1 for every FFT stage.
    // Round to nearest (ties toward +infinity), then saturate instead of wrapping.
    // Saturation also protects arbitrary complex inputs at the negative endpoint.
    function [7:0] scale_with_overflow;
        input signed [8:0] value;
        input [1:0] shift;
        reg signed [8:0] scaled;
        begin
            scaled = value;
            case (shift)
                2'd0: scaled = value;
                2'd1: scaled = (value + 9'sd1) >>> 1;
                2'd2: scaled = (value + 9'sd2) >>> 2;
                2'd3: scaled = (value + 9'sd4) >>> 3;
            endcase
            if (scaled > 9'sd63)
                scale_with_overflow = {1'b1, 7'b0111111};
            else if (scaled < -9'sd64)
                scale_with_overflow = {1'b1, 7'b1000000};
            else
                scale_with_overflow = {1'b0, scaled[6:0]};
        end
    endfunction

    reg [7:0] scaled_a_real, scaled_a_imag;
    reg [7:0] scaled_b_real, scaled_b_imag;

    // The +/-1/sqrt(2) multipliers read their own copy of B, so each B bit
    // also driving the direct twiddle paths stays within the fanout limit.
    // The real and imaginary twiddle muxes get separate select copies.
    wire [13:0] read_b_mul;
    wire [1:0]  twiddle_re;
    wire [1:0]  twiddle_im;
    fanout_buf #(.WIDTH(18)) bufs (
        .a({read_b, twiddle_index, twiddle_index}),
        .y({read_b_mul, twiddle_re, twiddle_im})
    );
    wire signed [7:0] mul_real = {read_b_mul[13], read_b_mul[13:7]};
    wire signed [7:0] mul_imag = {read_b_mul[6], read_b_mul[6:0]};
    wire signed [7:0] sum_b = mul_real + mul_imag;
    wire signed [7:0] diff_b = mul_imag - mul_real;

    always @(*) begin
        a_real = {{2{read_a[13]}}, read_a[13:7]};
        a_imag = {{2{read_a[6]}}, read_a[6:0]};
        b_real = {read_b[13], read_b[13:7]};
        b_imag = {read_b[6], read_b[6:0]};
        scaled_sum_b = times_sqrt_half(sum_b);
        scaled_diff_b = times_sqrt_half(diff_b);
        twiddle_real = b_real;
        twiddle_imag = b_imag;
        write_a_prime = 14'd0;
        write_b_prime = 14'd0;
        scaled_a_real = 8'd0;
        scaled_a_imag = 8'd0;
        scaled_b_real = 8'd0;
        scaled_b_imag = 8'd0;
        overflow = 1'b0;

        // Stage 0: W0; stage 1: W0/W2; stage 2: W0/W1/W2/W3.
        case (twiddle_re)
            2'd0: twiddle_real = b_real;
            2'd1: twiddle_real = scaled_sum_b;
            2'd2: twiddle_real = b_imag;
            2'd3: twiddle_real = scaled_diff_b;
        endcase
        case (twiddle_im)
            2'd0: twiddle_imag = b_imag;
            2'd1: twiddle_imag = scaled_diff_b;
            2'd2: twiddle_imag = -b_real;
            // q(-x) = -q(x), except the reachable half-way case x=-128.
            // Its +infinity tie rounding gives q(128)=91, q(-128)=-90.
            2'd3: twiddle_imag = -scaled_sum_b + ((sum_b == -8'sd128) ? 8'sd1 : 8'sd0);
        endcase

        scaled_a_real = scale_with_overflow(a_real + twiddle_real, shift_ctrl);
        scaled_a_imag = scale_with_overflow(a_imag + twiddle_imag, shift_ctrl);
        scaled_b_real = scale_with_overflow(a_real - twiddle_real, shift_ctrl);
        scaled_b_imag = scale_with_overflow(a_imag - twiddle_imag, shift_ctrl);
        write_a_prime = {scaled_a_real[6:0], scaled_a_imag[6:0]};
        write_b_prime = {scaled_b_real[6:0], scaled_b_imag[6:0]};
        overflow = scaled_a_real[7] | scaled_a_imag[7] |
                   scaled_b_real[7] | scaled_b_imag[7];
    end
endmodule

// Register file + butterfly datapath. read_a/read_b feed the butterfly, and its
// combinational results are written back to addr_a/addr_b on the we_math edge.
module fft_datapath (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        we_load,
    input  wire        we_math,
    input  wire [2:0]  addr_a,
    input  wire [2:0]  addr_b,
    input  wire [13:0] d_load,
    input  wire [1:0]  twiddle_index,
    input  wire [1:0]  shift_ctrl,
    output wire [13:0] d_out,
    output wire        overflow
);

    wire [13:0] read_a;
    wire [13:0] read_b;
    wire [13:0] write_a_prime;
    wire [13:0] write_b_prime;
    wire        butterfly_overflow;

    reg_file reg_file_inst (
        .clk(clk),
        .rst_n(rst_n),
        .we_load(we_load),
        .we_math(we_math),
        .addr_a(addr_a),
        .addr_b(addr_b),
        .d_load(d_load),
        .write_a_prime(write_a_prime),
        .write_b_prime(write_b_prime),
        .read_a(read_a),
        .read_b(read_b),
        .d_out(d_out)
    );

    fft_butterfly butterfly_inst (
        .read_a(read_a),
        .read_b(read_b),
        .twiddle_index(twiddle_index),
        .shift_ctrl(shift_ctrl),
        .write_a_prime(write_a_prime),
        .write_b_prime(write_b_prime),
        .overflow(butterfly_overflow)
    );

    assign overflow = butterfly_overflow;

endmodule

// Tiny Tapeout I/O side of the FFT datapath. The FSM owns the register-file
// addresses and write enables; it must hold each output-bin address for two
// cycles during unload (real first, then imaginary).
module fft_io_wrapper (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [6:0]  ui_in,
    input  wire [1:0]  Phase_State,
    input  wire [13:0] D_out,
    input  wire        overflow_flag,
    output wire [13:0] D_load,
    output reg  [7:0]  uo_out,
    output wire [7:0]  uio_out,
    output wire [7:0]  uio_oe
);
    localparam [1:0] PHASE_LOAD    = 2'd0;
    localparam [1:0] PHASE_UNLOAD  = 2'd2;

    reg [3:0] stream_cycle;
    wire is_valid_input;
    wire is_valid_output;

    assign D_load = {ui_in, 7'd0};
    assign is_valid_input = (Phase_State == PHASE_LOAD);
    assign is_valid_output = (Phase_State == PHASE_UNLOAD);

    // Expose phase-valid indicators on uio[0] and uio[1].
    assign uio_out = {5'b0, overflow_flag & is_valid_output, is_valid_output, is_valid_input};
    assign uio_oe = 8'b00000111;

    always @(posedge clk) begin
        if (!rst_n)
            stream_cycle <= 4'd0;
        else if (Phase_State != PHASE_UNLOAD)
            stream_cycle <= 4'd0;
        else if (stream_cycle != 4'd15)
            stream_cycle <= stream_cycle + 1'b1;
    end

    always @(*) begin
        uo_out = 8'd0;
        if (Phase_State == PHASE_UNLOAD) begin
            if (stream_cycle[0])
                uo_out = {1'b1, D_out[6:0]};
            else
                uo_out = {1'b0, D_out[13:7]};
        end
    end

endmodule

// FSM controller. One 4-bit step counter sequences every phase:
//   LOAD    step 0..7 : each rising edge with is_valid_input high writes the
//                       sample to address bitrev(step), so x[0..7] land at
//                       0,4,2,6,1,5,3,7.
//   COMPUTE step 0..11: one butterfly per clock. step[3:2] is the stage and
//                       step[1:0] the butterfly within it:
//                         stage 0: (0,1,W0) (2,3,W0) (4,5,W0) (6,7,W0)
//                         stage 1: (0,2,W0) (1,3,W2) (4,6,W0) (5,7,W2)
//                         stage 2: (0,4,W0) (1,5,W1) (2,6,W2) (3,7,W3)
//                       as (addr_a, addr_b, twiddle). Results are written at the
//                       same edge that advances step, so each butterfly reads the
//                       previous one's results with no pipeline hazard.
//   OUTPUT  step 0..15: is_valid_output is high and d_out = X[addr_a], with
//                       addr_a = step[3:1] in natural order; output_imag =
//                       step[0] selects the real (0) or imaginary (1) part.
// phase_state is exported for fft_io_wrapper; its encoding matches PHASE_LOAD,
// PHASE_COMPUTE, and PHASE_UNLOAD there.
// Writes are decoded from the phase, so we_load and we_math are never both high,
// and addr_a != addr_b whenever we_math is high.
module fft_controller (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       is_valid_input,
    output reg  [1:0] phase_state,
    output reg        we_load,
    output reg        we_math,
    output reg  [2:0] addr_a,
    output reg  [2:0] addr_b,
    output reg  [1:0] twiddle_index,
    output wire [1:0] shift_ctrl,
    output wire       is_valid_output,
    output wire       output_imag
);

    localparam [1:0] phase_load    = 2'd0,
                     phase_compute = 2'd1,
                     phase_output  = 2'd2;

    reg [3:0] step;

    // Halve every stage so the 7-bit outputs are X[k]/8 and cannot overflow.
    assign shift_ctrl      = 2'd1;
    assign is_valid_output = (phase_state == phase_output);
    assign output_imag     = step[0];

    // Returns {we_load, we_math, addr_a, addr_b, twiddle_index}.
    function [9:0] decode;
        input [1:0] phase;
        input [3:0] st;
        input       valid;
        reg         load, math;
        reg   [2:0] a, b;
        reg   [1:0] tw;
        begin
            load = 1'b0;
            math = 1'b0;
            a    = 3'd0;
            b    = 3'd0;
            tw   = 2'd0;
            case (phase)
                phase_load: begin
                    load = valid;
                    a    = {st[0], st[1], st[2]};
                end
                phase_compute: begin
                    math = 1'b1;
                    case (st[3:2])
                        2'd0: begin
                            a = {st[1:0], 1'b0};
                            b = {st[1:0], 1'b1};
                        end
                        2'd1: begin
                            a  = {st[1], 1'b0, st[0]};
                            b  = {st[1], 1'b1, st[0]};
                            tw = {st[0], 1'b0};
                        end
                        2'd2: begin
                            a  = {1'b0, st[1:0]};
                            b  = {1'b1, st[1:0]};
                            tw = st[1:0];
                        end
                        default: begin
                            math = 1'b0;
                        end
                    endcase
                end
                phase_output: begin
                    a = st[3:1];
                end
                default: begin
                end
            endcase
            decode = {load, math, a, b, tw};
        end
    endfunction

    // The decode reads a buffered copy of the state, so the state flops stay
    // within the fanout limit.
    wire [1:0]  phase_dec;
    wire [3:0]  step_dec;
    fanout_buf #(.WIDTH(6)) state_bufs (.a({phase_state, step}), .y({phase_dec, step_dec}));
    wire [9:0]  decoded = decode(phase_dec, step_dec, is_valid_input);

    always @(*) begin
        {we_load, we_math, addr_a, addr_b, twiddle_index} = decoded;
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            phase_state <= phase_load;
            step        <= 4'd0;
        end else begin
            case (phase_state)
                phase_load: begin
                    if (is_valid_input) begin
                        if (step == 4'd7) begin
                            phase_state <= phase_compute;
                            step        <= 4'd0;
                        end else begin
                            step <= step + 4'd1;
                        end
                    end
                end
                phase_compute: begin
                    if (step == 4'd11) begin
                        phase_state <= phase_output;
                        step        <= 4'd0;
                    end else begin
                        step <= step + 4'd1;
                    end
                end
                phase_output: begin
                    // step wraps from 15 to 0, ready for the next frame's first sample.
                    step <= step + 4'd1;
                    if (step == 4'd15) begin
                        phase_state <= phase_load;
                    end
                end
                default: begin
                    phase_state <= phase_load;
                    step        <= 4'd0;
                end
            endcase
        end
    end

endmodule

// Tiny Tapeout top level: FSM controller, datapath, and fft_io_wrapper pins.
//   ui_in[6:0]  signed 7-bit real sample; ui_in[7] is ignored
//   uio_out[0]  high throughout LOAD: ui_in is sampled at every rising edge
//   uio_out[1]  high throughout OUTPUT: uo_out = {0, real} then {1, imag}
//   uio_out[2]  overflow during OUTPUT if any butterfly saturated in this frame
//   uo_out      16 bytes, X[0]..X[7] in natural order; 0 outside OUTPUT
//   uio_in      ignored
// Frames repeat every 36 cycles: 8 load, 12 compute, and 16 output.
module tt_um_daniel6872_fft (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

    wire [1:0]  phase_state;
    wire        we_load;
    wire        we_math;
    wire [2:0]  addr_a;
    wire [2:0]  addr_b;
    wire [1:0]  twiddle_index;
    wire [1:0]  shift_ctrl;
    wire        is_valid_output;
    wire        output_imag;
    wire [13:0] d_load;
    wire [13:0] d_out;
    wire        butterfly_overflow;
    reg         overflow_latched;

    always @(posedge clk) begin
        if (!rst_n)
            overflow_latched <= 1'b0;
        else if (we_load)
            overflow_latched <= 1'b0;
        else if (we_math && butterfly_overflow)
            overflow_latched <= 1'b1;
    end

    fft_controller controller_inst (
        .clk(clk),
        .rst_n(rst_n),
        // fft_io_wrapper raises uio_out[0] for all of LOAD and takes a sample
        // every cycle, so the FSM loads on each LOAD cycle.
        .is_valid_input(uio_out[0]),
        .phase_state(phase_state),
        .we_load(we_load),
        .we_math(we_math),
        .addr_a(addr_a),
        .addr_b(addr_b),
        .twiddle_index(twiddle_index),
        .shift_ctrl(shift_ctrl),
        .is_valid_output(is_valid_output),
        .output_imag(output_imag)
    );

    fft_datapath datapath_inst (
        .clk(clk),
        .rst_n(rst_n),
        .we_load(we_load),
        .we_math(we_math),
        .addr_a(addr_a),
        .addr_b(addr_b),
        .d_load(d_load),
        .twiddle_index(twiddle_index),
        .shift_ctrl(shift_ctrl),
        .d_out(d_out),
        .overflow(butterfly_overflow)
    );

    fft_io_wrapper io_wrapper_inst (
        .clk(clk),
        .rst_n(rst_n),
        .ui_in(ui_in[6:0]),
        .Phase_State(phase_state),
        .D_out(d_out),
        .overflow_flag(overflow_latched),
        .D_load(d_load),
        .uo_out(uo_out),
        .uio_out(uio_out),
        .uio_oe(uio_oe)
    );

    // fft_io_wrapper derives its own valid and real/imaginary selects.
    wire _unused = &{ena, ui_in[7], uio_in, is_valid_output, output_imag, 1'b0};

endmodule
`default_nettype wire
