`timescale 1ns / 1ps

// Vivado behavioral simulation top for audio_buffer (with src_clk tied to clk) and fft.v.
// Compile the project's window_rom and fft_twiddle_rom with this file. Use tables that match
// N_POINT: e.g. for 1024 points set N_POINT=1024, WINDOW_MEM_FILE="hannwindow1024.mem",
// and TWIDDLE_MEM_FILE="twiddle_1024.mem".
module tb_fft #(
    parameter integer N_POINT = 8,
    parameter WINDOW_MEM_FILE = "hannwindow8.mem",
    parameter TWIDDLE_MEM_FILE = "twiddle_8.mem",
    parameter PERIODIC_HANN = 1'b0,
    parameter integer BIN_TOLERANCE = 8
);
    localparam integer ADDR_WIDTH = $clog2(N_POINT);
    localparam integer BUFFER_ADDR_WIDTH = ADDR_WIDTH + 1;
    localparam integer BUFFER_SIZE = 2 ** BUFFER_ADDR_WIDTH;
    localparam integer BUTTERFLIES_PER_FRAME = (N_POINT / 2) * ADDR_WIDTH;
    localparam [BUFFER_ADDR_WIDTH-1:0] FRAME_START =
        BUFFER_SIZE - 3;
    localparam real TWO_PI = 6.283185307179586;

    reg clk = 1'b0;
    reg rst_n = 1'b1;
    reg signed [15:0] sample_in = 16'sd0;
    reg sample_valid = 1'b0;
    wire sample_overflow;
    wire frame_ready;
    wire [BUFFER_ADDR_WIDTH-1:0] frame_start;
    wire signed [15:0] buffer_read_data;
    wire [BUFFER_ADDR_WIDTH-1:0] read_address;
    wire frame_accept, busy, fft_done;
    reg [ADDR_WIDTH-1:0] result_addr = {ADDR_WIDTH{1'b0}};
    wire signed [15:0] result_real;
    wire signed [15:0] result_imag;

    reg signed [15:0] audio_buffer [0:BUFFER_SIZE-1];
    integer frame_samples [0:N_POINT-1];
    integer windowed_samples [0:N_POINT-1];
    real dft_cos [0:N_POINT-1];
    real dft_sin [0:N_POINT-1];

    // 125 MHz FFT clock and a one-clock synchronous audio-buffer read.
    always #4 clk = ~clk;
    always @(posedge clk)
        buffer_read_data <= audio_buffer[read_address];

    audio_buffer #(
        .DATA_WIDTH(16),
        .BUFFER_SIZE(BUFFER_SIZE),
        .HOP_SIZE(HOP_SIZE),
        .ADDR_WIDTH(BUFFER_ADDR_WIDTH)
    ) u_audio_buffer (
        .src_clk(clk),
        .clk(clk),
        .rst_n(rst_n),
        .sample_in(sample_in),
        .sample_valid(sample_valid),
        .sample_overflow(sample_overflow),
        .read_addr(read_address),
        .read_data(buffer_read_data),
        .frame_ready(frame_ready),
        .frame_start(frame_start)
    );

    // Tag the real buffer's one-clock read for the waveform and scoreboard.
    always @(posedge clk) begin
        buffer_data_valid <= rst_n && buffer_read_valid;
        if (rst_n && buffer_read_valid)
            buffer_data_address <= read_address;
    end

    fft #(
        .N_POINT(N_POINT),
        .BUFFER_ADDR_WIDTH(BUFFER_ADDR_WIDTH),
        .WINDOW_MEM_FILE(WINDOW_MEM_FILE),
        .TWIDDLE_MEM_FILE(TWIDDLE_MEM_FILE)
    ) dut (
        .iClk(clk),
        .iNRst(rst_n),
        .iFrameReady(frame_ready),
        .iBufferReadData(buffer_read_data),
        .iFrameStart(FRAME_START),
        .oReadAddress(read_address),
        .oFrameAccept(frame_accept),
        .oBusy(busy),
        .oDone(fft_done),
        .iResultAddr(result_addr),
        .oResultReal(result_real),
        .oResultImag(result_imag)
    );

    integer cycle = 0;
    integer read_cycle = 0;
    integer frame_count = 0;
    integer done_count = 0;
    integer butterfly_count = 0;
    reg pending_butterfly = 1'b0;
    reg expect_done = 1'b0;

    // Check the serialized read/multiply/add/write schedule.
    always @(posedge clk) begin
        if (!rst_n) begin
            expect_done = 1'b0;
        end else begin
            cycle = cycle + 1;

            if (sample_overflow) begin
                $display("FAIL: audio_buffer reported sample_overflow");
                $stop;
                $finish;
            end

            if (fft_done !== expect_done) begin
                $display("FAIL: oDone mismatch (got %b, expected %b)", fft_done, expect_done);
                $stop;
                $finish;
            end
            expect_done = dut.fft_calc_done;

            if (frame_accept) begin
                frame_count = frame_count + 1;
                butterfly_count = 0;
                pending_butterfly = 1'b0;
            end

            if (dut.butterfly_read_en) begin
                if (pending_butterfly) begin
                    $display("FAIL: New butterfly issued before the previous write");
                    $stop;
                    $finish;
                end
                if (butterfly_count > 0 && cycle - read_cycle != 4) begin
                    $display("FAIL: Expected a new butterfly every four clocks");
                    $stop;
                    $finish;
                end
                read_cycle = cycle;
                pending_butterfly = 1'b1;
            end

            if (dut.butterfly_write_en) begin
                if (!pending_butterfly || cycle - read_cycle != 3) begin
                    $display("FAIL: Expected write three clocks after the read edge");
                    $stop;
                    $finish;
                end
                pending_butterfly = 1'b0;
                butterfly_count = butterfly_count + 1;
                if (butterfly_count > BUTTERFLIES_PER_FRAME) begin
                    $display("FAIL: Too many butterfly writes in frame %0d", frame_count);
                    $stop;
                    $finish;
                end
            end

            if (dut.fft_calc_done) begin
                if (!dut.butterfly_write_en || butterfly_count != BUTTERFLIES_PER_FRAME) begin
                    $display("FAIL: fft_calc_done did not coincide with the final write");
                    $stop;
                    $finish;
                end
                done_count = done_count + 1;
            end
        end
    end

    // Reduce the angle before evaluating the cosine series.
    function automatic real cosine;
        input angle;
        real angle;
        real x;
        real term;
        integer order;
        begin
            x = angle;
            while (x > TWO_PI / 2.0) x = x - TWO_PI;
            while (x < -TWO_PI / 2.0) x = x + TWO_PI;
            term = 1.0;
            cosine = term;
            for (order = 1; order <= 14; order = order + 1) begin
                term = -term * x * x / ((2 * order - 1) * (2 * order));
                cosine = cosine + term;
            end
        end
    endfunction

    function automatic integer nearest_integer;
        input value;
        real value;
        begin
            if (value >= 0.0)
                nearest_integer = $rtoi(value + 0.5);
            else
                nearest_integer = $rtoi(value - 0.5);
        end
    endfunction

    function automatic real absolute;
        input value;
        real value;
        begin
            if (value < 0.0)
                absolute = -value;
            else
                absolute = value;
        end
    endfunction

    task automatic prepare_frame;
        input integer frame_number;
        integer sample_index;
        integer hann_denominator;
        integer coeff_q15;
        real angle;
        real tone;
        begin
            hann_denominator = PERIODIC_HANN ? N_POINT : N_POINT - 1;
            for (sample_index = 0; sample_index < N_POINT; sample_index = sample_index + 1) begin
                if (frame_number == 1) begin
                    // An off-center negative impulse makes the phase visible.
                    frame_samples[sample_index] =
                        (sample_index == N_POINT / 2 - 1) ? -26000 : 0;
                end else begin
                    angle = TWO_PI * sample_index / N_POINT;
                    tone = 18000.0 * cosine(angle + 0.4) +
                            9000.0 * cosine(TWO_PI / 4.0 - 3.0 * angle);
                    // Add deterministic broadband content to exercise other bins.
                    frame_samples[sample_index] =
                        nearest_integer(tone) + ((sample_index * 127 + 53) % 509) - 254;
                end

    task automatic send_sample;
        input signed [15:0] value;
        begin
            @(negedge clk);
            sample_in = value;
            sample_valid = 1'b1;
            @(negedge clk);
            sample_valid = 1'b0;
            // Allow audio_buffer's 2-FF toggle CDC handshake to complete when src_clk == clk.
            repeat (6) @(negedge clk);
        end
    endtask

                // Independent Hann formula, with the DUT's Q15 window rounding.
                angle = TWO_PI * sample_index / hann_denominator;
                coeff_q15 = nearest_integer(32768.0 * (0.5 - 0.5 * cosine(angle)));
                windowed_samples[sample_index] =
                    (frame_samples[sample_index] * coeff_q15 + 16384) >>> 15;
            end
        end
    endtask

    task automatic check_bins;
        input integer frame_number;
        integer bin_index;
        integer sample_index;
        integer actual_real;
        integer actual_imag;
        integer mismatches;
        integer phase_index;
        real expected_real;
        real expected_imag;
        real error_real;
        real error_imag;
        real max_error;
        begin
            mismatches = 0;
            max_error = 0.0;
            for (bin_index = 0; bin_index < N_POINT; bin_index = bin_index + 1) begin
                expected_real = 0.0;
                expected_imag = 0.0;

                // Direct forward DFT. The implemented FFT divides by two
                // per stage, so the reference has an overall 1/N scale.
                for (sample_index = 0; sample_index < N_POINT; sample_index = sample_index + 1) begin
                    phase_index = (bin_index * sample_index) % N_POINT;
                    expected_real = expected_real + windowed_samples[sample_index] * dft_cos[phase_index];
                    expected_imag = expected_imag - windowed_samples[sample_index] * dft_sin[phase_index];
                end
                expected_real = expected_real / N_POINT;
                expected_imag = expected_imag / N_POINT;

                @(negedge clk);
                result_addr = bin_index;
                @(posedge clk);
                #1;

                if ((^{result_real, result_imag}) === 1'bx) begin
                    $display("FAIL: Frame %0d bin %0d contains X/Z", frame_number, bin_index);
                    $stop;
                    $finish;
                end

                actual_real = $signed(result_real);
                actual_imag = $signed(result_imag);
                error_real = absolute(actual_real - expected_real);
                error_imag = absolute(actual_imag - expected_imag);

                if (error_real > max_error) max_error = error_real;
                if (error_imag > max_error) max_error = error_imag;
                if (error_real > BIN_TOLERANCE || error_imag > BIN_TOLERANCE) begin
                    if (mismatches < 10)
                        $display("Mismatch frame %0d bin %0d: got (%0d, %0d), expected (%0.2f, %0.2f)",
                                 frame_number, bin_index, actual_real, actual_imag,
                                 expected_real, expected_imag);
                    mismatches = mismatches + 1;
                end
            end
            if (mismatches != 0) begin
                $display("FAIL: Frame %0d failed: %0d bins exceeded tolerance", frame_number, mismatches);
                $stop;
                $finish;
            end

            $display("PASS frame %0d: %0d bins and %0d butterflies, max component error %0.2f counts",
                     frame_number, N_POINT, butterfly_count, max_error);
        end
    endtask

    initial begin
        repeat (8 * N_POINT * ADDR_WIDTH + 64) @(posedge clk);
        $display("FAIL: Timeout waiting for the FFT");
        $stop;
        $finish;
    end

    integer frame_number;
    integer phase_index;
    real phase_angle;
    initial begin
        if (N_POINT < 4 || (N_POINT & (N_POINT - 1)) != 0) begin
            $display("FAIL: Use a power-of-two N_POINT of at least four");
            $stop;
            $finish;
        end

        for (phase_index = 0; phase_index < N_POINT; phase_index = phase_index + 1) begin
            phase_angle = TWO_PI * phase_index / N_POINT;
            dft_cos[phase_index] = cosine(phase_angle);
            dft_sin[phase_index] = cosine(TWO_PI / 4.0 - phase_angle);
        end

        #1 rst_n = 1'b0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;

        for (frame_number = 1; frame_number <= 2; frame_number = frame_number + 1) begin
            @(negedge clk);
            prepare_frame(frame_number);
            frame_ready = 1'b1;
            @(negedge clk);
            frame_ready = 1'b0;
            if (!busy || frame_count != frame_number) begin
                $display("FAIL: FFT failed to accept frame %0d", frame_number);
                $stop;
                $finish;
            end

            wait (!busy);
            @(negedge clk);
            if (done_count != frame_number) begin
                $display("FAIL: Missing or extra fft_calc_done pulse in frame %0d", frame_number);
                $stop;
                $finish;
            end
            check_bins(frame_number);
        end

        $display("All FFT tests passed for N_POINT=%0d", N_POINT);
        $finish;
    end
endmodule