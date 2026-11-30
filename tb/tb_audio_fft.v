`timescale 1ns / 1ps

//written by AI

module tb_audio_fft;

    // ========================================================
    // PARAMETERS
    // ========================================================

    parameter DATA_WIDTH = 16;
    parameter N_POINT = 8;
    parameter BUFFER_SIZE = 8;
    parameter HOP_SIZE = 4;

    parameter ADDR_WIDTH = 3;
    parameter BUFFER_ADDR_WIDTH = 3;

    parameter COEFF_WIDTH = 16;
    parameter FRAC = 15;

    parameter NUM_SAMPLES = 32;
    parameter EXPECTED_FRAMES = 7;

    // ========================================================
    // CLOCKS AND RESET
    // ========================================================

    reg clk;
    reg src_clk;
    reg rst_n;

    // 125 MHz base clock
    always #4 clk = ~clk;

    // Approximately 3.072 MHz I2S clock
    always #162.7604 src_clk = ~src_clk;

    // ========================================================
    // AUDIO SOURCE
    // ========================================================

    reg signed [DATA_WIDTH-1:0] sample_in;
    reg sample_valid;

    wire sample_overflow;

    // ========================================================
    // BUFFER - FFT INTERFACE
    // ========================================================

    wire frame_ready;

    wire [BUFFER_ADDR_WIDTH-1:0] frame_start;
    wire [BUFFER_ADDR_WIDTH-1:0] read_addr;

    wire signed [DATA_WIDTH-1:0] read_data;

    wire frame_accept;
    wire fft_busy;

    // ========================================================
    // AUDIO BUFFER
    // ========================================================

    audio_buffer #(
        .DATA_WIDTH(DATA_WIDTH),
        .BUFFER_SIZE(BUFFER_SIZE),
        .HOP_SIZE(HOP_SIZE),
        .ADDR_WIDTH(BUFFER_ADDR_WIDTH)
    ) audio_buffer_src (
        .src_clk(src_clk),
        .clk(clk),
        .rst_n(rst_n),

        .sample_in(sample_in),
        .sample_valid(sample_valid),
        .sample_overflow(sample_overflow),

        .read_addr(read_addr),
        .read_data(read_data),
        .frame_ready(frame_ready),
        .frame_start(frame_start)
    );

    // ========================================================
    // FFT
    // ========================================================

    fft #(
        .DATA_WIDTH(DATA_WIDTH),
        .N_POINT(N_POINT),
        .ADDR_WIDTH(ADDR_WIDTH),
        .BUFFER_ADDR_WIDTH(BUFFER_ADDR_WIDTH),
        .COEFF_WIDTH(COEFF_WIDTH),
        .FRAC(FRAC)
    ) fft_src (
        .iClk(clk),
        .iNRst(rst_n),

        .iFrameReady(frame_ready),
        .iFrameStart(frame_start),
        .iBufferReadData(read_data),

        .oReadAddress(read_addr),
        .oFrameAccept(frame_accept),
        .oBusy(fft_busy)
    );

    // ========================================================
    // REFERENCE DATA
    // ========================================================

    reg signed [DATA_WIDTH-1:0]
        input_samples [0:NUM_SAMPLES-1];

    reg [COEFF_WIDTH-1:0]
        window_reference [0:N_POINT-1];

    integer frame_count;
    integer accepted_frames;
    integer errors;

    integer i;
    integer n;

    integer original_index;
    integer reversed_address;
    integer expected_frame_start;

    reg signed [32:0] expected_product;
    reg signed [DATA_WIDTH-1:0] expected_sample;

    // ========================================================
    // BIT REVERSAL FUNCTION
    // ========================================================

    function [ADDR_WIDTH-1:0] bit_reverse;

        input [ADDR_WIDTH-1:0] index;

        integer j;

        begin

            for (j = 0; j < ADDR_WIDTH; j = j + 1)
            begin
                bit_reverse[j] = index[ADDR_WIDTH-1-j];
            end

        end

    endfunction

    // ========================================================
    // SEND ONE AUDIO SAMPLE
    // ========================================================

    task send_sample;

        input signed [DATA_WIDTH-1:0] value;

        begin

            @(negedge src_clk);

            sample_in = value;
            sample_valid = 1'b1;

            @(negedge src_clk);

            sample_valid = 1'b0;

            // Allow the CDC handshake to complete
            repeat (8) @(negedge src_clk);

        end

    endtask

    // ========================================================
    // MONITOR FRAME ACCEPTANCE
    // ========================================================

    always @(posedge clk)
    begin

        if (rst_n && frame_ready)
        begin

            if (frame_accept !== 1'b1)
            begin

                $display("ERROR: FFT missed a frame");

                $finish;

            end

            accepted_frames = accepted_frames + 1;

            $display(
                "Frame accepted: %0d, start address: %0d",
                accepted_frames,
                frame_start
            );

        end

    end

    // ========================================================
    // VERIFY FFT WORKING MEMORY
    // ========================================================

    always @(negedge clk)
    begin

        if (rst_n &&
            fft_src.s_FSM_current == fft_src.s_fftstages)
        begin

            $display("----------------------------------------");
            $display("Checking frame %0d", frame_count);
            $display("----------------------------------------");

            expected_frame_start =
                (frame_count * HOP_SIZE) % BUFFER_SIZE;

            if (fft_src.frame_start !==
                expected_frame_start[BUFFER_ADDR_WIDTH-1:0])
            begin

                $display("ERROR: Incorrect frame start");

                errors = errors + 1;

            end

            for (n = 0; n < N_POINT; n = n + 1)
            begin

                // Index in the original audio sequence

                original_index =
                    frame_count * HOP_SIZE + n;

                // Destination address in FFT RAM

                reversed_address = bit_reverse(n);

                // Window multiplication

                expected_product =
                    input_samples[original_index] *
                    $signed({1'b0, window_reference[n]});

                // Rounding and conversion to Q1.15

                expected_sample =
                    (expected_product + 33'sd16384)
                    >>> FRAC;

                // Verify real component

                if (fft_src.fft_real[reversed_address]
                    !== expected_sample)
                begin

                    $display(
                        "ERROR: index=%0d addr=%0d expected=%0d actual=%0d",
                        n,
                        reversed_address,
                        expected_sample,
                        fft_src.fft_real[reversed_address]
                    );

                    errors = errors + 1;

                end
                else
                begin

                    $display(
                        "PASS: index=%0d addr=%0d input=%0d result=%0d",
                        n,
                        reversed_address,
                        input_samples[original_index],
                        expected_sample
                    );

                end

                // Verify imaginary component

                if (fft_src.fft_imag[reversed_address] !== 0)
                begin

                    $display("ERROR: Imaginary component not zero");

                    errors = errors + 1;

                end

            end

            frame_count = frame_count + 1;

        end

    end

    // ========================================================
    // MAIN TEST SEQUENCE
    // ========================================================

    initial
    begin

        // Initialize signals

        clk = 1'b0;
        src_clk = 1'b0;
        rst_n = 1'b0;

        sample_in = 0;
        sample_valid = 1'b0;

        frame_count = 0;
        accepted_frames = 0;
        errors = 0;

        // ====================================================
        // REFERENCE HANN WINDOW (8 POINTS, UQ1.15)
        // ====================================================

        window_reference[0] = 16'd0;
        window_reference[1] = 16'd6169;
        window_reference[2] = 16'd20030;
        window_reference[3] = 16'd31145;
        window_reference[4] = 16'd31145;
        window_reference[5] = 16'd20030;
        window_reference[6] = 16'd6169;
        window_reference[7] = 16'd0;

        // ====================================================
        // GENERATE AUDIO SAMPLES
        // ====================================================

        for (i = 0; i < NUM_SAMPLES; i = i + 1)
        begin

            if (i % 2 == 0)
                input_samples[i] = (i + 1) * 500;
            else
                input_samples[i] = -(i + 1) * 500;

        end

        // ====================================================
        // RESET
        // ====================================================

        repeat (5) @(negedge src_clk);

        rst_n = 1'b1;

        repeat (5) @(negedge src_clk);

        // ====================================================
        // TRANSMIT AUDIO SAMPLES
        // ====================================================

        for (i = 0; i < NUM_SAMPLES; i = i + 1)
        begin

            send_sample(input_samples[i]);

        end

        // Allow remaining operations to complete

        repeat (100) @(posedge clk);

        @(negedge clk);
        #1;

        // ====================================================
        // FINAL CHECKS
        // ====================================================

        if (sample_overflow !== 1'b0)
        begin

            $display("ERROR: Audio buffer overflow");

            errors = errors + 1;

        end

        if (frame_count != EXPECTED_FRAMES)
        begin

            $display("ERROR: Incorrect number of verified frames");

            errors = errors + 1;

        end

        if (accepted_frames != EXPECTED_FRAMES)
        begin

            $display("ERROR: Incorrect number of accepted frames");

            errors = errors + 1;

        end

        $display("");
        $display("========================================");
        $display("SIMULATION RESULTS");
        $display("========================================");

        $display("Samples sent:    %0d", NUM_SAMPLES);
        $display("Expected frames: %0d", EXPECTED_FRAMES);
        $display("Accepted frames: %0d", accepted_frames);
        $display("Verified frames: %0d", frame_count);
        $display("Errors:          %0d", errors);

        if (errors == 0)
            $display("TEST PASSED");
        else
            $display("TEST FAILED");

        $finish;

    end

    // ========================================================
    // SIMULATION TIMEOUT
    // ========================================================

    initial
    begin

        #1000000;

        $display("ERROR: Simulation timeout");

        $finish;

    end

endmodule