`timescale 1ns / 1ps

// Self-checking testbench for fft_band_accumulator.v.
// Models fft.v's oDone -> s_idle 1-cycle BRAM read latency and verifies both
// peak-power mode (MODE_ENERGY=0) and energy-sum mode (MODE_ENERGY=1) with
// 0..8*256 dBFS level mapping and fast-attack / slow-decay smoothing.
module tb_fft_band_accumulator;

    localparam integer DATA_WIDTH = 16;
    localparam integer N_POINT = 1024;
    localparam integer ADDR_WIDTH = $clog2(N_POINT);
    localparam integer NUM_BANDS = 8;
    localparam integer GAIN_WIDTH = 16;
    localparam integer GAIN_FRAC = 8;
    localparam integer LEVEL_WIDTH = 12;
    localparam integer LEVEL_MAX = 8 * 256;
    localparam integer LEVEL_TOLERANCE = 3;
    localparam integer SCALED_WIDTH = DATA_WIDTH + GAIN_WIDTH - GAIN_FRAC;
    localparam integer POWER_WIDTH = 2 * SCALED_WIDTH;
    localparam integer ACC_WIDTH_MAX = POWER_WIDTH;
    localparam integer ACC_WIDTH_ENG = POWER_WIDTH + ADDR_WIDTH;

    localparam real LOG10_2 = 0.3010299956639812;
    localparam real DB_MIN = -65.0;
    localparam real DB_MAX = -15.0;
    localparam real FULL_SCALE_POWER = (32767.0 / 2.0) * (32767.0 / 2.0);

    localparam [(NUM_BANDS+1)*16-1:0] BIN_EDGES = {
        16'd513, 16'd171, 16'd86, 16'd43, 16'd22, 16'd11, 16'd6, 16'd3, 16'd1
    };
    localparam [NUM_BANDS*GAIN_WIDTH-1:0] BAND_GAIN_Q8 = {
        16'd1024, 16'd768, 16'd640, 16'd512, 16'd384, 16'd256, 16'd205, 16'd128
    };

    reg clk = 1'b0;
    reg rst_n = 1'b1;
    reg fft_done = 1'b0;
    reg fft_busy = 1'b0;

    reg signed [DATA_WIDTH-1:0] fft_real [0:N_POINT-1];
    reg signed [DATA_WIDTH-1:0] fft_imag [0:N_POINT-1];

    wire [ADDR_WIDTH-1:0] addr_max;
    wire [ADDR_WIDTH-1:0] addr_eng;
    reg signed [DATA_WIDTH-1:0] res_real_max = 16'sd0;
    reg signed [DATA_WIDTH-1:0] res_imag_max = 16'sd0;
    reg signed [DATA_WIDTH-1:0] res_real_eng = 16'sd0;
    reg signed [DATA_WIDTH-1:0] res_imag_eng = 16'sd0;

    wire [LEVEL_WIDTH-1:0] band_level_max0, band_level_max1, band_level_max2, band_level_max3;
    wire [LEVEL_WIDTH-1:0] band_level_max4, band_level_max5, band_level_max6, band_level_max7;
    wire bands_valid_max;
    wire busy_max;

    wire [LEVEL_WIDTH-1:0] band_level_eng0, band_level_eng1, band_level_eng2, band_level_eng3;
    wire [LEVEL_WIDTH-1:0] band_level_eng4, band_level_eng5, band_level_eng6, band_level_eng7;
    wire bands_valid_eng;
    wire busy_eng;

    always #4 clk = ~clk;

    // Model fft.v's Port A synchronous read active only while !fft_busy (s_idle).
    always @(posedge clk) begin
        if (!fft_busy) begin
            res_real_max <= fft_real[addr_max];
            res_imag_max <= fft_imag[addr_max];
            res_real_eng <= fft_real[addr_eng];
            res_imag_eng <= fft_imag[addr_eng];
        end
    end

    fft_band_accumulator #(
        .DATA_WIDTH(DATA_WIDTH),
        .N_POINT(N_POINT),
        .MODE_ENERGY(0),
        .ENABLE_SMOOTHING(1),
        .BIN_EDGES(BIN_EDGES),
        .BAND_GAIN_Q8(BAND_GAIN_Q8)
    ) dut_max (
        .iClk(clk),
        .iNRst(rst_n),
        .iFftDone(fft_done),
        .iResultReal(res_real_max),
        .iResultImag(res_imag_max),
        .oResultAddr(addr_max),
        .oBandLevel0(band_level_max0),
        .oBandLevel1(band_level_max1),
        .oBandLevel2(band_level_max2),
        .oBandLevel3(band_level_max3),
        .oBandLevel4(band_level_max4),
        .oBandLevel5(band_level_max5),
        .oBandLevel6(band_level_max6),
        .oBandLevel7(band_level_max7),
        .oBandsValid(bands_valid_max),
        .oBusy(busy_max)
    );

    fft_band_accumulator #(
        .DATA_WIDTH(DATA_WIDTH),
        .N_POINT(N_POINT),
        .MODE_ENERGY(1),
        .ENABLE_SMOOTHING(1),
        .BIN_EDGES(BIN_EDGES),
        .BAND_GAIN_Q8(BAND_GAIN_Q8)
    ) dut_eng (
        .iClk(clk),
        .iNRst(rst_n),
        .iFftDone(fft_done),
        .iResultReal(res_real_eng),
        .iResultImag(res_imag_eng),
        .oResultAddr(addr_eng),
        .oBandLevel0(band_level_eng0),
        .oBandLevel1(band_level_eng1),
        .oBandLevel2(band_level_eng2),
        .oBandLevel3(band_level_eng3),
        .oBandLevel4(band_level_eng4),
        .oBandLevel5(band_level_eng5),
        .oBandLevel6(band_level_eng6),
        .oBandLevel7(band_level_eng7),
        .oBandsValid(bands_valid_eng),
        .oBusy(busy_eng)
    );

    integer valid_pulses_max = 0;
    integer valid_pulses_eng = 0;
    always @(posedge clk) begin
        if (rst_n) begin
            if (bands_valid_max) valid_pulses_max = valid_pulses_max + 1;
            if (bands_valid_eng) valid_pulses_eng = valid_pulses_eng + 1;
        end
    end

    integer prev_max [0:NUM_BANDS-1];
    integer prev_eng [0:NUM_BANDS-1];
    integer expected_max [0:NUM_BANDS-1];
    integer expected_eng [0:NUM_BANDS-1];

    function automatic real log2_real;
        input value;
        real value;
        real x;
        real frac_bit;
        integer exp_int;
        integer bit_idx;
        begin
            if (value <= 0.0) begin
                log2_real = 0.0;
            end else begin
                x = value;
                exp_int = 0;
                while (x >= 2.0) begin
                    x = x * 0.5;
                    exp_int = exp_int + 1;
                end
                while (x < 1.0) begin
                    x = x * 2.0;
                    exp_int = exp_int - 1;
                end
                log2_real = exp_int;
                frac_bit = 0.5;
                for (bit_idx = 0; bit_idx < 24; bit_idx = bit_idx + 1) begin
                    x = x * x;
                    if (x >= 2.0) begin
                        x = x * 0.5;
                        log2_real = log2_real + frac_bit;
                    end
                    frac_bit = frac_bit * 0.5;
                end
            end
        end
    endfunction

    function automatic integer power_to_level_ref;
        input real power;
        real db;
        real level_f;
        integer level_i;
        begin
            if (power <= 0.0) begin
                power_to_level_ref = 0;
            end else begin
                db = 10.0 * LOG10_2 * log2_real(power / FULL_SCALE_POWER);
                level_f = LEVEL_MAX * (db - DB_MIN) / (DB_MAX - DB_MIN);
                if (level_f <= 0.0)
                    power_to_level_ref = 0;
                else if (level_f >= LEVEL_MAX)
                    power_to_level_ref = LEVEL_MAX;
                else begin
                    level_i = $rtoi(level_f + 0.5);
                    power_to_level_ref = level_i;
                end
            end
        end
    endfunction

    function automatic integer smooth_ref;
        input integer old_val;
        input integer target_val;
        begin
            if (target_val > old_val)
                smooth_ref = (old_val + 7 * target_val + 4) >> 3;
            else
                smooth_ref = (7 * old_val + target_val + 4) >> 3;
        end
    endfunction

    task automatic populate_spectrum;
        input integer mode_case;
        integer k;
        integer b;
        integer b_start;
        integer b_end;
        integer r_val;
        integer i_val;
        reg signed [DATA_WIDTH-1:0] r_s16;
        reg signed [DATA_WIDTH-1:0] i_s16;
        reg [GAIN_WIDTH-1:0] g_q8;
        reg signed [DATA_WIDTH+GAIN_WIDTH:0] prod_r;
        reg signed [DATA_WIDTH+GAIN_WIDTH:0] prod_i;
        reg signed [SCALED_WIDTH-1:0] sr;
        reg signed [SCALED_WIDTH-1:0] si;
        reg signed [POWER_WIDTH-1:0] sq_r;
        reg signed [POWER_WIDTH-1:0] sq_i;
        reg [POWER_WIDTH-1:0] pwr;
        reg [ACC_WIDTH_MAX-1:0] acc_max;
        reg [ACC_WIDTH_ENG-1:0] acc_eng;
        real pwr_max_r;
        real pwr_eng_r;
        integer tgt_max;
        integer tgt_eng;
        begin
            for (k = 0; k < N_POINT; k = k + 1) begin
                if (k == 0) begin
                    // Large DC component: must be ignored because BIN_EDGES starts at 1.
                    fft_real[k] = 16'sd30000;
                    fft_imag[k] = -16'sd30000;
                end else if (mode_case == 3) begin
                    // Silence frame to test decay smoothing.
                    fft_real[k] = 16'sd0;
                    fft_imag[k] = 16'sd0;
                end else begin
                    r_val = ((k * 17 + mode_case * 73) % 201) - 100;
                    i_val = ((k * 29 + mode_case * 97) % 201) - 100;
                    if (k == 2 || k == 4 || k == 9 || k == 15 ||
                        k == 30 || k == 60 || k == 120 || k == 512) begin
                        if (mode_case == 1) begin
                            r_val = -300 - k;
                            i_val = 200 + (k / 2);
                        end else begin
                            r_val = -2000 - k * 4;
                            i_val = 1500 + k * 2;
                        end
                    end
                    fft_real[k] = r_val[DATA_WIDTH-1:0];
                    fft_imag[k] = i_val[DATA_WIDTH-1:0];
                end
            end

            for (b = 0; b < NUM_BANDS; b = b + 1) begin
                acc_max = {ACC_WIDTH_MAX{1'b0}};
                acc_eng = {ACC_WIDTH_ENG{1'b0}};
                b_start = BIN_EDGES[b*16 +: 16];
                b_end   = BIN_EDGES[(b+1)*16 +: 16];
                g_q8    = BAND_GAIN_Q8[b*GAIN_WIDTH +: GAIN_WIDTH];

                for (k = b_start; k < b_end; k = k + 1) begin
                    r_s16 = fft_real[k];
                    i_s16 = fft_imag[k];
                    prod_r = r_s16 * $signed({1'b0, g_q8});
                    prod_i = i_s16 * $signed({1'b0, g_q8});
                    sr = prod_r >>> GAIN_FRAC;
                    si = prod_i >>> GAIN_FRAC;
                    sq_r = sr * sr;
                    sq_i = si * si;
                    pwr = $unsigned(sq_r) + $unsigned(sq_i);
                    if (pwr > acc_max)
                        acc_max = pwr;
                    acc_eng = acc_eng + pwr;
                end

                pwr_max_r = acc_max;
                pwr_eng_r = acc_eng;
                tgt_max = power_to_level_ref(pwr_max_r);
                tgt_eng = power_to_level_ref(pwr_eng_r);
                expected_max[b] = smooth_ref(prev_max[b], tgt_max);
                expected_eng[b] = smooth_ref(prev_eng[b], tgt_eng);
                prev_max[b] = expected_max[b];
                prev_eng[b] = expected_eng[b];
            end
        end
    endtask

    task automatic run_and_check_frame;
        input integer frame_num;
        integer b;
        integer got_max;
        integer got_eng;
        integer diff_max;
        integer diff_eng;
        begin
            populate_spectrum(frame_num);

            // Simulate fft.v's s_done (oDone=1, oBusy=1) -> s_idle (oDone=0, oBusy=0).
            @(negedge clk);
            fft_busy = 1'b1;
            fft_done = 1'b1;
            @(negedge clk);
            fft_busy = 1'b0;
            fft_done = 1'b0;

            wait (bands_valid_max && bands_valid_eng);
            #1;
            for (b = 0; b < NUM_BANDS; b = b + 1) begin
                case (b)
                    0: begin got_max = band_level_max0; got_eng = band_level_eng0; end
                    1: begin got_max = band_level_max1; got_eng = band_level_eng1; end
                    2: begin got_max = band_level_max2; got_eng = band_level_eng2; end
                    3: begin got_max = band_level_max3; got_eng = band_level_eng3; end
                    4: begin got_max = band_level_max4; got_eng = band_level_eng4; end
                    5: begin got_max = band_level_max5; got_eng = band_level_eng5; end
                    6: begin got_max = band_level_max6; got_eng = band_level_eng6; end
                    7: begin got_max = band_level_max7; got_eng = band_level_eng7; end
                endcase

                if (got_max < 0 || got_max > LEVEL_MAX || got_eng < 0 || got_eng > LEVEL_MAX) begin
                    $display("FAIL frame %0d band %0d out of range [0, %0d]: max=%0d eng=%0d",
                             frame_num, b, LEVEL_MAX, got_max, got_eng);
                    $stop;
                    $finish;
                end

                diff_max = (got_max > expected_max[b]) ? (got_max - expected_max[b]) : (expected_max[b] - got_max);
                diff_eng = (got_eng > expected_eng[b]) ? (got_eng - expected_eng[b]) : (expected_eng[b] - got_eng);

                if (diff_max > LEVEL_TOLERANCE) begin
                    $display("FAIL frame %0d max band %0d: got %0d, expected %0d",
                             frame_num, b, got_max, expected_max[b]);
                    $stop;
                    $finish;
                end
                if (diff_eng > LEVEL_TOLERANCE) begin
                    $display("FAIL frame %0d energy band %0d: got %0d, expected %0d",
                             frame_num, b, got_eng, expected_eng[b]);
                    $stop;
                    $finish;
                end
            end

            @(negedge clk);
            if (busy_max || busy_eng || bands_valid_max || bands_valid_eng) begin
                $display("FAIL frame %0d: expected busy and valid to return low", frame_num);
                $stop;
                $finish;
            end

            if (valid_pulses_max !== frame_num || valid_pulses_eng !== frame_num) begin
                $display("FAIL frame %0d: unexpected oBandsValid pulse count", frame_num);
                $stop;
                $finish;
            end

            $display("PASS frame %0d: all %0d bands matched (0..%0d)",
                     frame_num, NUM_BANDS, LEVEL_MAX);
        end
    endtask

    initial begin
        repeat (5000) @(posedge clk);
        $display("FAIL: Timeout waiting for fft_band_accumulator");
        $stop;
        $finish;
    end

    integer b_init;
    initial begin
        for (b_init = 0; b_init < NUM_BANDS; b_init = b_init + 1) begin
            prev_max[b_init] = 0;
            prev_eng[b_init] = 0;
        end

        #1 rst_n = 1'b0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;

        run_and_check_frame(1); // attack from 0
        run_and_check_frame(2); // attack to higher level
        run_and_check_frame(3); // decay on silence + DC only

        $display("All fft_band_accumulator tests passed.");
        $finish;
    end
endmodule
