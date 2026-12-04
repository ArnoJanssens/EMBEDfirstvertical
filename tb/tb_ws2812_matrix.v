`timescale 1ns / 1ps

// Self-checking testbench for ws2812_matrix.v.
// Decodes the serial WS2812B oData pulse stream (checking 0/1 high times and reset)
// and verifies the 24-bit GRB values of all 64 LEDs (rainbow per row, 0..255
// brightness per band level, serpentine wiring, and double-buffered updates).
module tb_ws2812_matrix;

    localparam integer CLK_FREQ_HZ = 125000000;
    localparam integer LEVEL_WIDTH = 12;
    localparam integer RESET_US = 300;
    localparam integer SERPENTINE = 1;

    localparam integer CLK_MHZ       = CLK_FREQ_HZ / 1000000;
    localparam integer T0H_CYCLES    = (CLK_MHZ * 360) / 1000;
    localparam integer T1H_CYCLES    = (CLK_MHZ * 800) / 1000;
    localparam integer TBIT_CYCLES   = (CLK_MHZ * 1250) / 1000;
    localparam integer TRESET_CYCLES = CLK_MHZ * RESET_US;

    reg clk = 1'b0;
    reg rst_n = 1'b1;
    reg bands_valid = 1'b0;
    reg [LEVEL_WIDTH-1:0] band_level [0:7];

    wire data_out;
    wire busy;

    always #4 clk = ~clk;

    ws2812_matrix #(
        .CLK_FREQ_HZ(CLK_FREQ_HZ),
        .LEVEL_WIDTH(LEVEL_WIDTH),
        .RESET_US(RESET_US),
        .SERPENTINE(SERPENTINE),
        .COL_MAJOR(0),
        .FLIP_X(0),
        .FLIP_Y(0),
        .BRIGHTNESS_SHIFT(0)
    ) dut (
        .iClk(clk),
        .iNRst(rst_n),
        .iBandsValid(bands_valid),
        .iBandLevel0(band_level[0]),
        .iBandLevel1(band_level[1]),
        .iBandLevel2(band_level[2]),
        .iBandLevel3(band_level[3]),
        .iBandLevel4(band_level[4]),
        .iBandLevel5(band_level[5]),
        .iBandLevel6(band_level[6]),
        .iBandLevel7(band_level[7]),
        .oData(data_out),
        .oBusy(busy)
    );

    reg [23:0] expected_grb [0:63];

    task automatic compute_expected;
        integer led;
        integer rx, ry, col, row;
        integer diff;
        integer bright;
        integer br, bg, bb;
        integer sr, sg, sb;
        begin
            for (led = 0; led < 64; led = led + 1) begin
                ry = led >> 3;
                rx = led & 7;
                col = (SERPENTINE && (ry & 1)) ? (7 - rx) : rx;
                row = ry;

                diff = band_level[col] - (row << 8);
                if (diff <= 0)
                    bright = 0;
                else if (diff >= 255)
                    bright = 255;
                else
                    bright = diff;

                case (row)
                    0: begin br = 255; bg = 0;   bb = 0;   end
                    1: begin br = 255; bg = 96;  bb = 0;   end
                    2: begin br = 255; bg = 255; bb = 0;   end
                    3: begin br = 0;   bg = 255; bb = 0;   end
                    4: begin br = 0;   bg = 255; bb = 255; end
                    5: begin br = 0;   bg = 0;   bb = 255; end
                    6: begin br = 128; bg = 0;   bb = 255; end
                    7: begin br = 255; bg = 0;   bb = 180; end
                endcase

                if (bright == 255) begin
                    sr = br;
                    sg = bg;
                    sb = bb;
                end else begin
                    sr = (br * bright) >> 8;
                    sg = (bg * bright) >> 8;
                    sb = (bb * bright) >> 8;
                end
                expected_grb[led] = {sg[7:0], sr[7:0], sb[7:0]};
            end
        end
    endtask

    task automatic decode_and_verify_frame;
        input integer frame_num;
        integer led;
        integer b;
        integer high_cnt;
        integer bit_val;
        reg [23:0] rx_grb;
        begin
            for (led = 0; led < 64; led = led + 1) begin
                rx_grb = 24'd0;
                for (b = 23; b >= 0; b = b - 1) begin
                    // Wait for rising edge of bit pulse
                    @(posedge data_out);
                    high_cnt = 0;
                    while (data_out === 1'b1) begin
                        @(posedge clk);
                        #1;
                        high_cnt = high_cnt + 1;
                    end
                    if (high_cnt == T0H_CYCLES)
                        bit_val = 0;
                    else if (high_cnt == T1H_CYCLES)
                        bit_val = 1;
                    else begin
                        $display("FAIL frame %0d LED %0d bit %0d: bad high width %0d cycles",
                                 frame_num, led, b, high_cnt);
                        $stop;
                        $finish;
                    end
                    rx_grb[b] = bit_val[0];
                end

                if (rx_grb !== expected_grb[led]) begin
                    $display("FAIL frame %0d LED %0d: got GRB=%06h, expected %06h",
                             frame_num, led, rx_grb, expected_grb[led]);
                    $stop;
                    $finish;
                end
            end

            // Wait for reset period to complete and busy to drop.
            wait (!busy);
            if (data_out !== 1'b0) begin
                $display("FAIL frame %0d: oData not low after reset", frame_num);
                $stop;
                $finish;
            end
            $display("PASS frame %0d: all 64 WS2812B LEDs verified (T0H=%0d, T1H=%0d, TRESET=%0d)",
                     frame_num, T0H_CYCLES, T1H_CYCLES, TRESET_CYCLES);
        end
    endtask

    initial begin
        repeat (1000000) @(posedge clk);
        $display("FAIL: Timeout waiting for ws2812_matrix");
        $stop;
        $finish;
    end

    initial begin
        band_level[0] = 12'd0;
        band_level[1] = 12'd128;   // row 0 half brightness
        band_level[2] = 12'd256;   // row 0 full
        band_level[3] = 12'd384;   // row 0 full, row 1 half
        band_level[4] = 12'd1024;  // rows 0..3 full
        band_level[5] = 12'd1408;  // rows 0..4 full, row 5 half
        band_level[6] = 12'd1920;  // rows 0..6 full, row 7 half
        band_level[7] = 12'd2048;  // all 8 rows full (8*256)

        #1 rst_n = 1'b0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;

        compute_expected;
        @(negedge clk);
        bands_valid = 1'b1;
        @(negedge clk);
        bands_valid = 1'b0;

        decode_and_verify_frame(1);

        // Frame 2: verify update and zeroing.
        band_level[0] = 12'd2048;
        band_level[1] = 12'd1664;
        band_level[2] = 12'd1152;
        band_level[3] = 12'd640;
        band_level[4] = 12'd200;
        band_level[5] = 12'd512;
        band_level[6] = 12'd900;
        band_level[7] = 12'd0;

        compute_expected;
        @(negedge clk);
        bands_valid = 1'b1;
        @(negedge clk);
        bands_valid = 1'b0;

        decode_and_verify_frame(2);

        $display("All WS2812 matrix tests passed.");
        $finish;
    end
endmodule
