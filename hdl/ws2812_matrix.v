`timescale 1ns / 1ps

// 8x8 WS2812B LED matrix bar-graph driver for fft_band_accumulator.
// Expects 8 band levels in 0..8*256 (0..2048): each LED row (0=bottom .. 7=top)
// has a fixed rainbow color whose brightness varies from 0 to 255 according to
// clamp(band_level - row*256, 0, 255). Outputs 24-bit GRB MSB-first.
module ws2812_matrix #(
    parameter integer CLK_FREQ_HZ = 125000000,
    parameter integer LEVEL_WIDTH = 12,
    parameter integer RESET_US = 300,
    parameter integer SERPENTINE = 0,
    parameter integer COL_MAJOR = 1,
    parameter integer FLIP_X = 0,
    parameter integer FLIP_Y = 0,
    parameter integer BRIGHTNESS_SHIFT = 0
)(
    input  wire iClk,
    input  wire iNRst,

    input  wire iBandsValid,
    input  wire [LEVEL_WIDTH-1:0] iBandLevel0,
    input  wire [LEVEL_WIDTH-1:0] iBandLevel1,
    input  wire [LEVEL_WIDTH-1:0] iBandLevel2,
    input  wire [LEVEL_WIDTH-1:0] iBandLevel3,
    input  wire [LEVEL_WIDTH-1:0] iBandLevel4,
    input  wire [LEVEL_WIDTH-1:0] iBandLevel5,
    input  wire [LEVEL_WIDTH-1:0] iBandLevel6,
    input  wire [LEVEL_WIDTH-1:0] iBandLevel7,

    output reg  oData,
    output wire oBusy
);

    localparam integer CLK_MHZ       = CLK_FREQ_HZ / 1000000;
    localparam integer T0H_CYCLES    = (CLK_MHZ * 360) / 1000;
    localparam integer T1H_CYCLES    = (CLK_MHZ * 800) / 1000;
    localparam integer TBIT_CYCLES   = (CLK_MHZ * 1250) / 1000;
    localparam integer TRESET_CYCLES = CLK_MHZ * RESET_US;
    localparam integer CNT_WIDTH     = $clog2(TRESET_CYCLES + 1);

    localparam [2:0] S_IDLE        = 3'd0;
    localparam [2:0] S_LOAD_ADDR   = 3'd1;
    localparam [2:0] S_LOAD_BRIGHT = 3'd2;
    localparam [2:0] S_LOAD_COLOR  = 3'd3;
    localparam [2:0] S_SEND_BIT    = 3'd4;
    localparam [2:0] S_RESET       = 3'd5;

    reg [2:0] state;
    reg [CNT_WIDTH-1:0] cycle_cnt;
    reg [5:0] led_idx;
    reg [4:0] bit_idx;
    reg [23:0] shift_reg;

    reg frame_pending;
    reg [LEVEL_WIDTH-1:0] band_pending0, band_pending1, band_pending2, band_pending3;
    reg [LEVEL_WIDTH-1:0] band_pending4, band_pending5, band_pending6, band_pending7;
    reg [LEVEL_WIDTH-1:0] band_active0,  band_active1,  band_active2,  band_active3;
    reg [LEVEL_WIDTH-1:0] band_active4,  band_active5,  band_active6,  band_active7;

    // Pipeline registers between led_idx -> shift_reg to meet 125 MHz timing.
    reg [2:0] row_r;
    reg [LEVEL_WIDTH-1:0] col_level_r;
    reg [7:0] led_brightness_r;
    reg [7:0] base_r_r, base_g_r, base_b_r;

    assign oBusy = (state != S_IDLE);

    // Stage A (S_LOAD_ADDR): map linear LED index (0..63) to (col, row) and select band level.
    wire [2:0] raw_x = COL_MAJOR ? led_idx[5:3] : led_idx[2:0];
    wire [2:0] raw_y = COL_MAJOR ? led_idx[2:0] : led_idx[5:3];
    wire [2:0] x_serp = (SERPENTINE && !COL_MAJOR && raw_y[0]) ? (3'd7 - raw_x) : raw_x;
    wire [2:0] y_serp = (SERPENTINE &&  COL_MAJOR && raw_x[0]) ? (3'd7 - raw_y) : raw_y;
    wire [2:0] col_w  = FLIP_X ? (3'd7 - x_serp) : x_serp;
    wire [2:0] row_w  = FLIP_Y ? (3'd7 - y_serp) : y_serp;

    reg [LEVEL_WIDTH-1:0] col_level_w;
    always @(*) begin
        case (col_w)
            3'd0: col_level_w = band_active0;
            3'd1: col_level_w = band_active1;
            3'd2: col_level_w = band_active2;
            3'd3: col_level_w = band_active3;
            3'd4: col_level_w = band_active4;
            3'd5: col_level_w = band_active5;
            3'd6: col_level_w = band_active6;
            3'd7: col_level_w = band_active7;
        endcase
    end

    // Stage B (S_LOAD_BRIGHT): compute per-LED brightness (0..255) and lookup row color.
    wire signed [LEVEL_WIDTH:0] level_diff_w =
        $signed({1'b0, col_level_r}) - $signed({{(LEVEL_WIDTH-10){1'b0}}, row_r, 8'd0});
    wire [7:0] led_brightness_w =
        (level_diff_w <= 0)   ? 8'd0 :
        (level_diff_w >= 255) ? 8'd255 :
                                level_diff_w[7:0];

    reg [7:0] base_r_w;
    reg [7:0] base_g_w;
    reg [7:0] base_b_w;
    always @(*) begin
        case (row_r)
            3'd0: begin base_r_w = 8'd255; base_g_w = 8'd0;   base_b_w = 8'd0;   end // Red
            3'd1: begin base_r_w = 8'd255; base_g_w = 8'd96;  base_b_w = 8'd0;   end // Orange
            3'd2: begin base_r_w = 8'd255; base_g_w = 8'd255; base_b_w = 8'd0;   end // Yellow
            3'd3: begin base_r_w = 8'd0;   base_g_w = 8'd255; base_b_w = 8'd0;   end // Green
            3'd4: begin base_r_w = 8'd0;   base_g_w = 8'd255; base_b_w = 8'd255; end // Cyan
            3'd5: begin base_r_w = 8'd0;   base_g_w = 8'd0;   base_b_w = 8'd255; end // Blue
            3'd6: begin base_r_w = 8'd128; base_g_w = 8'd0;   base_b_w = 8'd255; end // Indigo
            3'd7: begin base_r_w = 8'd255; base_g_w = 8'd0;   base_b_w = 8'd180; end // Magenta
        endcase
    end

    // Stage C (S_LOAD_COLOR): scale each RGB channel by registered brightness.
    wire [15:0] prod_r_w = base_r_r * led_brightness_r;
    wire [15:0] prod_g_w = base_g_r * led_brightness_r;
    wire [15:0] prod_b_w = base_b_r * led_brightness_r;

    wire [7:0] scaled_r_w = (led_brightness_r == 8'd255) ? base_r_r : prod_r_w[15:8];
    wire [7:0] scaled_g_w = (led_brightness_r == 8'd255) ? base_g_r : prod_g_w[15:8];
    wire [7:0] scaled_b_w = (led_brightness_r == 8'd255) ? base_b_r : prod_b_w[15:8];

    wire [7:0] out_r_w = scaled_r_w >> BRIGHTNESS_SHIFT;
    wire [7:0] out_g_w = scaled_g_w >> BRIGHTNESS_SHIFT;
    wire [7:0] out_b_w = scaled_b_w >> BRIGHTNESS_SHIFT;

    wire [CNT_WIDTH-1:0] high_cycles_w =
        shift_reg[23] ? T1H_CYCLES : T0H_CYCLES;

    always @(posedge iClk or negedge iNRst) begin
        if (!iNRst) begin
            state            <= S_IDLE;
            cycle_cnt        <= {CNT_WIDTH{1'b0}};
            led_idx          <= 6'd0;
            bit_idx          <= 5'd0;
            shift_reg        <= 24'd0;
            oData            <= 1'b0;
            frame_pending    <= 1'b0;
            row_r            <= 3'd0;
            col_level_r      <= {LEVEL_WIDTH{1'b0}};
            led_brightness_r <= 8'd0;
            base_r_r         <= 8'd0;
            base_g_r         <= 8'd0;
            base_b_r         <= 8'd0;

            band_pending0 <= {LEVEL_WIDTH{1'b0}};
            band_pending1 <= {LEVEL_WIDTH{1'b0}};
            band_pending2 <= {LEVEL_WIDTH{1'b0}};
            band_pending3 <= {LEVEL_WIDTH{1'b0}};
            band_pending4 <= {LEVEL_WIDTH{1'b0}};
            band_pending5 <= {LEVEL_WIDTH{1'b0}};
            band_pending6 <= {LEVEL_WIDTH{1'b0}};
            band_pending7 <= {LEVEL_WIDTH{1'b0}};

            band_active0  <= {LEVEL_WIDTH{1'b0}};
            band_active1  <= {LEVEL_WIDTH{1'b0}};
            band_active2  <= {LEVEL_WIDTH{1'b0}};
            band_active3  <= {LEVEL_WIDTH{1'b0}};
            band_active4  <= {LEVEL_WIDTH{1'b0}};
            band_active5  <= {LEVEL_WIDTH{1'b0}};
            band_active6  <= {LEVEL_WIDTH{1'b0}};
            band_active7  <= {LEVEL_WIDTH{1'b0}};
        end else begin
            // Double-buffer incoming frames to prevent mid-frame tearing.
            if (iBandsValid) begin
                band_pending0 <= iBandLevel0;
                band_pending1 <= iBandLevel1;
                band_pending2 <= iBandLevel2;
                band_pending3 <= iBandLevel3;
                band_pending4 <= iBandLevel4;
                band_pending5 <= iBandLevel5;
                band_pending6 <= iBandLevel6;
                band_pending7 <= iBandLevel7;
                frame_pending <= 1'b1;
            end

            case (state)
                S_IDLE: begin
                    oData     <= 1'b0;
                    cycle_cnt <= {CNT_WIDTH{1'b0}};
                    if (frame_pending || iBandsValid) begin
                        band_active0  <= iBandsValid ? iBandLevel0 : band_pending0;
                        band_active1  <= iBandsValid ? iBandLevel1 : band_pending1;
                        band_active2  <= iBandsValid ? iBandLevel2 : band_pending2;
                        band_active3  <= iBandsValid ? iBandLevel3 : band_pending3;
                        band_active4  <= iBandsValid ? iBandLevel4 : band_pending4;
                        band_active5  <= iBandsValid ? iBandLevel5 : band_pending5;
                        band_active6  <= iBandsValid ? iBandLevel6 : band_pending6;
                        band_active7  <= iBandsValid ? iBandLevel7 : band_pending7;
                        frame_pending <= 1'b0;
                        led_idx       <= 6'd0;
                        state         <= S_LOAD_ADDR;
                    end
                end

                S_LOAD_ADDR: begin
                    oData       <= 1'b0;
                    row_r       <= row_w;
                    col_level_r <= col_level_w;
                    state       <= S_LOAD_BRIGHT;
                end

                S_LOAD_BRIGHT: begin
                    oData            <= 1'b0;
                    led_brightness_r <= led_brightness_w;
                    base_r_r         <= base_r_w;
                    base_g_r         <= base_g_w;
                    base_b_r         <= base_b_w;
                    state            <= S_LOAD_COLOR;
                end

                S_LOAD_COLOR: begin
                    oData     <= 1'b0;
                    // WS2812B expects 24-bit GRB, MSB first.
                    shift_reg <= {out_g_w, out_r_w, out_b_w};
                    bit_idx   <= 5'd23;
                    cycle_cnt <= {CNT_WIDTH{1'b0}};
                    state     <= S_SEND_BIT;
                end

                S_SEND_BIT: begin
                    oData <= (cycle_cnt < high_cycles_w) ? 1'b1 : 1'b0;

                    if (cycle_cnt == TBIT_CYCLES - 1) begin
                        cycle_cnt <= {CNT_WIDTH{1'b0}};
                        if (bit_idx == 5'd0) begin
                            if (led_idx == 6'd63) begin
                                state <= S_RESET;
                            end else begin
                                led_idx <= led_idx + 6'd1;
                                state   <= S_LOAD_ADDR;
                            end
                        end else begin
                            shift_reg <= {shift_reg[22:0], 1'b0};
                            bit_idx   <= bit_idx - 5'd1;
                        end
                    end else begin
                        cycle_cnt <= cycle_cnt + 1'b1;
                    end
                end

                S_RESET: begin
                    oData <= 1'b0;
                    if (cycle_cnt == TRESET_CYCLES - 1) begin
                        cycle_cnt <= {CNT_WIDTH{1'b0}};
                        state     <= S_IDLE;
                    end else begin
                        cycle_cnt <= cycle_cnt + 1'b1;
                    end
                end

                default: begin
                    oData <= 1'b0;
                    state <= S_IDLE;
                end
            endcase
        end
    end

endmodule
