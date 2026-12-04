`timescale 1ns / 1ps

// Sequential FFT bin-to-band reducer matching floatingpointFFT.py / fpga_fft_visualizer.
// After fft.v pulses oDone, scans bins [BIN_EDGES[b], BIN_EDGES[b+1]) via iResultAddr,
// applies per-band Q8.8 gain, reduces each band via peak power (MODE_ENERGY=0) or summed
// energy (MODE_ENERGY=1), converts power in [DB_MIN, DB_MAX] dBFS to 0..8*256 (0..2048),
// and applies fast-attack (7/8) / slow-decay (1/8) smoothing across frames.
module fft_band_accumulator #(
    parameter integer DATA_WIDTH = 16,
    parameter integer N_POINT = 1024,
    parameter integer ADDR_WIDTH = $clog2(N_POINT),
    parameter integer GAIN_WIDTH = 16,
    parameter integer GAIN_FRAC = 8,
    parameter integer MODE_ENERGY = 0,
    parameter integer LEVEL_WIDTH = 12,
    parameter integer LEVEL_MAX = 8 * 256,
    parameter integer ENABLE_SMOOTHING = 1,
    // Log2-to-level constants for DB_MIN=-65, DB_MAX=-15, P_FS=(32767/2)^2, LEVEL_MAX=2048:
    //   LOG2_SCALE_Q16  = round((2048 / 50) * 10 * log10(2) * 65536 / 1024) = 7891
    //   LOG2_OFFSET_Q16 = round((2048 / 50) * (DB_MIN + 10 * log10(P_FS)) * 65536) = 51776190
    parameter [31:0] LOG2_SCALE_Q16  = 32'd7891,
    parameter [31:0] LOG2_OFFSET_Q16 = 32'd51776190,
    // 18-bit signed scaled components fit in a single 25x18 DSP48E1 squarer and
    // represent full 16-bit FFT outputs up to 4.0x gain (Q8.8=1024) without clamping.
    parameter integer SCALED_WIDTH = 18,
    parameter integer POWER_WIDTH = 2 * SCALED_WIDTH,
    parameter integer ACC_WIDTH = (MODE_ENERGY != 0) ? (POWER_WIDTH + ADDR_WIDTH) : POWER_WIDTH,
    // Default bin edges for N_POINT=1024, FS=48000 (end-exclusive, skips DC bin 0):
    // [1, 3, 6, 11, 22, 43, 86, 171, 513]
    parameter [9*16-1:0] BIN_EDGES = {
        16'd513, 16'd171, 16'd86, 16'd43, 16'd22, 16'd11, 16'd6, 16'd3, 16'd1
    },
    // Default Q8.8 gains matching floatingpointFFT.py [0.5, 0.8, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0]
    parameter [8*GAIN_WIDTH-1:0] BAND_GAIN_Q8 = {
        16'd1024, 16'd768, 16'd640, 16'd512, 16'd384, 16'd256, 16'd205, 16'd128
    }
)(
    input  wire iClk,
    input  wire iNRst,

    // Interface to fft.v
    input  wire iFftDone,
    input  wire signed [DATA_WIDTH-1:0] iResultReal,
    input  wire signed [DATA_WIDTH-1:0] iResultImag,
    output wire [ADDR_WIDTH-1:0] oResultAddr,

    // Smoothed band levels in 0..8*256 (0..2048), one per frequency band
    output reg  [LEVEL_WIDTH-1:0] oBandLevel0,
    output reg  [LEVEL_WIDTH-1:0] oBandLevel1,
    output reg  [LEVEL_WIDTH-1:0] oBandLevel2,
    output reg  [LEVEL_WIDTH-1:0] oBandLevel3,
    output reg  [LEVEL_WIDTH-1:0] oBandLevel4,
    output reg  [LEVEL_WIDTH-1:0] oBandLevel5,
    output reg  [LEVEL_WIDTH-1:0] oBandLevel6,
    output reg  [LEVEL_WIDTH-1:0] oBandLevel7,
    output reg  oBandsValid,
    output wire oBusy
);

    localparam integer NUM_BANDS = 8;
    localparam integer BAND_ADDR_WIDTH = 3;
    localparam integer MSB_WIDTH = (ACC_WIDTH > 1) ? $clog2(ACC_WIDTH) : 1;
    localparam integer PROD_WIDTH = DATA_WIDTH + GAIN_WIDTH + 1;
    localparam [LEVEL_WIDTH-1:0] LEVEL_MAX_U = LEVEL_MAX;
    localparam [31:0] NET_OFFSET_Q16 =
        (LOG2_OFFSET_Q16 >= 32'd32768) ? (LOG2_OFFSET_Q16 - 32'd32768) : 32'd0;
    localparam signed [SCALED_WIDTH-1:0] MAX_SCALED = {1'b0, {(SCALED_WIDTH-1){1'b1}}};
    localparam signed [SCALED_WIDTH-1:0] MIN_SCALED = {1'b1, {(SCALED_WIDTH-1){1'b0}}};

    localparam S_IDLE = 1'b0;
    localparam S_SCAN = 1'b1;

    reg state;
    reg [BAND_ADDR_WIDTH-1:0] band_idx;
    reg [15:0] bin_addr;

    wire [15:0] cur_end = BIN_EDGES[(band_idx+1)*16 +: 16];
    wire [GAIN_WIDTH-1:0] cur_gain = BAND_GAIN_Q8[band_idx*GAIN_WIDTH +: GAIN_WIDTH];

    assign oResultAddr = bin_addr[ADDR_WIDTH-1:0];

    // Stage 1: aligned with fft.v 1-cycle BRAM read latency
    reg valid_d1;
    reg empty_band_d1;
    reg [BAND_ADDR_WIDTH-1:0] band_d1;
    reg [GAIN_WIDTH-1:0] gain_d1;
    reg last_in_band_d1;
    reg done_d1;

    // Stage 2: per-band gain multiply (no async reset on DSP PREGs)
    reg valid_d2;
    reg empty_band_d2;
    reg [BAND_ADDR_WIDTH-1:0] band_d2;
    reg last_in_band_d2;
    reg done_d2;
    reg signed [PROD_WIDTH-1:0] prod_real_d2;
    reg signed [PROD_WIDTH-1:0] prod_imag_d2;

    // Stage 2b: shift & clamp to 18-bit signed for single-DSP squaring
    reg valid_d2b;
    reg empty_band_d2b;
    reg [BAND_ADDR_WIDTH-1:0] band_d2b;
    reg last_in_band_d2b;
    reg done_d2b;
    reg signed [SCALED_WIDTH-1:0] scaled_real_d2b;
    reg signed [SCALED_WIDTH-1:0] scaled_imag_d2b;

    // Stage 3: square real and imag components (single DSP48E1 PREG each)
    reg valid_d3;
    reg empty_band_d3;
    reg [BAND_ADDR_WIDTH-1:0] band_d3;
    reg last_in_band_d3;
    reg done_d3;
    reg signed [POWER_WIDTH-1:0] sq_real_d3;
    reg signed [POWER_WIDTH-1:0] sq_imag_d3;

    // Stage 4: squared magnitude
    reg valid_d4;
    reg empty_band_d4;
    reg [BAND_ADDR_WIDTH-1:0] band_d4;
    reg last_in_band_d4;
    reg done_d4;
    reg [POWER_WIDTH-1:0] power_d4;

    // Stage 5: per-band max/energy accumulation
    reg [ACC_WIDTH-1:0] band_acc;
    reg band_done_d5;
    reg frame_done_d5;
    reg [BAND_ADDR_WIDTH-1:0] band_num_d5;
    reg [ACC_WIDTH-1:0] band_pwr_d5;

    // Stage 6a: leading-one detection
    reg band_done_d5b;
    reg frame_done_d5b;
    reg [BAND_ADDR_WIDTH-1:0] band_num_d5b;
    reg pwr_nonzero_d5b;
    reg [MSB_WIDTH-1:0] msb_idx_d5b;
    reg [ACC_WIDTH-1:0] band_pwr_d5b;

    // Stage 6b: normalization shift for log2(band_power)
    reg band_done_d6;
    reg frame_done_d6;
    reg [BAND_ADDR_WIDTH-1:0] band_num_d6;
    reg pwr_nonzero_d6;
    reg [MSB_WIDTH-1:0] msb_idx_d6;
    reg [5:0] lut_idx_d6;

    // Stage 7: log2 LUT lookup and linear dB-to-level multiply (DSP PREG)
    reg band_done_d7;
    reg frame_done_d7;
    reg [BAND_ADDR_WIDTH-1:0] band_num_d7;
    reg pwr_nonzero_d7;
    reg [31:0] scaled_prod_d7;

    // Stage 8a: dB offset subtract and clamp to 0..2048
    reg band_done_d8;
    reg frame_done_d8;
    reg [BAND_ADDR_WIDTH-1:0] band_num_d8;
    reg [LEVEL_WIDTH-1:0] target_level_d8;

    wire pipeline_active =
        valid_d1 | valid_d2 | valid_d2b | valid_d3 | valid_d4 |
        empty_band_d1 | empty_band_d2 | empty_band_d2b | empty_band_d3 | empty_band_d4 |
        done_d1  | done_d2  | done_d2b  | done_d3  | done_d4  |
        band_done_d5 | band_done_d5b | band_done_d6 | band_done_d7 | band_done_d8 |
        frame_done_d5 | frame_done_d5b | frame_done_d6 | frame_done_d7 | frame_done_d8;
    assign oBusy = (state == S_SCAN) || pipeline_active;

    // Stage 2b clamp helpers
    wire signed [PROD_WIDTH-1:0] shifted_real_w = prod_real_d2 >>> GAIN_FRAC;
    wire signed [PROD_WIDTH-1:0] shifted_imag_w = prod_imag_d2 >>> GAIN_FRAC;
    wire signed [SCALED_WIDTH-1:0] clamped_real_w =
        (shifted_real_w > MAX_SCALED) ? MAX_SCALED :
        (shifted_real_w < MIN_SCALED) ? MIN_SCALED :
        shifted_real_w[SCALED_WIDTH-1:0];
    wire signed [SCALED_WIDTH-1:0] clamped_imag_w =
        (shifted_imag_w > MAX_SCALED) ? MAX_SCALED :
        (shifted_imag_w < MIN_SCALED) ? MIN_SCALED :
        shifted_imag_w[SCALED_WIDTH-1:0];

    wire [ACC_WIDTH-1:0] power_ext = power_d4;
    wire [ACC_WIDTH-1:0] next_acc = (MODE_ENERGY != 0) ?
        (band_acc + power_ext) :
        ((power_ext > band_acc) ? power_ext : band_acc);

    // Leading-one detector (Stage 6a) and barrel-shift normalization (Stage 6b)
    integer bit_i;
    reg pwr_nonzero_w;
    reg [MSB_WIDTH-1:0] msb_idx_w;
    always @(*) begin
        pwr_nonzero_w = (band_pwr_d5 != {ACC_WIDTH{1'b0}});
        msb_idx_w = {MSB_WIDTH{1'b0}};
        for (bit_i = 0; bit_i < ACC_WIDTH; bit_i = bit_i + 1) begin
            if (band_pwr_d5[bit_i])
                msb_idx_w = bit_i[MSB_WIDTH-1:0];
        end
    end

    wire [ACC_WIDTH-1:0] norm_pwr_w = band_pwr_d5b << (ACC_WIDTH - 1 - msb_idx_d5b);

    // 64-entry LUT: round(1024 * log2(1 + (i + 0.5) / 64))
    reg [9:0] lut_val_w;
    always @(*) begin
        case (lut_idx_d6)
            6'd0:  lut_val_w = 10'd11;
            6'd1:  lut_val_w = 10'd34;
            6'd2:  lut_val_w = 10'd57;
            6'd3:  lut_val_w = 10'd79;
            6'd4:  lut_val_w = 10'd100;
            6'd5:  lut_val_w = 10'd122;
            6'd6:  lut_val_w = 10'd143;
            6'd7:  lut_val_w = 10'd164;
            6'd8:  lut_val_w = 10'd184;
            6'd9:  lut_val_w = 10'd204;
            6'd10: lut_val_w = 10'd224;
            6'd11: lut_val_w = 10'd244;
            6'd12: lut_val_w = 10'd264;
            6'd13: lut_val_w = 10'd283;
            6'd14: lut_val_w = 10'd302;
            6'd15: lut_val_w = 10'd320;
            6'd16: lut_val_w = 10'd339;
            6'd17: lut_val_w = 10'd357;
            6'd18: lut_val_w = 10'd375;
            6'd19: lut_val_w = 10'd393;
            6'd20: lut_val_w = 10'd411;
            6'd21: lut_val_w = 10'd428;
            6'd22: lut_val_w = 10'd445;
            6'd23: lut_val_w = 10'd462;
            6'd24: lut_val_w = 10'd479;
            6'd25: lut_val_w = 10'd495;
            6'd26: lut_val_w = 10'd512;
            6'd27: lut_val_w = 10'd528;
            6'd28: lut_val_w = 10'd544;
            6'd29: lut_val_w = 10'd560;
            6'd30: lut_val_w = 10'd576;
            6'd31: lut_val_w = 10'd591;
            6'd32: lut_val_w = 10'd607;
            6'd33: lut_val_w = 10'd622;
            6'd34: lut_val_w = 10'd637;
            6'd35: lut_val_w = 10'd652;
            6'd36: lut_val_w = 10'd667;
            6'd37: lut_val_w = 10'd681;
            6'd38: lut_val_w = 10'd696;
            6'd39: lut_val_w = 10'd710;
            6'd40: lut_val_w = 10'd724;
            6'd41: lut_val_w = 10'd738;
            6'd42: lut_val_w = 10'd752;
            6'd43: lut_val_w = 10'd766;
            6'd44: lut_val_w = 10'd780;
            6'd45: lut_val_w = 10'd793;
            6'd46: lut_val_w = 10'd807;
            6'd47: lut_val_w = 10'd820;
            6'd48: lut_val_w = 10'd833;
            6'd49: lut_val_w = 10'd846;
            6'd50: lut_val_w = 10'd859;
            6'd51: lut_val_w = 10'd872;
            6'd52: lut_val_w = 10'd885;
            6'd53: lut_val_w = 10'd898;
            6'd54: lut_val_w = 10'd910;
            6'd55: lut_val_w = 10'd922;
            6'd56: lut_val_w = 10'd935;
            6'd57: lut_val_w = 10'd947;
            6'd58: lut_val_w = 10'd959;
            6'd59: lut_val_w = 10'd971;
            6'd60: lut_val_w = 10'd983;
            6'd61: lut_val_w = 10'd995;
            6'd62: lut_val_w = 10'd1007;
            6'd63: lut_val_w = 10'd1018;
        endcase
    end

    wire [MSB_WIDTH+9:0] log2_q10_w = {msb_idx_d6, lut_val_w};

    // Stage 8a combinational offset & clamp
    wire [31:0] offset_diff_w = scaled_prod_d7 - NET_OFFSET_Q16;
    wire [15:0] raw_level_w = (scaled_prod_d7 >= NET_OFFSET_Q16) ?
        offset_diff_w[31:16] : 16'd0;
    wire [LEVEL_WIDTH-1:0] target_level_w = !pwr_nonzero_d7 ? {LEVEL_WIDTH{1'b0}} :
        ((raw_level_w > LEVEL_MAX) ? LEVEL_MAX_U : raw_level_w[LEVEL_WIDTH-1:0]);

    // Stage 8b combinational attack/decay smoothing
    reg [LEVEL_WIDTH-1:0] old_level_w;
    always @(*) begin
        case (band_num_d8)
            3'd0: old_level_w = oBandLevel0;
            3'd1: old_level_w = oBandLevel1;
            3'd2: old_level_w = oBandLevel2;
            3'd3: old_level_w = oBandLevel3;
            3'd4: old_level_w = oBandLevel4;
            3'd5: old_level_w = oBandLevel5;
            3'd6: old_level_w = oBandLevel6;
            3'd7: old_level_w = oBandLevel7;
        endcase
    end

    // Fast attack (7/8) and slower decay (1/8) matching fpga_fft_visualizer.
    wire [LEVEL_WIDTH+2:0] smooth_num_w = (target_level_d8 > old_level_w) ?
        ({3'b0, old_level_w} + ({target_level_d8, 3'b0} - {3'b0, target_level_d8}) + {{LEVEL_WIDTH{1'b0}}, 3'd4}) :
        (({old_level_w, 3'b0} - {3'b0, old_level_w}) + {3'b0, target_level_d8} + {{LEVEL_WIDTH{1'b0}}, 3'd4});
    wire [LEVEL_WIDTH-1:0] smoothed_level_w =
        (ENABLE_SMOOTHING != 0) ? smooth_num_w[LEVEL_WIDTH+2:3] : target_level_d8;

    // Control & Stage 1 (scan bins across all bands)
    always @(posedge iClk or negedge iNRst) begin
        if (!iNRst) begin
            state           <= S_IDLE;
            band_idx        <= {BAND_ADDR_WIDTH{1'b0}};
            bin_addr        <= 16'd0;
            valid_d1        <= 1'b0;
            empty_band_d1   <= 1'b0;
            band_d1         <= {BAND_ADDR_WIDTH{1'b0}};
            gain_d1         <= {GAIN_WIDTH{1'b0}};
            last_in_band_d1 <= 1'b0;
            done_d1         <= 1'b0;
        end else begin
            valid_d1        <= 1'b0;
            empty_band_d1   <= 1'b0;
            last_in_band_d1 <= 1'b0;
            done_d1         <= 1'b0;

            case (state)
                S_IDLE: begin
                    if (iFftDone) begin
                        state    <= S_SCAN;
                        band_idx <= {BAND_ADDR_WIDTH{1'b0}};
                        bin_addr <= BIN_EDGES[15:0];
                    end
                end

                S_SCAN: begin
                    if (bin_addr < cur_end) begin
                        valid_d1        <= 1'b1;
                        band_d1         <= band_idx;
                        gain_d1         <= cur_gain;
                        last_in_band_d1 <= (bin_addr + 16'd1 == cur_end);

                        if (bin_addr + 16'd1 == cur_end) begin
                            if (band_idx == NUM_BANDS - 1) begin
                                done_d1 <= 1'b1;
                                state   <= S_IDLE;
                            end else begin
                                band_idx <= band_idx + 1'b1;
                                bin_addr <= BIN_EDGES[(band_idx+1)*16 +: 16];
                            end
                        end else begin
                            bin_addr <= bin_addr + 16'd1;
                        end
                    end else begin
                        empty_band_d1 <= 1'b1;
                        band_d1       <= band_idx;
                        if (band_idx == NUM_BANDS - 1) begin
                            done_d1 <= 1'b1;
                            state   <= S_IDLE;
                        end else begin
                            band_idx <= band_idx + 1'b1;
                            bin_addr <= BIN_EDGES[(band_idx+1)*16 +: 16];
                        end
                    end
                end
            endcase
        end
    end

    // DSP multiplier registers kept reset-free so Vivado absorbs them into DSP PREGs.
    always @(posedge iClk) begin
        if (valid_d1) begin
            prod_real_d2 <= iResultReal * $signed({1'b0, gain_d1});
            prod_imag_d2 <= iResultImag * $signed({1'b0, gain_d1});
        end
        if (valid_d2b) begin
            sq_real_d3 <= scaled_real_d2b * scaled_real_d2b;
            sq_imag_d3 <= scaled_imag_d2b * scaled_imag_d2b;
        end
        if (band_done_d6) begin
            scaled_prod_d7 <= log2_q10_w * LOG2_SCALE_Q16;
        end
    end

    // Stages 2-8a control and non-DSP datapath
    always @(posedge iClk or negedge iNRst) begin
        if (!iNRst) begin
            valid_d2        <= 1'b0;
            empty_band_d2   <= 1'b0;
            band_d2         <= {BAND_ADDR_WIDTH{1'b0}};
            last_in_band_d2 <= 1'b0;
            done_d2         <= 1'b0;

            valid_d2b        <= 1'b0;
            empty_band_d2b   <= 1'b0;
            band_d2b         <= {BAND_ADDR_WIDTH{1'b0}};
            last_in_band_d2b <= 1'b0;
            done_d2b         <= 1'b0;
            scaled_real_d2b  <= {SCALED_WIDTH{1'b0}};
            scaled_imag_d2b  <= {SCALED_WIDTH{1'b0}};

            valid_d3        <= 1'b0;
            empty_band_d3   <= 1'b0;
            band_d3         <= {BAND_ADDR_WIDTH{1'b0}};
            last_in_band_d3 <= 1'b0;
            done_d3         <= 1'b0;

            valid_d4        <= 1'b0;
            empty_band_d4   <= 1'b0;
            band_d4         <= {BAND_ADDR_WIDTH{1'b0}};
            last_in_band_d4 <= 1'b0;
            done_d4         <= 1'b0;
            power_d4        <= {POWER_WIDTH{1'b0}};

            band_acc        <= {ACC_WIDTH{1'b0}};
            band_done_d5    <= 1'b0;
            frame_done_d5   <= 1'b0;
            band_num_d5     <= {BAND_ADDR_WIDTH{1'b0}};
            band_pwr_d5     <= {ACC_WIDTH{1'b0}};

            band_done_d5b   <= 1'b0;
            frame_done_d5b  <= 1'b0;
            band_num_d5b    <= {BAND_ADDR_WIDTH{1'b0}};
            pwr_nonzero_d5b <= 1'b0;
            msb_idx_d5b     <= {MSB_WIDTH{1'b0}};
            band_pwr_d5b    <= {ACC_WIDTH{1'b0}};

            band_done_d6    <= 1'b0;
            frame_done_d6   <= 1'b0;
            band_num_d6     <= {BAND_ADDR_WIDTH{1'b0}};
            pwr_nonzero_d6  <= 1'b0;
            msb_idx_d6      <= {MSB_WIDTH{1'b0}};
            lut_idx_d6      <= 6'd0;

            band_done_d7    <= 1'b0;
            frame_done_d7   <= 1'b0;
            band_num_d7     <= {BAND_ADDR_WIDTH{1'b0}};
            pwr_nonzero_d7  <= 1'b0;

            band_done_d8    <= 1'b0;
            frame_done_d8   <= 1'b0;
            band_num_d8     <= {BAND_ADDR_WIDTH{1'b0}};
            target_level_d8 <= {LEVEL_WIDTH{1'b0}};
        end else begin
            // Stage 2
            valid_d2        <= valid_d1;
            empty_band_d2   <= empty_band_d1;
            band_d2         <= band_d1;
            last_in_band_d2 <= last_in_band_d1;
            done_d2         <= done_d1;

            // Stage 2b
            valid_d2b        <= valid_d2;
            empty_band_d2b   <= empty_band_d2;
            band_d2b         <= band_d2;
            last_in_band_d2b <= last_in_band_d2;
            done_d2b         <= done_d2;
            if (valid_d2) begin
                scaled_real_d2b <= clamped_real_w;
                scaled_imag_d2b <= clamped_imag_w;
            end

            // Stage 3
            valid_d3        <= valid_d2b;
            empty_band_d3   <= empty_band_d2b;
            band_d3         <= band_d2b;
            last_in_band_d3 <= last_in_band_d2b;
            done_d3         <= done_d2b;

            // Stage 4
            valid_d4        <= valid_d3;
            empty_band_d4   <= empty_band_d3;
            band_d4         <= band_d3;
            last_in_band_d4 <= last_in_band_d3;
            done_d4         <= done_d3;
            if (valid_d3) begin
                power_d4 <= $unsigned(sq_real_d3) + $unsigned(sq_imag_d3);
            end

            // Stage 5: band accumulate / peak hold
            band_done_d5  <= 1'b0;
            frame_done_d5 <= done_d4;
            if (state == S_IDLE && iFftDone) begin
                band_acc <= {ACC_WIDTH{1'b0}};
            end else if (empty_band_d4) begin
                band_done_d5 <= 1'b1;
                band_num_d5  <= band_d4;
                band_pwr_d5  <= {ACC_WIDTH{1'b0}};
                band_acc     <= {ACC_WIDTH{1'b0}};
            end else if (valid_d4) begin
                if (last_in_band_d4) begin
                    band_done_d5 <= 1'b1;
                    band_num_d5  <= band_d4;
                    band_pwr_d5  <= next_acc;
                    band_acc     <= {ACC_WIDTH{1'b0}};
                end else begin
                    band_acc <= next_acc;
                end
            end

            // Stage 6a: leading-one detection
            band_done_d5b   <= band_done_d5;
            frame_done_d5b  <= frame_done_d5;
            band_num_d5b    <= band_num_d5;
            pwr_nonzero_d5b <= pwr_nonzero_w;
            msb_idx_d5b     <= msb_idx_w;
            band_pwr_d5b    <= band_pwr_d5;

            // Stage 6b: normalization shift
            band_done_d6   <= band_done_d5b;
            frame_done_d6  <= frame_done_d5b;
            band_num_d6    <= band_num_d5b;
            pwr_nonzero_d6 <= pwr_nonzero_d5b;
            msb_idx_d6     <= msb_idx_d5b;
            lut_idx_d6     <= norm_pwr_w[ACC_WIDTH-2 -: 6];

            // Stage 7: LUT + linear scale
            band_done_d7   <= band_done_d6;
            frame_done_d7  <= frame_done_d6;
            band_num_d7    <= band_num_d6;
            pwr_nonzero_d7 <= pwr_nonzero_d6;

            // Stage 8a: dB offset & clamp
            band_done_d8    <= band_done_d7;
            frame_done_d8   <= frame_done_d7;
            band_num_d8     <= band_num_d7;
            target_level_d8 <= target_level_w;
        end
    end

    // Stage 8b: attack/decay smoothing and per-band output latch
    always @(posedge iClk or negedge iNRst) begin
        if (!iNRst) begin
            oBandLevel0 <= {LEVEL_WIDTH{1'b0}};
            oBandLevel1 <= {LEVEL_WIDTH{1'b0}};
            oBandLevel2 <= {LEVEL_WIDTH{1'b0}};
            oBandLevel3 <= {LEVEL_WIDTH{1'b0}};
            oBandLevel4 <= {LEVEL_WIDTH{1'b0}};
            oBandLevel5 <= {LEVEL_WIDTH{1'b0}};
            oBandLevel6 <= {LEVEL_WIDTH{1'b0}};
            oBandLevel7 <= {LEVEL_WIDTH{1'b0}};
            oBandsValid <= 1'b0;
        end else begin
            oBandsValid <= frame_done_d8;

            if (band_done_d8) begin
                case (band_num_d8)
                    3'd0: oBandLevel0 <= smoothed_level_w;
                    3'd1: oBandLevel1 <= smoothed_level_w;
                    3'd2: oBandLevel2 <= smoothed_level_w;
                    3'd3: oBandLevel3 <= smoothed_level_w;
                    3'd4: oBandLevel4 <= smoothed_level_w;
                    3'd5: oBandLevel5 <= smoothed_level_w;
                    3'd6: oBandLevel6 <= smoothed_level_w;
                    3'd7: oBandLevel7 <= smoothed_level_w;
                endcase
            end
        end
    end

endmodule
