`timescale 1ns / 1ps

module fft #(
    parameter DATA_WIDTH = 16,
    parameter N_POINT = 8,
    parameter STAGES = $clog2(N_POINT),
    parameter ADDR_WIDTH = $clog2(N_POINT),
    parameter BUFFER_ADDR_WIDTH = ADDR_WIDTH,
    parameter COEFF_WIDTH = 16,
    parameter FRAC = 15,
    parameter WINDOW_MEM_FILE = "hannwindow8.mem",
    parameter TWIDDLE_MEM_FILE = "twiddle_8.mem"
)(
    input wire iClk,
    input wire iNRst,

    // Audio buffer interface
    input wire iFrameReady,
    input wire signed [DATA_WIDTH-1:0] iBufferReadData,
    input wire [BUFFER_ADDR_WIDTH-1:0] iFrameStart,

    output wire [BUFFER_ADDR_WIDTH-1:0] oReadAddress,

    output wire oFrameAccept,
    output wire oBusy,
    output wire oDone,

    // Spectrum readout interface (valid while !oBusy, 1-cycle read latency)
    input wire [ADDR_WIDTH-1:0] iResultAddr,
    output wire signed [DATA_WIDTH-1:0] oResultReal,
    output wire signed [DATA_WIDTH-1:0] oResultImag
);

    // ========================================================
    // FSM STATES
    // ========================================================

    localparam s_idle           = 2'b00;
    localparam s_datacollwindow = 2'b01;
    localparam s_fftstages      = 2'b10;
    localparam s_done           = 2'b11;

    reg [1:0] s_FSM_current;
    reg [1:0] s_FSM_next;

    wire fft_calc_done;

    assign oBusy = (s_FSM_current != s_idle);
    assign oDone = (s_FSM_current == s_done);

    assign oFrameAccept = (s_FSM_current == s_idle) && iFrameReady;

    // ========================================================
    // DATA COLLECTION SIGNALS
    // ========================================================

    reg [BUFFER_ADDR_WIDTH-1:0] frame_start; //to save the buffer start pointer during reading

    reg [ADDR_WIDTH-1:0] sample_index; //starts from zero, added to frame_start

    reg all_requested; //all necessary data has been collected

    wire read_valid; // One audio-buffer read request per clock.

    assign read_valid = (s_FSM_current == s_datacollwindow)
                        && !all_requested;

    assign oReadAddress = frame_start + sample_index; 

    // ========================================================
    // WINDOW ROM (cointains precalculated hann window coefficients -> hannwindowgen.py)
    // ========================================================

    wire [COEFF_WIDTH-1:0] window_coeff;

    window_rom #(
        .N(N_POINT),
        .COEFF_WIDTH(COEFF_WIDTH),
        .MEM_FILE(WINDOW_MEM_FILE)
    ) window_rom_src (
        .clk(iClk),
        .i_addr(sample_index),
        .o_coeff(window_coeff)
    );

    // ========================================================
    // FFT WORKING MEMORY -> saves output throughout stages
    // ========================================================

    (* ram_style = "block" *)
    reg signed [DATA_WIDTH-1:0] fft_real [0:N_POINT-1];

    (* ram_style = "block" *)
    reg signed [DATA_WIDTH-1:0] fft_imag [0:N_POINT-1];

    // ========================================================
    // WINDOWING PIPELINE SIGNALS
    // ========================================================

    // valid variables for correct pipeline process, change together with variables
    // after an operation so its clear what is in what register
    // Stage 1: memory read
    reg valid_d1;
    reg [ADDR_WIDTH-1:0] index_d1;

    // Stage 2: multiplication
    reg valid_d2;
    reg [ADDR_WIDTH-1:0] index_d2;

    reg signed [DATA_WIDTH+COEFF_WIDTH:0] product;

    localparam signed [DATA_WIDTH+COEFF_WIDTH:0] WINDOW_ROUND =
        $signed({{(DATA_WIDTH+COEFF_WIDTH){1'b0}}, 1'b1}) <<< (FRAC-1);

    wire signed [DATA_WIDTH-1:0] windowed_sample;

    // Round and convert back to Q1.15
    assign windowed_sample =
        (product + WINDOW_ROUND) >>> FRAC; 

    wire collection_done;

    assign collection_done = valid_d2 &&
                             (index_d2 == N_POINT-1);

    // ========================================================
    // BIT REVERSAL FUNCTION
    // ========================================================

    function [ADDR_WIDTH-1:0] bit_reverse; //gets unrolled by vivado into combinational logic

        input [ADDR_WIDTH-1:0] index;

        integer i;

        begin
            for (i = 0; i < ADDR_WIDTH; i = i + 1)
                begin
                    bit_reverse[i] = index[ADDR_WIDTH-1-i];
                end
        end

    endfunction

    // ========================================================
    // FSM STATE REGISTER
    // ========================================================

    always @(posedge iClk or negedge iNRst)
        begin
            if (!iNRst)
                begin
                    s_FSM_current <= s_idle;
                end
            else
                begin
                    s_FSM_current <= s_FSM_next;
                end
        end

    // ========================================================
    // FSM NEXT STATE LOGIC
    // ========================================================

    always @(*)
        begin

            s_FSM_next = s_FSM_current;

            case (s_FSM_current)

                s_idle:
                    begin
                        if (iFrameReady)
                            s_FSM_next = s_datacollwindow;
                    end

                s_datacollwindow:
                    begin
                        if (collection_done)
                            s_FSM_next = s_fftstages;
                    end

                s_fftstages:
                    begin
                        if (fft_calc_done)
                            s_FSM_next = s_done;
                    end

                s_done:
                    begin
                        s_FSM_next = s_idle;
                    end

                default:
                    begin
                        s_FSM_next = s_idle;
                    end

            endcase

        end

    // ========================================================
    // DATA COLLECTION COUNTER
    // ========================================================

    always @(posedge iClk or negedge iNRst)
        begin

            if (!iNRst)
                begin
                    frame_start <= 0;
                    sample_index <= 0;
                    all_requested <= 0;
                end

            else
                begin

                    case (s_FSM_current)

                        s_idle:
                            begin
                                sample_index <= 0;
                                all_requested <= 0;

                                if (iFrameReady)
                                    frame_start <= iFrameStart;
                            end

                        s_datacollwindow:
                            begin

                                if (!all_requested)
                                    begin

                                        if (sample_index == N_POINT-1)
                                            all_requested <= 1;

                                        else
                                            sample_index <= sample_index + 1;

                                    end

                            end

                    endcase

                end

        end

    // ========================================================
    // PIPELINE 1 STAGE 1: MEMORY READ
    // ========================================================

    always @(posedge iClk or negedge iNRst)
        begin

            if (!iNRst)
                begin
                    valid_d1 <= 0;
                    index_d1 <= 0;
                end

            else
                begin
                    valid_d1 <= read_valid;
                    index_d1 <= sample_index;
                    //address is already calculated in data collection counter
                end

        end

    // ========================================================
    // PIPELINE 1 STAGE 2: WINDOW MULTIPLICATION
    // ========================================================

    always @(posedge iClk or negedge iNRst)
        begin

            if (!iNRst)
                begin
                    valid_d2 <= 0;
                    index_d2 <= 0;
                    product <= 0;
                end

            else
                begin

                    valid_d2 <= valid_d1;
                    index_d2 <= index_d1;

                    if (valid_d1)
                        begin

                            product <= iBufferReadData *
                                       $signed({1'b0, window_coeff});

                        end

                end

        end

    // ========================================================
    // STAGE AND BUTTERFLY COUNTERS
    // ========================================================

    localparam STAGE_INDEX_WIDTH = (STAGES > 1) ? $clog2(STAGES) : 1;
    localparam BUTTERFLY_INDEX_WIDTH = (N_POINT > 2) ? $clog2(N_POINT / 2) : 1;
    reg [STAGE_INDEX_WIDTH-1:0] stage_index;
    reg [BUTTERFLY_INDEX_WIDTH-1:0] butterfly_index;

    localparam [2:0] p_read     = 3'd0;
    localparam [2:0] p_multiply = 3'd1;
    localparam [2:0] p_round    = 3'd2;
    localparam [2:0] p_add      = 3'd3;
    localparam [2:0] p_write    = 3'd4;
    reg [2:0] butterfly_phase;

    wire fft_active = (s_FSM_current == s_fftstages);
    wire butterfly_read_en = fft_active && (butterfly_phase == p_read);
    wire butterfly_write_en = fft_active && (butterfly_phase == p_write);
    wire last_butterfly = (butterfly_index == N_POINT / 2 - 1);
    wire last_stage = (stage_index == STAGES - 1);

    assign fft_calc_done = butterfly_write_en && last_butterfly && last_stage;

    always @(posedge iClk or negedge iNRst) begin
        if (!iNRst) begin
            stage_index     <= 0;
            butterfly_index <= 0;
            butterfly_phase <= p_read;
        end else if (!fft_active) begin
            stage_index     <= 0;
            butterfly_index <= 0;
            butterfly_phase <= p_read;
        end else begin
            case (butterfly_phase)
                p_read:     butterfly_phase <= p_multiply;
                p_multiply: butterfly_phase <= p_round;
                p_round:    butterfly_phase <= p_add;
                p_add:      butterfly_phase <= p_write;
                p_write: begin
                    butterfly_phase <= p_read;
                    // Advance only after both results are written to RAM.
                    if (last_butterfly) begin
                        butterfly_index <= 0;
                        if (!last_stage)
                            stage_index <= stage_index + 1'b1;
                    end else begin
                        butterfly_index <= butterfly_index + 1'b1;
                    end
                end
                default:    butterfly_phase <= p_read;
            endcase
        end
    end

    // ========================================================
    // ADDRESS CALCULATION
    // ========================================================

    localparam [ADDR_WIDTH-1:0] ONE = 1;

    // Insert a zero at bit stage_index to form addr_a, then set it for addr_b.
    wire [ADDR_WIDTH-1:0] index_full = butterfly_index;
    wire [ADDR_WIDTH-1:0] stage_bit  = ONE << stage_index;
    wire [ADDR_WIDTH-1:0] low_mask   = stage_bit - ONE;
    wire [ADDR_WIDTH-1:0] addr_a =
        ((index_full & ~low_mask) << 1) | (index_full & low_mask);
    wire [ADDR_WIDTH-1:0] addr_b = addr_a | stage_bit;

    reg signed [DATA_WIDTH-1:0] u_real;
    reg signed [DATA_WIDTH-1:0] u_imag;
    reg [ADDR_WIDTH-1:0] addr_a_save;

    reg signed [DATA_WIDTH-1:0] v_real;
    reg signed [DATA_WIDTH-1:0] v_imag;
    reg [ADDR_WIDTH-1:0] addr_b_save;

    localparam integer TWIDDLE_WIDTH = 16;
    localparam integer TWIDDLE_FRAC  = 15;
    wire signed [TWIDDLE_WIDTH-1:0] twiddle_real;
    wire signed [TWIDDLE_WIDTH-1:0] twiddle_imag;
    wire twiddle_valid;

    fft_twiddle_rom #(
        .N_POINT(N_POINT),
        .TWIDDLE_WIDTH(TWIDDLE_WIDTH),
        .MEM_FILE(TWIDDLE_MEM_FILE)
    ) u_twiddle_rom (
        .iClk(iClk),
        .iNRst(iNRst),
        .iRead(butterfly_read_en),
        .iStageIndex(stage_index),
        .iButterflyIndex(butterfly_index),
        .oTwiddleReal(twiddle_real),
        .oTwiddleImag(twiddle_imag),
        .oValid(twiddle_valid)
    );

    // ========================================================
    // STAGE 3: FFT MEMORY WRITE
    // 2 STAGE 1: READ U, V AND W
    // STAGE 4: WRITE BACK BOTH RESULTS
    // ========================================================

    reg signed [DATA_WIDTH-1:0] result_a_real, result_a_imag;
    reg signed [DATA_WIDTH-1:0] result_b_real, result_b_imag;

    wire window_write = (s_FSM_current == s_datacollwindow) && valid_d2;
    wire result_read  = (s_FSM_current == s_idle);
    wire [ADDR_WIDTH-1:0] ram_addr_a =
        window_write ? bit_reverse(index_d2) :
        (butterfly_write_en ? addr_a_save :
        (result_read ? iResultAddr : addr_a));
    wire [ADDR_WIDTH-1:0] ram_addr_b =
        butterfly_write_en ? addr_b_save : addr_b;

    assign oResultReal = u_real;
    assign oResultImag = u_imag;

    // Window writes and idle spectrum readout share port A with the butterfly so each RAM has two ports.
    // The twiddle ROM registers W on the same edge that registers U and V.
    always @(posedge iClk) begin
        if (iNRst && (window_write || butterfly_write_en)) begin
            fft_real[ram_addr_a] <= window_write ? windowed_sample : result_a_real;
            fft_imag[ram_addr_a] <= window_write ? {DATA_WIDTH{1'b0}} : result_a_imag;
        end else if (butterfly_read_en || result_read) begin
            u_real      <= fft_real[ram_addr_a];
            u_imag      <= fft_imag[ram_addr_a];
            addr_a_save <= addr_a;
        end
    end

    always @(posedge iClk) begin
        if (iNRst && butterfly_write_en) begin
            fft_real[ram_addr_b] <= result_b_real;
            fft_imag[ram_addr_b] <= result_b_imag;
        end else if (butterfly_read_en) begin
            v_real      <= fft_real[ram_addr_b];
            v_imag      <= fft_imag[ram_addr_b];
            addr_b_save <= addr_b;
        end
    end

    // ========================================================
    // STAGE 2: REGISTER THE PRODUCTS FOR T = W * V
    // ========================================================

    localparam integer MULT_WIDTH = DATA_WIDTH + TWIDDLE_WIDTH;
    localparam integer MIX_WIDTH  = MULT_WIDTH + 1;
    reg signed [MULT_WIDTH-1:0] vr_wr, vi_wi, vr_wi, vi_wr;

    always @(posedge iClk) begin
        if (fft_active && (butterfly_phase == p_multiply) && twiddle_valid) begin
            vr_wr <= v_real * twiddle_real;
            vi_wi <= v_imag * twiddle_imag;
            vr_wi <= v_real * twiddle_imag;
            vi_wr <= v_imag * twiddle_real;
        end
    end

    wire signed [MIX_WIDTH-1:0] mixed_real = vr_wr - vi_wi;
    wire signed [MIX_WIDTH-1:0] mixed_imag = vr_wi + vi_wr;
    localparam signed [MIX_WIDTH-1:0] TWIDDLE_ROUND = 1 << (TWIDDLE_FRAC - 1);
    reg signed [DATA_WIDTH:0] t_real_r;
    reg signed [DATA_WIDTH:0] t_imag_r;

    always @(posedge iClk) begin
        if (fft_active && (butterfly_phase == p_round)) begin
            t_real_r <= (mixed_real + TWIDDLE_ROUND) >>> TWIDDLE_FRAC;
            t_imag_r <= (mixed_imag + TWIDDLE_ROUND) >>> TWIDDLE_FRAC;
        end
    end

    // ========================================================
    // STAGE 3: U + T AND U - T WITH STAGE SCALING
    // ========================================================

    function signed [DATA_WIDTH-1:0] scale_butterfly_result;
        input signed [DATA_WIDTH+1:0] value;
        reg signed [DATA_WIDTH+1:0] scaled;
        localparam signed [DATA_WIDTH-1:0] MAX_SAMPLE =
            {1'b0, {(DATA_WIDTH-1){1'b1}}};
        localparam signed [DATA_WIDTH-1:0] MIN_SAMPLE =
            {1'b1, {(DATA_WIDTH-1){1'b0}}};
        begin
            scaled = value >>> 1;
            if (scaled > MAX_SAMPLE)
                scale_butterfly_result = MAX_SAMPLE;
            else if (scaled < MIN_SAMPLE)
                scale_butterfly_result = MIN_SAMPLE;
            else
                scale_butterfly_result = scaled[DATA_WIDTH-1:0];
        end
    endfunction

    always @(posedge iClk) begin
        if (fft_active && (butterfly_phase == p_add)) begin
            result_a_real <= scale_butterfly_result(u_real + t_real_r);
            result_a_imag <= scale_butterfly_result(u_imag + t_imag_r);
            result_b_real <= scale_butterfly_result(u_real - t_real_r);
            result_b_imag <= scale_butterfly_result(u_imag - t_imag_r);
        end
    end

endmodule