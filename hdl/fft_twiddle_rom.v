// Shared twiddle ROM for a forward radix-2 DIT FFT.
// N_POINT must be a power of two >= 2. Stages are zero-based.
// Issue iRead with the same stage and butterfly index as the FFT BRAM reads.
module fft_twiddle_rom #(
    parameter integer N_POINT = 8,
    parameter integer TWIDDLE_WIDTH = 16,
    parameter MEM_FILE = "twiddle_8.mem"
) (
    input  wire iClk,
    input  wire iNRst,
    input  wire iRead,
    input  wire [((N_POINT <= 4) ? 1 : $clog2($clog2(N_POINT)))-1:0] iStageIndex,
    input  wire [((N_POINT <= 2) ? 1 : $clog2(N_POINT / 2))-1:0] iButterflyIndex,
    output wire signed [TWIDDLE_WIDTH-1:0] oTwiddleReal,
    output wire signed [TWIDDLE_WIDTH-1:0] oTwiddleImag,
    output reg  oValid
);
    localparam integer STAGES = $clog2(N_POINT);
    localparam integer ROM_DEPTH = N_POINT / 2;
    localparam integer ROM_ADDR_WIDTH = (ROM_DEPTH == 1) ? 1 : $clog2(ROM_DEPTH);
    localparam [ROM_ADDR_WIDTH-1:0] ONE = 1;

    reg [2*TWIDDLE_WIDTH-1:0] rom [0:ROM_DEPTH-1];
    reg [2*TWIDDLE_WIDTH-1:0] twiddle_word;

    // Each group in stage s contains 2^s butterflies. The low s bits
    // of the butterfly index give its position within the group.
    wire [ROM_ADDR_WIDTH-1:0] low_mask = (ONE << iStageIndex) - ONE;
    wire [ROM_ADDR_WIDTH-1:0] k = iButterflyIndex & low_mask;
    wire [ROM_ADDR_WIDTH-1:0] rom_addr = k << (STAGES - 1 - iStageIndex);

    initial begin
        $readmemh(MEM_FILE, rom);
    end

    // Keep the ROM data register free of reset logic.
    always @(posedge iClk) begin
        if (iRead)
            twiddle_word <= rom[rom_addr];
    end

    always @(posedge iClk or negedge iNRst) begin
        if (!iNRst)
            oValid <= 1'b0;
        else
            oValid <= iRead;
    end

    assign oTwiddleReal = twiddle_word[2*TWIDDLE_WIDTH-1:TWIDDLE_WIDTH];
    assign oTwiddleImag = twiddle_word[TWIDDLE_WIDTH-1:0];
endmodule
