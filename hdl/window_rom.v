module window_rom #(
    parameter N = 8,
    parameter COEFF_WIDTH = 16,
    parameter MEM_FILE = "hannwindow8.mem"
)(
    input wire clk,

    input wire [$clog2(N)-1:0] i_addr,

    output reg [COEFF_WIDTH-1:0] o_coeff
);

    (* rom_style = "block" *)
    reg [COEFF_WIDTH-1:0] rom [0:N-1];

    initial begin
        $readmemh(MEM_FILE, rom);
    end

    always @(posedge clk) begin
        o_coeff <= rom[i_addr];
    end

endmodule