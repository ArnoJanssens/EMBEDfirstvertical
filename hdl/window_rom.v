module window_rom #(
    parameter N = 1024,
    parameter COEFF_WIDTH = 16
)(
    input wire clk,

    input wire [$clog2(N)-1:0] i_addr,

    output reg [COEFF_WIDTH-1:0] o_coeff
);

    (* rom_style = "block" *)
    reg [COEFF_WIDTH-1:0] rom [0:N-1];

    initial begin
        $readmemh("hannwindow8.mem", rom);
    end

    always @(posedge clk) begin
        o_coeff <= rom[i_addr];
    end

endmodule