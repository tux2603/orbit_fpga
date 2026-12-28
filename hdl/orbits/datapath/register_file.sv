`timescale 1ns / 1ps


module register_file (
        input logic clk,
        input logic arstn,
        input logic [4:0] a_addr,
        input logic [4:0] b_addr,
        input logic [4:0] c_addr,
        input logic [4:0] d_addr,
        output logic [31:0] a_data,
        output logic [31:0] b_data,
        output logic [31:0] c_data,
        input logic [31:0] d_data,
        input logic d_wen
    );

    genvar i;

    // Make sure that the register file is implemented using SLICEM
    generate
        for (i = 0; i < 16; i = i + 1) begin : slicem_gen_loop
            RAM32M #(
                .INIT_A(64'h0000_0000_0000_0000),
                .INIT_B(64'h0000_0000_0000_0000),
                .INIT_C(64'h0000_0000_0000_0000),
                .INIT_D(64'h0000_0000_0000_0000)
            ) RAM32M_inst (
                .DOA(a_data[(i*2)+:2]),
                .DOB(b_data[(i*2)+:2]),
                .DOC(c_data[(i*2)+:2]),
                .DOD(), // Unused output
                .DIA(d_data[(i*2)+:2]),
                .DIB(d_data[(i*2)+:2]),
                .DIC(d_data[(i*2)+:2]),
                .DID(d_data[(i*2)+:2]),
                .ADDRA(a_addr),
                .ADDRB(b_addr),
                .ADDRC(c_addr),
                .ADDRD(d_addr),
                .WCLK(clk),
                .WE(d_wen)
            );
        end
    endgenerate
endmodule
