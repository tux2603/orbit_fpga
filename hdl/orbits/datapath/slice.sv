`timescale 1ns / 1ps

module slice
    import datapath_types::*;
    #(
        parameter OFFSET = 0
    ) (
        input logic clk,
        input logic arstn,

        // Addresses for the registers
        input logic [4:0] reg_a_addr,
        input logic [4:0] reg_b_addr,
        input logic [4:0] reg_c_addr,
        input logic [4:0] reg_d_addr,

        // immediate values from the instruction decode and control unit
        input logic [31:0] imm_a,
        input logic [31:0] imm_b,
        input logic [31:0] imm_c,

        // Control logics to select the operand sources
        input op_a_src_t op_a_src,
        input op_b_src_t op_b_src,
        input op_c_src_t op_c_src,
        input reg_d_src_t reg_d_src,

        // control logic to select the operation for the DSP
        input logic dsp_negate_product,
        input logic dsp_subtract_c,
        input logic dsp_raw_add,

        input logic reg_d_wen,

        output logic [31:0] reg_a_out
        // output logic [31:0] reg_b_out,
        // output logic [31:0] reg_c_out
    );

    // Values to carry the three operands selected for the various values
    logic [31:0] op_a;
    logic [31:0] op_b;
    logic [31:0] op_c;
    logic [31:0] reg_d_data;

    logic [31:0] reg_a_data;
    logic [31:0] reg_b_data;
    logic [31:0] reg_c_data;

    logic [31:0] alu_result;

    assign reg_a_out = reg_a_data;
    assign reg_b_out = reg_b_data;
    assign reg_c_out = reg_c_data;


    // Select the operand sources based on the control signals
    always_comb begin
        case (op_a_src)
            OP_A_REGISTER: op_a = reg_a_data;
            OP_A_IMMEDIATE: op_a = imm_a;
            default: op_a = 32'b0;
        endcase

        case (op_b_src)
            OP_B_REGISTER: op_b = reg_b_data;
            OP_B_IMMEDIATE: op_b = imm_b;
            default: op_b = 32'b0;
        endcase

        case (op_c_src)
            OP_C_REGISTER: op_c = reg_c_data;
            OP_C_IMMEDIATE: op_c = imm_c;
            default: op_c = 32'b0;
        endcase

        case (reg_d_src)
            REG_D_ALU: reg_d_data = alu_result;
            default: reg_d_data = 32'b0;
        endcase
    end

    // Create an instance of the register file for the slice
    register_file rf_inst (
        .clk(clk),
        .arstn(arstn),
        .a_addr(reg_a_addr),
        .b_addr(reg_b_addr),
        .c_addr(reg_c_addr),
        .d_addr(reg_d_addr),
        .a_data(reg_a_data),
        .b_data(reg_b_data),
        .c_data(reg_c_data),
        .d_data(reg_d_data),
        .d_wen(reg_d_wen)
    );

    dsp dsp_inst (
        .clk(clk),
        .arstn(arstn),
        .op_a(op_a),
        .op_b(op_b),
        .op_c(op_c),
        .negate_product(dsp_negate_product),
        .subtract_c(dsp_subtract_c),
        .raw_add(dsp_raw_add),
        .result(alu_result)
    );
endmodule
