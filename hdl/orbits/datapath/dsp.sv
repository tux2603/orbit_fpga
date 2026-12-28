`timescale 1ns / 1ps

module dsp (
    input logic clk,
    input logic arstn,
    input logic [31:0] op_a,
    input logic [31:0] op_b,
    input logic [31:0] op_c,
    input logic negate_product,
    input logic subtract_c,
    input logic raw_add,
    output logic [31:0] result
);
    logic signed [24:0] dsp_a;
    logic signed [17:0] dsp_b;
    logic signed [47:0] dsp_c;
    logic carry_in;

    logic [3:0] dsp_alumode;
    logic [4:0] dsp_inmode;
    logic [6:0] dsp_opmode;

    logic [47:0] alu_result;

    // Extract the exponent values from the operands so we can compute floating point values correctly
    logic signed [7:0] exponent_a;
    logic signed [7:0] exponent_b;
    logic signed [7:0] exponent_c;
    logic signed [7:0] exponent_result;

    assign exponent_a = $signed(op_a[24+:8]);
    assign exponent_b = $signed(op_b[24+:8]);
    assign exponent_c = $signed(op_c[24+:8]);


    always_comb begin
        // Calculate the exponent of the product a*b and compare it to the exponent of c to determine if we need to shift a or c
        logic signed [7:0] exponent_product;
        logic signed [7:0] raw_shift;

        logic signed [7:0] a_shift_amt;
        logic signed [7:0] c_shift_amt;

        exponent_product = exponent_a + exponent_b;

        // If c is zero, we don't need to shift anything
        if (op_c[30:0] == 31'b0) begin
            raw_shift = 0;
        end else begin
            raw_shift = exponent_product - exponent_c;
        end

        if (raw_shift < -7) begin
            a_shift_amt = -7 - raw_shift;
            c_shift_amt = -7;
            exponent_result = exponent_c - 7;
        end else if (raw_shift < 0) begin
            a_shift_amt = 0;
            c_shift_amt = raw_shift;
            exponent_result = exponent_product;
        end else begin
            a_shift_amt = 0;
            c_shift_amt = raw_shift;
            exponent_result = exponent_product;
        end

        // DSP A should only ever be shifted to the right, so if a_shift_amt is negative
        //  we will just ignore it and set a to zero
        if (a_shift_amt < 0) begin
            dsp_a = 25'b0;
        end else begin
            dsp_a = $signed({op_a[23], op_a[23:0]}) >>> a_shift_amt;
        end

        // DSP c can be shifted by a negative amount, and also should start with an initial bit
        //  shift of 17 to account for the location of the floating point in the product result
        dsp_c = $signed({{7{op_c[31]}}, op_c[23:0], 17'b0});

        if (c_shift_amt < 0) begin
            dsp_c = dsp_c <<< -c_shift_amt;
        end else begin
            dsp_c = dsp_c >>> c_shift_amt;
        end

        // dsp_b will never need to be shifted, so just read it from the input
        dsp_b = $signed(op_b[23:6]);

        // If we are just adding directly, we don't actually need any of that so just
        // overwrite it with the raw bits
        if (raw_add) begin
            dsp_a = $signed({{11{op_a[31]}}, op_a[31:18]});
            dsp_b = $signed(op_a[17:0]);
            dsp_c = $signed({{16{op_c[31]}}, op_c});
        end
    end


    DSP48E1 #(
    	.ACASCREG      (0),
    	.ADREG         (0),
    	.ALUMODEREG    (0),
    	.AREG          (0),
    	.BCASCREG      (0),
    	.BREG          (0),
    	.CARRYINREG    (0),
    	.CARRYINSELREG (0),
    	.CREG          (0),
    	.INMODEREG     (0),
    	.MREG          (0), // TODO: Check optimizations for making this 1
    	.OPMODEREG     (0),
    	.PREG          (1),
    	.USE_DPORT     ("TRUE"),
    	.USE_MULT      ("DYNAMIC")
     ) dsp_inst (
         // Clock and reset
       	.CLK           (clk),
       	.RSTP          (!arstn),
       	.CEP           (1'b1),

        // Data inputs
    	.A             ({{5{dsp_a[24]}}, dsp_a}),
    	.B             (dsp_b),
    	.C             (dsp_c),
    	.D             (25'b0),
    	.CARRYIN       (carry_in),

        // Control inputs
    	.ALUMODE       (dsp_alumode),
    	.INMODE        (dsp_inmode),
    	.OPMODE        (dsp_opmode),
    	.CARRYINSEL    (3'b000),

        // Outputs
    	.P             (alu_result),

        // Unused inputs
       	.CEA1          (1'b0),
       	.CEA2          (1'b0),
       	.CEAD          (1'b0),
       	.CEALUMODE     (1'b0),
       	.CEB1          (1'b0),
       	.CEB2          (1'b0),
       	.CEC           (1'b0),
       	.CECARRYIN     (1'b0),
       	.CECTRL        (1'b0),
       	.CED           (1'b0),
       	.CEINMODE      (1'b0),
       	.CEM           (1'b0),
       	.MULTSIGNIN    (1'b0),
       	.PCIN          (48'b0),
       	.RSTA          (1'b0),
       	.RSTALLCARRYIN (1'b0),
       	.RSTALUMODE    (1'b0),
       	.RSTB          (1'b0),
       	.RSTC          (1'b0),
       	.RSTCTRL       (1'b0),
       	.RSTD          (1'b0),
       	.RSTINMODE     (1'b0),
       	.RSTM          (1'b0),

        // Unused outputs
       	.ACOUT         (),
       	.BCOUT         (),
       	.CARRYCASCOUT  (),
       	.CARRYOUT      (),
       	.MULTSIGNOUT   (),
       	.OVERFLOW      (),
       	.PATTERNBDETECT(),
       	.PATTERNDETECT (),
       	.PCOUT         (),
       	.UNDERFLOW     (),
       	.CARRYCASCIN   (),
       	.ACIN          (),
       	.BCIN          (),
    );

endmodule
