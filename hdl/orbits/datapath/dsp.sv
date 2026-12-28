`timescale 1ns / 1ps

// ? Split the raw add and subtract out into a separate integer DSP? This might reduce the LUT usage a bit, since it'd need one mux for the outputs
// ? instead of three muxes for the inputs. Could also look into using 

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

    logic [47:0] dsp_result;
    logic dsp_result_is_zero; // Pattern detect output from the DSP, aligned with dsp_result

    // Extract the exponent values from the operands so we can compute floating point values correctly
    logic signed [7:0] exponent_a;
    logic signed [7:0] exponent_b;
    logic signed [7:0] exponent_c;
    logic signed [7:0] exponent_result;

    // Pipelined copies of (exponent_result + 7). The +7 is applied before the registers so that the
    // logic after the DSP only has to subtract the normalization shift.
    logic signed [7:0] exponent_plus7_reg1;
    logic signed [7:0] exponent_plus7_reg2;
    logic raw_add_reg1;
    logic raw_add_reg2;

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
            c_shift_amt = 0;
            exponent_result = exponent_c - 7;
        end else if (raw_shift < 0) begin
            a_shift_amt = 0;
            c_shift_amt = raw_shift + 7;
            exponent_result = exponent_product;
        end else begin
            a_shift_amt = 0;
            c_shift_amt = raw_shift + 7;
            exponent_result = exponent_product;
        end

        // DSP A should only ever be shifted to the right, so if a_shift_amt is negative
        //  we will just ignore it and set a to zero
        dsp_a = $signed({op_a[23], op_a[23:0]}) >>> a_shift_amt[4:0];

        // DSP c can be shifted by a negative amount, and also should start with an initial bit
        //  shift of 24 to account for the location of the floating point in the product result
        dsp_c = $signed({op_c[23:0], 24'b0}) >>> c_shift_amt[5:0];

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


    // Generate the alumode, opmode, and inmode signals based on the requested operation
    always_comb begin
        case ({raw_add, negate_product, subtract_c}) inside
            3'b000: begin // result = a*b + c
                dsp_alumode = 4'b0000;
                dsp_inmode = 5'b00000;
                dsp_opmode = 7'b0110101;
                carry_in = 1'b0;
            end
            3'b001: begin // result = a*b - c
                dsp_alumode = 4'b0001;
                dsp_inmode = 5'b00000;
                dsp_opmode = 7'b0110101;
                carry_in = 1'b1;
            end
            3'b010: begin // result = -a*b + c
                dsp_alumode = 4'b0011;
                dsp_inmode = 5'b00000;
                dsp_opmode = 7'b0110101;
                carry_in = 1'b0;
            end
            3'b011: begin // result = -a*b - c
                dsp_alumode = 4'b0001;
                dsp_inmode = 5'b01000;
                dsp_opmode = 7'b0110101;
                carry_in = 1'b1;
            end
            3'b1?0: begin // result = raw(a + c)
                dsp_alumode = 4'b0000;
                dsp_inmode = 5'b00000;
                dsp_opmode = 7'b0110011;
                carry_in = 1'b0;
            end
            3'b1?1: begin // result = raw(a - c)
                dsp_alumode = 4'b0001;
                dsp_inmode = 5'b00000;
                dsp_opmode = 7'b0110011;
                carry_in = 1'b1;
            end
            default: begin // result = result
                dsp_alumode = 4'b0000;
                dsp_inmode = 5'b00000;
                dsp_opmode = 7'b0100000;
                carry_in = 1'b0;
            end
        endcase
    end


    // Pipeline the result's exponent so it shows up at the same time as the result
    always_ff @(posedge clk or negedge arstn) begin
        if (!arstn) begin
            exponent_plus7_reg1 <= 8'b0;
            exponent_plus7_reg2 <= 8'b0;
            raw_add_reg1 <= 1'b0;
            raw_add_reg2 <= 1'b0;
        end else begin
            exponent_plus7_reg1 <= exponent_result + 8'sd7;
            exponent_plus7_reg2 <= exponent_plus7_reg1;
            raw_add_reg1 <= raw_add;
            raw_add_reg2 <= raw_add_reg1;
        end
    end


    // Re-normalize the result to convert it back to our custom floating point value.
    //
    // The normalizer counts the redundant leading sign bits of the result (norm_shift) and then shifts
    // left by that amount so that the top two bits differ (bit 47 != bit 46). The count is computed
    // directly from the DSP output, with no dependency on the shifter, so the count and the shift are
    // not chained together. Bit k of P ^ (P >> 1) is set where the bit pattern changes, so the number of
    // redundant sign bits is the number of leading zeros of that vector.
    //
    // As in the Python reference model (testing_software/core.py), the result must end up with its MSB
    // at bit 39 of the SQ7.40 result, which is a shift of (7 - norm_shift) to the right (negative means
    // left). Because only redundant sign bits are ever shifted out of the top, shifting the fully
    // normalized value right by 7
    // is identical to shifting the original value by (7 - norm_shift) in either direction, so we only
    // ever need left shifters. The mantissa is then bits [40:17] of that result, which is bits [47:24] of
    // the fully normalized value.
    logic [47:0] norm_edges;
    logic [4:0] norm_clz_hi, norm_clz_mid, norm_clz_lo; // {group is all zero, leading zero count [3:0]}
    logic [5:0] norm_shift;
    logic [47:0] norm_shifted;
    logic signed [7:0] final_result_exponent;

    // Leading zero count of a 16-bit value. Bit 4 of the result is set if the value is all zero.
    function automatic logic [4:0] clz16(input logic [15:0] x);
        logic [4:0] r;
        r = 5'b1_0000;
        // The last (highest) set bit wins
        for (int i = 0; i < 16; i++) begin
            if (x[i]) begin
                r = {1'b0, ~i[3:0]}; // 15 - i
            end
        end
        return r;
    endfunction

    // norm_edges[k] is set where dsp_result[k] != dsp_result[k-1]. Bit 0 is a sentinel that is always set
    // so the count never exceeds 47 (the all-ones result), and the low group is never all zero.
    assign norm_edges = {dsp_result[47:1] ^ dsp_result[46:0], 1'b1};

    assign norm_clz_hi  = clz16(norm_edges[47:32]);
    assign norm_clz_mid = clz16(norm_edges[31:16]);
    assign norm_clz_lo  = clz16(norm_edges[15:0]);

    always_comb begin
        if (!norm_clz_hi[4]) begin
            norm_shift = {2'd0, norm_clz_hi[3:0]};
        end else if (!norm_clz_mid[4]) begin
            norm_shift = {2'd1, norm_clz_mid[3:0]};
        end else begin
            norm_shift = {2'd2, norm_clz_lo[3:0]};
        end
    end

    // Left shift by norm_shift using three 4:1 mux levels (shift by 0/16/32, then 0/4/8/12, then 0-3).
    // Only norm_shifted[47:24] is used, so the unused low bits are optimized away.
    always_comb begin
        logic [47:0] stage1, stage2;

        case (norm_shift[5:4])
            2'd0: stage1 = dsp_result;
            2'd1: stage1 = dsp_result << 16;
            default: stage1 = dsp_result << 32;
        endcase

        case (norm_shift[3:2])
            2'd0: stage2 = stage1;
            2'd1: stage2 = stage1 << 4;
            2'd2: stage2 = stage1 << 8;
            default: stage2 = stage1 << 12;
        endcase

        case (norm_shift[1:0])
            2'd0: norm_shifted = stage2;
            2'd1: norm_shifted = stage2 << 1;
            2'd2: norm_shifted = stage2 << 2;
            default: norm_shifted = stage2 << 3;
        endcase
    end

    // Shifting right by 7 - norm_shift adds that amount to the exponent. The +7 is already included
    // in exponent_plus7_reg2.
    assign final_result_exponent = exponent_plus7_reg2 - $signed({2'b00, norm_shift});

    always_comb begin
        // IF the result is zero, we don't need to do anything
        if (dsp_result_is_zero) begin
            result = 32'b0;

        // Similarly, if we are just adding or subtracting raw values directly, we can just
        // return the raw result from the dsp block
        end else if (raw_add_reg2) begin
            result = dsp_result[31:0];

        // Otherwise, we actually have to do the math
        end else begin
            result[31:24] = $unsigned(final_result_exponent);
            result[23:0] = norm_shifted[47:24];
        end
    end


    // Instantiate the DSP48E1 primitive to perform the multiply and add/subtract operations
    DSP48E1 #(
    	.ACASCREG      (0),
    	.ADREG         (0),
    	.ALUMODEREG    (1),
    	.AREG          (1),
    	.BCASCREG      (0),
    	.BREG          (1),
    	.CARRYINREG    (1),
    	.CARRYINSELREG (1),
    	.CREG          (1),
    	.INMODEREG     (1),
    	.MREG          (0), // TODO: Check optimizations for making this 1
    	.OPMODEREG     (1),
    	.PREG          (1),
    	// Use the pattern detector to flag an all-zero result (P == 0). A set bit in MASK
    	// means "ignore this bit", so a MASK of 0 compares all 48 bits against PATTERN.
    	.USE_PATTERN_DETECT("PATDET"),
    	.SEL_PATTERN   ("PATTERN"),
    	.SEL_MASK      ("MASK"),
    	.PATTERN       (48'h0000_0000_0000),
    	.MASK          (48'h0000_0000_0000),
    	.AUTORESET_PATDET("NO_RESET"),
    	.USE_DPORT     ("TRUE"),
    	.USE_MULT      ("DYNAMIC")
     ) dsp_inst (
         // Clock and reset
       	.CLK           (clk),


       	.RSTA          (!arstn),
       	.RSTCTRL       (!arstn),
        .RSTB          (!arstn),
       	.RSTC          (!arstn),
       	.RSTP          (!arstn),
       	.RSTALLCARRYIN (!arstn),
       	.RSTINMODE     (!arstn),
       	.RSTALUMODE    (!arstn),

       	.CEA2          (1'b1),
       	.CEB2          (1'b1),
       	.CEC           (1'b1),
       	.CEP           (1'b1),
       	.CECARRYIN     (1'b1),
       	.CEALUMODE     (1'b1),
       	.CEINMODE      (1'b1),
       	.CECTRL        (1'b1),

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
    	.P             (dsp_result),
    	.PATTERNDETECT (dsp_result_is_zero),

        // Unused inputs
       	.CEA1          (1'b0),
       	.CEAD          (1'b0),
       	.CEB1          (1'b0),
       	.CED           (1'b0),
       	.CEM           (1'b0),
       	.MULTSIGNIN    (1'b0),
       	.PCIN          (48'b0),
       	.RSTD          (1'b0),
       	.RSTM          (1'b0),

        // Unused outputs
       	.ACOUT         (),
       	.BCOUT         (),
       	.CARRYCASCOUT  (),
       	.CARRYOUT      (),
       	.MULTSIGNOUT   (),
       	.OVERFLOW      (),
       	.PATTERNBDETECT(),

       	.PCOUT         (),
       	.UNDERFLOW     (),
       	.CARRYCASCIN   (),
       	.ACIN          (),
       	.BCIN          ()
    );

endmodule
