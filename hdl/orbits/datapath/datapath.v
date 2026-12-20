`timescale 1ns / 1ps

module datapath #(
        parameter X_OFFSET = 0,
        parameter Y_OFFSET = 0
    ) (
        input wire clk,
        input wire arstn,
        input wire [7:0] instr,
        input wire [31:0] data_in,
    );