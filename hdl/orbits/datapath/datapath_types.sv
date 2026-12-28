package datapath_types;
    typedef enum {
        OP_A_REGISTER,
        OP_A_IMMEDIATE
    } op_a_src_t;

    typedef enum {
        OP_B_REGISTER,
        OP_B_IMMEDIATE
    } op_b_src_t;

    typedef enum {
        OP_C_REGISTER,
        OP_C_IMMEDIATE
    } op_c_src_t;

    typedef enum {
        REG_D_ALU
    } reg_d_src_t;
endpackage : datapath_types
