module det_engine #(
        // Parameters for the input AXI Stream
        parameter C_S_AXIS_TDATA_WIDTH = 32,

        // Parameters for the output AXI Stream
        parameter C_M_AXIS_TDATA_WIDTH = 32
    ) (
        // Input axi stream to accept orbital determination requests. Packets consist of 10 32-bit transfers.
        //  Transfers are ordered as follows:
        // - [0] Header (Includes destination information)
        // - [1] r0.x (Initial x position). 32-bit float
        // - [2] r0.y (Initial y position). 32-bit float
        // - [3] r0.z (Initial z position). 32-bit float
        // - [4] t0 (Initial time). 32-bit int
        // - [5] r1.x (Final x position). 32-bit float
        // - [6] r1.y (Final y position). 32-bit float
        // - [7] r1.z (Final z position). 32-bit float
        // - [8] t1 (Final time). 32-bit int
        // - [9] mu (Gravitational parameter). 32-bit float
        input wire s_axis_aclk,
        input wire s_axis_aresetn,
        input wire s_axis_tvalid,
        input wire [C_S_AXIS_TDATA_WIDTH-1:0] s_axis_tdata,
        input wire s_axis_tlast,
        output reg s_axis_tready,

        // Output axi stream to send orbital determination results back to the requesting module. Packets
        //  consist of 8 32-bit transfers. Transfers are ordered as follows:
        // - [0] Header (Includes destination information)
        // - [1] a (Semi-major axis). 32-bit float
        // - [2] e (Eccentricity). 32-bit float
        // - [3] i (Inclination). 32-bit float
        // - [4] Ω (Longitude of ascending node). 32-bit float
        // - [5] ω (Argument of periapsis). 32-bit float
        // - [6] ν (True anomaly). 32-bit float
        // - [7] μ (Gravitational parameter). 32-bit float
        input wire m_axis_aclk,
        input wire m_axis_aresetn,
        output reg m_axis_tvalid,
        output reg [C_M_AXIS_TDATA_WIDTH-1:0] m_axis_tdata,
        output reg m_axis_tlast,
        input wire m_axis_tready
    );

    // Register to store the packet header and gravitational parameter for the output packet
    reg [C_S_AXIS_TDATA_WIDTH-1:0] header_reg;
    reg [C_S_AXIS_TDATA_WIDTH-1:0] mu_reg;

    // Registers to store input info
    reg [C_S_AXIS_TDATA_WIDTH-1:0] r0_x_reg, r0_y_reg, r0_z_reg;
    reg [C_S_AXIS_TDATA_WIDTH-1:0] r1_x_reg, r1_y_reg, r1_z_reg;
    reg [C_S_AXIS_TDATA_WIDTH-1:0] t0_reg, t1_reg;

    // Registers to store output info
    reg [C_M_AXIS_TDATA_WIDTH-1:0] semi_major_axis_reg,
        eccentricity_reg, inclination_reg, longitude_of_ascending_node_reg,
        argument_of_periapsis_reg, true_anomaly_reg;

    // AXI FSM state registers
    reg [3:0] s_axis_current_idx, s_axis_packet_complete;
    reg [3:0] m_axis_current_idx, m_axis_packet_complete;

    localparam [3:0] M_AXIS_PACKET_SIZE = 8; // Number of transfers in the output packet

    // Initial values for I/O registers and AXIS FSMs
    initial begin
        s_axis_tready = 'b1;
        m_axis_tvalid = 'b0;
        m_axis_tdata = 'b0;
        m_axis_tlast = 'b0;

        header_reg = 'b0;
        mu_reg = 'b0;

        r0_x_reg = 'b0;
        r0_y_reg = 'b0;
        r0_z_reg = 'b0;
        r1_x_reg = 'b0;
        r1_y_reg = 'b0;
        r1_z_reg = 'b0;
        t0_reg = 'b0;
        t1_reg = 'b0;

        semi_major_axis_reg = 'b0;
        eccentricity_reg = 'b0;
        inclination_reg = 'b0;
        longitude_of_ascending_node_reg = 'b0;
        argument_of_periapsis_reg = 'b0;
        true_anomaly_reg = 'b0;

        s_axis_current_idx = 'b0;
        m_axis_current_idx = 'b0;
    end


    // ################################
    // ##### AXI STREAM INPUT FSM #####
    // ################################

    always @(posedge s_axis_aclk) begin
        if (!s_axis_aresetn) begin
            s_axis_current_idx <= 'b0;
        end else begin
            // Default to deasserting the packet compleated signal
            s_axis_packet_complete <= 'b0;

            if (s_axis_tvalid && s_axis_tready) begin
                case (s_axis_current_idx)
                    0: header_reg <= s_axis_tdata;
                    1: r0_x_reg <= s_axis_tdata;
                    2: r0_y_reg <= s_axis_tdata;
                    3: r0_z_reg <= s_axis_tdata;
                    4: t0_reg <= s_axis_tdata;
                    5: r1_x_reg <= s_axis_tdata;
                    6: r1_y_reg <= s_axis_tdata;
                    7: r1_z_reg <= s_axis_tdata;
                    8: t1_reg <= s_axis_tdata;
                    9: mu_reg <= s_axis_tdata;
                    default: ; // Do nothing for indices outside the expected range
                endcase

                if (s_axis_tlast) begin
                    s_axis_packet_complete <= 'b1;
                    s_axis_current_idx <= 'b0; // Reset index for next packet
                end else begin
                    s_axis_current_idx <= s_axis_current_idx + 1;
                end
            end
        end
    end

    // TODO: Make sure that this will properly wait for new input to complete
    always @(posedge m_axis_aclk) begin
        if (!m_axis_aresetn) begin
            m_axis_current_idx <= 'b0;
            m_axis_tvalid <= 'b0;
            m_axis_tdata <= 'b0;
            m_axis_tlast <= 'b0;
        end else begin
            // Default to deasserting the packet compleated signal
            m_axis_packet_complete <= 'b0;

            if (m_axis_tvalid && m_axis_tready) begin
                if (m_axis_current_idx < M_AXIS_PACKET_SIZE - 1) begin
                    m_axis_current_idx <= m_axis_current_idx + 1;
                end else begin
                    m_axis_packet_complete <= 'b1;
                    m_axis_current_idx <= 'b0; // Reset index for next packet
                end
            end

            // ! ##### MORE STUFF NEEDED ##### !
        end
    end

    always @(*) begin
        case (m_axis_current_idx)
            0: m_axis_tdata = header_reg;
            1: m_axis_tdata = semi_major_axis_reg;
            2: m_axis_tdata = eccentricity_reg;
            3: m_axis_tdata = inclination_reg;
            4: m_axis_tdata = longitude_of_ascending_node_reg;
            5: m_axis_tdata = argument_of_periapsis_reg;
            6: m_axis_tdata = true_anomaly_reg;
            7: m_axis_tdata = mu_reg;
            default: m_axis_tdata = 'b?; // Default case to avoid latches
        endcase
    end


endmodule
