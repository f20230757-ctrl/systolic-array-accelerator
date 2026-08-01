// sa_top.v — Tiling Controller for 8×8 Output-Stationary Systolic Array
//
// Computes C = A * B for arbitrary M×K × K×N matrices (INT8 → INT32).
// M, K, N must be multiples of 8.
//
// For each 8×8 output tile:
//   LOAD_A → LOAD_B → CLEAR → STREAM (K cycles) → WAIT (14 cycles) → DRAIN → NEXT_TILE
//
// AXI-Stream: s_axis_a / s_axis_b receive INT8 tiles; m_axis_c emits INT32 results.

module sa_top #(
    parameter MAX_DIM = 256,
    parameter DIM_W   = 9
) (
    input  wire clk, rst_n,

    input  wire [DIM_W-1:0] cfg_M, cfg_K, cfg_N,
    input  wire             start,
    output reg              done,

    input  wire [7:0] s_axis_a_tdata,
    input  wire       s_axis_a_tvalid,
    output reg        s_axis_a_tready,

    input  wire [7:0] s_axis_b_tdata,
    input  wire       s_axis_b_tvalid,
    output reg        s_axis_b_tready,

    output reg  [31:0] m_axis_c_tdata,
    output reg         m_axis_c_tvalid,
    output reg         m_axis_c_tlast,
    input  wire        m_axis_c_tready
);

    // Tile buffers
    reg signed [7:0] a_buf [0:7][0:MAX_DIM-1];
    reg signed [7:0] b_buf [0:MAX_DIM-1][0:7];

    // Array control
    reg        arr_clear, arr_valid;
    reg signed [7:0] a_col [0:7];
    reg signed [7:0] b_row [0:7];

    wire signed [31:0] acc [0:7][0:7];

    sa_array u_array (
        .clk(clk), .rst_n(rst_n), .clear(arr_clear), .valid_in(arr_valid),
        .a_col_0(a_col[0]), .a_col_1(a_col[1]), .a_col_2(a_col[2]), .a_col_3(a_col[3]),
        .a_col_4(a_col[4]), .a_col_5(a_col[5]), .a_col_6(a_col[6]), .a_col_7(a_col[7]),
        .b_row_0(b_row[0]), .b_row_1(b_row[1]), .b_row_2(b_row[2]), .b_row_3(b_row[3]),
        .b_row_4(b_row[4]), .b_row_5(b_row[5]), .b_row_6(b_row[6]), .b_row_7(b_row[7]),
        .acc_00(acc[0][0]),.acc_01(acc[0][1]),.acc_02(acc[0][2]),.acc_03(acc[0][3]),
        .acc_04(acc[0][4]),.acc_05(acc[0][5]),.acc_06(acc[0][6]),.acc_07(acc[0][7]),
        .acc_10(acc[1][0]),.acc_11(acc[1][1]),.acc_12(acc[1][2]),.acc_13(acc[1][3]),
        .acc_14(acc[1][4]),.acc_15(acc[1][5]),.acc_16(acc[1][6]),.acc_17(acc[1][7]),
        .acc_20(acc[2][0]),.acc_21(acc[2][1]),.acc_22(acc[2][2]),.acc_23(acc[2][3]),
        .acc_24(acc[2][4]),.acc_25(acc[2][5]),.acc_26(acc[2][6]),.acc_27(acc[2][7]),
        .acc_30(acc[3][0]),.acc_31(acc[3][1]),.acc_32(acc[3][2]),.acc_33(acc[3][3]),
        .acc_34(acc[3][4]),.acc_35(acc[3][5]),.acc_36(acc[3][6]),.acc_37(acc[3][7]),
        .acc_40(acc[4][0]),.acc_41(acc[4][1]),.acc_42(acc[4][2]),.acc_43(acc[4][3]),
        .acc_44(acc[4][4]),.acc_45(acc[4][5]),.acc_46(acc[4][6]),.acc_47(acc[4][7]),
        .acc_50(acc[5][0]),.acc_51(acc[5][1]),.acc_52(acc[5][2]),.acc_53(acc[5][3]),
        .acc_54(acc[5][4]),.acc_55(acc[5][5]),.acc_56(acc[5][6]),.acc_57(acc[5][7]),
        .acc_60(acc[6][0]),.acc_61(acc[6][1]),.acc_62(acc[6][2]),.acc_63(acc[6][3]),
        .acc_64(acc[6][4]),.acc_65(acc[6][5]),.acc_66(acc[6][6]),.acc_67(acc[6][7]),
        .acc_70(acc[7][0]),.acc_71(acc[7][1]),.acc_72(acc[7][2]),.acc_73(acc[7][3]),
        .acc_74(acc[7][4]),.acc_75(acc[7][5]),.acc_76(acc[7][6]),.acc_77(acc[7][7])
    );

    // FSM
    localparam [3:0]
        S_IDLE      = 4'd0,
        S_LOAD_A    = 4'd1,
        S_LOAD_B    = 4'd2,
        S_CLEAR     = 4'd3,
        S_STREAM    = 4'd4,
        S_WAIT      = 4'd5,
        S_DRAIN     = 4'd6,
        S_NEXT_TILE = 4'd7,
        S_DONE      = 4'd8;

    reg [3:0]       state;
    reg [DIM_W-1:0] tile_m, tile_n;
    reg [DIM_W+2:0] buf_idx;
    reg [DIM_W-1:0] k_cnt;
    reg [3:0]       wait_cnt;
    reg [2:0]       drain_r, drain_c;
    reg [2:0]       load_row;
    reg [DIM_W-1:0] load_col;

    wire [DIM_W+2:0] b_bytes = {cfg_K, 3'b000};   // K * 8
    wire last_tile = (tile_m + 9'd8 >= cfg_M) && (tile_n + 9'd8 >= cfg_N);
    wire last_elem = (drain_r == 3'd7) && (drain_c == 3'd7);
    wire [2:0] nxt_r = (drain_c == 3'd7) ? drain_r + 3'd1 : drain_r;
    wire [2:0] nxt_c = (drain_c == 3'd7) ? 3'd0 : drain_c + 3'd1;

    integer ii, jj;

    always @(posedge clk) begin
        if (!rst_n) begin
            state <= S_IDLE; done <= 1'b0;
            arr_clear <= 1'b0; arr_valid <= 1'b0;
            m_axis_c_tvalid <= 1'b0; m_axis_c_tlast <= 1'b0;
            s_axis_a_tready <= 1'b0; s_axis_b_tready <= 1'b0;
            tile_m <= 0; tile_n <= 0; buf_idx <= 0; k_cnt <= 0;
            drain_r <= 0; drain_c <= 0;
            load_row <= 0; load_col <= 0;
            for (ii=0; ii<8; ii=ii+1) begin a_col[ii] <= 8'sd0; b_row[ii] <= 8'sd0; end
        end else begin
            done      <= 1'b0;
            arr_clear <= 1'b0;
            arr_valid <= 1'b0;

            case (state)

                S_IDLE: begin
                    s_axis_a_tready <= 1'b0;
                    s_axis_b_tready <= 1'b0;
                    m_axis_c_tvalid <= 1'b0;
                    tile_m <= 0; tile_n <= 0;
                    if (start) begin buf_idx <= 0; state <= S_LOAD_A; end
                end

                S_LOAD_A: begin
                    s_axis_a_tready <= 1'b1;
                    if (s_axis_a_tvalid && s_axis_a_tready) begin
                        a_buf[load_row][load_col] <= $signed(s_axis_a_tdata);
                        if (load_row == 3'd7 && load_col == cfg_K - 1) begin
                            s_axis_a_tready <= 1'b0;
                            load_row <= 0; load_col <= 0;
                            state <= S_LOAD_B;
                        end else if (load_col == cfg_K - 1) begin
                            load_col <= 0;
                            load_row <= load_row + 1;
                        end else
                            load_col <= load_col + 1;
                    end
                end

                S_LOAD_B: begin
                    s_axis_b_tready <= 1'b1;
                    if (s_axis_b_tvalid && s_axis_b_tready) begin
                        b_buf[buf_idx >> 3][buf_idx[2:0]] <= $signed(s_axis_b_tdata);
                        if (buf_idx == b_bytes - 1) begin
                            s_axis_b_tready <= 1'b0;
                            buf_idx <= 0; state <= S_CLEAR;
                        end else
                            buf_idx <= buf_idx + 1;
                    end
                end

                S_CLEAR: begin
                    arr_clear <= 1'b1;
                    k_cnt <= 0; state <= S_STREAM;
                end

                S_STREAM: begin
                    arr_valid <= 1'b1;
                    a_col[0] <= a_buf[0][k_cnt]; a_col[1] <= a_buf[1][k_cnt];
                    a_col[2] <= a_buf[2][k_cnt]; a_col[3] <= a_buf[3][k_cnt];
                    a_col[4] <= a_buf[4][k_cnt]; a_col[5] <= a_buf[5][k_cnt];
                    a_col[6] <= a_buf[6][k_cnt]; a_col[7] <= a_buf[7][k_cnt];
                    b_row[0] <= b_buf[k_cnt][0]; b_row[1] <= b_buf[k_cnt][1];
                    b_row[2] <= b_buf[k_cnt][2]; b_row[3] <= b_buf[k_cnt][3];
                    b_row[4] <= b_buf[k_cnt][4]; b_row[5] <= b_buf[k_cnt][5];
                    b_row[6] <= b_buf[k_cnt][6]; b_row[7] <= b_buf[k_cnt][7];
                    if (k_cnt == cfg_K - 1) begin
                        wait_cnt <= 4'd14; state <= S_WAIT;
                    end else
                        k_cnt <= k_cnt + 1;
                end

                S_WAIT: begin
                    if (wait_cnt == 0) begin drain_r <= 0; drain_c <= 0; state <= S_DRAIN; end
                    else wait_cnt <= wait_cnt - 1;
                end

                S_DRAIN: begin
                    if (!m_axis_c_tvalid) begin
                        m_axis_c_tvalid <= 1'b1;
                        m_axis_c_tdata  <= acc[drain_r][drain_c];
                        m_axis_c_tlast  <= last_elem && last_tile;
                    end else if (m_axis_c_tready) begin
                        if (last_elem) begin
                            m_axis_c_tvalid <= 1'b0;
                            m_axis_c_tlast  <= 1'b0;
                            state <= S_NEXT_TILE;
                        end else begin
                            drain_r <= nxt_r; drain_c <= nxt_c;
                            m_axis_c_tdata  <= acc[nxt_r][nxt_c];
                            m_axis_c_tlast  <= (nxt_r == 3'd7) && (nxt_c == 3'd7) && last_tile;
                        end
                    end
                end

                S_NEXT_TILE: begin
                    if (tile_n + 9'd8 >= cfg_N) begin
                        tile_n <= 0;
                        if (tile_m + 9'd8 >= cfg_M)
                            state <= S_DONE;
                        else begin
                            tile_m <= tile_m + 9'd8;
                            load_row <= 0; load_col <= 0;
                            buf_idx <= 0; state <= S_LOAD_A;
                        end
                    end else begin
                        tile_n  <= tile_n + 9'd8;
                        load_row <= 0; load_col <= 0;
                        buf_idx <= 0; state <= S_LOAD_A;
                    end
                end

                S_DONE: begin done <= 1'b1; state <= S_IDLE; end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
