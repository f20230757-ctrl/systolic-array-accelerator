// sa_array.v — 8×8 Output-Stationary Systolic Array
//
// Computes one 8×8 output tile: C = A[8][K] * B[K][8]
//
// Input skewing: row i of A is delayed i cycles, col j of B is delayed j cycles,
// so A[i][k] and B[k][j] always meet at PE(i,j) on the same cycle (cycle k+i+j).
// After streaming K cycles, PE(7,7) finishes 14 cycles later (7 A-hops + 7 B-hops).

module sa_array #(parameter N = 8) (
    input  wire        clk, rst_n, clear, valid_in,

    input  wire signed [7:0] a_col_0, a_col_1, a_col_2, a_col_3,
                              a_col_4, a_col_5, a_col_6, a_col_7,

    input  wire signed [7:0] b_row_0, b_row_1, b_row_2, b_row_3,
                              b_row_4, b_row_5, b_row_6, b_row_7,

    output wire signed [31:0]
        acc_00, acc_01, acc_02, acc_03, acc_04, acc_05, acc_06, acc_07,
        acc_10, acc_11, acc_12, acc_13, acc_14, acc_15, acc_16, acc_17,
        acc_20, acc_21, acc_22, acc_23, acc_24, acc_25, acc_26, acc_27,
        acc_30, acc_31, acc_32, acc_33, acc_34, acc_35, acc_36, acc_37,
        acc_40, acc_41, acc_42, acc_43, acc_44, acc_45, acc_46, acc_47,
        acc_50, acc_51, acc_52, acc_53, acc_54, acc_55, acc_56, acc_57,
        acc_60, acc_61, acc_62, acc_63, acc_64, acc_65, acc_66, acc_67,
        acc_70, acc_71, acc_72, acc_73, acc_74, acc_75, acc_76, acc_77
);

    // Collect flat inputs into indexable arrays
    wire signed [7:0] a_raw [0:N-1];
    wire signed [7:0] b_raw [0:N-1];

    assign a_raw[0]=a_col_0; assign a_raw[1]=a_col_1;
    assign a_raw[2]=a_col_2; assign a_raw[3]=a_col_3;
    assign a_raw[4]=a_col_4; assign a_raw[5]=a_col_5;
    assign a_raw[6]=a_col_6; assign a_raw[7]=a_col_7;

    assign b_raw[0]=b_row_0; assign b_raw[1]=b_row_1;
    assign b_raw[2]=b_row_2; assign b_raw[3]=b_row_3;
    assign b_raw[4]=b_row_4; assign b_raw[5]=b_row_5;
    assign b_raw[6]=b_row_6; assign b_raw[7]=b_row_7;

    // Skew shift registers: sr_a[i][d] = stage d of row-i delay chain
    reg signed [7:0] sr_a [0:N-1][0:N-2];
    reg signed [7:0] sr_b [0:N-1][0:N-2];
    reg              sr_va[0:N-1][0:N-2];
    reg              sr_vb[0:N-1][0:N-2];

    wire signed [7:0] a_skew  [0:N-1];
    wire signed [7:0] b_skew  [0:N-1];
    wire              v_a_skew[0:N-1];
    wire              v_b_skew[0:N-1];

    // Row 0 / Col 0: zero delay
    assign a_skew[0]   = a_raw[0];
    assign b_skew[0]   = b_raw[0];
    assign v_a_skew[0] = valid_in;
    assign v_b_skew[0] = valid_in;

    genvar gi;
    generate
        for (gi = 1; gi < N; gi = gi+1) begin : skew_gen
            assign a_skew[gi]   = sr_a[gi][gi-1];
            assign v_a_skew[gi] = sr_va[gi][gi-1];
            assign b_skew[gi]   = sr_b[gi][gi-1];
            assign v_b_skew[gi] = sr_vb[gi][gi-1];
        end
    endgenerate

    integer ri, di;
    always @(posedge clk) begin
        if (!rst_n) begin
            for (ri = 1; ri < N; ri = ri+1)
                for (di = 0; di < N-1; di = di+1) begin
                    sr_a[ri][di] <= 8'sd0; sr_b[ri][di] <= 8'sd0;
                    sr_va[ri][di] <= 1'b0; sr_vb[ri][di] <= 1'b0;
                end
        end else begin
            for (ri = 1; ri < N; ri = ri+1) begin
                sr_a[ri][0]  <= a_raw[ri];
                sr_b[ri][0]  <= b_raw[ri];
                sr_va[ri][0] <= valid_in;
                sr_vb[ri][0] <= valid_in;
                for (di = 1; di < ri; di = di+1) begin
                    sr_a[ri][di]  <= sr_a[ri][di-1];
                    sr_b[ri][di]  <= sr_b[ri][di-1];
                    sr_va[ri][di] <= sr_va[ri][di-1];
                    sr_vb[ri][di] <= sr_vb[ri][di-1];
                end
            end
        end
    end

    // PE grid
    wire signed [7:0]  pe_a_out [0:N-1][0:N-1];
    wire signed [7:0]  pe_b_out [0:N-1][0:N-1];
    wire               pe_va_out[0:N-1][0:N-1];
    wire signed [31:0] pe_acc   [0:N-1][0:N-1];

    genvar gj;
    generate
        for (gi = 0; gi < N; gi = gi+1) begin : row_gen
            for (gj = 0; gj < N; gj = gj+1) begin : col_gen
                wire signed [7:0] pe_a_in = (gj==0) ? a_skew[gi]   : pe_a_out[gi][gj-1];
                wire signed [7:0] pe_b_in = (gi==0) ? b_skew[gj]   : pe_b_out[gi-1][gj];
                wire              pe_vi   = (gj==0) ? v_a_skew[gi] : pe_va_out[gi][gj-1];
                sa_pe pe_inst (
                    .clk(clk), .rst_n(rst_n), .clear(clear), .valid_in(pe_vi),
                    .a_in(pe_a_in), .b_in(pe_b_in),
                    .a_out(pe_a_out[gi][gj]), .b_out(pe_b_out[gi][gj]),
                    .valid_out(pe_va_out[gi][gj]), .acc(pe_acc[gi][gj])
                );
            end
        end
    endgenerate

    // Expose all 64 accumulators
    assign acc_00=pe_acc[0][0]; assign acc_01=pe_acc[0][1];
    assign acc_02=pe_acc[0][2]; assign acc_03=pe_acc[0][3];
    assign acc_04=pe_acc[0][4]; assign acc_05=pe_acc[0][5];
    assign acc_06=pe_acc[0][6]; assign acc_07=pe_acc[0][7];
    assign acc_10=pe_acc[1][0]; assign acc_11=pe_acc[1][1];
    assign acc_12=pe_acc[1][2]; assign acc_13=pe_acc[1][3];
    assign acc_14=pe_acc[1][4]; assign acc_15=pe_acc[1][5];
    assign acc_16=pe_acc[1][6]; assign acc_17=pe_acc[1][7];
    assign acc_20=pe_acc[2][0]; assign acc_21=pe_acc[2][1];
    assign acc_22=pe_acc[2][2]; assign acc_23=pe_acc[2][3];
    assign acc_24=pe_acc[2][4]; assign acc_25=pe_acc[2][5];
    assign acc_26=pe_acc[2][6]; assign acc_27=pe_acc[2][7];
    assign acc_30=pe_acc[3][0]; assign acc_31=pe_acc[3][1];
    assign acc_32=pe_acc[3][2]; assign acc_33=pe_acc[3][3];
    assign acc_34=pe_acc[3][4]; assign acc_35=pe_acc[3][5];
    assign acc_36=pe_acc[3][6]; assign acc_37=pe_acc[3][7];
    assign acc_40=pe_acc[4][0]; assign acc_41=pe_acc[4][1];
    assign acc_42=pe_acc[4][2]; assign acc_43=pe_acc[4][3];
    assign acc_44=pe_acc[4][4]; assign acc_45=pe_acc[4][5];
    assign acc_46=pe_acc[4][6]; assign acc_47=pe_acc[4][7];
    assign acc_50=pe_acc[5][0]; assign acc_51=pe_acc[5][1];
    assign acc_52=pe_acc[5][2]; assign acc_53=pe_acc[5][3];
    assign acc_54=pe_acc[5][4]; assign acc_55=pe_acc[5][5];
    assign acc_56=pe_acc[5][6]; assign acc_57=pe_acc[5][7];
    assign acc_60=pe_acc[6][0]; assign acc_61=pe_acc[6][1];
    assign acc_62=pe_acc[6][2]; assign acc_63=pe_acc[6][3];
    assign acc_64=pe_acc[6][4]; assign acc_65=pe_acc[6][5];
    assign acc_66=pe_acc[6][6]; assign acc_67=pe_acc[6][7];
    assign acc_70=pe_acc[7][0]; assign acc_71=pe_acc[7][1];
    assign acc_72=pe_acc[7][2]; assign acc_73=pe_acc[7][3];
    assign acc_74=pe_acc[7][4]; assign acc_75=pe_acc[7][5];
    assign acc_76=pe_acc[7][6]; assign acc_77=pe_acc[7][7];

endmodule
