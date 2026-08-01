// sa_tb.v — Self-checking testbench for sa_top
//
// TC1: 8×8  × 8×8   identity matrices
// TC2: 8×8  × 8×8   random INT8
// TC3: 16×8 × 8×16  2×2 output tiles
// TC4: 8×16 × 16×8  K=16
// TC5: 24×16 × 16×24  9 output tiles, stress test
//
// Compile: iverilog sa_pe.v sa_array.v sa_top.v sa_tb.v -o sa_sim && vvp sa_sim

`timescale 1ns/1ps

module sa_tb;

    reg clk, rst_n;
    initial clk = 0;
    always #5 clk = ~clk;

    localparam DIM_W = 9;

    reg  [DIM_W-1:0] cfg_M, cfg_K, cfg_N;
    reg               start;
    wire              done;

    reg  [7:0] s_axis_a_tdata;  reg s_axis_a_tvalid;  wire s_axis_a_tready;
    reg  [7:0] s_axis_b_tdata;  reg s_axis_b_tvalid;  wire s_axis_b_tready;
    wire [31:0] m_axis_c_tdata; wire m_axis_c_tvalid; wire m_axis_c_tlast;
    reg         m_axis_c_tready;

    sa_top #(.MAX_DIM(256), .DIM_W(DIM_W)) dut (
        .clk(clk), .rst_n(rst_n),
        .cfg_M(cfg_M), .cfg_K(cfg_K), .cfg_N(cfg_N), .start(start), .done(done),
        .s_axis_a_tdata(s_axis_a_tdata), .s_axis_a_tvalid(s_axis_a_tvalid),
        .s_axis_a_tready(s_axis_a_tready),
        .s_axis_b_tdata(s_axis_b_tdata), .s_axis_b_tvalid(s_axis_b_tvalid),
        .s_axis_b_tready(s_axis_b_tready),
        .m_axis_c_tdata(m_axis_c_tdata), .m_axis_c_tvalid(m_axis_c_tvalid),
        .m_axis_c_tlast(m_axis_c_tlast), .m_axis_c_tready(m_axis_c_tready)
    );

    reg signed [7:0]  mat_A [0:63][0:63];
    reg signed [7:0]  mat_B [0:63][0:63];
    reg signed [31:0] ref_C [0:63][0:63];
    reg signed [31:0] got_C [0:63][0:63];
    integer pass_cnt, fail_cnt, ii, jj, kk;

    task sw_matmul;
        input integer M, K, N;
        begin
            for (ii=0; ii<M; ii=ii+1)
                for (jj=0; jj<N; jj=jj+1) begin
                    ref_C[ii][jj] = 0;
                    for (kk=0; kk<K; kk=kk+1)
                        ref_C[ii][jj] = ref_C[ii][jj]
                            + $signed(mat_A[ii][kk]) * $signed(mat_B[kk][jj]);
                end
        end
    endtask

    reg [31:0] rng;
    task rng_next;
        begin
            rng = rng ^ (rng << 13);
            rng = rng ^ (rng >> 17);
            rng = rng ^ (rng << 5);
        end
    endtask

    task fill_random;
        input integer M, K, N;
        begin
            for (ii=0; ii<M; ii=ii+1) for (kk=0; kk<K; kk=kk+1)
                begin rng_next; mat_A[ii][kk] = rng[7:0]; end
            for (kk=0; kk<K; kk=kk+1) for (jj=0; jj<N; jj=jj+1)
                begin rng_next; mat_B[kk][jj] = rng[7:0]; end
        end
    endtask

    task stream_a_tile;
        input integer tm, K;
        integer r, k;
        begin
            for (r=0; r<8; r=r+1)
                for (k=0; k<K; k=k+1) begin
                    @(negedge clk);
                    s_axis_a_tdata = mat_A[tm+r][k]; s_axis_a_tvalid = 1'b1;
                    @(posedge clk);
                    while (!s_axis_a_tready) @(posedge clk);
                end
            @(negedge clk); s_axis_a_tvalid = 1'b0;
        end
    endtask

    task stream_b_tile;
        input integer tn, K;
        integer r, c;
        begin
            for (r=0; r<K; r=r+1)
                for (c=0; c<8; c=c+1) begin
                    @(negedge clk);
                    s_axis_b_tdata = mat_B[r][tn+c]; s_axis_b_tvalid = 1'b1;
                    @(posedge clk);
                    while (!s_axis_b_tready) @(posedge clk);
                end
            @(negedge clk); s_axis_b_tvalid = 1'b0;
        end
    endtask

    integer cap_col_n, cap_idx, cap_tm, cap_tn;
    reg cap_done;
    initial begin cap_done=0; cap_idx=0; cap_tm=0; cap_tn=0; end

    // DUT drains tile-by-tile (row-major within tile; tn inner, tm outer)
    always @(posedge clk) begin
        if (m_axis_c_tvalid && m_axis_c_tready) begin
            got_C[cap_tm + cap_idx/8][cap_tn + cap_idx%8] = $signed(m_axis_c_tdata);
            if (cap_idx == 63) begin
                cap_idx = 0;
                if (cap_tn + 8 >= cap_col_n) begin
                    cap_tn = 0; cap_tm = cap_tm + 8;
                end else
                    cap_tn = cap_tn + 8;
            end else
                cap_idx = cap_idx + 1;
            if (m_axis_c_tlast) cap_done = 1;
        end
    end

    task check_result;
        input [127:0] name;
        input integer M, N;
        integer mis;
        begin
            mis = 0;
            for (ii=0; ii<M; ii=ii+1) for (jj=0; jj<N; jj=jj+1)
                if (got_C[ii][jj] !== ref_C[ii][jj]) begin
                    if (mis < 4)
                        $display("    MISMATCH[%0d][%0d] got=%0d ref=%0d",
                                 ii, jj, got_C[ii][jj], ref_C[ii][jj]);
                    mis = mis + 1;
                end
            if (mis==0) begin $display("  PASS: %s", name); pass_cnt=pass_cnt+1; end
            else        begin $display("  FAIL: %s (%0d mismatches)", name, mis); fail_cnt=fail_cnt+1; end
        end
    endtask

    task run_test;
        input [127:0] name;
        input integer M, K, N;
        integer tm, tn;
        begin
            cfg_M=M; cfg_K=K; cfg_N=N; cap_col_n=N;
            cap_done=0; cap_idx=0; cap_tm=0; cap_tn=0;
            @(negedge clk); start=1'b1;
            @(negedge clk); start=1'b0;
            m_axis_c_tready=1'b1;
            for (tm=0; tm<M; tm=tm+8)
                for (tn=0; tn<N; tn=tn+8) begin
                    stream_a_tile(tm, K);
                    stream_b_tile(tn, K);
                end
            wait (cap_done);
            repeat (4) @(posedge clk);
            check_result(name, M, N);
        end
    endtask

    initial begin
        $dumpfile("sa_tb.vcd"); $dumpvars(0, sa_tb);
        rst_n=1'b0; start=1'b0; s_axis_a_tvalid=1'b0; s_axis_b_tvalid=1'b0;
        m_axis_c_tready=1'b0; rng=32'hCAFEBABE; pass_cnt=0; fail_cnt=0;
        repeat(4) @(negedge clk); rst_n=1'b1;
        repeat(2) @(negedge clk);

        $display("=== 8x8 Systolic Array Testbench ===");

        $display("\n[TC1] 8x8 x 8x8  identity");
        for (ii=0; ii<8; ii=ii+1) for (jj=0; jj<8; jj=jj+1) begin
            mat_A[ii][jj] = (ii==jj) ? 8'sd1 : 8'sd0;
            mat_B[ii][jj] = (ii==jj) ? 8'sd1 : 8'sd0;
        end
        sw_matmul(8,8,8); run_test("TC1 identity 8x8", 8, 8, 8);

        $display("\n[TC2] 8x8 x 8x8  random");
        fill_random(8,8,8); sw_matmul(8,8,8);
        run_test("TC2 random 8x8", 8, 8, 8);

        $display("\n[TC3] 16x8 x 8x16  (2x2 tiles)");
        fill_random(16,8,16); sw_matmul(16,8,16);
        run_test("TC3 16x8x16 tiled", 16, 8, 16);

        $display("\n[TC4] 8x16 x 16x8  (K=16)");
        fill_random(8,16,8); sw_matmul(8,16,8);
        run_test("TC4 8x16x8 K=16", 8, 16, 8);

        $display("\n[TC5] 24x16 x 16x24  (9 tiles)");
        fill_random(24,16,24); sw_matmul(24,16,24);
        run_test("TC5 24x16x24 stress", 24, 16, 24);

        $display("\n=== Results: %0d/%0d passed ===", pass_cnt, pass_cnt+fail_cnt);
        if (fail_cnt==0) $display("ALL PASS"); else $display("FAILURES: %0d", fail_cnt);
        #100; $finish;
    end

    initial begin #20_000_000; $display("TIMEOUT"); $finish; end

endmodule
