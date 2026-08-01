// sa_system.v — Clock-Domain-Crossing Wrapper for the 8×8 Systolic Array
//
// Bridges clk_sys (DMA/CPU) and clk_sa (systolic array) via three async FIFOs:
//   FIFO A / B : clk_sys write, clk_sa read  (INT8 input tiles)
//   FIFO C     : clk_sa  write, clk_sys read (INT32 output tile, 33-bit with tlast)
//
// start/done use toggle synchronizers for safe single-cycle pulse crossing.
// cfg_M/K/N are latched in clk_sa on start_sa (stable well before start).

module sa_system #(
    parameter MAX_DIM       = 256,
    parameter DIM_W         = 9,
    parameter FIFO_AB_DEPTH = 2048,
    parameter FIFO_AB_AW    = 11,
    parameter FIFO_C_DEPTH  = 64,
    parameter FIFO_C_AW     = 6
) (
    input  wire clk_sys, clk_sa, rst_n,

    input  wire [DIM_W-1:0] cfg_M, cfg_K, cfg_N,
    input  wire             start,
    output wire             done,

    input  wire [7:0] s_axis_a_tdata,
    input  wire       s_axis_a_tvalid,
    output wire       s_axis_a_tready,

    input  wire [7:0] s_axis_b_tdata,
    input  wire       s_axis_b_tvalid,
    output wire       s_axis_b_tready,

    output wire [31:0] m_axis_c_tdata,
    output wire        m_axis_c_tvalid,
    output wire        m_axis_c_tlast,
    input  wire        m_axis_c_tready
);

    // -------------------------------------------------------------------------
    // start CDC: clk_sys → clk_sa (toggle synchronizer)
    // -------------------------------------------------------------------------
    reg start_toggle_sys;
    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) start_toggle_sys <= 1'b0;
        else if (start) start_toggle_sys <= ~start_toggle_sys;
    end

    reg start_tog_s1, start_tog_sa, start_tog_sa_d;
    always @(posedge clk_sa or negedge rst_n) begin
        if (!rst_n) begin start_tog_s1 <= 0; start_tog_sa <= 0; start_tog_sa_d <= 0; end
        else begin
            start_tog_s1  <= start_toggle_sys;
            start_tog_sa  <= start_tog_s1;
            start_tog_sa_d <= start_tog_sa;
        end
    end
    wire start_sa = start_tog_sa ^ start_tog_sa_d;

    // -------------------------------------------------------------------------
    // cfg CDC: latch in clk_sa on start_sa
    // -------------------------------------------------------------------------
    reg [DIM_W-1:0] cfg_M_sa, cfg_K_sa, cfg_N_sa;
    always @(posedge clk_sa) begin
        if (start_sa) begin cfg_M_sa <= cfg_M; cfg_K_sa <= cfg_K; cfg_N_sa <= cfg_N; end
    end

    // -------------------------------------------------------------------------
    // done CDC: clk_sa → clk_sys (toggle synchronizer)
    // -------------------------------------------------------------------------
    wire done_sa;
    reg done_toggle_sa;
    always @(posedge clk_sa or negedge rst_n) begin
        if (!rst_n) done_toggle_sa <= 1'b0;
        else if (done_sa) done_toggle_sa <= ~done_toggle_sa;
    end

    reg done_tog_s1, done_tog_sys, done_tog_sys_d;
    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin done_tog_s1 <= 0; done_tog_sys <= 0; done_tog_sys_d <= 0; end
        else begin
            done_tog_s1    <= done_toggle_sa;
            done_tog_sys   <= done_tog_s1;
            done_tog_sys_d <= done_tog_sys;
        end
    end
    assign done = done_tog_sys ^ done_tog_sys_d;

    // -------------------------------------------------------------------------
    // FIFO A: clk_sys → clk_sa, 8-bit
    // -------------------------------------------------------------------------
    wire fifo_a_full, fifo_a_empty;
    wire [7:0] fifo_a_rdata;
    wire sa_a_tvalid, sa_a_tready;

    assign s_axis_a_tready = !fifo_a_full;
    assign sa_a_tvalid     = !fifo_a_empty;

    afifo #(.WIDTH(8), .DEPTH(FIFO_AB_DEPTH), .ADDR_W(FIFO_AB_AW)) u_fifo_a (
        .wr_clk(clk_sys), .wr_rst_n(rst_n),
        .wr_en(s_axis_a_tvalid && !fifo_a_full), .wr_data(s_axis_a_tdata), .full(fifo_a_full),
        .rd_clk(clk_sa), .rd_rst_n(rst_n),
        .rd_en(sa_a_tvalid && sa_a_tready), .rd_data(fifo_a_rdata), .empty(fifo_a_empty)
    );

    // -------------------------------------------------------------------------
    // FIFO B: clk_sys → clk_sa, 8-bit
    // -------------------------------------------------------------------------
    wire fifo_b_full, fifo_b_empty;
    wire [7:0] fifo_b_rdata;
    wire sa_b_tvalid, sa_b_tready;

    assign s_axis_b_tready = !fifo_b_full;
    assign sa_b_tvalid     = !fifo_b_empty;

    afifo #(.WIDTH(8), .DEPTH(FIFO_AB_DEPTH), .ADDR_W(FIFO_AB_AW)) u_fifo_b (
        .wr_clk(clk_sys), .wr_rst_n(rst_n),
        .wr_en(s_axis_b_tvalid && !fifo_b_full), .wr_data(s_axis_b_tdata), .full(fifo_b_full),
        .rd_clk(clk_sa), .rd_rst_n(rst_n),
        .rd_en(sa_b_tvalid && sa_b_tready), .rd_data(fifo_b_rdata), .empty(fifo_b_empty)
    );

    // -------------------------------------------------------------------------
    // FIFO C: clk_sa → clk_sys, 33-bit (data[31:0] + tlast[32])
    // -------------------------------------------------------------------------
    wire        fifo_c_full, fifo_c_empty;
    wire [32:0] fifo_c_rdata;
    wire        sa_c_tvalid, sa_c_tready;
    wire [31:0] sa_c_tdata;
    wire        sa_c_tlast;

    assign sa_c_tready     = !fifo_c_full;
    assign m_axis_c_tvalid = !fifo_c_empty;
    assign m_axis_c_tdata  = fifo_c_rdata[31:0];
    assign m_axis_c_tlast  = fifo_c_rdata[32];

    afifo #(.WIDTH(33), .DEPTH(FIFO_C_DEPTH), .ADDR_W(FIFO_C_AW)) u_fifo_c (
        .wr_clk(clk_sa), .wr_rst_n(rst_n),
        .wr_en(sa_c_tvalid && !fifo_c_full), .wr_data({sa_c_tlast, sa_c_tdata}), .full(fifo_c_full),
        .rd_clk(clk_sys), .rd_rst_n(rst_n),
        .rd_en(!fifo_c_empty && m_axis_c_tready), .rd_data(fifo_c_rdata), .empty(fifo_c_empty)
    );

    // -------------------------------------------------------------------------
    // sa_top (entirely in clk_sa domain)
    // -------------------------------------------------------------------------
    sa_top #(.MAX_DIM(MAX_DIM), .DIM_W(DIM_W)) u_sa_top (
        .clk(clk_sa), .rst_n(rst_n),
        .cfg_M(cfg_M_sa), .cfg_K(cfg_K_sa), .cfg_N(cfg_N_sa),
        .start(start_sa), .done(done_sa),
        .s_axis_a_tdata(fifo_a_rdata), .s_axis_a_tvalid(sa_a_tvalid), .s_axis_a_tready(sa_a_tready),
        .s_axis_b_tdata(fifo_b_rdata), .s_axis_b_tvalid(sa_b_tvalid), .s_axis_b_tready(sa_b_tready),
        .m_axis_c_tdata(sa_c_tdata), .m_axis_c_tvalid(sa_c_tvalid),
        .m_axis_c_tlast(sa_c_tlast), .m_axis_c_tready(sa_c_tready)
    );

endmodule
