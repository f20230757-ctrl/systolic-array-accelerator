// afifo.v — Asynchronous FIFO with Gray-Code Pointers
//
// DEPTH must be a power of 2. ADDR_W = log2(DEPTH).
// Full/empty derived from ADDR_W+1 bit gray-code pointers
// synchronized across domains via 2-FF chains.

module afifo #(
    parameter WIDTH  = 8,
    parameter DEPTH  = 16,
    parameter ADDR_W = 4
) (
    input  wire             wr_clk, wr_rst_n,
    input  wire             wr_en,
    input  wire [WIDTH-1:0] wr_data,
    output wire             full,

    input  wire             rd_clk, rd_rst_n,
    input  wire             rd_en,
    output wire [WIDTH-1:0] rd_data,
    output wire             empty
);

    reg [WIDTH-1:0] mem [0:DEPTH-1];

    // Pointers: ADDR_W+1 bits (MSB = wrap bit)
    reg [ADDR_W:0] wr_bin, wr_gray;
    reg [ADDR_W:0] rd_bin, rd_gray;

    // 2-FF synchronizers
    reg [ADDR_W:0] wr_gray_s1, wr_gray_sync;   // wr_gray → rd domain
    reg [ADDR_W:0] rd_gray_s1, rd_gray_sync;   // rd_gray → wr domain

    // Write logic
    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin wr_bin <= 0; wr_gray <= 0; end
        else if (wr_en && !full) begin
            wr_bin  <= wr_bin + 1'b1;
            wr_gray <= (wr_bin + 1'b1) ^ ((wr_bin + 1'b1) >> 1);
        end
    end

    always @(posedge wr_clk) begin
        if (wr_en && !full) mem[wr_bin[ADDR_W-1:0]] <= wr_data;
    end

    // Read logic
    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin rd_bin <= 0; rd_gray <= 0; end
        else if (rd_en && !empty) begin
            rd_bin  <= rd_bin + 1'b1;
            rd_gray <= (rd_bin + 1'b1) ^ ((rd_bin + 1'b1) >> 1);
        end
    end

    assign rd_data = mem[rd_bin[ADDR_W-1:0]];  // show-ahead (combinational)

    // Sync wr_gray → rd domain
    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin wr_gray_s1 <= 0; wr_gray_sync <= 0; end
        else begin wr_gray_s1 <= wr_gray; wr_gray_sync <= wr_gray_s1; end
    end

    // Sync rd_gray → wr domain
    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin rd_gray_s1 <= 0; rd_gray_sync <= 0; end
        else begin rd_gray_s1 <= rd_gray; rd_gray_sync <= rd_gray_s1; end
    end

    // Full: top two gray bits differ, rest equal
    assign full  = (wr_gray == {~rd_gray_sync[ADDR_W:ADDR_W-1],
                                  rd_gray_sync[ADDR_W-2:0]});
    // Empty: gray pointers match
    assign empty = (rd_gray == wr_gray_sync);

endmodule
