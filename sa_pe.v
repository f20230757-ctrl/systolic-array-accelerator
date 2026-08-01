// sa_pe.v — Output-Stationary Processing Element
// C[i][j] = sum_k A[i][k] * B[k][j]
// A passes right, B passes down, acc stays fixed per tile.

module sa_pe (
    input  wire        clk, rst_n,
    input  wire        clear, valid_in,
    input  wire signed [7:0]  a_in, b_in,
    output reg  signed [7:0]  a_out, b_out,
    output reg                valid_out,
    output reg  signed [31:0] acc
);

    always @(posedge clk) begin
        if (!rst_n) begin
            a_out <= 8'sd0; b_out <= 8'sd0;
            valid_out <= 1'b0; acc <= 32'sd0;
        end else begin
            if (clear)
                acc <= 32'sd0;
            else if (valid_in)
                acc <= acc + (a_in * b_in);
            a_out     <= a_in;
            b_out     <= b_in;
            valid_out <= valid_in;
        end
    end

endmodule
