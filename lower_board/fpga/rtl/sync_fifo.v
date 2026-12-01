// Single-clock show-ahead FIFO. rd_data is valid whenever count != 0.
// Writes while full are dropped and raise `overflow` for one cycle.
// On the FPGA, synthesis maps `mem` onto EMB 9Kb blocks.
module sync_fifo #(
    parameter integer WIDTH = 80,
    parameter integer ADDR_BITS = 10
) (
    input  wire              clk,
    input  wire              rst,
    input  wire              clear,
    input  wire              wr_en,
    input  wire [WIDTH-1:0]  wr_data,
    input  wire              rd_en,
    output wire [WIDTH-1:0]  rd_data,
    output reg  [ADDR_BITS:0] count,
    output reg               overflow
);
    localparam integer DEPTH = 1 << ADDR_BITS;

    reg [WIDTH-1:0] mem [0:DEPTH-1];
    reg [ADDR_BITS-1:0] wr_ptr;
    reg [ADDR_BITS-1:0] rd_ptr;

    wire full  = (count == DEPTH);
    wire empty = (count == 0);
    wire do_wr = wr_en && !full;
    wire do_rd = rd_en && !empty;

    assign rd_data = mem[rd_ptr];

    always @(posedge clk) begin
        if (do_wr) begin
            mem[wr_ptr] <= wr_data;
        end
    end

    always @(posedge clk) begin
        if (rst || clear) begin
            wr_ptr   <= 0;
            rd_ptr   <= 0;
            count    <= 0;
            overflow <= 1'b0;
        end else begin
            overflow <= wr_en && full;
            if (do_wr) wr_ptr <= wr_ptr + 1'b1;
            if (do_rd) rd_ptr <= rd_ptr + 1'b1;
            case ({do_wr, do_rd})
            2'b10:   count <= count + 1'b1;
            2'b01:   count <= count - 1'b1;
            default: count <= count;
            endcase
        end
    end
endmodule
