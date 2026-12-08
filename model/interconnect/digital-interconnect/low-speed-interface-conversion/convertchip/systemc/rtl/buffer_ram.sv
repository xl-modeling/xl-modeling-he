// Single-port storage: registered read, no reset of memory or read data.
// 同一时钟沿只能读或写；读结果在该沿后更新，使用方在下一沿采样。
// 写入或 en_i=0 时保持 rdata_o；未初始化内容由上层 result_valid 屏蔽。
module buffer_ram #(
    parameter integer BUFFER_DEPTH = 1024,
    parameter integer ADDR_WIDTH = $clog2(BUFFER_DEPTH)
) (
    input wire clk_i,
    input wire en_i,
    input wire we_i,
    input wire [ADDR_WIDTH-1:0] addr_i,
    input wire [7:0] wdata_i,
    output reg [7:0] rdata_o
);
    reg [7:0] mem [0:BUFFER_DEPTH-1];
    always @(posedge clk_i) begin
        if (en_i) begin
            if (we_i)
                mem[addr_i] <= wdata_i;
            else
                rdata_o <= mem[addr_i];
        end
    end
endmodule
