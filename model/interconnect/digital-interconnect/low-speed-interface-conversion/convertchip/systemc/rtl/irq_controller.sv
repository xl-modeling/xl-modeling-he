// 保存完成状态而非输出单拍脉冲；irq_oe_o=1 请求 wrapper 拉低 IRQ。
// 优先级：异步复位 > 完成置位 > 普通清除，避免同时清除时丢失新完成事件。
module irq_controller (
    input wire clk_i,
    input wire rst_ni,
    input wire set_i,
    input wire clear_i,
    output reg irq_oe_o
);
    always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni)
            irq_oe_o <= 1'b0;
        else if (set_i)
            irq_oe_o <= 1'b1;
        else if (clear_i)
            irq_oe_o <= 1'b0;
    end
endmodule
