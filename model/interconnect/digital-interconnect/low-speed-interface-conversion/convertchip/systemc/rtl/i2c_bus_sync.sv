// 将异步 SDA/SCL 转为 clk_i 域电平和单周期事件，不执行命令解析。
// 两级同步用于降低亚稳态传播风险。边界事件多等一拍确认 SCL，
// 避免两条输入路径的采样偏差制造 START/STOP；这不是完整的毛刺滤波器。
module i2c_bus_sync (
    input wire clk_i,
    input wire rst_ni,
    input wire scl_i,
    input wire sda_i,
    output wire scl_o,
    output wire sda_o,
    output wire scl_rise_o,
    output wire scl_fall_o,
    output wire start_o,
    output wire stop_o,
    output wire ready_o
);
    (* ASYNC_REG = "TRUE" *) reg [1:0] scl_sync;
    (* ASYNC_REG = "TRUE" *) reg [1:0] sda_sync;
    reg scl_previous;
    reg sda_previous;
    reg start_pending;
    reg stop_pending;
    // 先填满两级同步链和一级历史寄存器，防止初值变化被误识别为总线事件。
    reg [2:0] history_valid;

    assign ready_o = history_valid[2];
    assign scl_o = scl_sync[1];
    assign sda_o = sda_sync[1];
    assign scl_rise_o = ready_o && scl_sync[1] && !scl_previous;
    assign scl_fall_o = ready_o && !scl_sync[1] && scl_previous;
    // Independent synchronizers can observe simultaneous SCL/SDA edges one
    // cycle apart. Confirm SCL for one further sample before publishing a
    // boundary; genuine START/STOP holds SCL high for much longer than this.
    assign start_o = start_pending && scl_sync[1];
    assign stop_o = stop_pending && scl_sync[1];

    always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            scl_sync <= 2'b11;
            sda_sync <= 2'b11;
            scl_previous <= 1'b1;
            sda_previous <= 1'b1;
            start_pending <= 1'b0;
            stop_pending <= 1'b0;
            history_valid <= 3'b000;
        end else begin
            scl_sync <= {scl_sync[0], scl_i};
            sda_sync <= {sda_sync[0], sda_i};
            scl_previous <= scl_sync[1];
            sda_previous <= sda_sync[1];
            start_pending <= ready_o && scl_sync[1] && scl_previous &&
                             sda_previous && !sda_sync[1];
            stop_pending <= ready_o && scl_sync[1] && scl_previous &&
                            !sda_previous && sda_sync[1];
            history_valid <= {history_valid[1:0], 1'b1};
        end
    end
endmodule
