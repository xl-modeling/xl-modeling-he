// 管理已提交命令、结果有效性和唯一 RAM 端口，不产生 I²C/SPI 位级波形。
// 接收/回读均可发生在 IDLE；busy 只覆盖 STOP 后的验证和执行阶段。
module transaction_manager #(
    parameter integer BUFFER_DEPTH = 1024,
    parameter integer ADDR_WIDTH = $clog2(BUFFER_DEPTH),
    parameter integer LEN_WIDTH = ADDR_WIDTH + 1
) (
    input wire clk_i,
    input wire rst_ni,
    input wire address_match_i,
    input wire frontend_fault_i,
    input wire invalidate_result_i,
    input wire submit_i,
    input wire submit_valid_i,
    input wire [7:0] function_i,
    input wire [7:0] config_i,
    input wire [LEN_WIDTH-1:0] length_i,
    input wire packet_write_i,
    input wire [ADDR_WIDTH-1:0] packet_addr_i,
    input wire [7:0] packet_data_i,
    input wire read_request_i,
    input wire [LEN_WIDTH-1:0] read_index_i,
    input wire read_end_i,
    output reg read_valid_o,
    output wire [7:0] read_data_o,
    output wire busy_o,
    output reg result_valid_o,
    output reg [LEN_WIDTH-1:0] result_length_o,
    output reg [7:0] spi_config_o,
    output wire spi_enable_o,
    output wire abort_o, // 取消 SPI、I2C 前端及未提交的 packet。
    output wire spi_start_o,
    output wire [2:0] spi_cs_mask_o,
    output wire [LEN_WIDTH-1:0] spi_length_o,
    input wire spi_ready_i,
    input wire spi_done_i,
    input wire spi_fault_i,
    input wire spi_ram_en_i,
    input wire spi_ram_we_i,
    input wire [ADDR_WIDTH-1:0] spi_ram_addr_i,
    input wire [7:0] spi_ram_wdata_i,
    output reg spi_ram_valid_o,
    output wire [7:0] spi_ram_rdata_o,
    output wire irq_set_o,
    output wire irq_clear_o,
    output reg ram_en_o,
    output reg ram_we_o,
    output reg [ADDR_WIDTH-1:0] ram_addr_o,
    output reg [7:0] ram_wdata_o,
    input wire [7:0] ram_rdata_i
);
    // 路径：IDLE -> VALIDATE -> 本地操作或 SPI_START/SPI_WAIT -> IDLE。
    // CONFIG_WAIT 给 engine 一拍应用新 CPOL；LOCAL_INFO 独占 RAM 写版本信息。
    localparam [2:0] IDLE = 3'd0, VALIDATE = 3'd1, CONFIG_WAIT = 3'd2,
        LOCAL_INFO = 3'd3, SPI_START = 3'd4, SPI_WAIT = 3'd5;
    reg [2:0] state;
    reg [2:0] state_next;
    reg submitted_valid;
    reg [7:0] submitted_function;
    reg [7:0] submitted_config;
    reg [LEN_WIDTH-1:0] submitted_length;
    reg idle_mode; // F2 的功能性省电标志，区别于事务状态机的 IDLE 状态。
    reg [3:0] info_index;
    reg read_zero;

    wire legal_state = state <= SPI_WAIT;
    wire fault = frontend_fault_i || spi_fault_i || !legal_state;
    // 前端保证读写事务互斥；这里再禁止提交周期和 packet 写入周期分配给读。
    wire read_grant = state == IDLE && !fault && result_valid_o &&
                      read_request_i && !packet_write_i && !submit_i;
    wire spi_grant = state == SPI_WAIT && !fault && spi_ram_en_i;

    assign busy_o = state != IDLE;
    assign spi_enable_o = !idle_mode;
    assign abort_o = fault;
    // ready 还包含前次 SPI 的 CS 高电平间隔约束，不能仅由 busy 清零判断可启动。
    assign spi_start_o = state == SPI_START && spi_ready_i && !fault;
    assign spi_cs_mask_o = submitted_function[2:0];
    assign spi_length_o = submitted_length;
    // 越界读仍产生有效应答，但用零替代 RAM 数据，避免暴露旧内容。
    assign read_data_o = read_zero ? 8'h00 : ram_rdata_i;
    assign spi_ram_rdata_o = ram_rdata_i;
    // engine 的 done 保证 RX 写回和 CS 释放已完成；FE 等本地操作不产生新 IRQ。
    assign irq_set_o = state == SPI_WAIT && spi_done_i && !fault;
    assign irq_clear_o = read_end_i ||
        (state == VALIDATE && submitted_valid && submitted_function == 8'hf1 && !fault);

    function [7:0] info_byte;
        input [3:0] index;
        begin
            case (index)
                0: info_byte = "I";
                1: info_byte = "2";
                2: info_byte = "C";
                3: info_byte = "S";
                4: info_byte = "P";
                5: info_byte = "I";
                6: info_byte = "B";
                7: info_byte = " ";
                8: info_byte = "1";
                9: info_byte = ".";
                10: info_byte = "0";
                11: info_byte = ".";
                12: info_byte = "0";
                default: info_byte = 8'h00;
            endcase
        end
    endfunction

    // This is the only RAM arbiter. A read response is tagged at the
    // sampling edge; consumers see registered RAM data on the next edge.
    always @* begin
        ram_en_o = 0;
        ram_we_o = 0;
        ram_addr_o = 0;
        ram_wdata_o = 0;
        if (rst_ni && !fault) begin
            // 各执行阶段互斥；IDLE 下才可能接收 payload 或读回结果。
            if (state == LOCAL_INFO) begin
                ram_en_o = 1;
                ram_we_o = 1;
                ram_addr_o = {{(ADDR_WIDTH-4){1'b0}}, info_index};
                ram_wdata_o = info_byte(info_index);
            end else if (spi_grant) begin
                ram_en_o = 1;
                ram_we_o = spi_ram_we_i;
                ram_addr_o = spi_ram_addr_i;
                ram_wdata_o = spi_ram_wdata_i;
            end else if (state == IDLE && packet_write_i && !submit_i) begin
                ram_en_o = 1;
                ram_we_o = 1;
                ram_addr_o = packet_addr_i;
                ram_wdata_o = packet_data_i;
            end else if (read_grant && read_index_i < result_length_o) begin
                ram_en_o = 1;
                ram_addr_o = read_index_i[ADDR_WIDTH-1:0];
            end
        end
    end

    // 1. 状态寄存器。
    always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni)
            state <= IDLE;
        else
            state <= state_next;
    end

    // 2. 状态转移；fault 取消完整事务，优先于同拍提交/完成。
    always @* begin
        state_next = state;
        if (fault) begin
            state_next = IDLE;
        end else begin
            case (state)
                IDLE: if (submit_i) state_next = VALIDATE;
                VALIDATE: begin
                    if (!submitted_valid) state_next = IDLE;
                    else if (submitted_function >= 8'h01 && submitted_function <= 8'h07)
                        state_next = SPI_START;
                    else begin
                        case (submitted_function)
                            8'hf0: state_next = CONFIG_WAIT;
                            8'hfe: state_next = LOCAL_INFO;
                            default: state_next = IDLE;
                        endcase
                    end
                end
                CONFIG_WAIT: state_next = IDLE;
                LOCAL_INFO: if (info_index == 15) state_next = IDLE;
                SPI_START: if (spi_ready_i) state_next = SPI_WAIT;
                SPI_WAIT: if (spi_done_i) state_next = IDLE;
                default: state_next = IDLE;
            endcase
        end
    end

    // 3. 命令快照、配置、结果发布和读响应标签；RAM 仲裁在上方单独定义。
    always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            submitted_valid <= 0;
            submitted_function <= 0;
            submitted_config <= 0;
            submitted_length <= 0;
            idle_mode <= 0;
            info_index <= 0;
            result_valid_o <= 0;
            result_length_o <= 0;
            spi_config_o <= 0;
            read_valid_o <= 0;
            read_zero <= 1;
            spi_ram_valid_o <= 0;
        end else begin
            // RAM 与归属标志在同一沿寄存，消费者下一沿用 valid 采样返回数据。
            read_valid_o <= read_grant;
            read_zero <= read_index_i >= result_length_o;
            spi_ram_valid_o <= spi_grant && !spi_ram_we_i;
            // 地址匹配事件早于地址应答结束，唤醒不会要求 controller 重试寻址。
            if (address_match_i)
                idle_mode <= 0;
            if (invalidate_result_i) begin
                result_valid_o <= 0;
                result_length_o <= 0;
            end
            // 内部故障可能已部分修改 buffer，统一停止执行并使结果无效。
            if (fault) begin
                submitted_valid <= 0;
                result_valid_o <= 0;
                result_length_o <= 0;
                idle_mode <= 0;
                read_valid_o <= 0;
                spi_ram_valid_o <= 0;
            end else begin
                case (state)
                    IDLE: begin
                        // 保存 STOP 时的快照，接收器清空 staging 不影响已提交命令。
                        if (submit_i) begin
                            submitted_valid <= submit_valid_i;
                            submitted_function <= function_i;
                            submitted_config <= config_i;
                            submitted_length <= length_i;
                        end
                    end
                    VALIDATE: begin
                        if (submitted_valid) begin
                            case (submitted_function)
                                8'hf0: begin
                                    // Reserved bits are ignored, not latched.
                                    spi_config_o <= submitted_config & 8'h2f;
                                end
                                8'hf1: begin end
                                8'hf2: begin
                                    idle_mode <= 1;
                                end
                                8'hfe: begin
                                    // 先使旧结果不可读，再进入独占 RAM 的 16 拍写入阶段。
                                    result_valid_o <= 0;
                                    result_length_o <= 0;
                                    info_index <= 0;
                                end
                                default: begin end
                            endcase
                        end
                    end
                    CONFIG_WAIT: begin end
                    LOCAL_INFO: begin
                        if (info_index == 15) begin
                            // 本沿 RAM 写入最后的补零字节；之后即可公开全部 16 bytes。
                            result_valid_o <= 1;
                            result_length_o <= LEN_WIDTH'(16);
                        end else begin
                            info_index <= info_index + 1'b1;
                        end
                    end
                    SPI_START: begin end // start/ready 握手为上方组合输出。
                    SPI_WAIT: begin
                        if (spi_done_i) begin
                            result_valid_o <= 1;
                            result_length_o <= submitted_length;
                        end
                    end
                    default: begin
                        result_valid_o <= 0;
                        result_length_o <= 0;
                        idle_mode <= 0;
                    end
                endcase
            end
        end
    end
endmodule
