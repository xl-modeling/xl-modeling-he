// 接收未提交的 write 帧：首字节为 Function ID，后续为 payload。
// SPI payload 可以提前写入 RAM，但只有合法 STOP 才允许 manager 执行命令。
module packet_receiver #(
    parameter integer BUFFER_DEPTH = 1024,
    parameter integer ADDR_WIDTH = $clog2(BUFFER_DEPTH),
    parameter integer LEN_WIDTH = ADDR_WIDTH + 1
) (
    input wire clk_i,
    input wire rst_ni,
    input wire abort_i, // 内部异常优先于字节接受和 STOP 提交。
    input wire write_begin_i,
    // STOP 可同时产生 end 和 abort（截断帧）；repeated START 只产生 abort。
    input wire write_end_i,
    input wire write_abort_i,
    input wire [7:0] byte_i,
    input wire byte_valid_i,
    input wire byte_acked_i,
    output wire byte_ack_o,
    output wire ram_write_o,
    output wire [ADDR_WIDTH-1:0] ram_addr_o,
    output wire [7:0] ram_data_o,
    output wire invalidate_result_o,
    output wire submit_o,
    output wire submit_valid_o,
    output wire [7:0] function_o,
    output wire [7:0] config_o,
    output wire [LEN_WIDTH-1:0] length_o
);
    localparam [LEN_WIDTH-1:0] CAPACITY = LEN_WIDTH'(BUFFER_DEPTH);
    reg receiving;
    reg have_function;
    // 一旦出现 NACK 即保持到帧结束，禁止超长帧因长度计数未增长而再次合法。
    reg frame_invalid;
    reg [7:0] function_reg;
    reg [7:0] staging; // 本地配置命令不占用 RAM，失败时不会破坏旧 SPI 结果。
    reg [LEN_WIDTH-1:0] length_reg;

    wire offered_spi = byte_i >= 8'h01 && byte_i <= 8'h07;
    wire supported = offered_spi || byte_i == 8'hf0 || byte_i == 8'hf1 ||
                     byte_i == 8'hf2 || byte_i == 8'hfe;
    wire spi_command = function_reg >= 8'h01 && function_reg <= 8'h07;
    wire accept_byte = !abort_i && receiving && byte_valid_i && byte_acked_i && !frame_invalid;

    // 这里只给出 ACK 意图；byte_valid_i/byte_acked_i 表示第九个时钟已采样。
    // 因此接收第八个数据位本身不会增加长度或写入 RAM。
    assign byte_ack_o = !abort_i && receiving && !frame_invalid &&
        (!have_function ? supported :
         spi_command ? length_reg < CAPACITY :
         function_reg == 8'hf0 && length_reg == 0);
    assign ram_write_o = accept_byte && have_function && spi_command;
    assign ram_addr_o = length_reg[ADDR_WIDTH-1:0];
    assign ram_data_o = byte_i;
    // 单 buffer 没有回滚：接受 SPI ID 后即使后续空帧、溢出或中止，旧结果也无效。
    assign invalidate_result_o = accept_byte && !have_function && offered_spi;
    // submit 表示有待验证的命令，不等于验证通过；无 Function ID 的 probe 不提交。
    // manager 在采样提交的同一沿锁存这些组合输出，随后本模块才清空帧状态。
    assign submit_o = !abort_i && receiving && have_function && write_end_i;
    assign submit_valid_o = !frame_invalid && !write_abort_i &&
        (spi_command ? length_reg != 0 && length_reg <= CAPACITY :
         function_reg == 8'hf0 ? length_reg == 1 : length_reg == 0);
    assign function_o = function_reg;
    assign config_o = staging;
    assign length_o = length_reg;

    reg receiving_next;
    reg have_function_next;
    reg frame_invalid_next;
    reg [7:0] function_reg_next;
    reg [7:0] staging_next;
    reg [LEN_WIDTH-1:0] length_reg_next;

    // 接收状态/计数/staging 的组合 next 值。abort 优先，正常帧结束保留原提交时序。
    always @* begin
        receiving_next = receiving;
        have_function_next = have_function;
        frame_invalid_next = frame_invalid;
        function_reg_next = function_reg;
        staging_next = staging;
        length_reg_next = length_reg;
        if (abort_i) begin
            receiving_next = 1'b0;
            have_function_next = 1'b0;
            frame_invalid_next = 1'b0;
            function_reg_next = 0;
            staging_next = 0;
            length_reg_next = 0;
        end else if (write_begin_i) begin
            receiving_next = 1'b1;
            have_function_next = 1'b0;
            frame_invalid_next = 1'b0;
            function_reg_next = 0;
            staging_next = 0;
            length_reg_next = 0;
        end else if (write_end_i || write_abort_i) begin
            receiving_next = 1'b0;
            have_function_next = 1'b0;
            frame_invalid_next = 1'b0;
            staging_next = 0;
            length_reg_next = 0;
        end else if (receiving && byte_valid_i) begin
            if (!byte_acked_i) begin
                frame_invalid_next = 1'b1;
            end else if (!frame_invalid) begin
                if (!have_function) begin
                    function_reg_next = byte_i;
                    have_function_next = 1'b1;
                end else begin
                    length_reg_next = length_reg + 1'b1;
                    if (function_reg == 8'hf0)
                        staging_next = byte_i;
                end
            end
        end
    end

    // 寄存器只负责复位和装载，所有接受/丢弃决策位于上方。
    always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            receiving <= 1'b0;
            have_function <= 1'b0;
            frame_invalid <= 1'b0;
            function_reg <= 0;
            staging <= 0;
            length_reg <= 0;
        end else begin
            receiving <= receiving_next;
            have_function <= have_function_next;
            frame_invalid <= frame_invalid_next;
            function_reg <= function_reg_next;
            staging <= staging_next;
            length_reg <= length_reg_next;
        end
    end
endmodule
