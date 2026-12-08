// 功能核：把总线协议、命令解析、事务管理和位级 SPI 控制分开。
// 所有子模块使用同一 clk_i；开漏引脚在本层只表达为固定数据 0 和 OE。
module i2c_spi_bridge_top #(
    parameter integer SYS_CLK_HZ = 30_000_000,
    parameter integer BUFFER_DEPTH = 1024,
    parameter integer NUM_CS = 3
) (
    input wire clk_i,
    input wire rst_ni,
    input wire [2:0] addr_i,
    input wire scl_i,
    input wire sda_i,
    output wire sda_o,
    output wire sda_oe_o,
    output wire spi_sck_o,
    output wire spi_mosi_o,
    input wire spi_miso_i,
    output wire [2:0] spi_csb_o,
    output wire irq_oe_o
);
    localparam integer ADDR_WIDTH = $clog2(BUFFER_DEPTH);
    // 地址只需表示 0..DEPTH-1，长度还必须能表示恰好 DEPTH 个字节。
    localparam integer LEN_WIDTH = ADDR_WIDTH + 1;
    // Unsupported product configurations deliberately fail elaboration.
    generate
        if (SYS_CLK_HZ != 30_000_000 || NUM_CS != 3 || BUFFER_DEPTH < 16 ||
            BUFFER_DEPTH > 1024 || (BUFFER_DEPTH & (BUFFER_DEPTH-1)) != 0) begin : g_bad_config
            unsupported_bridge_parameter_configuration invalid_configuration();
        end
    endgenerate

    // 外部复位可立即拉低内部复位；释放必须连续经过两个 clk_i 上升沿。
    // 子模块统一接 reset_n，避免各模块在不同周期退出复位。
    (* ASYNC_REG = "TRUE" *) reg reset_meta;
    (* ASYNC_REG = "TRUE" *) reg reset_n;
    reg [2:0] address_latched;
    reg address_valid;
    always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            reset_meta <= 0;
            reset_n <= 0;
        end else begin
            reset_meta <= 1;
            reset_n <= reset_meta;
        end
    end
    // 地址引脚是复位期间保持稳定的配置输入，只锁存一次，不随运行时变化。
    always @(posedge clk_i or negedge reset_n) begin
        if (!reset_n) begin
            address_latched <= 0;
            address_valid <= 0;
        end else if (!address_valid) begin
            address_latched <= addr_i;
            address_valid <= 1;
        end
    end

    // 前端输出的是字节/边界事件；只有 packet_receiver 解释 Function ID。
    wire unused_scl_sync, sda_sync, scl_rise, scl_fall, bus_start, bus_stop, bus_ready;
    wire address_match, write_begin, write_end, write_abort;
    wire [7:0] rx_byte;
    wire rx_valid, rx_acked, rx_ack;
    wire read_request, read_valid, read_end, frontend_fault;
    wire [LEN_WIDTH-1:0] read_index;
    wire [7:0] read_data;
    wire packet_write, invalidate_result, submit, submit_valid;
    wire [ADDR_WIDTH-1:0] packet_addr;
    wire [7:0] packet_data, packet_function, packet_config;
    wire [LEN_WIDTH-1:0] packet_length;
    // busy 控制能否接受新寻址，result_valid 额外控制能否 ACK read 地址。
    wire busy, result_valid;
    wire [LEN_WIDTH-1:0] unused_result_length;
    wire [7:0] spi_config;
    wire spi_enable, transaction_abort, spi_start, spi_ready, spi_done, spi_fault;
    wire [2:0] spi_mask;
    wire [LEN_WIDTH-1:0] spi_length;
    wire spi_ram_en, spi_ram_we, spi_ram_valid;
    wire [ADDR_WIDTH-1:0] spi_ram_addr;
    wire [7:0] spi_ram_wdata, spi_ram_rdata;
    wire irq_set, irq_clear;
    // RAM 控制线仅由 manager 驱动，其他模块通过各自的请求接口申请访问。
    wire ram_en, ram_we;
    wire [ADDR_WIDTH-1:0] ram_addr;
    wire [7:0] ram_wdata, ram_rdata;

    assign sda_o = 1'b0;
    i2c_bus_sync u_bus_sync (
        .clk_i(clk_i),
        .rst_ni(reset_n),
        .scl_i(scl_i),
        .sda_i(sda_i),
        .scl_o(unused_scl_sync),
        .sda_o(sda_sync),
        .scl_rise_o(scl_rise),
        .scl_fall_o(scl_fall),
        .start_o(bus_start),
        .stop_o(bus_stop),
        .ready_o(bus_ready)
    );
    // 地址锁存和同步历史都有效之后，才允许前端识别新的 START。
    i2c_target_frontend #(.BUFFER_DEPTH(BUFFER_DEPTH)) u_frontend (
        .clk_i(clk_i),
        .rst_ni(reset_n),
        .enable_i(address_valid && bus_ready),
        .abort_i(transaction_abort),
        .address_i({4'b0101, address_latched}),
        .scl_rise_i(scl_rise),
        .scl_fall_i(scl_fall),
        .sda_i(sda_sync),
        .start_i(bus_start),
        .stop_i(bus_stop),
        .busy_i(busy),
        .result_valid_i(result_valid),
        .sda_oe_o(sda_oe_o),
        .address_match_o(address_match),
        .write_begin_o(write_begin),
        .write_end_o(write_end),
        .write_abort_o(write_abort),
        .byte_o(rx_byte),
        .byte_valid_o(rx_valid),
        .byte_acked_o(rx_acked),
        .byte_ack_i(rx_ack),
        .read_request_o(read_request),
        .read_index_o(read_index),
        .read_valid_i(read_valid),
        .read_data_i(read_data),
        .read_end_o(read_end),
        .fault_o(frontend_fault)
    );
    packet_receiver #(.BUFFER_DEPTH(BUFFER_DEPTH)) u_packet (
        .clk_i(clk_i),
        .rst_ni(reset_n),
        .abort_i(transaction_abort),
        .write_begin_i(write_begin),
        .write_end_i(write_end),
        .write_abort_i(write_abort),
        .byte_i(rx_byte),
        .byte_valid_i(rx_valid),
        .byte_acked_i(rx_acked),
        .byte_ack_o(rx_ack),
        .ram_write_o(packet_write),
        .ram_addr_o(packet_addr),
        .ram_data_o(packet_data),
        .invalidate_result_o(invalidate_result),
        .submit_o(submit),
        .submit_valid_o(submit_valid),
        .function_o(packet_function),
        .config_o(packet_config),
        .length_o(packet_length)
    );
    transaction_manager #(.BUFFER_DEPTH(BUFFER_DEPTH)) u_manager (
        .clk_i(clk_i),
        .rst_ni(reset_n),
        .address_match_i(address_match),
        .frontend_fault_i(frontend_fault),
        .invalidate_result_i(invalidate_result),
        .submit_i(submit),
        .submit_valid_i(submit_valid),
        .function_i(packet_function),
        .config_i(packet_config),
        .length_i(packet_length),
        .packet_write_i(packet_write),
        .packet_addr_i(packet_addr),
        .packet_data_i(packet_data),
        .read_request_i(read_request),
        .read_index_i(read_index),
        .read_end_i(read_end),
        .read_valid_o(read_valid),
        .read_data_o(read_data),
        .busy_o(busy),
        .result_valid_o(result_valid),
        .result_length_o(unused_result_length),
        .spi_config_o(spi_config),
        .spi_enable_o(spi_enable),
        .abort_o(transaction_abort),
        .spi_start_o(spi_start),
        .spi_cs_mask_o(spi_mask),
        .spi_length_o(spi_length),
        .spi_ready_i(spi_ready),
        .spi_done_i(spi_done),
        .spi_fault_i(spi_fault),
        .spi_ram_en_i(spi_ram_en),
        .spi_ram_we_i(spi_ram_we),
        .spi_ram_addr_i(spi_ram_addr),
        .spi_ram_wdata_i(spi_ram_wdata),
        .spi_ram_valid_o(spi_ram_valid),
        .spi_ram_rdata_o(spi_ram_rdata),
        .irq_set_o(irq_set),
        .irq_clear_o(irq_clear),
        .ram_en_o(ram_en),
        .ram_we_o(ram_we),
        .ram_addr_o(ram_addr),
        .ram_wdata_o(ram_wdata),
        .ram_rdata_i(ram_rdata)
    );
    spi_host_engine #(.BUFFER_DEPTH(BUFFER_DEPTH)) u_spi (
        .clk_i(clk_i),
        .rst_ni(reset_n),
        .enable_i(spi_enable),
        .abort_i(transaction_abort),
        .start_i(spi_start),
        .config_i(spi_config),
        .cs_mask_i(spi_mask),
        .length_i(spi_length),
        .ready_o(spi_ready),
        .done_o(spi_done),
        .fault_o(spi_fault),
        .ram_en_o(spi_ram_en),
        .ram_we_o(spi_ram_we),
        .ram_addr_o(spi_ram_addr),
        .ram_wdata_o(spi_ram_wdata),
        .ram_valid_i(spi_ram_valid),
        .ram_rdata_i(spi_ram_rdata),
        .spi_miso_i(spi_miso_i),
        .spi_sck_o(spi_sck_o),
        .spi_mosi_o(spi_mosi_o),
        .spi_csb_o(spi_csb_o)
    );
    buffer_ram #(.BUFFER_DEPTH(BUFFER_DEPTH)) u_buffer (
        .clk_i(clk_i),
        .en_i(ram_en),
        .we_i(ram_we),
        .addr_i(ram_addr),
        .wdata_i(ram_wdata),
        .rdata_o(ram_rdata)
    );
    irq_controller u_irq (
        .clk_i(clk_i),
        .rst_ni(reset_n),
        .set_i(irq_set),
        .clear_i(irq_clear),
        .irq_oe_o(irq_oe_o)
    );
endmodule
