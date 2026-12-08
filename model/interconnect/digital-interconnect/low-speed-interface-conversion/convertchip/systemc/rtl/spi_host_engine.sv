// Byte writeback/read scheduling runs between SCK edges. SCK never clocks RTL.
// 每次 start 锁存配置、长度和 CS mask；每字节 TX 读出后由 RX 原位覆盖。
// 位传输与 RAM 调度分别推进，RAM 访问不暂停 SCK 分频计数器。
module spi_host_engine #(
    parameter integer BUFFER_DEPTH = 1024,
    parameter integer ADDR_WIDTH = $clog2(BUFFER_DEPTH),
    parameter integer LEN_WIDTH = ADDR_WIDTH + 1
) (
    input wire clk_i,
    input wire rst_ni,
    input wire enable_i,
    input wire abort_i,
    input wire start_i,
    input wire [7:0] config_i,
    input wire [2:0] cs_mask_i,
    input wire [LEN_WIDTH-1:0] length_i,
    output wire ready_o, // 只有前次 CS 高电平间隔也已满足，才允许接受新 start。
    output reg done_o,
    output reg fault_o,
    output wire ram_en_o,
    output wire ram_we_o,
    output wire [ADDR_WIDTH-1:0] ram_addr_o,
    output wire [7:0] ram_wdata_o,
    input wire ram_valid_i,
    input wire [7:0] ram_rdata_i,
    input wire spi_miso_i,
    output reg spi_sck_o,
    output reg spi_mosi_o,
    output reg [2:0] spi_csb_o
);
    // IDLE -> PRELOAD(首字节) -> ARM(CS 建立) -> SHIFT -> HOLD_CS -> GAP。
    // done 在 CS 释放时产生，GAP 仍独立运行，完成通知无需等到下一次可启动。
    localparam [2:0] IDLE = 3'd0, PRELOAD = 3'd1, ARM = 3'd2,
        SHIFT = 3'd3, HOLD_CS = 3'd4, GAP = 3'd5;
    localparam [1:0] MEM_IDLE = 2'd0, MEM_WRITE = 2'd1,
        MEM_READ = 2'd2, MEM_WAIT = 2'd3;
    reg [2:0] state;
    reg [2:0] state_next;
    reg [1:0] mem_state;
    reg [1:0] mem_state_next;
    reg cpol;
    reg cpha;
    reg lsb_first;
    reg [2:0] cs_mask;
    reg [8:0] half_period; // 最大半周期为 259 拍，需要 9 bit。
    reg [8:0] divider_count;
    reg [9:0] gap_count; // CS 高电平间隔为两个半周期，最大 518 拍。
    reg [3:0] edge_index; // 每字节 0..15：偶数为 leading edge，奇数为 trailing edge。
    reg [LEN_WIDTH-1:0] length_reg;
    reg [LEN_WIDTH-1:0] byte_index;
    reg [ADDR_WIDTH-1:0] mem_index;
    reg mem_more;
    reg [7:0] tx_shift;
    reg [7:0] rx_shift;
    reg [7:0] next_tx;
    reg next_tx_valid;
    reg [7:0] rx_pending; // 保存待写回的完整 RX，避免下一字节移位覆盖它。

    wire unused_config_reserved = ^{config_i[7:6], config_i[4]};

    // 包含本次 MISO 采样的新值；最后一位不能直接取尚未更新的 rx_shift。
    wire [7:0] rx_sample = lsb_first ? {spi_miso_i, rx_shift[7:1]} :
                                                      {rx_shift[6:0], spi_miso_i};
    wire last_byte = byte_index == length_reg - 1'b1;
    wire state_valid = state <= GAP;
    assign ready_o = state == IDLE;
    assign ram_en_o = rst_ni && !abort_i && state_valid &&
                     (mem_state == MEM_WRITE || mem_state == MEM_READ);
    assign ram_we_o = mem_state == MEM_WRITE;
    assign ram_addr_o = mem_index;
    assign ram_wdata_o = rx_pending;

    // 表项以 30 MHz 系统时钟为前提，表示半周期拍数而非完整 SCK 周期。
    function [8:0] decode_half_period;
        input [1:0] frequency;
        begin
            case (frequency)
                2'b00: decode_half_period = 9'd8;
                2'b01: decode_half_period = 9'd33;
                2'b10: decode_half_period = 9'd130;
                default: decode_half_period = 9'd259;
            endcase
        end
    endfunction

    wire valid_request = cs_mask_i != 0 && length_i != 0 &&
                         length_i <= LEN_WIDTH'(BUFFER_DEPTH);
    wire sample_tick = state == SHIFT && divider_count == 0 && edge_index[0] == cpha;
    wire byte_sample_tick = sample_tick && edge_index[3:1] == 7;
    wire tx_underflow = state == SHIFT && divider_count == 0 && !next_tx_valid &&
        ((cpha && edge_index == 0) || (!cpha && edge_index == 15 && !last_byte));
    wire cancel = abort_i || !state_valid;

    // 1. 独立保存 SPI 波形状态与 RAM 调度状态。
    always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            state <= IDLE;
            mem_state <= MEM_IDLE;
        end else begin
            state <= state_next;
            mem_state <= mem_state_next;
        end
    end

    // 2a. SPI 状态转移；数据装载是否完成通过 valid 显式交接。
    always @* begin
        state_next = state;
        if (cancel) begin
            state_next = IDLE;
        end else begin
            case (state)
                IDLE: if (enable_i && start_i && valid_request) state_next = PRELOAD;
                PRELOAD: if (next_tx_valid) state_next = ARM;
                ARM: state_next = SHIFT;
                SHIFT: begin
                    if (tx_underflow) state_next = IDLE;
                    else if (divider_count == 0 && edge_index == 15 && last_byte)
                        state_next = HOLD_CS;
                end
                HOLD_CS: if (divider_count == 0)
                    state_next = mem_state == MEM_IDLE ? GAP : IDLE;
                GAP: if (gap_count == 0) state_next = IDLE;
                default: state_next = IDLE;
            endcase
        end
    end

    // 2b. RAM 调度；取消/故障优先，末位采样申请写回，再安排下一字节预取。
    always @* begin
        mem_state_next = mem_state;
        if (cancel || tx_underflow || (state == HOLD_CS && divider_count == 0)) begin
            mem_state_next = MEM_IDLE;
        end else if (state == IDLE && enable_i && start_i && valid_request) begin
            mem_state_next = MEM_READ;
        end else if (byte_sample_tick) begin
            mem_state_next = MEM_WRITE;
        end else begin
            case (mem_state)
                MEM_IDLE: mem_state_next = MEM_IDLE;
                MEM_WRITE: mem_state_next = mem_more ? MEM_READ : MEM_IDLE;
                MEM_READ: mem_state_next = MEM_WAIT;
                MEM_WAIT: if (ram_valid_i) mem_state_next = MEM_IDLE;
                default: mem_state_next = MEM_IDLE;
            endcase
        end
    end

    // 3. 计数器、移位寄存器和输出；全部在 clk_i 域更新，CS/SCK/MOSI 保持寄存。
    always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            cpol <= 0;
            cpha <= 0;
            lsb_first <= 0;
            cs_mask <= 0;
            half_period <= 9'd8;
            divider_count <= 0;
            gap_count <= 0;
            edge_index <= 0;
            length_reg <= 0;
            byte_index <= 0;
            mem_index <= 0;
            mem_more <= 0;
            tx_shift <= 0;
            rx_shift <= 0;
            next_tx <= 0;
            next_tx_valid <= 0;
            rx_pending <= 0;
            done_o <= 0;
            fault_o <= 0;
            spi_sck_o <= 0;
            spi_mosi_o <= 0;
            spi_csb_o <= 3'b111;
        end else begin
            done_o <= 0;
            fault_o <= 0;
            if (cancel) begin
                next_tx_valid <= 0;
                spi_sck_o <= config_i[3];
                spi_mosi_o <= 0;
                spi_csb_o <= 3'b111;
                fault_o <= !state_valid;
            end else begin
                // 字节最后采样沿之后：下一拍写 RX，再下一拍读 TX，再下一拍接收返回。
                // 最快半周期有 8 拍，三拍 RAM 调度可在下一个移位沿前完成。
                case (mem_state)
                    MEM_IDLE: begin end
                    MEM_WRITE: begin
                        if (mem_more) begin
                            mem_index <= mem_index + 1'b1;
                        end
                    end
                    MEM_READ: begin end
                    MEM_WAIT: begin
                        if (ram_valid_i) begin
                            next_tx <= ram_rdata_i;
                            next_tx_valid <= 1;
                        end
                    end
                    default: begin end
                endcase

                case (state)
                    IDLE: begin
                        if (enable_i) begin
                            spi_sck_o <= config_i[3];
                            if (start_i) begin
                                if (!valid_request) begin
                                    fault_o <= 1;
                                end else begin
                                    // 使用事务快照，活动期间不再读取外部配置或长度。
                                    cpol <= config_i[3];
                                    cpha <= config_i[2];
                                    lsb_first <= config_i[5];
                                    cs_mask <= cs_mask_i;
                                    half_period <= decode_half_period(config_i[1:0]);
                                    length_reg <= length_i;
                                    byte_index <= 0;
                                    mem_index <= 0;
                                    edge_index <= 0;
                                    rx_shift <= 0;
                                    next_tx_valid <= 0;
                                end
                            end
                        end
                    end
                    PRELOAD: begin end // 等待 RAM，输出和计数器保持。
                    ARM: begin
                        // CS 建立时 CPHA=0 已预装 MOSI；CPHA=1 留到第一个 leading edge。
                        spi_csb_o <= ~cs_mask;
                        spi_sck_o <= cpol;
                        // 包含计数为 0 的翻转拍，因此重装 H-1 可得到恰好 H 拍间隔。
                        divider_count <= half_period - 1'b1;
                        tx_shift <= next_tx;
                        if (!cpha) begin
                            spi_mosi_o <= lsb_first ? next_tx[0] : next_tx[7];
                            next_tx_valid <= 0;
                        end
                    end
                    SHIFT: begin
                        if (divider_count != 0) begin
                            divider_count <= divider_count - 1'b1;
                        end else begin
                            divider_count <= half_period - 1'b1;
                            spi_sck_o <= ~spi_sck_o;
                            edge_index <= edge_index + 1'b1;
                            // CPHA=0 在偶数边沿采样，CPHA=1 在奇数边沿采样。
                            if (edge_index[0] == cpha) begin
                                if (edge_index[3:1] == 7) begin
                                    rx_pending <= rx_sample;
                                    mem_index <= byte_index[ADDR_WIDTH-1:0];
                                    mem_more <= !last_byte;
                                    rx_shift <= 0;
                                end else begin
                                    rx_shift <= rx_sample;
                                end
                            end else if (cpha && edge_index == 0) begin
                                // CPHA=1 的字节边界先完成上一字节采样，再于此加载新首 bit。
                                if (next_tx_valid) begin
                                    spi_mosi_o <= lsb_first ? next_tx[0] : next_tx[7];
                                    tx_shift <= lsb_first ? {1'b0, next_tx[7:1]} :
                                                          {next_tx[6:0], 1'b0};
                                    next_tx_valid <= 0;
                                end else begin
                                    fault_o <= 1;
                                    spi_csb_o <= 3'b111;
                                    spi_sck_o <= cpol;
                                    spi_mosi_o <= 0;
                                end
                            end else if (!cpha && edge_index == 15) begin
                                // CPHA=0 已在 edge 14 采完末位；此处预装下一字节以保持 SCK 连续。
                                if (!last_byte) begin
                                    if (next_tx_valid) begin
                                        tx_shift <= next_tx;
                                        spi_mosi_o <= lsb_first ? next_tx[0] : next_tx[7];
                                        next_tx_valid <= 0;
                                    end else begin
                                        fault_o <= 1;
                                        spi_csb_o <= 3'b111;
                                        spi_sck_o <= cpol;
                                        spi_mosi_o <= 0;
                                    end
                                end
                            end else begin
                                if (cpha) begin
                                    spi_mosi_o <= lsb_first ? tx_shift[0] : tx_shift[7];
                                end else begin
                                    spi_mosi_o <= lsb_first ? tx_shift[1] : tx_shift[6];
                                end
                                tx_shift <= lsb_first ? {1'b0, tx_shift[7:1]} :
                                                       {tx_shift[6:0], 1'b0};
                            end
                            if (edge_index == 15) begin
                                // 总是输出完整的 16 个边沿，使 SCK 回到 CPOL 后才进入 hold。
                                if (!last_byte)
                                    byte_index <= byte_index + 1'b1;
                            end
                        end
                    end
                    HOLD_CS: begin
                        if (divider_count != 0) begin
                            divider_count <= divider_count - 1'b1;
                        end else begin
                            spi_csb_o <= 3'b111;
                            spi_mosi_o <= 0;
                            spi_sck_o <= cpol;
                            // Final RAM write has completed before CS release.
                            if (mem_state == MEM_IDLE) begin
                                done_o <= 1;
                                gap_count <= {half_period, 1'b0} - 1'b1;
                            end else begin
                                fault_o <= 1;
                            end
                        end
                    end
                    GAP: begin
                        // 仍使用本次锁存的分频计数，下一条配置不能缩短 CS 高电平间隔。
                        spi_sck_o <= config_i[3];
                        if (gap_count != 0)
                            gap_count <= gap_count - 1'b1;
                    end
                    default: begin
                        spi_csb_o <= 3'b111;
                        spi_sck_o <= config_i[3];
                        spi_mosi_o <= 0;
                        fault_o <= 1;
                    end
                endcase
            end
        end
    end
endmodule
