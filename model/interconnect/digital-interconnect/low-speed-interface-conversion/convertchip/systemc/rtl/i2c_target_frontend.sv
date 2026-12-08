// All protocol state is clocked by clk_i. No SCL output or stretching.
// 接收同步后的总线事件，负责寻址和字节收发；不解释 Function ID。
// 所有 *_begin/end/abort、byte_valid、read_request 输出均为单拍事件。
module i2c_target_frontend #(
    parameter integer BUFFER_DEPTH = 1024,
    parameter integer LEN_WIDTH = $clog2(BUFFER_DEPTH) + 1
) (
    input wire clk_i,
    input wire rst_ni,
    input wire enable_i,
    input wire abort_i, // 内部异常取消，不提交命令、不按正常读结束清 IRQ。
    input wire [6:0] address_i,
    input wire scl_rise_i,
    input wire scl_fall_i,
    input wire sda_i,
    input wire start_i,
    input wire stop_i,
    input wire busy_i,
    input wire result_valid_i,
    output reg sda_oe_o,
    output reg address_match_o,
    output reg write_begin_o,
    output reg write_end_o,
    output reg write_abort_o,
    output wire [7:0] byte_o,
    output reg byte_valid_o,
    output reg byte_acked_o,
    input wire byte_ack_i, // packet_receiver 对完整接收字节给出的组合 ACK 意图。
    output reg read_request_o,
    output reg [LEN_WIDTH-1:0] read_index_o,
    input wire read_valid_i,
    input wire [7:0] read_data_i,
    output reg read_end_o, // 仅在已完整送出至少一个数据字节的 read 结束时产生。
    output reg fault_o
);
    // 接收应答分三步：第八位下降沿驱动 ACK，第九位上升沿确认，下降沿释放。
    // 这样 ACK 电平不会因 busy 或命令判断变化而在 SCL 高电平期间改变。
    localparam [3:0] WAIT_START = 4'd0, ADDRESS = 4'd1,
        ADDR_ACK_LOW = 4'd2, ADDR_ACK_HIGH = 4'd3, ADDR_ACK_END = 4'd4,
        RECEIVE = 4'd5, RX_DECIDE = 4'd6, RX_ACK_LOW = 4'd7,
        RX_ACK_HIGH = 4'd8, RX_ACK_END = 4'd9,
        TRANSMIT = 4'd10, TX_ACK = 4'd11, TX_ACK_END = 4'd12;
    localparam [LEN_WIDTH-1:0] CAPACITY = LEN_WIDTH'(BUFFER_DEPTH);
    reg [3:0] state;
    reg [3:0] state_next;
    reg [7:0] shift_reg;
    reg [3:0] bit_count;
    reg ack_reg;
    reg direction_read;
    reg write_active;
    reg read_active;
    reg read_complete_byte; // 本次 read 的保持标志，第八个数据采样沿即满足完整字节。
    reg receive_clock_fell;
    reg first_pending; // 首次 RAM 返回装入 current_byte，其后返回装入 next_byte。
    reg current_valid;
    reg next_valid;
    reg [7:0] current_byte;
    reg [7:0] next_byte; // 当前字节发送期间预取，避免等待 controller ACK 后才访问 RAM。
    reg [LEN_WIDTH-1:0] current_index;

    assign byte_o = shift_reg;
    // The high phase used to form STOP is not an additional payload bit.
    // 正常 STOP 可能带来一次 SCL 上升沿，但不会再出现对应的下降沿。
    // 多余的完整位时钟或尚未结束的 ACK 周期不满足这个例外，必须丢弃。
    wire clean_write_end = state == RECEIVE &&
        (bit_count == 0 || (bit_count == 1 && !receive_clock_fell));

    // 用容量值作为越界哨兵并保持饱和，长 read 不会回绕到 RAM 地址 0。
    function [LEN_WIDTH-1:0] increment_index;
        input [LEN_WIDTH-1:0] value;
        begin
            increment_index = value < CAPACITY ? value + 1'b1 : CAPACITY;
        end
    endfunction

    // 1. 状态寄存器：复位外只接收组合 next-state。
    always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni)
            state <= WAIT_START;
        else
            state <= state_next;
    end

    // 2. 状态转移：内部取消 > 初始化屏蔽 > START/STOP > 位级进展。
    always @* begin
        state_next = state;
        if (abort_i || !enable_i) begin
            state_next = WAIT_START;
        end else if (start_i || stop_i) begin
            state_next = start_i ? ADDRESS : WAIT_START;
        end else begin
            case (state)
                WAIT_START: state_next = WAIT_START;
                ADDRESS: if (scl_rise_i && bit_count == 7) state_next = ADDR_ACK_LOW;
                ADDR_ACK_LOW: if (scl_fall_i) state_next = ADDR_ACK_HIGH;
                ADDR_ACK_HIGH: if (scl_rise_i) state_next = ADDR_ACK_END;
                ADDR_ACK_END: begin
                    if (scl_fall_i) begin
                        if (!ack_reg) state_next = WAIT_START;
                        else if (!direction_read) state_next = RECEIVE;
                        else state_next = current_valid ? TRANSMIT : WAIT_START;
                    end
                end
                RECEIVE: if (scl_rise_i && bit_count == 7) state_next = RX_DECIDE;
                RX_DECIDE: state_next = RX_ACK_LOW;
                RX_ACK_LOW: if (scl_fall_i) state_next = RX_ACK_HIGH;
                RX_ACK_HIGH: if (scl_rise_i) state_next = RX_ACK_END;
                RX_ACK_END: if (scl_fall_i) state_next = RECEIVE;
                TRANSMIT: if (scl_fall_i && bit_count == 7) state_next = TX_ACK;
                TX_ACK: if (scl_rise_i) state_next = sda_i ? WAIT_START : TX_ACK_END;
                TX_ACK_END: if (scl_fall_i) state_next = next_valid ? TRANSMIT : WAIT_START;
                default: state_next = WAIT_START;
            endcase
        end
    end

    // 3. 数据通路和寄存输出：事件维持原有单拍延迟，不用组合逻辑驱动 SDA。
    always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            shift_reg <= 0;
            bit_count <= 0;
            ack_reg <= 0;
            direction_read <= 0;
            write_active <= 0;
            read_active <= 0;
            read_complete_byte <= 0;
            receive_clock_fell <= 0;
            first_pending <= 0;
            current_valid <= 0;
            next_valid <= 0;
            current_byte <= 0;
            next_byte <= 0;
            current_index <= 0;
            sda_oe_o <= 0;
            address_match_o <= 0;
            write_begin_o <= 0;
            write_end_o <= 0;
            write_abort_o <= 0;
            byte_valid_o <= 0;
            byte_acked_o <= 0;
            read_request_o <= 0;
            read_index_o <= 0;
            read_end_o <= 0;
            fault_o <= 0;
        end else begin
            address_match_o <= 0;
            write_begin_o <= 0;
            write_end_o <= 0;
            write_abort_o <= 0;
            byte_valid_o <= 0;
            byte_acked_o <= 0;
            read_request_o <= 0;
            read_end_o <= 0;
            fault_o <= 0;

            // 中止后 read_active 清零，忽略旧请求的返回；同拍边界处理还会清 valid。
            if (read_active && read_valid_i) begin
                if (first_pending) begin
                    current_byte <= read_data_i;
                    current_valid <= 1;
                    first_pending <= 0;
                end else begin
                    next_byte <= read_data_i;
                    next_valid <= 1;
                end
            end

            if (abort_i || !enable_i) begin
                sda_oe_o <= 0;
                write_active <= 0;
                read_active <= 0;
                current_valid <= 0;
                next_valid <= 0;
                first_pending <= 0;
                read_complete_byte <= 0;
                read_request_o <= 0;
                bit_count <= 0;
                shift_reg <= 0;
                receive_clock_fell <= 0;
            end else if (start_i || stop_i) begin
                // 边界事件优先于收发状态；任何 START 都重新收地址，绝不提交旧 write。
                sda_oe_o <= 0;
                if (write_active) begin
                    write_end_o <= stop_i && !start_i;
                    write_abort_o <= start_i || !clean_write_end;
                end
                if (read_active && read_complete_byte)
                    read_end_o <= 1;
                write_active <= 0;
                read_active <= 0;
                read_complete_byte <= 0;
                current_valid <= 0;
                next_valid <= 0;
                first_pending <= 0;
                read_request_o <= 0;
                bit_count <= 0;
                shift_reg <= 0;
                receive_clock_fell <= 0;
            end else begin
                case (state)
                    WAIT_START: sda_oe_o <= 0;
                    ADDRESS: begin
                        if (scl_rise_i) begin
                            shift_reg <= {shift_reg[6:0], sda_i};
                            if (bit_count == 7) begin
                                bit_count <= 0;
                                // 此时 shift_reg[6:0] 是前七位地址，当前 SDA 才是 R/W 位。
                                direction_read <= sda_i;
                                ack_reg <= shift_reg[6:0] == address_i &&
                                           !busy_i && (!sda_i || result_valid_i);
                                address_match_o <= shift_reg[6:0] == address_i;
                                if (shift_reg[6:0] == address_i && !busy_i &&
                                    sda_i && result_valid_i) begin
                                    // 地址判断后立即取第一个字节，利用地址 ACK 周期隐藏 RAM 延迟。
                                    read_active <= 1;
                                    read_complete_byte <= 0;
                                    first_pending <= 1;
                                    current_valid <= 0;
                                    next_valid <= 0;
                                    current_index <= 0;
                                    read_index_o <= 0;
                                    read_request_o <= 1;
                                end
                            end else begin
                                bit_count <= bit_count + 1'b1;
                            end
                        end
                    end
                    ADDR_ACK_LOW: begin
                        if (scl_fall_i) begin
                            sda_oe_o <= ack_reg;
                        end
                    end
                    ADDR_ACK_HIGH: begin
                        if (scl_rise_i) begin
                            if (ack_reg && !direction_read) begin
                                write_active <= 1;
                                write_begin_o <= 1;
                            end
                        end
                    end
                    ADDR_ACK_END: begin
                        if (scl_fall_i) begin
                            sda_oe_o <= 0;
                            bit_count <= 0;
                            if (ack_reg && !direction_read) begin
                                receive_clock_fell <= 0;
                            end else if (ack_reg && current_valid) begin
                                // 地址 ACK 的下降沿直接建立首 bit，同时申请第二字节。
                                sda_oe_o <= !current_byte[7];
                                read_index_o <= increment_index(current_index);
                                read_request_o <= 1;
                            end else if (ack_reg) begin
                                // No backpressure is permitted. A missed prefetch
                                // is an internal fault, never uninitialized data.
                                fault_o <= 1;
                                read_active <= 0;
                            end
                        end
                    end
                    RECEIVE: begin
                        if (scl_fall_i && bit_count != 0)
                            receive_clock_fell <= 1;
                        if (scl_rise_i) begin
                            shift_reg <= {shift_reg[6:0], sda_i};
                            bit_count <= bit_count + 1'b1;
                        end
                    end
                    RX_DECIDE: begin
                        // 第八位已经进入 shift_reg，留一个系统周期接收命令层的 ACK 决策。
                        ack_reg <= byte_ack_i;
                    end
                    RX_ACK_LOW: begin
                        if (scl_fall_i) begin
                            sda_oe_o <= ack_reg;
                        end
                    end
                    RX_ACK_HIGH: begin
                        if (scl_rise_i) begin
                            // NACK 字节也通知命令层，使其锁存整帧无效；不能只报告 ACK 字节。
                            byte_valid_o <= 1;
                            byte_acked_o <= ack_reg;
                        end
                    end
                    RX_ACK_END: begin
                        if (scl_fall_i) begin
                            sda_oe_o <= 0;
                            bit_count <= 0;
                            receive_clock_fell <= 0;
                        end
                    end
                    TRANSMIT: begin
                        // 只在下降沿改变 SDA；第八位上升沿记录完整字节，尚不依赖第九位。
                        if (scl_rise_i && bit_count == 7)
                            read_complete_byte <= 1;
                        if (scl_fall_i) begin
                            if (bit_count == 7) begin
                                sda_oe_o <= 0;
                            end else begin
                                current_byte <= {current_byte[6:0], 1'b0};
                                sda_oe_o <= !current_byte[6];
                                bit_count <= bit_count + 1'b1;
                            end
                        end
                    end
                    TX_ACK: begin
                        if (scl_rise_i) begin
                            if (sda_i) begin
                                // controller NACK 后停止发送且不递增索引；后续 STOP 不重复清 IRQ。
                                read_end_o <= read_complete_byte;
                                read_active <= 0;
                                next_valid <= 0;
                            end
                        end
                    end
                    TX_ACK_END: begin
                        if (scl_fall_i) begin
                            if (next_valid) begin
                                current_byte <= next_byte;
                                sda_oe_o <= !next_byte[7];
                                next_valid <= 0;
                                bit_count <= 0;
                                current_index <= increment_index(current_index);
                                // RHS 仍是旧索引：当前 byte 从 k 切到 k+1，需预取的是 k+2。
                                read_index_o <= increment_index(increment_index(current_index));
                                read_request_o <= 1;
                            end else begin
                                sda_oe_o <= 0;
                                read_active <= 0;
                                fault_o <= 1;
                            end
                        end
                    end
                    default: begin
                        sda_oe_o <= 0;
                        write_abort_o <= write_active;
                        write_active <= 0;
                        read_active <= 0;
                        current_valid <= 0;
                        next_valid <= 0;
                        first_pending <= 0;
                        fault_o <= 1;
                    end
                endcase
            end
        end
    end
endmodule
