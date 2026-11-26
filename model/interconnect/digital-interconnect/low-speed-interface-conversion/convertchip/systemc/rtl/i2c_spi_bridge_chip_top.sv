// Simulation/FPGA pad semantics. Replace only this wrapper for ASIC pads.
module i2c_spi_bridge_chip_top (
    input wire clk_i,
    input wire rst_ni,
    input wire [2:0] addr_i,
    input wire scl_i,
    inout wire sda_io,
    output wire spi_sck_o,
    output wire spi_mosi_o,
    input wire spi_miso_i,
    output wire [2:0] spi_csb_o,
    output wire irq_no
);
    wire sda_o;
    wire sda_oe;
    wire irq_oe;
    // OE=0 只释放引脚，不主动驱动高；SDA/IRQ 上拉由板级或 testbench 提供。
    // 功能核必须从 sda_io 读取实际总线电平，不能用固定为 0 的 sda_o 回灌。
    assign sda_io = sda_oe ? sda_o : 1'bz;
    assign irq_no = irq_oe ? 1'b0 : 1'bz;
    // 产品配置固定；缩小 buffer 的参数仅供功能核单元测试使用。
    i2c_spi_bridge_top #(
        .SYS_CLK_HZ(30_000_000), .BUFFER_DEPTH(1024), .NUM_CS(3)
    ) u_core (
        .clk_i(clk_i), .rst_ni(rst_ni), .addr_i(addr_i), .scl_i(scl_i),
        .sda_i(sda_io), .sda_o(sda_o), .sda_oe_o(sda_oe),
        .spi_sck_o(spi_sck_o), .spi_mosi_o(spi_mosi_o), .spi_miso_i(spi_miso_i),
        .spi_csb_o(spi_csb_o), .irq_oe_o(irq_oe)
    );
endmodule
