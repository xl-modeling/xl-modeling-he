`timescale 1ps/1ps
// Only observation aliases; the product wrapper and all nine RTL files are unchanged.
module harness_top (
    input logic clk_i, rst_ni,
    input logic [2:0] addr_i,
    input logic scl_low_i, sda_low_i, miso_i,
    output wire scl_o, sda_o, irq_n_o, sck_o, mosi_o,
    output wire [2:0] csb_o,
    output wire ready_o, reset_n_o, busy_o, result_valid_o, idle_o,
    output wire [6:0] address_o,
    output wire [7:0] config_o,
    output wire [10:0] result_length_o,
    output wire bus_start_o, bus_stop_o, submit_o, submit_valid_o,
    output wire spi_start_o, spi_ready_o, spi_done_o, read_end_o, write_abort_o,
    output wire fault_o, sda_oe_o,
    output wire [2:0] manager_state_o, spi_state_o,
    output wire [3:0] frontend_state_o,
    output wire cpol_o, cpha_o, lsb_o,
    output wire [8:0] half_period_o
);
    tri1 scl, sda, irq_n;
    assign scl = scl_low_i ? 1'b0 : 1'bz;
    assign sda = sda_low_i ? 1'b0 : 1'bz;
    assign scl_o = scl;
    assign sda_o = sda;
    assign irq_n_o = irq_n;
    i2c_spi_bridge_chip_top dut (
        .clk_i(clk_i), .rst_ni(rst_ni), .addr_i(addr_i), .scl_i(scl), .sda_io(sda),
        .spi_sck_o(sck_o), .spi_mosi_o(mosi_o), .spi_miso_i(miso_i),
        .spi_csb_o(csb_o), .irq_no(irq_n)
    );
    assign ready_o = dut.u_core.address_valid && dut.u_core.bus_ready;
    assign reset_n_o = dut.u_core.reset_n;
    assign address_o = {4'b0101, dut.u_core.address_latched};
    assign busy_o = dut.u_core.busy;
    assign config_o = dut.u_core.spi_config;
    assign result_valid_o = dut.u_core.result_valid;
    assign result_length_o = dut.u_core.unused_result_length;
    assign idle_o = dut.u_core.u_manager.idle_mode;
    assign bus_start_o = dut.u_core.bus_start;
    assign bus_stop_o = dut.u_core.bus_stop;
    assign submit_o = dut.u_core.submit;
    assign submit_valid_o = dut.u_core.submit_valid;
    assign spi_start_o = dut.u_core.spi_start;
    assign spi_ready_o = dut.u_core.spi_ready;
    assign spi_done_o = dut.u_core.spi_done;
    assign read_end_o = dut.u_core.read_end;
    assign write_abort_o = dut.u_core.write_abort;
    assign fault_o = dut.u_core.frontend_fault || dut.u_core.spi_fault || dut.u_core.transaction_abort;
    assign sda_oe_o = dut.u_core.sda_oe_o;
    assign manager_state_o = dut.u_core.u_manager.state;
    assign spi_state_o = dut.u_core.u_spi.state;
    assign frontend_state_o = dut.u_core.u_frontend.state;
    assign cpol_o = dut.u_core.u_spi.cpol;
    assign cpha_o = dut.u_core.u_spi.cpha;
    assign lsb_o = dut.u_core.u_spi.lsb_first;
    assign half_period_o = dut.u_core.u_spi.half_period;
endmodule
