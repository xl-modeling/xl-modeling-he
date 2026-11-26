// Verilated -*- SystemC -*-
// DESCRIPTION: Verilator output: Design implementation internals
// See Vrv32i_cpu_bench_soc.h for the primary calling header

#include "Vrv32i_cpu_bench_soc__pch.h"
#include "Vrv32i_cpu_bench_soc__Syms.h"
#include "Vrv32i_cpu_bench_soc___024root.h"

void Vrv32i_cpu_bench_soc___024root___ctor_var_reset(Vrv32i_cpu_bench_soc___024root* vlSelf);

Vrv32i_cpu_bench_soc___024root::Vrv32i_cpu_bench_soc___024root(Vrv32i_cpu_bench_soc__Syms* symsp, const char* v__name)
    : VerilatedModule{v__name}
    , clk_i("clk_i")
    , rst_ni("rst_ni")
    , run_i("run_i")
    , prog_we_i("prog_we_i")
    , prog_data_i("prog_data_i")
    , gpio_o("gpio_o")
    , halted_o("halted_o")
    , trap_o("trap_o")
    , console_valid_o("console_valid_o")
    , console_data_o("console_data_o")
    , result_o("result_o")
    , vlSymsp{symsp}
 {
    // Reset structure values
    Vrv32i_cpu_bench_soc___024root___ctor_var_reset(this);
}

void Vrv32i_cpu_bench_soc___024root::__Vconfigure(bool first) {
    if (false && first) {}  // Prevent unused
}

Vrv32i_cpu_bench_soc___024root::~Vrv32i_cpu_bench_soc___024root() {
}
