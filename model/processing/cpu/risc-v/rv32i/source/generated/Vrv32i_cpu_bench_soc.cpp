// Verilated -*- SystemC -*-
// DESCRIPTION: Verilator output: Model implementation (design independent parts)

#include "Vrv32i_cpu_bench_soc__pch.h"

//============================================================
// Constructors

Vrv32i_cpu_bench_soc::Vrv32i_cpu_bench_soc(sc_core::sc_module_name /* unused */)
    : VerilatedModel{*Verilated::threadContextp()}
    , vlSymsp{new Vrv32i_cpu_bench_soc__Syms(contextp(), name(), this)}
    , clk_i{vlSymsp->TOP.clk_i}
    , rst_ni{vlSymsp->TOP.rst_ni}
    , run_i{vlSymsp->TOP.run_i}
    , prog_we_i{vlSymsp->TOP.prog_we_i}
    , prog_data_i{vlSymsp->TOP.prog_data_i}
    , gpio_o{vlSymsp->TOP.gpio_o}
    , halted_o{vlSymsp->TOP.halted_o}
    , trap_o{vlSymsp->TOP.trap_o}
    , console_valid_o{vlSymsp->TOP.console_valid_o}
    , console_data_o{vlSymsp->TOP.console_data_o}
    , result_o{vlSymsp->TOP.result_o}
    , rootp{&(vlSymsp->TOP)}
{
    // Register model with the context
    contextp()->addModel(this);
    // Sensitivities on all clocks and combinational inputs
    SC_METHOD(eval);
    sensitive << clk_i;
    sensitive << rst_ni;
    sensitive << run_i;
    sensitive << prog_we_i;
    sensitive << prog_data_i;

}

//============================================================
// Destructor

Vrv32i_cpu_bench_soc::~Vrv32i_cpu_bench_soc() {
    delete vlSymsp;
}

//============================================================
// Evaluation function

#ifdef VL_DEBUG
void Vrv32i_cpu_bench_soc___024root___eval_debug_assertions(Vrv32i_cpu_bench_soc___024root* vlSelf);
#endif  // VL_DEBUG
void Vrv32i_cpu_bench_soc___024root___eval_static(Vrv32i_cpu_bench_soc___024root* vlSelf);
void Vrv32i_cpu_bench_soc___024root___eval_initial(Vrv32i_cpu_bench_soc___024root* vlSelf);
void Vrv32i_cpu_bench_soc___024root___eval_settle(Vrv32i_cpu_bench_soc___024root* vlSelf);
void Vrv32i_cpu_bench_soc___024root___eval(Vrv32i_cpu_bench_soc___024root* vlSelf);

void Vrv32i_cpu_bench_soc::eval_step() {
    VL_DEBUG_IF(VL_DBG_MSGF("+++++TOP Evaluate Vrv32i_cpu_bench_soc::eval_step\n"); );
#ifdef VL_DEBUG
    // Debug assertions
    Vrv32i_cpu_bench_soc___024root___eval_debug_assertions(&(vlSymsp->TOP));
#endif  // VL_DEBUG
    vlSymsp->__Vm_deleter.deleteAll();
    if (VL_UNLIKELY(!vlSymsp->__Vm_didInit)) {
        vlSymsp->__Vm_didInit = true;
        VL_DEBUG_IF(VL_DBG_MSGF("+ Initial\n"););
        Vrv32i_cpu_bench_soc___024root___eval_static(&(vlSymsp->TOP));
        Vrv32i_cpu_bench_soc___024root___eval_initial(&(vlSymsp->TOP));
        Vrv32i_cpu_bench_soc___024root___eval_settle(&(vlSymsp->TOP));
    }
    VL_DEBUG_IF(VL_DBG_MSGF("+ Eval\n"););
    Vrv32i_cpu_bench_soc___024root___eval(&(vlSymsp->TOP));
    // Evaluate cleanup
    Verilated::endOfEval(vlSymsp->__Vm_evalMsgQp);
}

//============================================================
// Events and timing
bool Vrv32i_cpu_bench_soc::eventsPending() { return false; }

uint64_t Vrv32i_cpu_bench_soc::nextTimeSlot() {
    VL_FATAL_MT(__FILE__, __LINE__, "", "%Error: No delays in the design");
    return 0;
}

//============================================================
// Utilities

//============================================================
// Invoke final blocks

void Vrv32i_cpu_bench_soc___024root___eval_final(Vrv32i_cpu_bench_soc___024root* vlSelf);

VL_ATTR_COLD void Vrv32i_cpu_bench_soc::final() {
    Vrv32i_cpu_bench_soc___024root___eval_final(&(vlSymsp->TOP));
}

//============================================================
// Implementations of abstract methods from VerilatedModel

const char* Vrv32i_cpu_bench_soc::hierName() const { return vlSymsp->name(); }
const char* Vrv32i_cpu_bench_soc::modelName() const { return "Vrv32i_cpu_bench_soc"; }
unsigned Vrv32i_cpu_bench_soc::threads() const { return 1; }
void Vrv32i_cpu_bench_soc::prepareClone() const { contextp()->prepareClone(); }
void Vrv32i_cpu_bench_soc::atClone() const {
    contextp()->threadPoolpOnClone();
}
