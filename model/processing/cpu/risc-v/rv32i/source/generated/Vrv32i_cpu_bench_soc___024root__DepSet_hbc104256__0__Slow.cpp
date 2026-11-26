// Verilated -*- SystemC -*-
// DESCRIPTION: Verilator output: Design implementation internals
// See Vrv32i_cpu_bench_soc.h for the primary calling header

#include "Vrv32i_cpu_bench_soc__pch.h"
#include "Vrv32i_cpu_bench_soc__Syms.h"
#include "Vrv32i_cpu_bench_soc___024root.h"

#ifdef VL_DEBUG
VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___dump_triggers__stl(Vrv32i_cpu_bench_soc___024root* vlSelf);
#endif  // VL_DEBUG

VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___eval_triggers__stl(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_triggers__stl\n"); );
    // Body
    vlSelf->__VstlTriggered.set(0U, (IData)(vlSelf->__VstlFirstIteration));
#ifdef VL_DEBUG
    if (VL_UNLIKELY(vlSymsp->_vm_contextp__->debug())) {
        Vrv32i_cpu_bench_soc___024root___dump_triggers__stl(vlSelf);
    }
#endif
}
