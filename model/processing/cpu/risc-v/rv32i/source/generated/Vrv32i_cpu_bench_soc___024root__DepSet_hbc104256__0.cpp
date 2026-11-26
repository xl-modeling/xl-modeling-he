// Verilated -*- SystemC -*-
// DESCRIPTION: Verilator output: Design implementation internals
// See Vrv32i_cpu_bench_soc.h for the primary calling header

#include "Vrv32i_cpu_bench_soc__pch.h"
#include "Vrv32i_cpu_bench_soc__Syms.h"
#include "Vrv32i_cpu_bench_soc___024root.h"

#ifdef VL_DEBUG
VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___dump_triggers__ico(Vrv32i_cpu_bench_soc___024root* vlSelf);
#endif  // VL_DEBUG

void Vrv32i_cpu_bench_soc___024root___eval_triggers__ico(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_triggers__ico\n"); );
    // Body
    vlSelf->__VicoTriggered.set(0U, (IData)(vlSelf->__VicoFirstIteration));
#ifdef VL_DEBUG
    if (VL_UNLIKELY(vlSymsp->_vm_contextp__->debug())) {
        Vrv32i_cpu_bench_soc___024root___dump_triggers__ico(vlSelf);
    }
#endif
}

#ifdef VL_DEBUG
VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___dump_triggers__act(Vrv32i_cpu_bench_soc___024root* vlSelf);
#endif  // VL_DEBUG

void Vrv32i_cpu_bench_soc___024root___eval_triggers__act(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_triggers__act\n"); );
    // Body
    vlSelf->__VactTriggered.set(0U, (((IData)(vlSelf->__Vcellinp__rv32i_cpu_bench_soc__clk_i) 
                                      & (~ (IData)(vlSelf->__Vtrigprevexpr___TOP____Vcellinp__rv32i_cpu_bench_soc__clk_i__0))) 
                                     | ((~ (IData)(vlSelf->__Vcellinp__rv32i_cpu_bench_soc__rst_ni)) 
                                        & (IData)(vlSelf->__Vtrigprevexpr___TOP____Vcellinp__rv32i_cpu_bench_soc__rst_ni__0))));
    vlSelf->__VactTriggered.set(1U, ((IData)(vlSelf->__Vcellinp__rv32i_cpu_bench_soc__clk_i) 
                                     & (~ (IData)(vlSelf->__Vtrigprevexpr___TOP____Vcellinp__rv32i_cpu_bench_soc__clk_i__0))));
    vlSelf->__Vtrigprevexpr___TOP____Vcellinp__rv32i_cpu_bench_soc__clk_i__0 
        = vlSelf->__Vcellinp__rv32i_cpu_bench_soc__clk_i;
    vlSelf->__Vtrigprevexpr___TOP____Vcellinp__rv32i_cpu_bench_soc__rst_ni__0 
        = vlSelf->__Vcellinp__rv32i_cpu_bench_soc__rst_ni;
#ifdef VL_DEBUG
    if (VL_UNLIKELY(vlSymsp->_vm_contextp__->debug())) {
        Vrv32i_cpu_bench_soc___024root___dump_triggers__act(vlSelf);
    }
#endif
}
