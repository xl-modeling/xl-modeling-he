// Verilated -*- SystemC -*-
// DESCRIPTION: Verilator output: Design implementation internals
// See Vrv32i_cpu_bench_soc.h for the primary calling header

#include "Vrv32i_cpu_bench_soc__pch.h"
#include "Vrv32i_cpu_bench_soc___024root.h"

VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___eval_static(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_static\n"); );
}

VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___eval_initial(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_initial\n"); );
    // Body
    vlSelf->__Vtrigprevexpr___TOP____Vcellinp__rv32i_cpu_bench_soc__clk_i__0 
        = vlSelf->__Vcellinp__rv32i_cpu_bench_soc__clk_i;
    vlSelf->__Vtrigprevexpr___TOP____Vcellinp__rv32i_cpu_bench_soc__rst_ni__0 
        = vlSelf->__Vcellinp__rv32i_cpu_bench_soc__rst_ni;
}

VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___eval_final(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_final\n"); );
}

#ifdef VL_DEBUG
VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___dump_triggers__stl(Vrv32i_cpu_bench_soc___024root* vlSelf);
#endif  // VL_DEBUG
VL_ATTR_COLD bool Vrv32i_cpu_bench_soc___024root___eval_phase__stl(Vrv32i_cpu_bench_soc___024root* vlSelf);

VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___eval_settle(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_settle\n"); );
    // Init
    IData/*31:0*/ __VstlIterCount;
    CData/*0:0*/ __VstlContinue;
    // Body
    __VstlIterCount = 0U;
    vlSelf->__VstlFirstIteration = 1U;
    __VstlContinue = 1U;
    while (__VstlContinue) {
        if (VL_UNLIKELY((0x64U < __VstlIterCount))) {
#ifdef VL_DEBUG
            Vrv32i_cpu_bench_soc___024root___dump_triggers__stl(vlSelf);
#endif
            VL_FATAL_MT("source/rtl/rv32i_cpu_bench_soc.sv", 2, "", "Settle region did not converge.");
        }
        __VstlIterCount = ((IData)(1U) + __VstlIterCount);
        __VstlContinue = 0U;
        if (Vrv32i_cpu_bench_soc___024root___eval_phase__stl(vlSelf)) {
            __VstlContinue = 1U;
        }
        vlSelf->__VstlFirstIteration = 0U;
    }
}

#ifdef VL_DEBUG
VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___dump_triggers__stl(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___dump_triggers__stl\n"); );
    // Body
    if ((1U & (~ (IData)(vlSelf->__VstlTriggered.any())))) {
        VL_DBG_MSGF("         No triggers active\n");
    }
    if ((1ULL & vlSelf->__VstlTriggered.word(0U))) {
        VL_DBG_MSGF("         'stl' region trigger index 0 is active: Internal 'stl' trigger - first iteration\n");
    }
}
#endif  // VL_DEBUG

VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___stl_sequent__TOP__0(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___stl_sequent__TOP__0\n"); );
    // Init
    CData/*0:0*/ rv32i_cpu_bench_soc__DOT__rom_select;
    rv32i_cpu_bench_soc__DOT__rom_select = 0;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__rd;
    rv32i_cpu_bench_soc__DOT__rd = 0;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__address;
    rv32i_cpu_bench_soc__DOT__u_core__DOT__address = 0;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__shifted_load;
    rv32i_cpu_bench_soc__DOT__u_core__DOT__shifted_load = 0;
    CData/*0:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__branch_taken;
    rv32i_cpu_bench_soc__DOT__u_core__DOT__branch_taken = 0;
    CData/*0:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_legal;
    rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_legal = 0;
    CData/*3:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_mask;
    rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_mask = 0;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgTmp_h8836db4f__0;
    rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgTmp_h8836db4f__0 = 0;
    // Body
    VL_ASSIGN_ISI(1,vlSelf->__Vcellinp__rv32i_cpu_bench_soc__clk_i, vlSelf->clk_i);
    VL_ASSIGN_ISI(1,vlSelf->__Vcellinp__rv32i_cpu_bench_soc__rst_ni, vlSelf->rst_ni);
    VL_ASSIGN_ISI(1,vlSelf->__Vcellinp__rv32i_cpu_bench_soc__prog_we_i, vlSelf->prog_we_i);
    VL_ASSIGN_ISU(4,vlSelf->__Vcellinp__rv32i_cpu_bench_soc__prog_data_i, vlSelf->prog_data_i);
    VL_ASSIGN_SUI(4,vlSelf->gpio_o, vlSelf->__Vcellout__rv32i_cpu_bench_soc__gpio_o);
    VL_ASSIGN_SUI(32,vlSelf->result_o, vlSelf->__Vcellout__rv32i_cpu_bench_soc__result_o);
    vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_fault_i 
        = (0x10000U <= vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__pc);
    VL_ASSIGN_SII(1,vlSelf->halted_o, vlSelf->__Vcellout__rv32i_cpu_bench_soc__halted_o);
    VL_ASSIGN_SII(1,vlSelf->trap_o, vlSelf->__Vcellout__rv32i_cpu_bench_soc__trap_o);
    VL_ASSIGN_SII(1,vlSelf->console_valid_o, vlSelf->__Vcellout__rv32i_cpu_bench_soc__console_valid_o);
    VL_ASSIGN_SUI(8,vlSelf->console_data_o, vlSelf->__Vcellout__rv32i_cpu_bench_soc__console_data_o);
    VL_ASSIGN_ISI(1,vlSelf->__Vcellinp__rv32i_cpu_bench_soc__run_i, vlSelf->run_i);
    vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
        = vlSelf->rv32i_cpu_bench_soc__DOT__imem[(0x3fffU 
                                                  & (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__pc 
                                                     >> 2U))];
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__trap_insn = 0U;
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__write_rd = 0U;
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__halt_insn = 0U;
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__imm_s 
        = (((- (IData)((vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                        >> 0x1fU))) << 0xcU) | ((0xfe0U 
                                                 & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                                    >> 0x14U)) 
                                                | (0x1fU 
                                                   & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                                      >> 7U))));
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__imm_i 
        = (((- (IData)((vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                        >> 0x1fU))) << 0xcU) | (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                                >> 0x14U));
    rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgTmp_h8836db4f__0 
        = vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf
        [(0x1fU & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                   >> 0x14U))];
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
        = ((0U == (0x1fU & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                            >> 0xfU))) ? 0U : vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf
           [(0x1fU & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                      >> 0xfU))]);
    if ((0U == (0x1fU & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                         >> 0x14U)))) {
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgTmp_h7d3c679f__0 = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__b = 0U;
    } else {
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgTmp_h7d3c679f__0 
            = (0x1fU & rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgTmp_h8836db4f__0);
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__b 
            = rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgTmp_h8836db4f__0;
    }
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hc20cdb77__0 
        = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
           + vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__imm_i);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_address 
        = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
           + ((3U == (0x7fU & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i))
               ? vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__imm_i
               : vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__imm_s));
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hcfad85b3__0 
        = VL_LTS_III(32, vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a, vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__b);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hd00717a1__0 
        = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
           < vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__b);
    rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_legal = 0U;
    rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_mask = 0U;
    if ((3U == (0x7fU & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i))) {
        rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_legal 
            = ((0x4000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)
                ? ((1U & (~ (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                             >> 0xdU))) && ((1U & (~ 
                                                   (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                                    >> 0xcU))) 
                                            || (1U 
                                                & (~ vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_address))))
                : ((0x2000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)
                    ? ((1U & (~ (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                 >> 0xcU))) && (0U 
                                                == 
                                                (3U 
                                                 & vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_address)))
                    : ((1U & (~ (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                 >> 0xcU))) || (1U 
                                                & (~ vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_address)))));
    } else if ((0x23U == (0x7fU & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i))) {
        if ((0U == (7U & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                          >> 0xcU)))) {
            rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_legal = 1U;
            rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_mask 
                = (0xfU & ((IData)(1U) << (3U & vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_address)));
        } else if ((1U == (7U & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                 >> 0xcU)))) {
            rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_legal 
                = (1U & (~ vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_address));
            rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_mask 
                = (0xfU & ((IData)(3U) << (3U & vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_address)));
        } else if ((2U == (7U & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                 >> 0xcU)))) {
            rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_legal 
                = (0U == (3U & vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_address));
            rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_mask = 0xfU;
        } else {
            rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_legal = 0U;
        }
    }
    vlSelf->rv32i_cpu_bench_soc__DOT__dv = 0U;
    vlSelf->rv32i_cpu_bench_soc__DOT__we = 0U;
    vlSelf->rv32i_cpu_bench_soc__DOT__da = 0U;
    vlSelf->rv32i_cpu_bench_soc__DOT__wd = 0U;
    vlSelf->rv32i_cpu_bench_soc__DOT__strobe = 0U;
    if ((((((IData)(rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_legal) 
            & (IData)(vlSelf->__Vcellinp__rv32i_cpu_bench_soc__run_i)) 
           & (~ (IData)(vlSelf->__Vcellout__rv32i_cpu_bench_soc__halted_o))) 
          & (0x10000U > vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__pc)) 
         & (0U == (3U & vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__pc)))) {
        vlSelf->rv32i_cpu_bench_soc__DOT__dv = 1U;
        vlSelf->rv32i_cpu_bench_soc__DOT__we = (0x23U 
                                                == 
                                                (0x7fU 
                                                 & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i));
        vlSelf->rv32i_cpu_bench_soc__DOT__da = vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_address;
        vlSelf->rv32i_cpu_bench_soc__DOT__wd = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__b 
                                                << 
                                                (0x18U 
                                                 & (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_address 
                                                    << 3U)));
        vlSelf->rv32i_cpu_bench_soc__DOT__strobe = rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_mask;
    }
    vlSelf->rv32i_cpu_bench_soc__DOT__ram_select = 
        ((0x10000U <= vlSelf->rv32i_cpu_bench_soc__DOT__da) 
         & (0x20000U > vlSelf->rv32i_cpu_bench_soc__DOT__da));
    rv32i_cpu_bench_soc__DOT__rom_select = ((0x20000000U 
                                             <= vlSelf->rv32i_cpu_bench_soc__DOT__da) 
                                            & (0x20010000U 
                                               > vlSelf->rv32i_cpu_bench_soc__DOT__da));
    vlSelf->rv32i_cpu_bench_soc__DOT__fault = (1U & 
                                               (~ ((IData)(vlSelf->rv32i_cpu_bench_soc__DOT__ram_select) 
                                                   | ((0x4000000U 
                                                       == 
                                                       (vlSelf->rv32i_cpu_bench_soc__DOT__da 
                                                        >> 2U)) 
                                                      | ((0x4000001U 
                                                          == 
                                                          (vlSelf->rv32i_cpu_bench_soc__DOT__da 
                                                           >> 2U)) 
                                                         | ((0x4000004U 
                                                             == 
                                                             (vlSelf->rv32i_cpu_bench_soc__DOT__da 
                                                              >> 2U)) 
                                                            | ((~ (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__we)) 
                                                               & ((IData)(rv32i_cpu_bench_soc__DOT__rom_select) 
                                                                  | ((0x4000002U 
                                                                      == 
                                                                      (vlSelf->rv32i_cpu_bench_soc__DOT__da 
                                                                       >> 2U)) 
                                                                     | (0x4000003U 
                                                                        == 
                                                                        (vlSelf->rv32i_cpu_bench_soc__DOT__da 
                                                                         >> 2U)))))))))));
    rv32i_cpu_bench_soc__DOT__rd = ((IData)(vlSelf->rv32i_cpu_bench_soc__DOT__ram_select)
                                     ? vlSelf->rv32i_cpu_bench_soc__DOT__dmem
                                    [(0x3fffU & ((vlSelf->rv32i_cpu_bench_soc__DOT__da 
                                                  - (IData)(0x10000U)) 
                                                 >> 2U))]
                                     : ((IData)(rv32i_cpu_bench_soc__DOT__rom_select)
                                         ? vlSelf->rv32i_cpu_bench_soc__DOT__imem
                                        [(0x3fffU & 
                                          ((vlSelf->rv32i_cpu_bench_soc__DOT__da 
                                            - (IData)(0x20000000U)) 
                                           >> 2U))]
                                         : ((0x4000000U 
                                             == (vlSelf->rv32i_cpu_bench_soc__DOT__da 
                                                 >> 2U))
                                             ? (IData)(vlSelf->__Vcellout__rv32i_cpu_bench_soc__gpio_o)
                                             : ((0x4000002U 
                                                 == 
                                                 (vlSelf->rv32i_cpu_bench_soc__DOT__da 
                                                  >> 2U))
                                                 ? (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__cycles)
                                                 : 
                                                ((0x4000003U 
                                                  == 
                                                  (vlSelf->rv32i_cpu_bench_soc__DOT__da 
                                                   >> 2U))
                                                  ? (IData)(
                                                            (vlSelf->rv32i_cpu_bench_soc__DOT__cycles 
                                                             >> 0x20U))
                                                  : 
                                                 ((0x4000004U 
                                                   == 
                                                   (vlSelf->rv32i_cpu_bench_soc__DOT__da 
                                                    >> 2U))
                                                   ? vlSelf->__Vcellout__rv32i_cpu_bench_soc__result_o
                                                   : 0U))))));
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__next_pc 
        = ((IData)(4U) + vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__pc);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result = 0U;
    rv32i_cpu_bench_soc__DOT__u_core__DOT__address = 0U;
    rv32i_cpu_bench_soc__DOT__u_core__DOT__shifted_load = 0U;
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 0U;
    rv32i_cpu_bench_soc__DOT__u_core__DOT__branch_taken = 0U;
    if ((0x40U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
        if ((0x20U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
            if ((0x10U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                if ((1U & (~ (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                              >> 3U)))) {
                    if ((1U & (~ (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                  >> 2U)))) {
                        if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                            if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                                if ((0x100073U != vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                                    if ((0x73U == vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__trap_insn = 1U;
                                    }
                                }
                                if ((0x100073U == vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__halt_insn = 1U;
                                } else if ((0x73U == vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__halt_insn = 1U;
                                }
                            }
                        }
                    }
                }
                if ((8U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                } else if ((4U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                } else if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        if ((0x100073U != vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                            if ((0x73U != vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                            }
                        }
                    } else {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                    }
                } else {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                }
            } else if ((8U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                if ((4U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__next_pc 
                                = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__pc 
                                   + (((- (IData)((vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                                   >> 0x1fU))) 
                                       << 0x15U) | 
                                      ((0x100000U & 
                                        (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                         >> 0xbU)) 
                                       | ((0xff000U 
                                           & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i) 
                                          | ((0x800U 
                                              & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                                 >> 9U)) 
                                             | (0x7feU 
                                                & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                                   >> 0x14U)))))));
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                                = ((IData)(4U) + vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__pc);
                            if ((0U != (3U & vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__next_pc))) {
                                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                            }
                        } else {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                        }
                    } else {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                    }
                } else {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                }
            } else if ((4U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__next_pc 
                            = (0xfffffffeU & vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hc20cdb77__0);
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                            = ((IData)(4U) + vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__pc);
                        if ((IData)(((0U != (0x7000U 
                                             & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) 
                                     | (0U != (3U & vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__next_pc))))) {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                        }
                    } else {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                    }
                } else {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                }
            } else if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((0x4000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        rv32i_cpu_bench_soc__DOT__u_core__DOT__branch_taken 
                            = ((0x2000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)
                                ? ((0x1000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)
                                    ? (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                                       >= vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__b)
                                    : (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hd00717a1__0))
                                : ((0x1000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)
                                    ? VL_GTES_III(32, vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a, vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__b)
                                    : (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hcfad85b3__0)));
                    } else if ((0x2000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                    } else {
                        rv32i_cpu_bench_soc__DOT__u_core__DOT__branch_taken 
                            = ((0x1000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)
                                ? (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                                   != vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__b)
                                : (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                                   == vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__b));
                    }
                    if (rv32i_cpu_bench_soc__DOT__u_core__DOT__branch_taken) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__next_pc 
                            = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__pc 
                               + (((- (IData)((vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                               >> 0x1fU))) 
                                   << 0xdU) | ((0x1000U 
                                                & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                                   >> 0x13U)) 
                                               | ((0x800U 
                                                   & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                                      << 4U)) 
                                                  | ((0x7e0U 
                                                      & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                                         >> 0x14U)) 
                                                     | (0x1eU 
                                                        & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                                           >> 7U)))))));
                        if ((0U != (3U & vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__next_pc))) {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                        }
                    }
                } else {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                }
            } else {
                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
            }
            if ((1U & (~ (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                          >> 4U)))) {
                if ((8U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((4U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                            if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__write_rd = 1U;
                            }
                        }
                    }
                } else if ((4U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__write_rd = 1U;
                        }
                    }
                }
            }
        } else {
            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
        }
    } else if ((0x20U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
        if ((0x10U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
            if ((1U & (~ (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                          >> 3U)))) {
                if ((4U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__write_rd = 1U;
                        }
                    }
                } else if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__write_rd = 1U;
                    }
                }
            }
            if ((8U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
            } else if ((4U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                            = (0xfffff000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i);
                    } else {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                    }
                } else {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                }
            } else if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((0x4000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        if ((0x2000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                            if ((0x1000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                                    = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                                       & vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__b);
                                if ((0U != (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                            >> 0x19U))) {
                                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                                }
                            } else {
                                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                                    = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                                       | vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__b);
                                if ((0U != (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                            >> 0x19U))) {
                                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                                }
                            }
                        } else if ((0x1000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                            if ((0U == (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                        >> 0x19U))) {
                                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                                    = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                                       >> (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgTmp_h7d3c679f__0));
                            } else if ((0x20U == (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                                  >> 0x19U))) {
                                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                                    = VL_SHIFTRS_III(32,32,5, vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a, (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgTmp_h7d3c679f__0));
                            } else {
                                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                            }
                        } else {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                                = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                                   ^ vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__b);
                            if ((0U != (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                        >> 0x19U))) {
                                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                            }
                        }
                    } else if ((0x2000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        if ((0x1000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                                = vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hd00717a1__0;
                            if ((0U != (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                        >> 0x19U))) {
                                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                            }
                        } else {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                                = vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hcfad85b3__0;
                            if ((0U != (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                        >> 0x19U))) {
                                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                            }
                        }
                    } else if ((0x1000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                            = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                               << (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgTmp_h7d3c679f__0));
                        if ((0U != (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                    >> 0x19U))) {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                        }
                    } else if ((0U == (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                       >> 0x19U))) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                            = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                               + vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__b);
                    } else if ((0x20U == (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                          >> 0x19U))) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                            = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                               - vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__b);
                    } else {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                    }
                } else {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                }
            } else {
                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
            }
        } else if ((8U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
        } else if ((4U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
        } else if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
            if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                rv32i_cpu_bench_soc__DOT__u_core__DOT__address 
                    = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                       + vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__imm_s);
                if ((0U != (7U & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                  >> 0xcU)))) {
                    if ((1U == (7U & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                      >> 0xcU)))) {
                        if ((1U & rv32i_cpu_bench_soc__DOT__u_core__DOT__address)) {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                        }
                    } else if ((2U == (7U & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                             >> 0xcU)))) {
                        if ((0U != (3U & rv32i_cpu_bench_soc__DOT__u_core__DOT__address))) {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                        }
                    } else {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                    }
                }
            } else {
                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
            }
        } else {
            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
        }
    } else if ((0x10U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
        if ((1U & (~ (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                      >> 3U)))) {
            if ((4U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__write_rd = 1U;
                    }
                }
            } else if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__write_rd = 1U;
                }
            }
        }
        if ((8U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
        } else if ((4U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
            if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                        = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__pc 
                           + (0xfffff000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i));
                } else {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                }
            } else {
                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
            }
        } else if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
            if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                if ((0x4000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((0x2000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                            = ((0x1000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)
                                ? (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                                   & vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__imm_i)
                                : (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                                   | vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__imm_i));
                    } else if ((0x1000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        if ((0U == (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                    >> 0x19U))) {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                                = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                                   >> (0x1fU & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                                >> 0x14U)));
                        } else if ((0x20U == (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                              >> 0x19U))) {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                                = VL_SHIFTRS_III(32,32,5, vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a, 
                                                 (0x1fU 
                                                  & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                                     >> 0x14U)));
                        } else {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                        }
                    } else {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                            = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                               ^ vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__imm_i);
                    }
                } else if ((0x2000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                        = ((0x1000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)
                            ? (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                               < vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__imm_i)
                            : VL_LTS_III(32, vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a, vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__imm_i));
                } else if ((0x1000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                        = (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a 
                           << (0x1fU & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                        >> 0x14U)));
                    if ((0U != (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                >> 0x19U))) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                    }
                } else {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                        = vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hc20cdb77__0;
                }
            } else {
                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
            }
        } else {
            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
        }
    } else {
        if ((1U & (~ (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                      >> 3U)))) {
            if ((1U & (~ (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                          >> 2U)))) {
                if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__write_rd = 1U;
                    }
                }
            }
        }
        if ((8U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
            if ((4U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        if ((0U != (7U & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                          >> 0xcU)))) {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                        }
                    } else {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                    }
                } else {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                }
            } else {
                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
            }
        } else if ((4U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
        } else if ((2U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
            if ((1U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                rv32i_cpu_bench_soc__DOT__u_core__DOT__address 
                    = vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hc20cdb77__0;
                rv32i_cpu_bench_soc__DOT__u_core__DOT__shifted_load 
                    = (rv32i_cpu_bench_soc__DOT__rd 
                       >> (0x18U & (rv32i_cpu_bench_soc__DOT__u_core__DOT__address 
                                    << 3U)));
                if ((0x4000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((0x2000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                    } else if ((0x1000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                            = (0xffffU & rv32i_cpu_bench_soc__DOT__u_core__DOT__shifted_load);
                        if ((1U & rv32i_cpu_bench_soc__DOT__u_core__DOT__address)) {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                        }
                    } else {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                            = (0xffU & rv32i_cpu_bench_soc__DOT__u_core__DOT__shifted_load);
                    }
                } else if ((0x2000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    if ((0x1000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                    } else {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                            = rv32i_cpu_bench_soc__DOT__rd;
                        if ((0U != (3U & rv32i_cpu_bench_soc__DOT__u_core__DOT__address))) {
                            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                        }
                    }
                } else if ((0x1000U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                        = (((- (IData)((1U & (rv32i_cpu_bench_soc__DOT__u_core__DOT__shifted_load 
                                              >> 0xfU)))) 
                            << 0x10U) | (0xffffU & rv32i_cpu_bench_soc__DOT__u_core__DOT__shifted_load));
                    if ((1U & rv32i_cpu_bench_soc__DOT__u_core__DOT__address)) {
                        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
                    }
                } else {
                    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result 
                        = (((- (IData)((1U & (rv32i_cpu_bench_soc__DOT__u_core__DOT__shifted_load 
                                              >> 7U)))) 
                            << 8U) | (0xffU & rv32i_cpu_bench_soc__DOT__u_core__DOT__shifted_load));
                }
            } else {
                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
            }
        } else {
            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
        }
    }
}

VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___eval_stl(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_stl\n"); );
    // Body
    if ((1ULL & vlSelf->__VstlTriggered.word(0U))) {
        Vrv32i_cpu_bench_soc___024root___stl_sequent__TOP__0(vlSelf);
    }
}

VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___eval_triggers__stl(Vrv32i_cpu_bench_soc___024root* vlSelf);

VL_ATTR_COLD bool Vrv32i_cpu_bench_soc___024root___eval_phase__stl(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_phase__stl\n"); );
    // Init
    CData/*0:0*/ __VstlExecute;
    // Body
    Vrv32i_cpu_bench_soc___024root___eval_triggers__stl(vlSelf);
    __VstlExecute = vlSelf->__VstlTriggered.any();
    if (__VstlExecute) {
        Vrv32i_cpu_bench_soc___024root___eval_stl(vlSelf);
    }
    return (__VstlExecute);
}

#ifdef VL_DEBUG
VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___dump_triggers__ico(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___dump_triggers__ico\n"); );
    // Body
    if ((1U & (~ (IData)(vlSelf->__VicoTriggered.any())))) {
        VL_DBG_MSGF("         No triggers active\n");
    }
    if ((1ULL & vlSelf->__VicoTriggered.word(0U))) {
        VL_DBG_MSGF("         'ico' region trigger index 0 is active: Internal 'ico' trigger - first iteration\n");
    }
}
#endif  // VL_DEBUG

#ifdef VL_DEBUG
VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___dump_triggers__act(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___dump_triggers__act\n"); );
    // Body
    if ((1U & (~ (IData)(vlSelf->__VactTriggered.any())))) {
        VL_DBG_MSGF("         No triggers active\n");
    }
    if ((1ULL & vlSelf->__VactTriggered.word(0U))) {
        VL_DBG_MSGF("         'act' region trigger index 0 is active: @(posedge __Vcellinp__rv32i_cpu_bench_soc__clk_i or negedge __Vcellinp__rv32i_cpu_bench_soc__rst_ni)\n");
    }
    if ((2ULL & vlSelf->__VactTriggered.word(0U))) {
        VL_DBG_MSGF("         'act' region trigger index 1 is active: @(posedge __Vcellinp__rv32i_cpu_bench_soc__clk_i)\n");
    }
}
#endif  // VL_DEBUG

#ifdef VL_DEBUG
VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___dump_triggers__nba(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___dump_triggers__nba\n"); );
    // Body
    if ((1U & (~ (IData)(vlSelf->__VnbaTriggered.any())))) {
        VL_DBG_MSGF("         No triggers active\n");
    }
    if ((1ULL & vlSelf->__VnbaTriggered.word(0U))) {
        VL_DBG_MSGF("         'nba' region trigger index 0 is active: @(posedge __Vcellinp__rv32i_cpu_bench_soc__clk_i or negedge __Vcellinp__rv32i_cpu_bench_soc__rst_ni)\n");
    }
    if ((2ULL & vlSelf->__VnbaTriggered.word(0U))) {
        VL_DBG_MSGF("         'nba' region trigger index 1 is active: @(posedge __Vcellinp__rv32i_cpu_bench_soc__clk_i)\n");
    }
}
#endif  // VL_DEBUG

VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___ctor_var_reset(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___ctor_var_reset\n"); );
    // Body
    vlSelf->__Vcellout__rv32i_cpu_bench_soc__result_o = VL_RAND_RESET_I(32);
    vlSelf->__Vcellout__rv32i_cpu_bench_soc__console_data_o = VL_RAND_RESET_I(8);
    vlSelf->__Vcellout__rv32i_cpu_bench_soc__console_valid_o = VL_RAND_RESET_I(1);
    vlSelf->__Vcellout__rv32i_cpu_bench_soc__trap_o = VL_RAND_RESET_I(1);
    vlSelf->__Vcellout__rv32i_cpu_bench_soc__halted_o = VL_RAND_RESET_I(1);
    vlSelf->__Vcellout__rv32i_cpu_bench_soc__gpio_o = VL_RAND_RESET_I(4);
    vlSelf->__Vcellinp__rv32i_cpu_bench_soc__prog_data_i = VL_RAND_RESET_I(4);
    vlSelf->__Vcellinp__rv32i_cpu_bench_soc__prog_we_i = VL_RAND_RESET_I(1);
    vlSelf->__Vcellinp__rv32i_cpu_bench_soc__run_i = VL_RAND_RESET_I(1);
    vlSelf->__Vcellinp__rv32i_cpu_bench_soc__rst_ni = VL_RAND_RESET_I(1);
    vlSelf->__Vcellinp__rv32i_cpu_bench_soc__clk_i = VL_RAND_RESET_I(1);
    for (int __Vi0 = 0; __Vi0 < 16384; ++__Vi0) {
        vlSelf->rv32i_cpu_bench_soc__DOT__imem[__Vi0] = VL_RAND_RESET_I(32);
    }
    for (int __Vi0 = 0; __Vi0 < 16384; ++__Vi0) {
        vlSelf->rv32i_cpu_bench_soc__DOT__dmem[__Vi0] = VL_RAND_RESET_I(32);
    }
    vlSelf->rv32i_cpu_bench_soc__DOT__load_shift = VL_RAND_RESET_I(32);
    vlSelf->rv32i_cpu_bench_soc__DOT__load_nibble = VL_RAND_RESET_I(3);
    vlSelf->rv32i_cpu_bench_soc__DOT__load_word = VL_RAND_RESET_I(14);
    vlSelf->rv32i_cpu_bench_soc__DOT__cycles = VL_RAND_RESET_Q(64);
    vlSelf->rv32i_cpu_bench_soc__DOT__da = VL_RAND_RESET_I(32);
    vlSelf->rv32i_cpu_bench_soc__DOT__wd = VL_RAND_RESET_I(32);
    vlSelf->rv32i_cpu_bench_soc__DOT__dv = VL_RAND_RESET_I(1);
    vlSelf->rv32i_cpu_bench_soc__DOT__we = VL_RAND_RESET_I(1);
    vlSelf->rv32i_cpu_bench_soc__DOT__strobe = VL_RAND_RESET_I(4);
    vlSelf->rv32i_cpu_bench_soc__DOT__ram_select = VL_RAND_RESET_I(1);
    vlSelf->rv32i_cpu_bench_soc__DOT__fault = VL_RAND_RESET_I(1);
    vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_fault_i = VL_RAND_RESET_I(1);
    vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i = VL_RAND_RESET_I(32);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__pc = VL_RAND_RESET_I(32);
    for (int __Vi0 = 0; __Vi0 < 32; ++__Vi0) {
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[__Vi0] = VL_RAND_RESET_I(32);
    }
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__a = VL_RAND_RESET_I(32);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__b = VL_RAND_RESET_I(32);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__imm_i = VL_RAND_RESET_I(32);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__imm_s = VL_RAND_RESET_I(32);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__next_pc = VL_RAND_RESET_I(32);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result = VL_RAND_RESET_I(32);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__write_rd = VL_RAND_RESET_I(1);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = VL_RAND_RESET_I(1);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__halt_insn = VL_RAND_RESET_I(1);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__trap_insn = VL_RAND_RESET_I(1);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_address = VL_RAND_RESET_I(32);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hcfad85b3__0 = VL_RAND_RESET_I(1);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hd00717a1__0 = VL_RAND_RESET_I(1);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hc20cdb77__0 = VL_RAND_RESET_I(32);
    vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgTmp_h7d3c679f__0 = 0;
    vlSelf->__Vdly__rv32i_cpu_bench_soc__DOT__load_nibble = VL_RAND_RESET_I(3);
    vlSelf->__Vdly__rv32i_cpu_bench_soc__DOT__load_word = VL_RAND_RESET_I(14);
    vlSelf->__Vdly__rv32i_cpu_bench_soc__DOT__load_shift = VL_RAND_RESET_I(32);
    vlSelf->__Vtrigprevexpr___TOP____Vcellinp__rv32i_cpu_bench_soc__clk_i__0 = VL_RAND_RESET_I(1);
    vlSelf->__Vtrigprevexpr___TOP____Vcellinp__rv32i_cpu_bench_soc__rst_ni__0 = VL_RAND_RESET_I(1);
}
