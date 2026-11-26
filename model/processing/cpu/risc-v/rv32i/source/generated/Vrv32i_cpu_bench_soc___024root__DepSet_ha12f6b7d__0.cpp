// Verilated -*- SystemC -*-
// DESCRIPTION: Verilator output: Design implementation internals
// See Vrv32i_cpu_bench_soc.h for the primary calling header

#include "Vrv32i_cpu_bench_soc__pch.h"
#include "Vrv32i_cpu_bench_soc___024root.h"

VL_INLINE_OPT void Vrv32i_cpu_bench_soc___024root___ico_sequent__TOP__0(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___ico_sequent__TOP__0\n"); );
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
    // Body
    VL_ASSIGN_ISI(1,vlSelf->__Vcellinp__rv32i_cpu_bench_soc__clk_i, vlSelf->clk_i);
    VL_ASSIGN_ISI(1,vlSelf->__Vcellinp__rv32i_cpu_bench_soc__rst_ni, vlSelf->rst_ni);
    VL_ASSIGN_ISI(1,vlSelf->__Vcellinp__rv32i_cpu_bench_soc__prog_we_i, vlSelf->prog_we_i);
    VL_ASSIGN_ISU(4,vlSelf->__Vcellinp__rv32i_cpu_bench_soc__prog_data_i, vlSelf->prog_data_i);
    VL_ASSIGN_ISI(1,vlSelf->__Vcellinp__rv32i_cpu_bench_soc__run_i, vlSelf->run_i);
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
        } else {
            vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal = 1U;
        }
    } else if ((0x20U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
        if ((0x10U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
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
    } else if ((8U & vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i)) {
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
                = (rv32i_cpu_bench_soc__DOT__rd >> 
                   (0x18U & (rv32i_cpu_bench_soc__DOT__u_core__DOT__address 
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

void Vrv32i_cpu_bench_soc___024root___eval_ico(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_ico\n"); );
    // Body
    if ((1ULL & vlSelf->__VicoTriggered.word(0U))) {
        Vrv32i_cpu_bench_soc___024root___ico_sequent__TOP__0(vlSelf);
    }
}

void Vrv32i_cpu_bench_soc___024root___eval_triggers__ico(Vrv32i_cpu_bench_soc___024root* vlSelf);

bool Vrv32i_cpu_bench_soc___024root___eval_phase__ico(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_phase__ico\n"); );
    // Init
    CData/*0:0*/ __VicoExecute;
    // Body
    Vrv32i_cpu_bench_soc___024root___eval_triggers__ico(vlSelf);
    __VicoExecute = vlSelf->__VicoTriggered.any();
    if (__VicoExecute) {
        Vrv32i_cpu_bench_soc___024root___eval_ico(vlSelf);
    }
    return (__VicoExecute);
}

void Vrv32i_cpu_bench_soc___024root___eval_act(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_act\n"); );
}

VL_INLINE_OPT void Vrv32i_cpu_bench_soc___024root___nba_sequent__TOP__0(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___nba_sequent__TOP__0\n"); );
    // Init
    CData/*4:0*/ __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v0;
    __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v0 = 0;
    IData/*31:0*/ __Vdlyvval__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v0;
    __Vdlyvval__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v0 = 0;
    CData/*0:0*/ __Vdlyvset__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v0;
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v0 = 0;
    CData/*0:0*/ __Vdlyvset__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v1;
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v1 = 0;
    CData/*0:0*/ __Vdlyvset__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v2;
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v2 = 0;
    // Body
    vlSelf->__Vdly__rv32i_cpu_bench_soc__DOT__load_shift 
        = vlSelf->rv32i_cpu_bench_soc__DOT__load_shift;
    vlSelf->__Vdly__rv32i_cpu_bench_soc__DOT__load_word 
        = vlSelf->rv32i_cpu_bench_soc__DOT__load_word;
    vlSelf->__Vdly__rv32i_cpu_bench_soc__DOT__load_nibble 
        = vlSelf->rv32i_cpu_bench_soc__DOT__load_nibble;
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v0 = 0U;
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v1 = 0U;
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v2 = 0U;
    if (vlSelf->__Vcellinp__rv32i_cpu_bench_soc__rst_ni) {
        if (((~ (IData)(vlSelf->__Vcellinp__rv32i_cpu_bench_soc__run_i)) 
             & (IData)(vlSelf->__Vcellinp__rv32i_cpu_bench_soc__prog_we_i))) {
            vlSelf->__Vdly__rv32i_cpu_bench_soc__DOT__load_shift 
                = (((IData)(vlSelf->__Vcellinp__rv32i_cpu_bench_soc__prog_data_i) 
                    << 0x1cU) | (vlSelf->rv32i_cpu_bench_soc__DOT__load_shift 
                                 >> 4U));
            vlSelf->__Vdly__rv32i_cpu_bench_soc__DOT__load_nibble 
                = (7U & ((IData)(1U) + (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__load_nibble)));
            if ((7U == (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__load_nibble))) {
                vlSelf->__Vdly__rv32i_cpu_bench_soc__DOT__load_word 
                    = (0x3fffU & ((IData)(1U) + (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__load_word)));
            }
        }
        if (((IData)(vlSelf->__Vcellinp__rv32i_cpu_bench_soc__run_i) 
             & (~ (IData)(vlSelf->__Vcellout__rv32i_cpu_bench_soc__halted_o)))) {
            vlSelf->rv32i_cpu_bench_soc__DOT__cycles 
                = (1ULL + vlSelf->rv32i_cpu_bench_soc__DOT__cycles);
        }
        if (((IData)(vlSelf->__Vcellinp__rv32i_cpu_bench_soc__run_i) 
             & (~ (IData)(vlSelf->__Vcellout__rv32i_cpu_bench_soc__halted_o)))) {
            if ((((((IData)(vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_fault_i) 
                    | (0U != (3U & vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__pc))) 
                   | (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal)) 
                  | (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__trap_insn)) 
                 | ((IData)(vlSelf->rv32i_cpu_bench_soc__DOT__dv) 
                    & (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__fault)))) {
                vlSelf->__Vcellout__rv32i_cpu_bench_soc__halted_o = 1U;
                vlSelf->__Vcellout__rv32i_cpu_bench_soc__trap_o = 1U;
            } else if (vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__halt_insn) {
                vlSelf->__Vcellout__rv32i_cpu_bench_soc__halted_o = 1U;
            } else {
                vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__pc 
                    = vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__next_pc;
                if (((IData)(vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__write_rd) 
                     & (0U != (0x1fU & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                        >> 7U))))) {
                    __Vdlyvval__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v0 
                        = vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__result;
                    __Vdlyvset__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v0 = 1U;
                    __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v0 
                        = (0x1fU & (vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i 
                                    >> 7U));
                }
            }
            __Vdlyvset__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v1 = 1U;
        }
        vlSelf->__Vcellout__rv32i_cpu_bench_soc__console_valid_o = 0U;
        if ((((IData)(vlSelf->rv32i_cpu_bench_soc__DOT__dv) 
              & (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__we)) 
             & (~ (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__fault)))) {
            if (((0x4000001U == (vlSelf->rv32i_cpu_bench_soc__DOT__da 
                                 >> 2U)) & (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__strobe))) {
                vlSelf->__Vcellout__rv32i_cpu_bench_soc__console_valid_o = 1U;
                vlSelf->__Vcellout__rv32i_cpu_bench_soc__console_data_o 
                    = (0xffU & vlSelf->rv32i_cpu_bench_soc__DOT__wd);
            }
            if (((0x4000004U == (vlSelf->rv32i_cpu_bench_soc__DOT__da 
                                 >> 2U)) & (0xfU == (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__strobe)))) {
                vlSelf->__Vcellout__rv32i_cpu_bench_soc__result_o 
                    = vlSelf->rv32i_cpu_bench_soc__DOT__wd;
            }
            if (((0x4000000U == (vlSelf->rv32i_cpu_bench_soc__DOT__da 
                                 >> 2U)) & (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__strobe))) {
                vlSelf->__Vcellout__rv32i_cpu_bench_soc__gpio_o 
                    = (0xfU & vlSelf->rv32i_cpu_bench_soc__DOT__wd);
            }
        }
    } else {
        vlSelf->__Vdly__rv32i_cpu_bench_soc__DOT__load_shift = 0U;
        vlSelf->__Vdly__rv32i_cpu_bench_soc__DOT__load_nibble = 0U;
        vlSelf->__Vdly__rv32i_cpu_bench_soc__DOT__load_word = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__cycles = 0ULL;
        vlSelf->__Vcellout__rv32i_cpu_bench_soc__console_valid_o = 0U;
        vlSelf->__Vcellout__rv32i_cpu_bench_soc__console_data_o = 0U;
        vlSelf->__Vcellout__rv32i_cpu_bench_soc__result_o = 0xffffffffU;
        vlSelf->__Vcellout__rv32i_cpu_bench_soc__gpio_o = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__pc = 0U;
        vlSelf->__Vcellout__rv32i_cpu_bench_soc__halted_o = 0U;
        vlSelf->__Vcellout__rv32i_cpu_bench_soc__trap_o = 0U;
        __Vdlyvset__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v2 = 1U;
    }
    if (__Vdlyvset__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v0) {
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[__Vdlyvdim0__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v0] 
            = __Vdlyvval__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v0;
    }
    if (__Vdlyvset__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v1) {
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0U] = 0U;
    }
    if (__Vdlyvset__rv32i_cpu_bench_soc__DOT__u_core__DOT__rf__v2) {
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[1U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[2U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[3U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[4U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[5U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[6U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[7U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[8U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[9U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0xaU] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0xbU] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0xcU] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0xdU] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0xeU] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0xfU] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x10U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x11U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x12U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x13U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x14U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x15U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x16U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x17U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x18U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x19U] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x1aU] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x1bU] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x1cU] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x1dU] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x1eU] = 0U;
        vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__rf[0x1fU] = 0U;
    }
    VL_ASSIGN_SII(1,vlSelf->console_valid_o, vlSelf->__Vcellout__rv32i_cpu_bench_soc__console_valid_o);
    VL_ASSIGN_SUI(8,vlSelf->console_data_o, vlSelf->__Vcellout__rv32i_cpu_bench_soc__console_data_o);
    VL_ASSIGN_SUI(32,vlSelf->result_o, vlSelf->__Vcellout__rv32i_cpu_bench_soc__result_o);
    VL_ASSIGN_SUI(4,vlSelf->gpio_o, vlSelf->__Vcellout__rv32i_cpu_bench_soc__gpio_o);
    VL_ASSIGN_SII(1,vlSelf->trap_o, vlSelf->__Vcellout__rv32i_cpu_bench_soc__trap_o);
    VL_ASSIGN_SII(1,vlSelf->halted_o, vlSelf->__Vcellout__rv32i_cpu_bench_soc__halted_o);
    vlSelf->rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_fault_i 
        = (0x10000U <= vlSelf->rv32i_cpu_bench_soc__DOT__u_core__DOT__pc);
}

VL_INLINE_OPT void Vrv32i_cpu_bench_soc___024root___nba_sequent__TOP__1(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___nba_sequent__TOP__1\n"); );
    // Init
    SData/*13:0*/ __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__imem__v0;
    __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__imem__v0 = 0;
    IData/*31:0*/ __Vdlyvval__rv32i_cpu_bench_soc__DOT__imem__v0;
    __Vdlyvval__rv32i_cpu_bench_soc__DOT__imem__v0 = 0;
    CData/*0:0*/ __Vdlyvset__rv32i_cpu_bench_soc__DOT__imem__v0;
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__imem__v0 = 0;
    SData/*13:0*/ __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v0;
    __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v0 = 0;
    CData/*4:0*/ __Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v0;
    __Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v0 = 0;
    CData/*7:0*/ __Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v0;
    __Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v0 = 0;
    CData/*0:0*/ __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v0;
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v0 = 0;
    SData/*13:0*/ __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v1;
    __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v1 = 0;
    CData/*4:0*/ __Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v1;
    __Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v1 = 0;
    CData/*7:0*/ __Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v1;
    __Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v1 = 0;
    CData/*0:0*/ __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v1;
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v1 = 0;
    SData/*13:0*/ __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v2;
    __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v2 = 0;
    CData/*4:0*/ __Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v2;
    __Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v2 = 0;
    CData/*7:0*/ __Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v2;
    __Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v2 = 0;
    CData/*0:0*/ __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v2;
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v2 = 0;
    SData/*13:0*/ __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v3;
    __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v3 = 0;
    CData/*4:0*/ __Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v3;
    __Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v3 = 0;
    CData/*7:0*/ __Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v3;
    __Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v3 = 0;
    CData/*0:0*/ __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v3;
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v3 = 0;
    // Body
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v0 = 0U;
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v1 = 0U;
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v2 = 0U;
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v3 = 0U;
    __Vdlyvset__rv32i_cpu_bench_soc__DOT__imem__v0 = 0U;
    if ((((((IData)(vlSelf->__Vcellinp__rv32i_cpu_bench_soc__rst_ni) 
            & (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__dv)) 
           & (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__we)) 
          & (~ (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__fault))) 
         & (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__ram_select))) {
        if ((1U & (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__strobe))) {
            __Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v0 
                = (0xffU & vlSelf->rv32i_cpu_bench_soc__DOT__wd);
            __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v0 = 1U;
            __Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v0 = 0U;
            __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v0 
                = (0x3fffU & ((vlSelf->rv32i_cpu_bench_soc__DOT__da 
                               - (IData)(0x10000U)) 
                              >> 2U));
        }
        if ((2U & (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__strobe))) {
            __Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v1 
                = (0xffU & (vlSelf->rv32i_cpu_bench_soc__DOT__wd 
                            >> 8U));
            __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v1 = 1U;
            __Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v1 = 8U;
            __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v1 
                = (0x3fffU & ((vlSelf->rv32i_cpu_bench_soc__DOT__da 
                               - (IData)(0x10000U)) 
                              >> 2U));
        }
        if ((4U & (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__strobe))) {
            __Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v2 
                = (0xffU & (vlSelf->rv32i_cpu_bench_soc__DOT__wd 
                            >> 0x10U));
            __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v2 = 1U;
            __Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v2 = 0x10U;
            __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v2 
                = (0x3fffU & ((vlSelf->rv32i_cpu_bench_soc__DOT__da 
                               - (IData)(0x10000U)) 
                              >> 2U));
        }
        if ((8U & (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__strobe))) {
            __Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v3 
                = (vlSelf->rv32i_cpu_bench_soc__DOT__wd 
                   >> 0x18U);
            __Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v3 = 1U;
            __Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v3 = 0x18U;
            __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v3 
                = (0x3fffU & ((vlSelf->rv32i_cpu_bench_soc__DOT__da 
                               - (IData)(0x10000U)) 
                              >> 2U));
        }
    }
    if (((((IData)(vlSelf->__Vcellinp__rv32i_cpu_bench_soc__rst_ni) 
           & (~ (IData)(vlSelf->__Vcellinp__rv32i_cpu_bench_soc__run_i))) 
          & (IData)(vlSelf->__Vcellinp__rv32i_cpu_bench_soc__prog_we_i)) 
         & (7U == (IData)(vlSelf->rv32i_cpu_bench_soc__DOT__load_nibble)))) {
        __Vdlyvval__rv32i_cpu_bench_soc__DOT__imem__v0 
            = (((IData)(vlSelf->__Vcellinp__rv32i_cpu_bench_soc__prog_data_i) 
                << 0x1cU) | (vlSelf->rv32i_cpu_bench_soc__DOT__load_shift 
                             >> 4U));
        __Vdlyvset__rv32i_cpu_bench_soc__DOT__imem__v0 = 1U;
        __Vdlyvdim0__rv32i_cpu_bench_soc__DOT__imem__v0 
            = vlSelf->rv32i_cpu_bench_soc__DOT__load_word;
    }
    if (__Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v0) {
        vlSelf->rv32i_cpu_bench_soc__DOT__dmem[__Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v0] 
            = (((~ ((IData)(0xffU) << (IData)(__Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v0))) 
                & vlSelf->rv32i_cpu_bench_soc__DOT__dmem
                [__Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v0]) 
               | (0xffffffffULL & ((IData)(__Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v0) 
                                   << (IData)(__Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v0))));
    }
    if (__Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v1) {
        vlSelf->rv32i_cpu_bench_soc__DOT__dmem[__Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v1] 
            = (((~ ((IData)(0xffU) << (IData)(__Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v1))) 
                & vlSelf->rv32i_cpu_bench_soc__DOT__dmem
                [__Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v1]) 
               | (0xffffffffULL & ((IData)(__Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v1) 
                                   << (IData)(__Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v1))));
    }
    if (__Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v2) {
        vlSelf->rv32i_cpu_bench_soc__DOT__dmem[__Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v2] 
            = (((~ ((IData)(0xffU) << (IData)(__Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v2))) 
                & vlSelf->rv32i_cpu_bench_soc__DOT__dmem
                [__Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v2]) 
               | (0xffffffffULL & ((IData)(__Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v2) 
                                   << (IData)(__Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v2))));
    }
    if (__Vdlyvset__rv32i_cpu_bench_soc__DOT__dmem__v3) {
        vlSelf->rv32i_cpu_bench_soc__DOT__dmem[__Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v3] 
            = (((~ ((IData)(0xffU) << (IData)(__Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v3))) 
                & vlSelf->rv32i_cpu_bench_soc__DOT__dmem
                [__Vdlyvdim0__rv32i_cpu_bench_soc__DOT__dmem__v3]) 
               | (0xffffffffULL & ((IData)(__Vdlyvval__rv32i_cpu_bench_soc__DOT__dmem__v3) 
                                   << (IData)(__Vdlyvlsb__rv32i_cpu_bench_soc__DOT__dmem__v3))));
    }
    if (__Vdlyvset__rv32i_cpu_bench_soc__DOT__imem__v0) {
        vlSelf->rv32i_cpu_bench_soc__DOT__imem[__Vdlyvdim0__rv32i_cpu_bench_soc__DOT__imem__v0] 
            = __Vdlyvval__rv32i_cpu_bench_soc__DOT__imem__v0;
    }
}

VL_INLINE_OPT void Vrv32i_cpu_bench_soc___024root___nba_sequent__TOP__2(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___nba_sequent__TOP__2\n"); );
    // Body
    vlSelf->rv32i_cpu_bench_soc__DOT__load_nibble = vlSelf->__Vdly__rv32i_cpu_bench_soc__DOT__load_nibble;
    vlSelf->rv32i_cpu_bench_soc__DOT__load_shift = vlSelf->__Vdly__rv32i_cpu_bench_soc__DOT__load_shift;
    vlSelf->rv32i_cpu_bench_soc__DOT__load_word = vlSelf->__Vdly__rv32i_cpu_bench_soc__DOT__load_word;
}

VL_INLINE_OPT void Vrv32i_cpu_bench_soc___024root___nba_comb__TOP__0(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___nba_comb__TOP__0\n"); );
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

void Vrv32i_cpu_bench_soc___024root___eval_nba(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_nba\n"); );
    // Body
    if ((1ULL & vlSelf->__VnbaTriggered.word(0U))) {
        Vrv32i_cpu_bench_soc___024root___nba_sequent__TOP__0(vlSelf);
    }
    if ((2ULL & vlSelf->__VnbaTriggered.word(0U))) {
        Vrv32i_cpu_bench_soc___024root___nba_sequent__TOP__1(vlSelf);
    }
    if ((1ULL & vlSelf->__VnbaTriggered.word(0U))) {
        Vrv32i_cpu_bench_soc___024root___nba_sequent__TOP__2(vlSelf);
    }
    if ((3ULL & vlSelf->__VnbaTriggered.word(0U))) {
        Vrv32i_cpu_bench_soc___024root___nba_comb__TOP__0(vlSelf);
    }
}

void Vrv32i_cpu_bench_soc___024root___eval_triggers__act(Vrv32i_cpu_bench_soc___024root* vlSelf);

bool Vrv32i_cpu_bench_soc___024root___eval_phase__act(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_phase__act\n"); );
    // Init
    VlTriggerVec<2> __VpreTriggered;
    CData/*0:0*/ __VactExecute;
    // Body
    Vrv32i_cpu_bench_soc___024root___eval_triggers__act(vlSelf);
    __VactExecute = vlSelf->__VactTriggered.any();
    if (__VactExecute) {
        __VpreTriggered.andNot(vlSelf->__VactTriggered, vlSelf->__VnbaTriggered);
        vlSelf->__VnbaTriggered.thisOr(vlSelf->__VactTriggered);
        Vrv32i_cpu_bench_soc___024root___eval_act(vlSelf);
    }
    return (__VactExecute);
}

bool Vrv32i_cpu_bench_soc___024root___eval_phase__nba(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_phase__nba\n"); );
    // Init
    CData/*0:0*/ __VnbaExecute;
    // Body
    __VnbaExecute = vlSelf->__VnbaTriggered.any();
    if (__VnbaExecute) {
        Vrv32i_cpu_bench_soc___024root___eval_nba(vlSelf);
        vlSelf->__VnbaTriggered.clear();
    }
    return (__VnbaExecute);
}

#ifdef VL_DEBUG
VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___dump_triggers__ico(Vrv32i_cpu_bench_soc___024root* vlSelf);
#endif  // VL_DEBUG
#ifdef VL_DEBUG
VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___dump_triggers__nba(Vrv32i_cpu_bench_soc___024root* vlSelf);
#endif  // VL_DEBUG
#ifdef VL_DEBUG
VL_ATTR_COLD void Vrv32i_cpu_bench_soc___024root___dump_triggers__act(Vrv32i_cpu_bench_soc___024root* vlSelf);
#endif  // VL_DEBUG

void Vrv32i_cpu_bench_soc___024root___eval(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval\n"); );
    // Init
    IData/*31:0*/ __VicoIterCount;
    CData/*0:0*/ __VicoContinue;
    IData/*31:0*/ __VnbaIterCount;
    CData/*0:0*/ __VnbaContinue;
    // Body
    __VicoIterCount = 0U;
    vlSelf->__VicoFirstIteration = 1U;
    __VicoContinue = 1U;
    while (__VicoContinue) {
        if (VL_UNLIKELY((0x64U < __VicoIterCount))) {
#ifdef VL_DEBUG
            Vrv32i_cpu_bench_soc___024root___dump_triggers__ico(vlSelf);
#endif
            VL_FATAL_MT("source/rtl/rv32i_cpu_bench_soc.sv", 2, "", "Input combinational region did not converge.");
        }
        __VicoIterCount = ((IData)(1U) + __VicoIterCount);
        __VicoContinue = 0U;
        if (Vrv32i_cpu_bench_soc___024root___eval_phase__ico(vlSelf)) {
            __VicoContinue = 1U;
        }
        vlSelf->__VicoFirstIteration = 0U;
    }
    __VnbaIterCount = 0U;
    __VnbaContinue = 1U;
    while (__VnbaContinue) {
        if (VL_UNLIKELY((0x64U < __VnbaIterCount))) {
#ifdef VL_DEBUG
            Vrv32i_cpu_bench_soc___024root___dump_triggers__nba(vlSelf);
#endif
            VL_FATAL_MT("source/rtl/rv32i_cpu_bench_soc.sv", 2, "", "NBA region did not converge.");
        }
        __VnbaIterCount = ((IData)(1U) + __VnbaIterCount);
        __VnbaContinue = 0U;
        vlSelf->__VactIterCount = 0U;
        vlSelf->__VactContinue = 1U;
        while (vlSelf->__VactContinue) {
            if (VL_UNLIKELY((0x64U < vlSelf->__VactIterCount))) {
#ifdef VL_DEBUG
                Vrv32i_cpu_bench_soc___024root___dump_triggers__act(vlSelf);
#endif
                VL_FATAL_MT("source/rtl/rv32i_cpu_bench_soc.sv", 2, "", "Active region did not converge.");
            }
            vlSelf->__VactIterCount = ((IData)(1U) 
                                       + vlSelf->__VactIterCount);
            vlSelf->__VactContinue = 0U;
            if (Vrv32i_cpu_bench_soc___024root___eval_phase__act(vlSelf)) {
                vlSelf->__VactContinue = 1U;
            }
        }
        if (Vrv32i_cpu_bench_soc___024root___eval_phase__nba(vlSelf)) {
            __VnbaContinue = 1U;
        }
    }
}

#ifdef VL_DEBUG
void Vrv32i_cpu_bench_soc___024root___eval_debug_assertions(Vrv32i_cpu_bench_soc___024root* vlSelf) {
    if (false && vlSelf) {}  // Prevent unused
    Vrv32i_cpu_bench_soc__Syms* const __restrict vlSymsp VL_ATTR_UNUSED = vlSelf->vlSymsp;
    VL_DEBUG_IF(VL_DBG_MSGF("+    Vrv32i_cpu_bench_soc___024root___eval_debug_assertions\n"); );
}
#endif  // VL_DEBUG
