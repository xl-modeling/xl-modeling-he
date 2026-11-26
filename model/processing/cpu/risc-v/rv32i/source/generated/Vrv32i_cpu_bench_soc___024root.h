// Verilated -*- SystemC -*-
// DESCRIPTION: Verilator output: Design internal header
// See Vrv32i_cpu_bench_soc.h for the primary calling header

#ifndef VERILATED_VRV32I_CPU_BENCH_SOC___024ROOT_H_
#define VERILATED_VRV32I_CPU_BENCH_SOC___024ROOT_H_  // guard

#include "systemc"
#include "verilated_sc.h"
#include "verilated.h"


class Vrv32i_cpu_bench_soc__Syms;

class alignas(VL_CACHE_LINE_BYTES) Vrv32i_cpu_bench_soc___024root final : public VerilatedModule {
  public:

    // DESIGN SPECIFIC STATE
    CData/*0:0*/ __Vcellinp__rv32i_cpu_bench_soc__rst_ni;
    CData/*0:0*/ __Vcellinp__rv32i_cpu_bench_soc__clk_i;
    CData/*7:0*/ __Vcellout__rv32i_cpu_bench_soc__console_data_o;
    CData/*0:0*/ __Vcellout__rv32i_cpu_bench_soc__console_valid_o;
    CData/*0:0*/ __Vcellout__rv32i_cpu_bench_soc__trap_o;
    CData/*0:0*/ __Vcellout__rv32i_cpu_bench_soc__halted_o;
    CData/*3:0*/ __Vcellout__rv32i_cpu_bench_soc__gpio_o;
    CData/*3:0*/ __Vcellinp__rv32i_cpu_bench_soc__prog_data_i;
    CData/*0:0*/ __Vcellinp__rv32i_cpu_bench_soc__prog_we_i;
    CData/*0:0*/ __Vcellinp__rv32i_cpu_bench_soc__run_i;
    CData/*2:0*/ rv32i_cpu_bench_soc__DOT__load_nibble;
    CData/*0:0*/ rv32i_cpu_bench_soc__DOT__dv;
    CData/*0:0*/ rv32i_cpu_bench_soc__DOT__we;
    CData/*3:0*/ rv32i_cpu_bench_soc__DOT__strobe;
    CData/*0:0*/ rv32i_cpu_bench_soc__DOT__ram_select;
    CData/*0:0*/ rv32i_cpu_bench_soc__DOT__fault;
    CData/*0:0*/ rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_fault_i;
    CData/*0:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__write_rd;
    CData/*0:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__illegal;
    CData/*0:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__halt_insn;
    CData/*0:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__trap_insn;
    CData/*0:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hcfad85b3__0;
    CData/*0:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hd00717a1__0;
    CData/*4:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgTmp_h7d3c679f__0;
    CData/*2:0*/ __Vdly__rv32i_cpu_bench_soc__DOT__load_nibble;
    CData/*0:0*/ __VstlFirstIteration;
    CData/*0:0*/ __VicoFirstIteration;
    CData/*0:0*/ __Vtrigprevexpr___TOP____Vcellinp__rv32i_cpu_bench_soc__clk_i__0;
    CData/*0:0*/ __Vtrigprevexpr___TOP____Vcellinp__rv32i_cpu_bench_soc__rst_ni__0;
    CData/*0:0*/ __VactContinue;
    SData/*13:0*/ rv32i_cpu_bench_soc__DOT__load_word;
    SData/*13:0*/ __Vdly__rv32i_cpu_bench_soc__DOT__load_word;
    IData/*31:0*/ __Vcellout__rv32i_cpu_bench_soc__result_o;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__load_shift;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__da;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__wd;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT____Vcellinp__u_core__imem_rdata_i;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__pc;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__a;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__b;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__imm_i;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__imm_s;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__next_pc;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__result;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT__bus_address;
    IData/*31:0*/ rv32i_cpu_bench_soc__DOT__u_core__DOT____VdfgExtracted_hc20cdb77__0;
    IData/*31:0*/ __Vdly__rv32i_cpu_bench_soc__DOT__load_shift;
    IData/*31:0*/ __VactIterCount;
    QData/*63:0*/ rv32i_cpu_bench_soc__DOT__cycles;
    VlUnpacked<IData/*31:0*/, 16384> rv32i_cpu_bench_soc__DOT__imem;
    VlUnpacked<IData/*31:0*/, 16384> rv32i_cpu_bench_soc__DOT__dmem;
    VlUnpacked<IData/*31:0*/, 32> rv32i_cpu_bench_soc__DOT__u_core__DOT__rf;
    sc_core::sc_in<bool> clk_i;
    sc_core::sc_in<bool> rst_ni;
    sc_core::sc_in<bool> run_i;
    sc_core::sc_in<bool> prog_we_i;
    sc_core::sc_in<sc_dt::sc_uint<4> > prog_data_i;
    sc_core::sc_out<sc_dt::sc_uint<4> > gpio_o;
    sc_core::sc_out<bool> halted_o;
    sc_core::sc_out<bool> trap_o;
    sc_core::sc_out<bool> console_valid_o;
    sc_core::sc_out<sc_dt::sc_uint<8> > console_data_o;
    sc_core::sc_out<sc_dt::sc_uint<32> > result_o;
    VlTriggerVec<1> __VstlTriggered;
    VlTriggerVec<1> __VicoTriggered;
    VlTriggerVec<2> __VactTriggered;
    VlTriggerVec<2> __VnbaTriggered;

    // INTERNAL VARIABLES
    Vrv32i_cpu_bench_soc__Syms* const vlSymsp;

    // CONSTRUCTORS
    Vrv32i_cpu_bench_soc___024root(Vrv32i_cpu_bench_soc__Syms* symsp, const char* v__name);
    ~Vrv32i_cpu_bench_soc___024root();
    VL_UNCOPYABLE(Vrv32i_cpu_bench_soc___024root);

    // INTERNAL METHODS
    void __Vconfigure(bool first);
};


#endif  // guard
