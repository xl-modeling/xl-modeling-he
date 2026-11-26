// Verilated -*- SystemC -*-
// DESCRIPTION: Verilator output: Symbol table implementation internals

#include "Vrv32i_cpu_bench_soc__pch.h"
#include "Vrv32i_cpu_bench_soc.h"
#include "Vrv32i_cpu_bench_soc___024root.h"

// FUNCTIONS
Vrv32i_cpu_bench_soc__Syms::~Vrv32i_cpu_bench_soc__Syms()
{
}

Vrv32i_cpu_bench_soc__Syms::Vrv32i_cpu_bench_soc__Syms(VerilatedContext* contextp, const char* namep, Vrv32i_cpu_bench_soc* modelp)
    : VerilatedSyms{contextp}
    // Setup internal state of the Syms class
    , __Vm_modelp{modelp}
    // Setup module instances
    , TOP{this, namep}
{
    // Configure time unit / time precision
    _vm_contextp__->timeunit(-12);
    _vm_contextp__->timeprecision(-12);
    // Setup each module's pointers to their submodules
    // Setup each module's pointer back to symbol table (for public functions)
    TOP.__Vconfigure(true);
}
