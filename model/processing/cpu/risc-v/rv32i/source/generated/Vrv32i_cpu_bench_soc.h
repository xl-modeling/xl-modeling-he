// Verilated -*- SystemC -*-
// DESCRIPTION: Verilator output: Primary model header
//
// This header should be included by all source files instantiating the design.
// The class here is then constructed to instantiate the design.
// See the Verilator manual for examples.

#ifndef VERILATED_VRV32I_CPU_BENCH_SOC_H_
#define VERILATED_VRV32I_CPU_BENCH_SOC_H_  // guard

#include "systemc"
#include "verilated_sc.h"
#include "verilated.h"

class Vrv32i_cpu_bench_soc__Syms;
class Vrv32i_cpu_bench_soc___024root;

// This class is the main interface to the Verilated model
class alignas(VL_CACHE_LINE_BYTES) Vrv32i_cpu_bench_soc VL_NOT_FINAL : public ::sc_core::sc_module, public VerilatedModel {
  private:
    // Symbol table holding complete model state (owned by this class)
    Vrv32i_cpu_bench_soc__Syms* const vlSymsp;

  public:

    // PORTS
    // The application code writes and reads these signals to
    // propagate new values into/out from the Verilated model.
    sc_core::sc_in<bool> &clk_i;
    sc_core::sc_in<bool> &rst_ni;
    sc_core::sc_in<bool> &run_i;
    sc_core::sc_in<bool> &prog_we_i;
    sc_core::sc_in<sc_dt::sc_uint<4> > &prog_data_i;
    sc_core::sc_out<sc_dt::sc_uint<4> > &gpio_o;
    sc_core::sc_out<bool> &halted_o;
    sc_core::sc_out<bool> &trap_o;
    sc_core::sc_out<bool> &console_valid_o;
    sc_core::sc_out<sc_dt::sc_uint<8> > &console_data_o;
    sc_core::sc_out<sc_dt::sc_uint<32> > &result_o;

    // CELLS
    // Public to allow access to /* verilator public */ items.
    // Otherwise the application code can consider these internals.

    // Root instance pointer to allow access to model internals,
    // including inlined /* verilator public_flat_* */ items.
    Vrv32i_cpu_bench_soc___024root* const rootp;

    // CONSTRUCTORS
    SC_CTOR(Vrv32i_cpu_bench_soc);
    virtual ~Vrv32i_cpu_bench_soc();
  private:
    VL_UNCOPYABLE(Vrv32i_cpu_bench_soc);  ///< Copying not allowed

  public:
    // API METHODS
  private:
    void eval() { eval_step(); }
    void eval_step();
  public:
    void final();
    /// Are there scheduled events to handle?
    bool eventsPending();
    /// Returns time at next time slot. Aborts if !eventsPending()
    uint64_t nextTimeSlot();

    // Abstract methods from VerilatedModel
    const char* hierName() const override final;
    const char* modelName() const override final;
    unsigned threads() const override final;
    /// Prepare for cloning the model at the process level (e.g. fork in Linux)
    /// Release necessary resources. Called before cloning.
    void prepareClone() const;
    /// Re-init after cloning the model at the process level (e.g. fork in Linux)
    /// Re-allocate necessary resources. Called after cloning.
    void atClone() const;
};

#endif  // guard
