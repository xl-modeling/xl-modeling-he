// ConvertChip transaction model, R01-R34; fixed extensions are included unchanged.
// i2c: one message, 7-bit address, ID+payload writes / result reads; I2cExt
// describes the current START and eventual STOP. No STOP keeps the frame open.
// spi: mask address, MOSI bytes and SpiExt; called once at CS release.
// rst_n is active low, addr_pins latch once; CS and IRQ are active low.
// b_transport consumes delay and advances time itself; caller must be a thread.
// Untimed waits use delta cycles to retain concurrent ordering, with zero time.
#ifndef CONVERTCHIP_H
#define CONVERTCHIP_H
#include "convertchip_ext.h"
#include "../../../../protocols/i2c.h"
#include <systemc>
#include <tlm_utils/simple_target_socket.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

class ConvertChip : public sc_core::sc_module {
public:
    tlm_utils::simple_target_socket<ConvertChip> i2c{"i2c"}; // R03: I2C target, one message per call.
    tlm_utils::simple_initiator_socket<ConvertChip> spi{"spi"}; // R17-R22: one full duplex CS interval.
    sc_core::sc_in<bool> rst_n{"rst_n"}; // R02/R31: asynchronous assertion.
    sc_core::sc_in<sc_dt::sc_uint<3>> addr_pins{"addr_pins"}; // R02: sampled once after reset release.
    sc_core::sc_out<sc_dt::sc_uint<3>> spi_csb{"spi_csb"}; // R17/R34: active low mask.
    sc_core::sc_out<bool> irq_n{"irq_n"}; // R30/R34: open drain represented by bool.
    struct Status {
        bool ready; // R03: address_valid && bus_ready, not address ACK eligibility.
        bool busy; // R15: transaction_manager not IDLE.
        unsigned address; // R02/R03: prefix plus latched pins.
        unsigned spi_config; // R16: retained configuration bits.
        bool result_valid; // R08/R24/R25: shields uninitialized RAM.
        unsigned result_length; // R08/R22/R24: published result length.
        bool irq_asserted; // R30: retained interrupt.
        bool idle_mode; // R05/R23: disables only SPI start.
        bool spi_ready; // R18/R22: engine IDLE, including the independent GAP.
        std::string spi_phase; // R21/R22: idle/preload/setup/shift/hold/gap, read-only timing observation.
    };
    SC_HAS_PROCESS(ConvertChip);
    ConvertChip(sc_core::sc_module_name name, const std::string& config_file); // R01: validate and load all parameters.
    std::string get_name() const; // R01: JSON metadata.
    double get_version() const; // R01: JSON metadata.
    double get_latency() const; // R21: documented N=1,H=8 reference, ns.
    Status status() const; // R02-R05/R15/R22-R30: read only, no time advance.

private:
    nlohmann::json cfg_; // R01: validated parameter values, never a scenario/oracle.
    bool timed_ = true; // R01: time abstraction chosen by JSON.
    double sys_hz_ = 0; // R01: fixed RTL system frequency.
    double scl_cycles_ = 0; // R03: external SCL period in system cycles.
    double low_cycles_ = 0; // R03: master timing convention, external to RTL.
    double high_cycles_ = 0; // R03: master timing convention, external to RTL.
    unsigned generation_ = 0; // R31: invalidates every interrupted wait.
    Status state_{}; // R02-R31: externally observable retained state.
    unsigned csb_ = 0; // R17/R34: value written by the sole port driver.
    bool irq_set_ = false; // R30: pending IRQ set, wins over clear in the same update.
    bool irq_clear_ = false; // R29/R30: pending read/F1 clear request.
    std::vector<uint8_t> ram_; // R09/R20/R33: single buffer, not cleared on reset.
    std::shared_ptr<const interconnect::i2c::ControllerSession> open_session_;
    bool bus_open_ = false; // R13: next message must begin with repeated START.
    bool receiving_ = false; // R06/R12: active write frame.
    bool have_id_ = false; // R06: accepted Function ID exists.
    bool invalid_ = false; // R10/R14: sticky invalid frame until boundary.
    unsigned function_ = 0; // R06: accepted ID.
    unsigned staging_ = 0; // R11/R16: local F0 byte, outside RAM.
    unsigned length_ = 0; // R09: accepted payload bytes only.
    bool read_active_ = false; // R27/R28: survives a missing STOP until next START.
    bool read_complete_ = false; // R27/R28: at least one byte fully shifted.
    struct Request {
        bool valid = false; // R12: STOP validation result.
        unsigned function = 0; // R15: submission snapshot.
        unsigned config = 0; // R15/R16: submitted staging byte.
        unsigned length = 0; // R15: already received bytes, not TLM total length.
    };
    Request request_; // R12/R15: manager submission latch.
    Request spi_request_; // R18: engine transfer snapshot.
    unsigned spi_config_ = 0; // R18: engine latched config, distinct from manager config.
    sc_core::sc_event reset_event_; // R31: interrupts all timed and delta waits.
    sc_core::sc_event submit_event_; // R12: STOP schedules manager.
    sc_core::sc_event spi_event_; // R18: independent SPI engine handshake.
    sc_core::sc_event outputs_event_; // R30/R34: serialize signal writes.
    double p(const char* key) const; // R01: numeric JSON parameter accessor.
    unsigned u(const char* key) const; // R01: unsigned JSON parameter accessor.
    bool is_spi(unsigned id) const; // R06/R17: exactly the supported mask IDs.
    bool supported(unsigned id) const; // R06: RTL supported IDs only.
    bool pause(double cycles, unsigned generation); // R02/R21/R31: cycles/sys_hz, reset aware; zero time in functional mode.
    void reset_assert(); // R02/R31: cancel both engines and clear visible state, preserve RAM.
    void reset_release(); // R02/R03: independent reset synchronizer and address initialization.
    void drive_outputs(); // R17/R30/R34: sole SystemC writer of output ports.
    void discard_bus_session();
    void clear_frame(); // R13/R31: discard staging without rolling back RAM/result invalidation.
    bool receive_byte(uint8_t byte); // R06-R11: decide ACK from received prefix only.
    void end_read(); // R27-R30: only a completed byte can clear IRQ.
    void transport(tlm::tlm_generic_payload& tx, sc_core::sc_time& delay); // R03-R16/R25-R31: bytewise I2C frontend.
    void manager_thread(); // R12/R15/R16/R22-R24: delayed validation and result publication.
    void spi_thread(); // R17-R22/R31/R33: preload, establish, shift, hold, publish, GAP.
};
#endif
