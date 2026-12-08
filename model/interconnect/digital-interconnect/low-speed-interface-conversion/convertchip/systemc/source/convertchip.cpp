#include "../../../../protocols/i2c.h"
#include "convertchip.h"
#include "../../../../protocols/spi.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>
using namespace sc_core;

// R01: validate types, declared ranges, and the fixed product identity.
ConvertChip::ConvertChip(sc_module_name name, const std::string& config_file) : sc_module(name) {
    std::ifstream input(config_file);
    if (!input) throw std::runtime_error("Cannot open ConvertChip JSON: " + config_file);
    nlohmann::json document; input >> document;
    for (auto it = document.begin(); it != document.end(); ++it) {
        const auto& item = it.value();
        if (!item.contains("type") || !item.contains("editable") || !item.contains("source") || !item.contains("value") ||
            !item.at("source").is_string() || item.at("source").get<std::string>().empty() || !item.at("editable").is_boolean())
            throw std::invalid_argument("Incomplete parameter: " + it.key());
        const auto& v = item.at("value");
        std::string type = item.at("type");
        bool correct = type == "string" ? v.is_string() : type == "bool" ? v.is_boolean() :
            type == "int" ? v.is_number_integer() : type == "float" ? v.is_number() :
            type == "int_array" || type == "ports" ? v.is_array() : false;
        if (!correct) throw std::invalid_argument("Parameter type: " + it.key());
        if (type == "int_array") for (const auto& x : v)
            if (!x.is_number_integer()) throw std::invalid_argument("Integer array: " + it.key());
        if (item.contains("valid_range")) {
            double lo = item.at("valid_range").at(0), hi = item.at("valid_range").at(1);
            auto check = [&](const nlohmann::json& number) {
                if (!number.is_number() || !std::isfinite(number.get<double>()) || number.get<double>() < lo || number.get<double>() > hi)
                    throw std::invalid_argument("Parameter range: " + it.key());
            };
            if (v.is_array()) { for (const auto& x : v) check(x); } else check(v);
        }
        if (item.contains("element_ranges")) {
            const auto& ranges = item.at("element_ranges");
            if (!v.is_array() || v.size() != ranges.size()) throw std::invalid_argument("Array shape: " + it.key());
            for (size_t i = 0; i < v.size(); ++i) {
                double number = v.at(i), lo = ranges.at(i).at(0), hi = ranges.at(i).at(1);
                if (number < lo || number > hi) throw std::invalid_argument("Fixed array element: " + it.key());
            }
        }
        cfg_[it.key()] = v;
    }
    // R01-R31: require all used fields at construction, including delayed paths.
    for (const char* key : {"buffer_depth","num_cs","address_prefix","spi_id_min","spi_id_max",
        "function_config","function_irq_clear","function_idle","function_info","config_mask",
        "speed_mask","cpha_bit","cpol_bit","order_bit","reset_config","bits_per_byte",
        "i2c_clocks_per_byte","spi_edges_per_byte","stop_sync_cycles","stop_to_submit_cycles",
        "validate_cycles","config_wait_cycles","spi_preload_cycles","spi_handshake_cycles",
        "bus_stop_to_cs_cycles","spi_setup_half_periods","spi_hold_half_periods","spi_gap_half_periods",
        "publish_cycles","info_write_cycles","manager_poll_cycles","reset_release_cycles","address_latch_cycles","ready_cycles",
        "address_sample_sync_cycles","byte_accept_sync_cycles","read_nack_clear_cycles",
        "read_boundary_clear_cycles","latency","i2c_low_fraction","i2c_low_fraction_100k"}) (void)p(key);
    if (cfg_.at("name") != "convertchip" || cfg_.at("version") != 0.1 ||
        cfg_.at("category") != "Interconnect-Digital-InterfaceConversion-LowSpeedInterfaceConversion")
        throw std::invalid_argument("ConvertChip identity mismatch");
    if (u("i2c_clock") != 100000 && u("i2c_clock") != 400000)
        throw std::invalid_argument("i2c_clock must be 100000 or 400000");
    if (cfg_.at("half_period_cycles").size() != u("speed_mask") + 1 ||
        cfg_.at("info_data").empty() || cfg_.at("info_data").size() > u("buffer_depth") ||
        !cfg_.at("ports").is_array()) throw std::invalid_argument("Invalid array shape");
    timed_ = cfg_.at("timing_enabled"); sys_hz_ = p("system_clock");
    scl_cycles_ = sys_hz_ / p("i2c_clock");
    low_cycles_ = scl_cycles_ * p(u("i2c_clock") == 100000 ? "i2c_low_fraction_100k" : "i2c_low_fraction");
    high_cycles_ = scl_cycles_ - low_cycles_;
    ram_.resize(u("buffer_depth")); // C++ storage value is never observable before result_valid.
    csb_ = (1u << u("num_cs")) - 1;
    irq_set_ = irq_clear_ = false;
    state_.address = u("address_prefix"); state_.spi_phase = "idle"; state_.spi_ready = true;
    i2c.register_b_transport(this, &ConvertChip::transport);
    SC_METHOD(reset_assert); sensitive << rst_n.neg();
    SC_THREAD(reset_release);
    SC_THREAD(manager_thread);
    SC_THREAD(spi_thread);
    SC_METHOD(drive_outputs); sensitive << outputs_event_;
}

// R01: the JSON is the single parameter source.
double ConvertChip::p(const char* key) const { return cfg_.at(key).get<double>(); }
// R01: integer fields are validated before use.
unsigned ConvertChip::u(const char* key) const { return cfg_.at(key).get<unsigned>(); }
// R01: required metadata accessors have no side effects.
std::string ConvertChip::get_name() const { return cfg_.at("name"); }
// R01: required metadata accessor.
double ConvertChip::get_version() const { return p("version"); }
// R21: N=1,H=8, bus_stop to CS up, per stage-two decision 5.
double ConvertChip::get_latency() const { return p("latency"); }
// R02-R05/R15/R22-R30: copy the actual model state without scheduling anything.
ConvertChip::Status ConvertChip::status() const { return state_; }
// R06/R17: SPI IDs are the RTL's three-bit nonzero mask range.
bool ConvertChip::is_spi(unsigned id) const { return id >= u("spi_id_min") && id <= u("spi_id_max"); }
// R06: no handbook-only functions are recognized.
bool ConvertChip::supported(unsigned id) const {
    return is_spi(id) || id == u("function_config") || id == u("function_irq_clear") || id == u("function_idle") || id == u("function_info");
}

// R02/R21/R31: time = cycles / system_clock. Each wait also listens for reset.
// Functional mode assigns one half-cycle to one delta, retaining engine overlap
// while sc_time_stamp() remains unchanged. Delta count is not device time.
bool ConvertChip::pause(double cycles, unsigned generation) {
    if (generation != generation_ || !rst_n.read()) return false;
    if (timed_) wait(sc_time(cycles / sys_hz_, SC_SEC), reset_event_);
    else {
        auto end = sc_delta_count() + static_cast<uint64_t>(std::llround(2 * cycles));
        do { wait(SC_ZERO_TIME, reset_event_); } while (sc_delta_count() < end && generation == generation_ && rst_n.read());
    }
    return generation == generation_ && rst_n.read();
}

// R13/R31: never roll back a received payload or an invalidated old result.
void ConvertChip::clear_frame() {
    receiving_ = have_id_ = invalid_ = false; function_ = staging_ = length_ = 0;
}
// R02/R31: assertion is asynchronous; RAM deliberately has no reset assignment.
void ConvertChip::reset_assert() {
    if (rst_n.read()) return;
    ++generation_; reset_event_.notify(SC_ZERO_TIME);
    submit_event_.cancel(); spi_event_.cancel();
    state_ = {}; state_.address = u("address_prefix"); state_.spi_config = u("reset_config");
    state_.spi_ready = true; state_.spi_phase = "idle";
    csb_ = (1u << u("num_cs")) - 1;
    irq_set_ = irq_clear_ = false;
    discard_bus_session();
    outputs_event_.notify(SC_ZERO_TIME);
}
// Abandon an incomplete transport without a STOP or a device reset.
void ConvertChip::discard_bus_session() {
    open_session_.reset();
    bus_open_ = read_active_ = read_complete_ = false;
    clear_frame();
}
// R02/R03: measured relative release/latch/ready times for the fixed input phase.
void ConvertChip::reset_release() {
    while (true) {
        wait(rst_n.posedge_event()); unsigned g = generation_;
        if (!pause(p("reset_release_cycles"), g)) continue;
        if (!pause(p("address_latch_cycles") - p("reset_release_cycles"), g)) continue;
        state_.address = u("address_prefix") | addr_pins.read().to_uint();
        if (!pause(p("ready_cycles") - p("address_latch_cycles"), g)) continue;
        state_.ready = true;
    }
}
// R17/R30/R34: a single SystemC process owns both output signals.
void ConvertChip::drive_outputs() {
    if (!rst_n.read()) state_.irq_asserted = false;
    else if (irq_set_) state_.irq_asserted = true;
    else if (irq_clear_) state_.irq_asserted = false;
    irq_set_ = irq_clear_ = false;
    spi_csb.write(csb_); irq_n.write(!state_.irq_asserted);
}

// R06-R11: only the received byte and accepted prefix determine its ACK.
bool ConvertChip::receive_byte(uint8_t byte) {
    bool ack = receiving_ && !invalid_ && (!have_id_ ? supported(byte) :
        is_spi(function_) ? length_ < u("buffer_depth") : function_ == u("function_config") && length_ == 0);
    if (!ack) { invalid_ = true; return false; }
    if (!have_id_) {
        have_id_ = true; function_ = byte;
        if (is_spi(function_)) { state_.result_valid = false; state_.result_length = 0; }
    } else {
        if (is_spi(function_)) ram_.at(length_) = byte;
        else if (function_ == u("function_config")) staging_ = byte;
        ++length_;
    }
    return true;
}
// R27-R30: result bytes remain available after read_end.
void ConvertChip::end_read() {
    if (read_active_ && read_complete_) { irq_clear_ = true; outputs_event_.notify(SC_ZERO_TIME); }
    read_active_ = read_complete_ = false;
}

// R03-R16/R25-R31: bytewise frontend. Length controls iteration/truncation only.
void ConvertChip::transport(tlm::tlm_generic_payload& tx, sc_time& delay) {
    auto* shared = tx.get_extension<interconnect::i2c::Extension>();
    if (shared) interconnect::i2c::consume_delay(delay);
    if (!interconnect::i2c::valid(tx, true)) return;
    if (open_session_ && open_session_->is_cancelled()) discard_bus_session();
    if (shared && shared->session && shared->session->is_cancelled()) {
        tx.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
        return;
    }
    // RTL calibration applies to the model's selected 100 or 400 kHz clock only.
    if (shared && timed_ && shared->clock_hz && shared->clock_hz != p("i2c_clock")) {
        tx.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE);
        return;
    }
    if (shared && interconnect::i2c::split_write_read(tx, delay, [this](auto& phase, auto& time) {
        transport(phase, time);
    })) return;
    convertchip::I2cExt fallback;
    auto* e = tx.get_extension<convertchip::I2cExt>();
    if (!e) {
        e = &fallback;
        if (shared) {
            e->stop = shared->stop;
            e->repeated_start = shared->repeated_start;
            e->last_ack = shared->last_ack;
            e->bits_in_last_byte = shared->bits_in_last_byte;
        }
    }
    if (shared) shared->target_clocked = timed_; // RTL frontend advances its own calibrated timeline.
    e->addr_acked = false; e->data_acked = 0;
    tx.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
    unsigned g = generation_, bits = u("bits_per_byte");
    if (!tx.is_read() && !tx.is_write()) { tx.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE); return; }
    if (e->bits_in_last_byte < 1 || e->bits_in_last_byte > bits || (tx.get_data_length() && !tx.get_data_ptr())) {
        tx.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return;
    }
    if (shared && e->repeated_start != bus_open_) {
        tx.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE);
        return;
    }
    if (e->repeated_start != bus_open_) throw std::invalid_argument("I2cExt repeated_start does not match previous STOP");
    if (delay != SC_ZERO_TIME && timed_) { wait(delay, reset_event_); delay = SC_ZERO_TIME; if (g != generation_ || !rst_n.read()) return; }
    delay = SC_ZERO_TIME;
    // Master framing: low + high + high before address; measured in the golden harness.
    if (!pause(low_cycles_ + high_cycles_, g)) return;
    double boundary = p("stop_sync_cycles") + p("read_boundary_clear_cycles");
    if (!pause(boundary, g)) return;
    if (e->repeated_start) { end_read(); clear_frame(); }
    if (!pause(high_cycles_ - boundary, g)) return;
    double byte_cycles = p("i2c_clocks_per_byte") * scl_cycles_;
    double address_sample = (bits - 1) * scl_cycles_ + low_cycles_ + p("address_sample_sync_cycles");
    if (!pause(address_sample, g)) return;
    bool match = state_.ready && tx.get_address() == state_.address;
    if (match) state_.idle_mode = false; // R05 also on a NACKed matched read.
    e->addr_acked = match && !state_.busy && (!tx.is_read() || state_.result_valid);
    if (!pause(byte_cycles - address_sample, g)) return;
    bool failed = false;
    if (e->addr_acked) {
        if (tx.is_write()) { clear_frame(); receiving_ = true; }
        else { read_active_ = true; read_complete_ = false; }
        for (unsigned i = 0; i < tx.get_data_length(); ++i) {
            bool partial = i + 1 == tx.get_data_length() && e->bits_in_last_byte < bits;
            if (partial) {
                double duration = e->bits_in_last_byte * scl_cycles_;
                if (tx.is_write()) duration += e->bits_in_last_byte * low_cycles_;
                if (!pause(duration, g)) { failed = true; break; }
                if (tx.is_write()) { invalid_ = true; failed = true; }
                else { unsigned index = std::min(i, u("buffer_depth")); tx.get_data_ptr()[i] = index < state_.result_length ? ram_.at(index) : 0; }
                break;
            }
            if (tx.is_write()) {
                double accepted_at = byte_cycles - high_cycles_ + p("byte_accept_sync_cycles");
                if (!pause(accepted_at, g)) { failed = true; break; }
                bool ack = receive_byte(tx.get_data_ptr()[i]);
                if (ack) ++e->data_acked; else failed = true;
                if (!pause(byte_cycles - accepted_at, g)) { failed = true; break; }
            } else {
                // R27: complete after eight bits; R29: NACK clears at ninth rise.
                if (!pause(bits * scl_cycles_, g)) { failed = true; break; }
                unsigned index = std::min(i, u("buffer_depth"));
                tx.get_data_ptr()[i] = index < state_.result_length ? ram_.at(index) : 0;
                ++e->data_acked; read_complete_ = true;
                bool nack = i + 1 == tx.get_data_length() && !e->last_ack;
                double clear_at = low_cycles_ + p("read_nack_clear_cycles");
                if (!pause(clear_at, g)) { failed = true; break; }
                if (nack) end_read();
                if (!pause(scl_cycles_ - clear_at, g)) { failed = true; break; }
            }
        }
    }
    if (g != generation_ || !rst_n.read()) { tx.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
    if (e->stop && !pause(scl_cycles_, g)) { tx.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
    if (shared && shared->session && shared->session->is_cancelled()) {
        discard_bus_session();
        tx.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
        return;
    }
    if (e->stop) {
        // Return at physical STOP. Synchronization/validation happen independently.
        bool submit = receiving_ && have_id_;
        if (submit) {
            request_ = {!invalid_ && (is_spi(function_) ? length_ != 0 :
                function_ == u("function_config") ? length_ == 1 : length_ == 0), function_, staging_, length_};
            submit_event_.notify(SC_ZERO_TIME);
        }
        // A read boundary may clear IRQ after STOP synchronization, even without a NACK.
        // The manager thread handles this separately from command submission.
        if (read_active_) submit_event_.notify(SC_ZERO_TIME);
        clear_frame();
    }
    // NACK is a byte response, not a STOP. A different device may have ACKed
    // the same physical segment. The master owns the next START/STOP or abort.
    bus_open_ = !e->stop;
    open_session_ = bus_open_ && shared ? shared->session : nullptr;
    if (shared && (!e->addr_acked || failed)) shared->nack_at = e->addr_acked ? int(e->data_acked + 1) : 0;
    tx.set_response_status(!e->addr_acked ? tlm::TLM_ADDRESS_ERROR_RESPONSE : failed ? tlm::TLM_GENERIC_ERROR_RESPONSE : tlm::TLM_OK_RESPONSE);
}

// R12/R15/R16/R22-R24: manager and SPI are independent hardware engines.
void ConvertChip::manager_thread() {
    while (true) {
        wait(submit_event_); unsigned g = generation_; Request r = request_; request_ = {};
        if (!pause(p("stop_sync_cycles"), g)) continue;
        if (read_active_) {
            if (!pause(p("read_boundary_clear_cycles"), g)) continue;
            end_read(); continue;
        }
        if (!r.function) continue;
        if (!pause(p("stop_to_submit_cycles"), g)) continue;
        state_.busy = true;
        if (!pause(p("validate_cycles"), g)) continue;
        if (!r.valid) { state_.busy = false; continue; }
        if (is_spi(r.function)) {
            while (!state_.spi_ready) { if (!pause(p("manager_poll_cycles"), g)) break; }
            if (g != generation_ || !rst_n.read()) continue;
            if (!pause(p("spi_handshake_cycles"), g)) continue;
            spi_request_ = r; spi_config_ = state_.spi_config; state_.spi_ready = false;
            spi_event_.notify(SC_ZERO_TIME);
        } else if (r.function == u("function_config")) {
            state_.spi_config = r.config & u("config_mask");
            if (!pause(p("config_wait_cycles"), g)) continue;
            state_.busy = false;
        } else if (r.function == u("function_irq_clear")) {
            irq_clear_ = true; outputs_event_.notify(SC_ZERO_TIME); state_.busy = false;
        } else if (r.function == u("function_idle")) {
            state_.idle_mode = true; state_.busy = false;
        } else if (r.function == u("function_info")) {
            state_.result_valid = false; state_.result_length = 0;
            auto info = cfg_.at("info_data").get<std::vector<uint8_t>>();
            bool aborted = false;
            for (unsigned i = 0; i < info.size(); ++i) {
                if (!pause(p("info_write_cycles"), g)) { aborted = true; break; }
                ram_.at(i) = info[i];
            }
            if (!aborted) { state_.result_valid = true; state_.result_length = info.size(); state_.busy = false; }
        }
    }
}

// R17-R22/R31/R33: RAM overlaps shifting; only the initial preload adds latency.
void ConvertChip::spi_thread() {
    while (true) {
        wait(spi_event_); unsigned g = generation_; Request r = spi_request_;
        unsigned config = spi_config_, h = cfg_.at("half_period_cycles").at(config & u("speed_mask"));
        std::vector<uint8_t> tx_bytes(ram_.begin(), ram_.begin() + r.length);
        state_.spi_phase = "preload";
        if (!pause(p("spi_preload_cycles"), g)) continue;
        csb_ = ((1u << u("num_cs")) - 1) ^ r.function;
        state_.spi_phase = "setup"; outputs_event_.notify(SC_ZERO_TIME);
        if (!pause(h * p("spi_setup_half_periods"), g)) continue;
        state_.spi_phase = "shift";
        if (!pause((p("spi_edges_per_byte") * r.length - p("spi_setup_half_periods")) * h, g)) continue;
        state_.spi_phase = "hold";
        if (!pause(h * p("spi_hold_half_periods"), g)) continue;
        csb_ = (1u << u("num_cs")) - 1; state_.spi_phase = "gap"; outputs_event_.notify(SC_ZERO_TIME);
        convertchip::SpiExt ext;
        ext.mode = (((config >> u("cpol_bit")) & 1) << 1) | ((config >> u("cpha_bit")) & 1);
        ext.lsb_first = (config >> u("order_bit")) & 1;
        ext.half_period_cycles = h; ext.sclk_hz = sys_hz_ / (2 * h);
        tlm::tlm_generic_payload tx;
        tx.set_command(tlm::TLM_WRITE_COMMAND); tx.set_address(r.function);
        tx.set_data_ptr(tx_bytes.data()); tx.set_data_length(tx_bytes.size()); tx.set_streaming_width(tx_bytes.size());
        // Keep the frozen RTL-facing extension for existing targets. New
        // protocol targets receive the same transfer at CS release.
        interconnect::spi::Frame frame;
        frame.mode = ext.mode; frame.lsb_first = ext.lsb_first;
        frame.sclk_hz = ext.sclk_hz; frame.wire_time_elapsed = true;
        interconnect::spi::BorrowedExtension protocol_extension(tx, frame);
        interconnect::spi::BorrowedExtension rtl_extension(tx, ext);
        sc_time delay = SC_ZERO_TIME;
        spi->b_transport(tx, delay);
        if (g != generation_ || !rst_n.read()) continue;
        const auto& miso = frame.miso.empty() ? ext.miso : frame.miso;
        if (tx.is_response_ok() && miso.size() == r.length) std::copy(miso.begin(), miso.end(), ram_.begin());
        else std::fill_n(ram_.begin(), r.length, uint8_t((1u << u("bits_per_byte")) - 1)); // Interface fallback, not an RTL fault path.
        if (!pause(p("publish_cycles"), g)) continue;
        state_.result_valid = true; state_.result_length = r.length;
        irq_set_ = true; state_.busy = false; outputs_event_.notify(SC_ZERO_TIME);
        if (!pause(h * p("spi_gap_half_periods") - p("publish_cycles"), g)) continue;
        state_.spi_ready = true; state_.spi_phase = "idle";
    }
}
