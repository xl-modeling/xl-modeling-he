#include "Vharness_top.h"
#include "verilated.h"
#include <nlohmann/json.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
using json = nlohmann::json;

// Pin driver/recorder only. No behavioral chip oracle and no direct RTL state writes.
class Harness {
    VerilatedContext context;
    Vharness_top dut{&context};
    std::ofstream trace;
    uint64_t half_ticks = 0, cycles = 0;
    int action = -1, hz = 400000, transfer = -1;
    int old_sda = 1, old_scl = 1, old_irq = 1, old_cs = 7, old_sck = 0;
    json old_debug = json::object();
    uint64_t old_debug_bits = ~0ULL;
    bool initialized = false, active = false;
    bool bus_open = false;
    int edges = 0, samples = 0, spi_mode = 0, spi_half = 8;
    bool spi_lsb = false;
    std::vector<int> miso_plan, tx, rx;
    uint64_t cs_cycle = 0, first_cycle = 0, last_cycle = 0, cs_ps = 0;
    uint64_t stop_cycle = 0, stop_ps = 0, bus_stop_cycle = 0;
    uint64_t origin_stop_cycle = 0, origin_stop_ps = 0, origin_bus_stop_cycle = 0;
    int last_write_action = -1, origin_action = -1;
    json timings = json::array();

    void emit(const std::string& name, json fields = json::object()) {
        fields["event"] = name;
        fields["time_ps"] = context.time();
        fields["cycle"] = cycles;
        fields["action"] = action;
        trace << fields.dump() << '\n';
    }
    int response_bit(int n) const {
        int byte = n / 8 < int(miso_plan.size()) ? miso_plan[n / 8] : 255;
        return (byte >> (spi_lsb ? n % 8 : 7 - n % 8)) & 1;
    }
    void monitor() {
        if (initialized && dut.scl_o && old_scl && dut.sda_o != old_sda) {
            if (dut.sda_o) {
                stop_cycle = cycles; stop_ps = context.time();
                emit("i2c_stop_pin");
            } else emit("i2c_start_pin");
        }
        old_sda = dut.sda_o; old_scl = dut.scl_o;
        if (!initialized || old_irq != dut.irq_n_o) emit("irq", {{"asserted", !bool(dut.irq_n_o)}});
        old_irq = dut.irq_n_o;
        uint64_t debug_bits = uint64_t(dut.result_length_o) << 32 | uint64_t(dut.config_o) << 24 |
            uint64_t(dut.ready_o) | uint64_t(dut.reset_n_o) << 1 | uint64_t(dut.busy_o) << 2 |
            uint64_t(dut.result_valid_o) << 3 | uint64_t(dut.idle_o) << 4 | uint64_t(dut.bus_start_o) << 5 |
            uint64_t(dut.bus_stop_o) << 6 | uint64_t(dut.submit_o) << 7 | uint64_t(dut.spi_start_o) << 8 |
            uint64_t(dut.spi_ready_o) << 9 | uint64_t(dut.spi_done_o) << 10 | uint64_t(dut.read_end_o) << 11 |
            uint64_t(dut.write_abort_o) << 12 | uint64_t(dut.fault_o) << 13;
        if (!initialized || debug_bits != old_debug_bits) {
          json debug = {{"ready", bool(dut.ready_o)}, {"reset_n", bool(dut.reset_n_o)},
            {"busy", bool(dut.busy_o)}, {"result_valid", bool(dut.result_valid_o)},
            {"result_length", dut.result_length_o}, {"config", dut.config_o},
            {"idle_mode", bool(dut.idle_o)}, {"bus_start", bool(dut.bus_start_o)},
            {"bus_stop", bool(dut.bus_stop_o)}, {"submit", bool(dut.submit_o)},
            {"spi_start", bool(dut.spi_start_o)}, {"spi_ready", bool(dut.spi_ready_o)},
            {"spi_done", bool(dut.spi_done_o)}, {"read_end", bool(dut.read_end_o)},
            {"write_abort", bool(dut.write_abort_o)}, {"fault", bool(dut.fault_o)}};
            if (dut.bus_stop_o && (!initialized || !old_debug.value("bus_stop", false))) bus_stop_cycle = cycles;
            emit("rtl_state", {{"signals", debug}, {"manager_state", dut.manager_state_o},
                {"spi_state", dut.spi_state_o}, {"frontend_state", dut.frontend_state_o},
                {"submit_valid", bool(dut.submit_valid_o)}});
            old_debug = debug; old_debug_bits = debug_bits;
        }
        if (dut.fault_o) throw std::runtime_error("Unexpected internal fault");
        if (dut.rst_ni && dut.reset_n_o && old_cs == 7 && dut.csb_o != 7) {
            active = true; ++transfer; edges = samples = 0; tx.clear(); rx.clear();
            spi_mode = 2 * dut.cpol_o + dut.cpha_o; spi_lsb = dut.lsb_o; spi_half = dut.half_period_o;
            cs_cycle = cycles; cs_ps = context.time(); first_cycle = last_cycle = cycles;
            origin_stop_cycle = stop_cycle; origin_stop_ps = stop_ps;
            origin_bus_stop_cycle = bus_stop_cycle; origin_action = last_write_action;
            emit("spi_cs", {{"active", true}, {"mask", 7 ^ dut.csb_o}, {"mode", spi_mode},
                {"lsb_first", spi_lsb}, {"half_period_cycles", spi_half}, {"transfer", transfer}});
            dut.miso_i = response_bit(0);
        } else if (active && dut.csb_o == 7) {
            bool complete = dut.rst_ni && dut.spi_done_o;
            emit("spi_cs", {{"active", false}, {"mask", 7 ^ old_cs}, {"transfer", transfer}});
            json t = {{"transfer", transfer}, {"mask", 7 ^ old_cs}, {"mode", spi_mode},
                {"lsb_first", spi_lsb}, {"half_period_cycles", spi_half},
                {"mosi", tx}, {"miso", rx}, {"edges", edges}, {"samples", samples},
                {"complete", complete}, {"cs_start_ps", cs_ps},
                {"request_action", origin_action},
                {"stop_to_cs_ps", cs_ps - origin_stop_ps}, {"stop_to_cs_cycles", cs_cycle - origin_stop_cycle},
                {"bus_stop_to_cs_cycles", cs_cycle - origin_bus_stop_cycle},
                {"setup_cycles", first_cycle - cs_cycle}, {"low_cycles", cycles - cs_cycle},
                {"hold_cycles", cycles - last_cycle}, {"cs_end_cycle", cycles}};
            emit("spi_transfer", t); timings.push_back(t); active = false;
        } else if (active && dut.sck_o != old_sck) {
            int interval = int(cycles - (edges ? last_cycle : cs_cycle));
            if (interval != spi_half) throw std::runtime_error("SPI edge interval mismatch");
            if (!edges) first_cycle = cycles;
            last_cycle = cycles;
            bool leading = dut.sck_o != ((spi_mode >> 1) & 1);
            bool sampling = (spi_mode & 1) ? !leading : leading;
            emit("spi_edge", {{"transfer", transfer}, {"index", edges}, {"sck", dut.sck_o},
                {"mosi", dut.mosi_o}, {"miso", dut.miso_i}, {"sample", sampling}});
            if (sampling) {
                if (samples % 8 == 0) { tx.push_back(0); rx.push_back(0); }
                int bit = spi_lsb ? samples % 8 : 7 - samples % 8;
                tx.back() |= int(dut.mosi_o) << bit; rx.back() |= int(dut.miso_i) << bit;
                ++samples;
            } else dut.miso_i = response_bit(samples);
            ++edges;
        }
        old_cs = dut.csb_o; old_sck = dut.sck_o; initialized = true;
    }
    void eval() { dut.eval(); monitor(); }
    void half_step() {
        ++half_ticks;
        context.time(half_ticks * 50000 / 3); // 30 MHz, exact rational schedule rounded down to ps.
        dut.clk_i = half_ticks & 1;
        if (dut.clk_i) ++cycles;
        eval();
    }
    void wait_cycles(uint64_t n) { for (uint64_t i = 0; i < n; ++i) { half_step(); half_step(); } }
    void wait_ps(uint64_t ps) { wait_cycles((ps * 3 + 99999) / 100000); }
    void low_delay() { wait_ps(hz == 400000 ? 1300000 : 5000000); }
    void high_delay() { wait_ps(hz == 400000 ? 1200000 : 5000000); }
    void scl(bool high) { dut.scl_low_i = !high; eval(); }
    void sda(bool high) { dut.sda_low_i = !high; eval(); }
    void start() {
        sda(true); low_delay(); scl(true); high_delay(); sda(false); high_delay(); scl(false);
        if (dut.sda_o) throw std::runtime_error("START was not driven low");
    }
    void stop() {
        sda(false); low_delay(); scl(true); high_delay(); sda(true);
        if (!dut.sda_o) throw std::runtime_error("Target held SDA low at requested STOP; choose released read boundary");
        // No wait after STOP: the next action can sample busy or assert reset immediately.
    }
    bool write_byte(int value, const std::string& role, int index) {
        for (int bit = 7; bit >= 0; --bit) {
            sda((value >> bit) & 1); low_delay(); scl(true); high_delay(); scl(false);
        }
        sda(true); low_delay(); scl(true);
        high_delay(); bool ack = !dut.sda_o;
        emit("i2c_ack", {{"role", role}, {"index", index}, {"byte", value}, {"acked", ack}});
        scl(false); return ack;
    }
    int read_byte(int bits, bool ack, bool ack_clock, int index) {
        sda(true); int value = 0;
        for (int bit = 0; bit < bits; ++bit) {
            low_delay(); scl(true); high_delay(); value = (value << 1) | dut.sda_o;
            scl(false);
        }
        emit("i2c_read_byte", {{"index", index}, {"bits", bits}, {"byte", value}, {"complete", bits == 8}});
        if (bits == 8 && ack_clock) {
            sda(!ack); low_delay(); scl(true); high_delay();
            emit("i2c_master_ack", {{"index", index}, {"acked", ack}});
            scl(false); sda(true);
        }
        return value;
    }
    json snapshot() {
        return {{"ready", bool(dut.ready_o)}, {"busy", bool(dut.busy_o)}, {"address", dut.address_o},
            {"spi_config", dut.config_o}, {"result_valid", bool(dut.result_valid_o)},
            {"result_length", dut.result_length_o}, {"irq_asserted", !bool(dut.irq_n_o)},
            {"idle_mode", bool(dut.idle_o)}};
    }
    static std::vector<int> data(const json& a, const std::string& key) {
        std::vector<int> d;
        if (!a.contains(key)) return d;
        auto x = a.at(key);
        if (x.is_array()) d = x.get<std::vector<int>>();
        else {
            int count = x.at("count"), seed = x.value("seed", 0), stride = x.value("stride", 1);
            if (count < 0 || count > 100000) throw std::runtime_error("Invalid data count");
            for (int i = 0; i < count; ++i) d.push_back((seed + i * stride) & 255);
        }
        for (int n : d) if (n < 0 || n > 255) throw std::runtime_error("Invalid byte");
        return d;
    }
    void check(const json& expected, const json& observed) {
        for (auto it = expected.begin(); it != expected.end(); ++it)
            if (!observed.contains(it.key()) || observed.at(it.key()) != it.value())
                throw std::runtime_error("Expectation mismatch " + it.key() + ": " + observed.dump());
    }
public:
    Harness(const std::string& path) : trace(path) { if (!trace) throw std::runtime_error("Cannot open trace"); }
    void run(const json& scenario) {
        hz = scenario.value("i2c_clock", 400000);
        if (hz != 100000 && hz != 400000) throw std::runtime_error("Unsupported I2C rate");
        dut.clk_i = 0; dut.rst_ni = 0; dut.addr_i = 0; dut.scl_low_i = dut.sda_low_i = 0; dut.miso_i = 1;
        emit("metadata", {{"schema", 1}, {"scenario", scenario.at("name")}, {"i2c_clock", hz},
            {"clock_period_ps", "100000/3"}, {"verilator", Verilated::productVersion()}});
        eval();
        for (const auto& a : scenario.at("actions")) {
            ++action; std::string op = a.at("op"); emit("action_begin", {{"op", op}, {"label", a.value("label", "")}});
            json observed = json::object();
            if (op == "reset") {
                bus_open = false;
                dut.rst_ni = 0; dut.addr_i = a.value("addr_pins", 0); eval();
                emit("reset_pin", {{"asserted", true}, {"addr_pins", dut.addr_i}});
                wait_cycles(a.value("assert_cycles", 4));
                dut.rst_ni = 1; eval(); emit("reset_pin", {{"asserted", false}});
                wait_cycles(a.value("settle_cycles", 10));
                if (a.value("release_bus", true)) { scl(false); sda(true); low_delay(); scl(true); high_delay(); }
                observed = snapshot();
            } else if (op == "wait") {
                if (a.contains("addr_pins")) { dut.addr_i = a.at("addr_pins"); eval(); }
                if (a.contains("cycles")) wait_cycles(a.at("cycles")); else wait_ps(a.at("time_ps"));
                observed = snapshot();
            } else if (op == "wait_irq") {
                bool target = a.value("asserted", true); uint64_t count = 0, timeout = a.value("timeout_cycles", 10000000ULL);
                while ((!bool(dut.irq_n_o)) != target && count++ < timeout) wait_cycles(1);
                if ((!bool(dut.irq_n_o)) != target) throw std::runtime_error("IRQ timeout");
                observed = snapshot();
            } else if (op == "status") {
                observed = snapshot(); emit("status", observed);
            } else if (op == "i2c_write" || op == "i2c_read") {
                if (a.value("repeated_start", false) != bus_open)
                    throw std::runtime_error("repeated_start must match the prior message's missing STOP");
                if (a.contains("spi_miso")) miso_plan = data(a, "spi_miso");
                start(); bool ack = write_byte((a.value("address", 40) << 1) | (op == "i2c_read"), "address", -1);
                observed["addr_acked"] = ack;
                if (op == "i2c_write") {
                    last_write_action = action;
                    auto bytes = data(a, "data");
                    if (a.contains("function")) bytes.insert(bytes.begin(), a.at("function").get<int>());
                    json acks = json::array(); int accepted = 0;
                    if (ack) {
                        int full_count = int(bytes.size()), bits = a.value("bits_in_last_byte", 8);
                        if (bits < 0 || bits > 8) throw std::runtime_error("Invalid partial bit count");
                        if (bits != 8 && full_count) --full_count;
                        for (int i = 0; i < full_count; ++i) {
                            bool ok = write_byte(bytes[i], "data", i); acks.push_back(ok); accepted += ok;
                            if (!ok && !a.value("continue_after_nack", false)) break;
                        }
                        if (bits != 8 && !bytes.empty()) {
                            for (int k = 0; k < bits; ++k) {
                                sda((bytes.back() >> (7-k)) & 1); low_delay(); scl(true); high_delay(); scl(false); low_delay();
                            }
                            emit("i2c_partial_write", {{"bits", bits}, {"byte", bytes.back()}});
                        }
                    }
                    observed["acks"] = acks; observed["data_acked"] = accepted;
                } else {
                    json bytes = json::array(); int count = a.value("length", 0), bits = a.value("bits_in_last_byte", 8);
                    if (bits < 1 || bits > 8) throw std::runtime_error("Invalid read bit count");
                    if (ack) for (int i = 0; i < count; ++i) {
                        int b = i == count-1 ? bits : 8;
                        bool master_ack = i != count-1 || a.value("last_ack", false);
                        bool ack_clock = i != count-1 || a.value("ack_clock", true);
                        bytes.push_back(read_byte(b, master_ack, ack_clock, i));
                    }
                    observed["data"] = bytes;
                }
                if (a.value("stop", true)) stop();
                bus_open = !a.value("stop", true);
                // repeated_start marks entry into the next report; no implicit extra START here.
                emit("i2c_result", observed);
            } else throw std::runtime_error("Unknown action: " + op);
            if (a.contains("expect")) check(a.at("expect"), observed);
            emit("action_end", {{"op", op}, {"observed", observed}});
        }
        if (active) throw std::runtime_error("Scenario ended during SPI");
        emit("scenario_pass", {{"actions", action + 1}, {"transfers", transfer + 1}});
        dut.final();
    }
};

int main(int argc, char** argv) {
    try {
        if (argc != 3) throw std::runtime_error("Usage: rtl_driver scenario.json trace.jsonl");
        std::ifstream input(argv[1]); json scenario; input >> scenario;
        Harness harness(argv[2]); harness.run(scenario);
        std::cout << scenario.at("name").get<std::string>() << " PASS\n";
        return 0;
    } catch (const std::exception& e) { std::cerr << "FAIL: " << e.what() << '\n'; return 1; }
}
