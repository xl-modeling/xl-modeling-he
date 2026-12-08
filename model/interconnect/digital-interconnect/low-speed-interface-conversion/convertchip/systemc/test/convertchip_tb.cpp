#include "wave_observer.h"
#include "convertchip.h"
#include "../../../../protocols/spi.h"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
using namespace sc_core;
using json = nlohmann::json;
namespace fs = std::filesystem;

// R01/R06: expand master stimulus; these bytes are not device predictions.
static std::vector<uint8_t> bytes(const json& action, const std::string& key) {
    std::vector<uint8_t> result;
    if (!action.contains(key)) return result;
    auto v = action.at(key);
    if (v.is_array()) return v.get<std::vector<uint8_t>>();
    for (unsigned i = 0; i < v.at("count").get<unsigned>(); ++i)
        result.push_back((v.value("seed", 0) + i * v.value("stride", 1)) & 255);
    return result;
}
// R02-R30: public status field names, matching the frozen RTL harness.
static json snapshot(const ConvertChip::Status& s) {
    return {{"ready",s.ready},{"busy",s.busy},{"address",s.address},{"spi_config",s.spi_config},
        {"result_valid",s.result_valid},{"result_length",s.result_length},{"irq_asserted",s.irq_asserted},{"idle_mode",s.idle_mode}};
}
// R01: local offline JSON reader.
static json read_json(const fs::path& path) { std::ifstream f(path); if (!f) throw std::runtime_error(path.string()); json j; f >> j; return j; }

class Bench : public sc_module {
public:
    ConvertChip chip; // R01: standalone DUT; no connection to the golden reader.
    tlm_utils::simple_initiator_socket<Bench> master{"master"}; // R03: I2C master stimulus.
    tlm_utils::simple_target_socket<Bench> peripheral{"peripheral"}; // R20: external MISO plan.
    sc_signal<bool> reset{"reset"}, irq{"irq",true}; // R02/R30: control signals.
    sc_signal<sc_dt::sc_uint<3>> pins{"pins"}, cs{"cs",sc_dt::sc_uint<3>(7)}; // R02/R17: address and CS signals.
    json scenario; // R03: immutable master script.
    std::vector<json> golden; // R01: independent RTL observations, comparator only.
    std::vector<json> trace; // R04-R30: observed model events with timestamps.
    std::vector<json> transfers; // R17-R22: observed CS interval/callback pairs.
    std::vector<uint8_t> miso_plan; // R20: external peripheral data, retained like RTL driver.
    std::vector<json> observations; // R04-R30: action results indexed by original script index.
    unsigned passed = 0, failed = 0, skipped = 0; // R01: comparator counts.
    unsigned timing_checks = 0; // R21: number of relative interval comparisons.
    double max_timing_error = 0; // R21: largest measured error in system cycles.
    bool timed, done = false, irq_tainted = false; // R01/R29: mode and explicit skipped-action dependency.
    int action = -1, request_action = -1; // R12/R15: script origin of current transfer.
    int old_cs = 7; // R17: previous observed physical CS.
    double cs_start = 0, stop_time = 0; // R21: real model timestamps in cycles.
    fs::path output; // R01: all generated artifacts stay under work/.
    std::string old_phase; // R21: timing observation of the abstract SPI phases.
    json old_state; // R02-R30: suppress unchanged snapshots.
    static unsigned remaining; // R01: stop only after every independent scenario finishes.
    SC_HAS_PROCESS(Bench);
    Bench(sc_module_name name, const std::string& config, json script, const fs::path& root, bool timing)
        : sc_module(name), chip("chip",config), scenario(std::move(script)), timed(timing), output(root) { // R01-R34: bind prescribed interfaces.
        master.bind(chip.i2c); chip.spi.bind(peripheral); peripheral.register_b_transport(this,&Bench::spi_target);
        chip.rst_n(reset); chip.addr_pins(pins); chip.spi_csb(cs); chip.irq_n(irq);
        std::ifstream f(fs::path(CONVERTCHIP_GOLDEN)/"rtl_traces"/(scenario.at("name").get<std::string>()+".jsonl"));
        std::string line; while (std::getline(f,line)) golden.push_back(json::parse(line));
        if (golden.empty()) throw std::runtime_error("Missing golden trace");
        observations.resize(scenario.at("actions").size());
        SC_THREAD(run);
        SC_THREAD(observe);
    }
    // R01/R21: one cycle is 1/30MHz; untimed delta ordering matches DUT abstraction.
    double now() const { return sc_time_stamp().to_seconds()*30000000.; }
    // R01/R31: stimulus waits never count as device waits.
    void advance(double cycles) {
        if (timed) wait(sc_time(cycles/30000000.,SC_SEC));
        else { auto end=sc_delta_count()+static_cast<uint64_t>(std::llround(2*cycles)); do { wait(SC_ZERO_TIME); } while(sc_delta_count()<end); }
    }
    // R04-R30: append only measured values, no golden values.
    void emit(std::string event, json fields=json::object()) {
        fields["event"]=event; fields["action"]=action; fields["time_ps"]=static_cast<uint64_t>(std::llround(sc_time_stamp().to_seconds()*1e12));
        fields["cycles"]=now(); trace.push_back(std::move(fields));
    }
    // R01: individual comparisons continue to expose all discrepancies.
    void check(bool ok, const std::string& label, json detail=json::object()) {
        if (ok) ++passed; else { ++failed; if (failed<25) std::cerr<<name()<<" action="<<action<<" FAIL "<<label<<" "<<detail.dump()<<'\n'; }
    }
    // R01/R21: relative timing, frozen RTL cycles; tolerance <= one system cycle.
    void interval(double observed, double expected, const std::string& label) {
        if (timed) {
            double error=std::abs(observed-expected); ++timing_checks; max_timing_error=std::max(max_timing_error,error);
            emit("timing_check",{{"item",label},{"observed_cycles",observed},{"rtl_cycles",expected},{"error_cycles",error}});
            check(error<=1.,label,{{"observed",observed},{"rtl",expected}});
        }
    }
    // R20: independent peripheral, called at CS release only; delay is zero.
    void spi_target(tlm::tlm_generic_payload& tx, sc_time& delay) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", tx);
        auto* ext=tx.get_extension<convertchip::SpiExt>();
        if (!ext) throw std::runtime_error("Missing SpiExt");
        std::vector<uint8_t> mosi(tx.get_data_ptr(),tx.get_data_ptr()+tx.get_data_length());
        ext->miso.resize(mosi.size(),255);
        for (size_t i=0;i<mosi.size() && i<miso_plan.size();++i) ext->miso[i]=miso_plan[i];
        emit("spi_callback",{{"mask",tx.get_address()},{"mode",ext->mode},{"lsb_first",ext->lsb_first},
            {"half_period_cycles",ext->half_period_cycles},{"sclk_hz",ext->sclk_hz},{"mosi",mosi},{"miso",ext->miso}});
        if (transfers.empty()) throw std::runtime_error("Callback without CS");
        auto& t=transfers.back();
        t["complete"]=true; t["callback_cycles"]=now(); t["mosi"]=mosi; t["miso"]=ext->miso;
        t["mask"]=tx.get_address(); t["mode"]=ext->mode; t["lsb_first"]=ext->lsb_first;
        t["half_period_cycles"]=ext->half_period_cycles; t["sclk_hz"]=ext->sclk_hz;
        irq_tainted=false; tx.set_response_status(tlm::TLM_OK_RESPONSE); delay=SC_ZERO_TIME;
    }
    // R02-R30: poll half a system cycle; records status transitions, CS and IRQ.
    void observe() {
        ConvertChip::Status previous{}; bool initialized=false, irq_initialized=false, old_irq=false;
        while (!done) {
            auto s=chip.status();
            if (!initialized || s.ready!=previous.ready || s.busy!=previous.busy ||
                s.spi_config!=previous.spi_config || s.result_valid!=previous.result_valid ||
                s.result_length!=previous.result_length || s.irq_asserted!=previous.irq_asserted ||
                s.idle_mode!=previous.idle_mode || s.spi_ready!=previous.spi_ready) {
                auto state=snapshot(s); state.erase("address"); state["spi_ready"]=s.spi_ready;
                emit("model_state",{{"signals",state}}); old_state=state;
            }
            bool asserted=!irq.read();
            if (!irq_initialized || asserted!=old_irq) {
                emit("irq",{{"asserted",asserted}}); old_irq=asserted; irq_initialized=true;
            }
            if (s.result_valid && !previous.result_valid && s.spi_phase=="gap" && !transfers.empty() &&
                transfers.back().contains("callback_cycles") && !transfers.back().contains("publish_cycles"))
                transfers.back()["publish_cycles"]=now();
            previous=s; initialized=true;
            if (s.spi_phase!=old_phase) {
                emit("spi_phase",{{"phase",s.spi_phase}});
                if (!transfers.empty()) {
                    auto& t=transfers.back();
                    if (s.spi_phase=="shift") t["first_edge_cycles"]=now();
                    if (s.spi_phase=="hold") t["last_edge_cycles"]=now();
                    if (s.spi_phase=="idle" && t.contains("cs_end_cycles")) t["ready_cycles"]=now();
                }
                old_phase=s.spi_phase;
            }
            int current=cs.read().to_uint();
            if (current!=old_cs) {
                if (current!=7) {
                    cs_start=now();
                    transfers.push_back({{"request_action",request_action},{"mask",7^current},{"cs_start_cycles",cs_start},
                        {"stop_cycles",stop_time},{"complete",false}});
                } else if (!transfers.empty()) transfers.back()["cs_end_cycles"]=now();
                emit("spi_cs",{{"active",current!=7},{"csb",current}}); old_cs=current;
            }
            advance(.5);
        }
    }
    // R04-R30: compare exactly the public fields produced by the frozen harness.
    void compare_action(const json& expected, const json& actual) {
        for (auto it=expected.begin();it!=expected.end();++it) {
            if (irq_tainted && it.key()=="irq_asserted") { ++skipped; emit("skipped",{{"field",it.key()},{"reason","depends on skipped no-ninth-clock read"}}); continue; }
            check(actual.contains(it.key()) && actual.at(it.key())==it.value(),"action field "+it.key(),{{"observed",actual},{"rtl",expected}});
        }
    }
    // R01/R12: replay the actual bytes sent by the RTL master (early NACK may
    // truncate the source data). Golden ACK values never feed the DUT.
    unsigned transmitted_count(int index) const {
        unsigned count=0;
        for (const auto& e:golden) if(e.at("action")==index && e.at("event")=="i2c_ack" && e.at("role")=="data") ++count;
        return count;
    }
    // R03-R31: execute the same script and compare after every action.
    void run() {
        try {
            for (const auto& a:scenario.at("actions")) {
                ++action; std::string op=a.at("op"); json observed;
                emit("action_begin",{{"op",op}});
                if (op=="reset") {
                    reset.write(false); pins.write(a.value("addr_pins",0)); advance(a.value("assert_cycles",4));
                    reset.write(true); advance(a.value("settle_cycles",10));
                    if(a.value("release_bus",true)) advance(30000000./scenario.at("i2c_clock").get<double>());
                    observed=snapshot(chip.status()); irq_tainted=false;
                } else if(op=="wait") {
                    if(a.contains("addr_pins")) pins.write(a.at("addr_pins").get<unsigned>());
                    advance(a.contains("cycles")?a.at("cycles").get<double>():a.at("time_ps").get<double>()*3e-5);
                    observed=snapshot(chip.status());
                } else if(op=="wait_irq") {
                    unsigned count=0, timeout=a.value("timeout_cycles",10000000u);
                    bool resynchronize=irq_tainted;
                    while((resynchronize ? !chip.status().result_valid || chip.status().busy :
                        chip.status().irq_asserted!=a.value("asserted",true)) && count++<timeout) advance(1);
                    check(count<=timeout,"wait_irq timeout"); observed=snapshot(chip.status());
                } else if(op=="status") observed=snapshot(chip.status());
                else if(op=="i2c_write" || op=="i2c_read") {
                    if(!a.value("ack_clock",true)) {
                        ++skipped; irq_tainted=true; observations.at(action)=nullptr;
                        emit("skipped",{{"reason","DECISIONS_STAGE2 2: ack_clock=false has no fixed-interface representation"}});
                        std::cout<<name()<<" action="<<action<<" 已跳过 ack_clock=false\n";
                        continue;
                    }
                    if(a.contains("spi_miso")) miso_plan=bytes(a,"spi_miso");
                    bool write=op=="i2c_write"; auto data=write?bytes(a,"data"):std::vector<uint8_t>(a.value("length",0));
                    if(write && a.contains("function")) data.insert(data.begin(),a.at("function").get<uint8_t>());
                    unsigned complete=write?transmitted_count(action):0;
                    bool partial=a.value("bits_in_last_byte",8)<8;
                    // Address NACK sends no data. Retain original payload in that case;
                    // DUT must still decide address independently and never consume it.
                    if(write && complete) {
                        auto partial_byte=data.empty()?uint8_t(0):data.back();
                        data.resize(complete);
                        if(partial) data.push_back(partial_byte);
                    }
                    convertchip::I2cExt ext; ext.stop=a.value("stop",true); ext.repeated_start=a.value("repeated_start",false);
                    ext.last_ack=a.value("last_ack",false); ext.bits_in_last_byte=a.value("bits_in_last_byte",8);
                    tlm::tlm_generic_payload tx; tx.set_command(write?tlm::TLM_WRITE_COMMAND:tlm::TLM_READ_COMMAND);
                    tx.set_address(a.value("address",40)); tx.set_data_ptr(data.data()); tx.set_data_length(data.size()); tx.set_streaming_width(data.size()); tx.set_extension(&ext);
                    if(write) request_action=action;
                    sc_time delay=SC_ZERO_TIME; double begin=now(); wave::transport(std::string(this->name()) + ".i2c", master, tx, delay); tx.clear_extension(&ext);
                    if(ext.stop) stop_time=now();
                    observed={{"addr_acked",ext.addr_acked}};
                    if(write) {
                        json acks=json::array();
                        if(ext.addr_acked) for(unsigned i=0;i<complete;++i) acks.push_back(i<ext.data_acked);
                        observed["acks"]=acks; observed["data_acked"]=ext.data_acked;
                    } else {
                        unsigned received=0;
                        for(const auto& e:golden) if(e.at("action")==action && e.at("event")=="i2c_read_byte" && e.at("complete")==true) ++received;
                        check(ext.data_acked==received,"read complete-byte count");
                        if(!ext.addr_acked) data.clear();
                        if(partial && !data.empty()) data.back()=(data.back()>>(8-ext.bits_in_last_byte))&((1u<<ext.bits_in_last_byte)-1);
                        observed["data"]=data;
                    }
                    auto expected_response=!ext.addr_acked?tlm::TLM_ADDRESS_ERROR_RESPONSE:
                        write && (ext.data_acked<complete || partial)?tlm::TLM_GENERIC_ERROR_RESPONSE:tlm::TLM_OK_RESPONSE;
                    check(tx.get_response_status()==expected_response,"TLM response");
                    emit("i2c_result",{{"observed",observed},{"duration_cycles",now()-begin}});
                    if(!timed) check(sc_time_stamp()==SC_ZERO_TIME,"untimed bus is zero time");
                } else throw std::runtime_error("Unknown op "+op);
                observations.at(action)=observed; emit("action_end",{{"op",op},{"observed",observed}});
                for(const auto& e:golden) if(e.at("action")==action && e.at("event")=="action_end") compare_action(e.at("observed"),observed);
            }
            advance(2); compare_transfers(); compare_events();
        } catch(const std::exception& e) { check(false,"exception",{{"what",e.what()}}); }
        done=true;
        fs::create_directories(output);
        std::ofstream f(output/(scenario.at("name").get<std::string>()+".jsonl")); for(const auto& e:trace) f<<e.dump()<<'\n';
        json summary={{"scenario",scenario.at("name")},{"passed",passed},{"failed",failed},{"skipped",skipped},{"timed",timed},
            {"timing_checks",timing_checks},{"max_timing_error_cycles",max_timing_error},{"transfers",transfers}};
        std::ofstream(output/(scenario.at("name").get<std::string>()+"_summary.json"))<<summary.dump(2)<<'\n';
        std::cout<<name()<<" passed="<<passed<<" failed="<<failed<<" skipped="<<skipped<<'\n';
        if(--remaining==0) sc_stop();
    }
    // R17-R22/R31: pair every complete and interrupted CS interval, forbid extras.
    void compare_transfers() {
        std::vector<json> reference;
        for(const auto& e:golden) if(e.at("event")=="spi_transfer") reference.push_back(e);
        check(reference.size()==transfers.size(),"SPI transfer count",{{"observed",transfers.size()},{"rtl",reference.size()}});
        for(size_t i=0;i<std::min(reference.size(),transfers.size());++i) {
            const auto& r=reference[i]; const auto& t=transfers[i];
            for(const std::string key:{"request_action","mask","complete"}) check(t.at(key)==r.at(key),"SPI "+key);
            if(!r.at("complete").get<bool>()) { check(!t.contains("callback_cycles"),"reset aborted SPI has no target call"); continue; }
            for(const std::string key:{"mode","lsb_first","half_period_cycles","mosi","miso"}) check(t.contains(key)&&t.at(key)==r.at(key),"SPI "+key);
            if(!t.contains("cs_end_cycles")) { check(false,"missing CS release"); continue; }
            double start=t.at("cs_start_cycles"), end=t.at("cs_end_cycles");
            interval(start-t.at("stop_cycles").get<double>(),r.at("stop_to_cs_ps").get<double>()*3e-5,"STOP to CS");
            interval(start-t.at("stop_cycles").get<double>()-2.5,r.at("bus_stop_to_cs_cycles"),"bus_stop to CS");
            interval(end-start,r.at("low_cycles"),"CS low");
            if(t.contains("first_edge_cycles")) interval(t.at("first_edge_cycles").get<double>()-start,r.at("setup_cycles"),"SPI setup");
            else check(false,"missing setup observation");
            if(t.contains("last_edge_cycles")) interval(end-t.at("last_edge_cycles").get<double>(),r.at("hold_cycles"),"SPI hold");
            else check(false,"missing hold observation");
            interval(t.at("callback_cycles").get<double>()-end,0,"callback at CS release");
            if(t.contains("publish_cycles")) interval(t.at("publish_cycles").get<double>()-end,1,"CS release to result/IRQ publication");
            else check(false,"missing result publication");
            if(t.contains("ready_cycles")) interval(t.at("ready_cycles").get<double>()-end,2*r.at("half_period_cycles").get<double>(),"CS release to engine ready");
            else check(false,"missing GAP observation");
        }
    }
    // R02-R30: compare projected state transitions independent of absolute time.
    // IRQ affected by the explicitly skipped no-clock action is removed until
    // the next successful SPI sets a known interrupt value again.
    void compare_events() {
        std::vector<json> ref,obs; json previous;
        auto project=[](json state) { state.erase("address"); return state; };
        for(const auto& e:golden) if(e.at("event")=="rtl_state") {
            const auto& s=e.at("signals");
            json state={{"ready",s.at("ready")},{"busy",s.at("busy")},{"spi_config",s.at("config")},
                {"result_valid",s.at("result_valid")},{"result_length",s.at("result_length")},{"idle_mode",s.at("idle_mode")},{"spi_ready",s.at("spi_ready")}};
            if(state!=previous) { ref.push_back(state); previous=state; }
        }
        previous=nullptr;
        for(const auto& e:trace) if(e.at("event")=="model_state") {
            json state=project(e.at("signals")); state.erase("irq_asserted");
            if(state!=previous) { obs.push_back(state); previous=state; }
        }
        check(obs==ref,"state transition sequence",{{"observed_count",obs.size()},{"rtl_count",ref.size()}});
        std::vector<bool> ri,oi;
        int next_spi_action=-1;
        for(size_t i=0;i<scenario.at("actions").size();++i) if(!scenario.at("actions").at(i).value("ack_clock",true)) {
            next_spi_action=static_cast<int>(i);
            for(const auto& t:transfers) if(t.at("request_action").get<int>()>next_spi_action) { next_spi_action=t.at("request_action"); break; }
        }
        for(const auto& e:golden) if(e.at("event")=="irq") {
            int a=e.at("action"); bool excluded=false;
            for(size_t k=0;k<scenario.at("actions").size();++k) if(!scenario.at("actions").at(k).value("ack_clock",true) && a>=int(k) && a<=next_spi_action) excluded=true;
            bool value=e.at("asserted");
            if(excluded || (!ri.empty() && ri.back()==value)) {
                ++skipped; emit("skipped",{{"reference_action",a},{"event","irq"},{"reason","IRQ edge depends on skipped no-ninth-clock read"}});
            } else ri.push_back(value);
        }
        for(const auto& e:trace) if(e.at("event")=="irq") oi.push_back(e.at("asserted"));
        check(oi==ri,"IRQ transition sequence",{{"observed",oi},{"rtl",ri}});
        // R12/R15/R22: every manager busy interval, including invalid submissions.
        std::vector<double> rb,ob; bool rbusy=false,obusy=false; double rbegin=0,obegin=0;
        for(const auto& e:golden) if(e.at("event")=="rtl_state") {
            bool value=e.at("signals").at("busy"); double at=e.at("time_ps").get<double>()*3e-5;
            if(value&&!rbusy) rbegin=at;
            if(!value&&rbusy) rb.push_back(at-rbegin);
            rbusy=value;
        }
        for(const auto& e:trace) if(e.at("event")=="model_state") {
            bool value=e.at("signals").at("busy"); double at=e.at("cycles");
            if(value&&!obusy) obegin=at;
            if(!value&&obusy) ob.push_back(at-obegin);
            obusy=value;
        }
        check(rb.size()==ob.size(),"busy interval count");
        for(size_t i=0;i<std::min(rb.size(),ob.size());++i) interval(ob[i],rb[i],"manager busy duration");
    }
};
unsigned Bench::remaining=0;

class ContractBench : public sc_module {
public:
    ConvertChip chip; // R01: separate DUT for interface contract checks.
    tlm_utils::simple_initiator_socket<ContractBench> master{"master"}; // R03: single I2C master.
    tlm_utils::simple_target_socket<ContractBench> peripheral{"peripheral"}; // R20: peripheral including documented failure responses.
    sc_signal<bool,SC_MANY_WRITERS> reset{"reset"}; // R31: master and asynchronous reset injector.
    sc_signal<bool> irq{"irq",true}; // R30: model's sole interrupt writer.
    sc_signal<sc_dt::sc_uint<3>> pins{"pins"}, cs{"cs",sc_dt::sc_uint<3>(7)}; // R17: inactive CS initially.
    sc_event inject_reset; // R31: reset injector independent of blocked I2C caller.
    unsigned passed=0,failed=0,calls=0,failure_mode=0; // R01: check and target accounting.
    double scl_cycles, reset_offset=0, cs_begin=0; // R03/R21: observed times and chosen stimulus.
    std::vector<double> lows, frequencies, durations; // R18/R21: measured sensitivity evidence.
    json rtl_rates; // R18/R21: actual RTL timings for matching N=2,H cases.
    std::vector<uint8_t> plan{105,165}; // R20: same peripheral stimulus as golden smoke.
    fs::path output; // R01: output inside work/.
    int old_cs=7; // R17: CS edge detector.
    SC_HAS_PROCESS(ContractBench);
    ContractBench(sc_module_name name,const std::string& config,unsigned hz,const fs::path& root,json rates)
        : sc_module(name),chip("chip",config),scl_cycles(30000000./hz),rtl_rates(std::move(rates)),output(root) { // R01-R34: interface-only additional checks.
        master.bind(chip.i2c); chip.spi.bind(peripheral); peripheral.register_b_transport(this,&ContractBench::target);
        chip.rst_n(reset); chip.addr_pins(pins); chip.spi_csb(cs); chip.irq_n(irq);
        SC_THREAD(run); SC_THREAD(reset_thread);
        SC_METHOD(monitor_cs); sensitive<<cs;
    }
    // R01/R21: cycle conversion only for stimulus and measurement.
    void advance(double cycles) { wait(sc_time(cycles/30000000.,SC_SEC)); }
    // R21: observe actual CS output, not the duration calculation in the DUT.
    void monitor_cs() {
        int current=cs.read().to_uint();
        if(old_cs==7 && current!=7) cs_begin=sc_time_stamp().to_seconds()*30000000.;
        if(old_cs!=7 && current==7) lows.push_back(sc_time_stamp().to_seconds()*30000000.-cs_begin);
        old_cs=current;
    }
    // R01: aggregate meaningful contract checks.
    void check(bool condition,const std::string& label) {
        if(condition) ++passed; else { ++failed; std::cerr<<name()<<" FAIL "<<label<<'\n'; }
    }
    // R20: failure handling is specified by INTERFACES.md, not an invented RTL fault.
    void target(tlm::tlm_generic_payload& tx,sc_time& delay) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", tx);
        // The golden bench covers frozen convertchip::SpiExt. This peer uses
        // only the common frame, including its MISO and error return path.
        ++calls;
        auto* e = interconnect::spi::receive(tx, delay);
        check(e && e->wire_time_elapsed, "completed common SPI frame");
        if (!e) return;
        check(tx.get_command()==tlm::TLM_WRITE_COMMAND,"SPI command");
        check(tx.get_data_length()==2 && tx.get_data_ptr()[0]==150 && tx.get_data_ptr()[1]==60,"MOSI bytes");
        frequencies.push_back(e->sclk_hz); e->miso=plan;
        if(failure_mode==2) e->miso.pop_back();
        tx.set_response_status(failure_mode==1?tlm::TLM_GENERIC_ERROR_RESPONSE:tlm::TLM_OK_RESPONSE); delay=SC_ZERO_TIME;
    }
    // R03-R31: use only the prescribed transaction and extension fields.
    tlm::tlm_response_status message(std::vector<uint8_t>& data,bool read=false) {
        convertchip::I2cExt e; tlm::tlm_generic_payload tx;
        tx.set_command(read?tlm::TLM_READ_COMMAND:tlm::TLM_WRITE_COMMAND); tx.set_address(40);
        tx.set_data_ptr(data.data()); tx.set_data_length(data.size()); tx.set_streaming_width(data.size()); tx.set_extension(&e);
        sc_time delay=SC_ZERO_TIME,begin=sc_time_stamp(); wave::transport(std::string(this->name()) + ".i2c", master, tx, delay); tx.clear_extension(&e);
        durations.push_back((sc_time_stamp()-begin).to_seconds()*30000000.);
        return tx.get_response_status();
    }
    // R22: wait for publication rather than an old asserted interrupt.
    void publish() {
        advance(20); unsigned count=0;
        while((chip.status().busy || !chip.status().result_valid) && count++<20000) advance(1);
        check(count<20000,"SPI publication completes"); advance(600);
    }
    // R31: caller remains blocked in I2C while this independent thread asserts reset.
    void reset_thread() { while(true) { wait(inject_reset); advance(reset_offset); reset.write(false); } }
    // R01/R03/R18/R21/R31: sensitivity plus reset and target error contracts.
    void run() {
        reset.write(false); advance(4); reset.write(true); advance(10);
        check(chip.get_name()=="convertchip" && chip.get_version()==.1 && chip.get_latency()==4800,"metadata");
        for(unsigned speed=0;speed<2;++speed) {
            std::vector<uint8_t> cfg{240,static_cast<uint8_t>(speed)}; check(message(cfg)==tlm::TLM_OK_RESPONSE,"configure speed"); advance(30);
            std::vector<uint8_t> data{1,150,60}; check(message(data)==tlm::TLM_OK_RESPONSE,"SPI write ACKs");
            double bus=durations.back(); publish();
            check(std::abs(lows.back()-rtl_rates.at(speed).at("low_cycles").get<double>())<=1.,"speed sensitivity vs RTL CS low");
            check(std::abs(frequencies.back()-30000000./(2*rtl_rates.at(speed).at("half_period_cycles").get<double>()))<.001,"speed sensitivity frequency");
            std::vector<uint8_t> read(2); check(message(read,true)==tlm::TLM_OK_RESPONSE && read==plan,"SPI MISO readback");
            check(chip.status().result_valid && !chip.status().irq_asserted,"read retains result, clears IRQ");
            std::cout<<name()<<" speed="<<speed<<" bus_cycles="<<bus<<" cs_low_cycles="<<lows.back()<<" sclk_hz="<<frequencies.back()<<'\n';
        }
        for(unsigned mode=1;mode<=2;++mode) {
            failure_mode=mode; std::vector<uint8_t> data{1,150,60}; message(data); publish();
            std::vector<uint8_t> read(2); message(read,true);
            check(read==std::vector<uint8_t>({255,255}),mode==1?"target failure -> FF":"wrong MISO length -> FF");
        }
        failure_mode=0;
        std::vector<uint8_t> slow{240,3}; message(slow); advance(30);
        std::vector<uint8_t> data{1,150,60}; message(data); advance(20);
        unsigned before=calls; reset_offset=300; inject_reset.notify(SC_ZERO_TIME); advance(400);
        check(calls==before && !chip.status().busy && !chip.status().result_valid && !chip.status().irq_asserted && cs.read()==7,"reset interrupts SPI without callback");
        reset.write(true); advance(10);
        std::vector<uint8_t> config{240,3}; reset_offset=scl_cycles*22.5; inject_reset.notify(SC_ZERO_TIME);
        sc_time begin=sc_time_stamp(); auto response=message(config);
        check(response==tlm::TLM_GENERIC_ERROR_RESPONSE,"in-flight I2C reset response");
        check((sc_time_stamp()-begin).to_seconds()*30000000. < scl_cycles*29,"I2C wait interrupted promptly");
        advance(scl_cycles*40);
        check(chip.status().spi_config==0 && !chip.status().result_valid && calls==before,"interrupted command never executes later");
        fs::create_directories(output);
        json report={{"passed",passed},{"failed",failed},{"i2c_clock",30000000./scl_cycles},{"cs_low_cycles",lows},{"sclk_hz",frequencies},{"message_cycles",durations}};
        std::ofstream(output/(std::string(name())+".json"))<<report.dump(2)<<'\n';
        std::cout<<name()<<" passed="<<passed<<" failed="<<failed<<'\n';
        if(--Bench::remaining==0) sc_stop();
    }
};

// R01/R03/R18: choose a mode-specific config copy; never modify the delivered JSON.
int sc_main(int argc,char** argv) {
    try {
        sc_set_time_resolution(1,SC_FS);
        bool timed=true, contract=false; std::string selection,validate; fs::path output=fs::current_path()/"results/manual";
        for(int i=1;i<argc;++i) {
            std::string arg=argv[i];
            if(arg=="--untimed") timed=false;
            else if(arg=="--contract") contract=true;
            else if(arg=="--scenario" && i+1<argc) selection=argv[++i];
            else if(arg=="--validate" && i+1<argc) validate=argv[++i];
            else if(arg=="--output" && i+1<argc) output=argv[++i];
            else throw std::invalid_argument("Usage: convertchip [--untimed] [--scenario name] [--output work/path] [--contract]");
        }
        if(!validate.empty()) { ConvertChip chip("validate",validate); std::cout<<"VALID CONFIG\n"; return 0; }
        fs::create_directories(output); json base=read_json(fs::path(CONVERTCHIP_JSON));
        if(contract) {
            json rates=json::array(); auto measurements=read_json(fs::path(CONVERTCHIP_GOLDEN)/"timing_measurements.json");
            for(unsigned h:{8u,33u}) for(const auto& t:measurements.at("spi"))
                if(t.at("complete")==true && t.at("half_period_cycles")==h && t.at("mosi").size()==2) { rates.push_back(t); break; }
            if(rates.size()!=2) throw std::runtime_error("Missing RTL sensitivity reference");
            std::vector<std::unique_ptr<ContractBench>> tests;
            for(unsigned hz:{400000u,100000u}) {
                json config=base; config["i2c_clock"]["value"]=hz;
                auto copy=output/("config_"+std::to_string(hz)+".json"); std::ofstream(copy)<<config.dump(2)<<'\n';
                std::string name="contract_"+std::to_string(hz);
                tests.push_back(std::make_unique<ContractBench>(name.c_str(),copy.string(),hz,output,rates));
            }
            Bench::remaining=tests.size(); wave::SignalObserver wave_pins("wave_pins"); sc_start(); unsigned passed=0,failed=0;
            for(const auto& t:tests) { passed+=t->passed; failed+=t->failed; }
            if(tests.at(0)->durations.empty() || tests.at(1)->durations.empty()) return 1;
            double ratio=tests.at(1)->durations.at(0)/tests.at(0)->durations.at(0);
            if(std::abs(ratio-4.)>.01) ++failed; else ++passed;
            json summary={{"passed",passed},{"failed",failed},{"i2c_100k_to_400k_duration_ratio",ratio}};
            std::ofstream(output/"summary.json")<<summary.dump(2)<<'\n'; std::cout<<"CONTRACT "<<summary.dump()<<'\n'; return failed?1:0;
        }
        std::vector<fs::path> paths; for(const auto& p:fs::directory_iterator(fs::path(CONVERTCHIP_GOLDEN)/"scenarios")) if(p.path().extension()==".json" && (selection.empty()||p.path().stem()==selection)) paths.push_back(p.path());
        std::sort(paths.begin(),paths.end()); if(paths.empty()) throw std::runtime_error("No scenarios selected");
        std::vector<std::unique_ptr<Bench>> benches;
        for(const auto& path:paths) {
            auto script=read_json(path); json config=base;
            config["timing_enabled"]["value"]=timed; config["i2c_clock"]["value"]=script.at("i2c_clock");
            auto copy=output/(path.stem().string()+"_config.json"); std::ofstream(copy)<<config.dump(2)<<'\n';
            std::string name="tb_"+path.stem().string();
            benches.push_back(std::make_unique<Bench>(name.c_str(),copy.string(),script,output,timed));
        }
        Bench::remaining=benches.size(); wave::SignalObserver wave_pins("wave_pins"); sc_start();
        unsigned passed=0,failed=0,skipped=0,timing_checks=0; double max_error=0;
        for(const auto& b:benches) { passed+=b->passed; failed+=b->failed; skipped+=b->skipped; timing_checks+=b->timing_checks; max_error=std::max(max_error,b->max_timing_error); }
        json summary={{"passed",passed},{"failed",failed},{"skipped",skipped},{"scenarios",benches.size()},{"timed",timed},
            {"timing_checks",timing_checks},{"max_timing_error_cycles",max_error}};
        std::ofstream(output/"summary.json")<<summary.dump(2)<<'\n';
        std::cout<<"TOTAL "<<summary.dump()<<'\n'; return failed?1:0;
    } catch(const std::exception& e) { std::cerr<<"FAIL "<<e.what()<<'\n'; return 1; }
}
