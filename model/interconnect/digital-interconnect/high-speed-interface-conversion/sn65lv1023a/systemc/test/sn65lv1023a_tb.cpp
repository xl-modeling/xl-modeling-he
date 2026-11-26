#include "wave_observer.h"
// SN65LV1023A模型测试平台：上电锁定、突发映射与帧时刻、SYNC、DEN高阻与切断、丢帧、掉电与功耗
// 用法：sn65lv1023a [config.json] [--untimed] [--falling] [--mhz <MHz>]
//   --untimed：timing_enabled改为false，器件延迟与能耗为0，TCLK仍按tTCP推进
//   --falling：TCLK_R/F改为下降沿采样（手工验证，不在ctest中）
//   --mhz：TCLK频率改为指定值，用于10 MHz的延迟与功耗（手工验证，不在ctest中）
// 时间轴以采样沿为单位：第k个采样沿记为E(k)，第k个采样沿与其后一个采样沿之间的中点记为M(k)。
// 控制引脚只在M(k)处改变，避免与采样沿重合。
#include "sn65lv1023a.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <nlohmann/json.hpp>
#include <vector>

using namespace sc_core;
using namespace tlm;
using sn65lv1023a_frame = SN65LV1023A::FrameExtension;

static int failures = 0, checks = 0;

// 数据帧的12位编码：起始1、DIN0..9、停止0
static uint16_t frame_of(unsigned v) { return uint16_t(1u | (v << 1)); }
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; \
    std::printf("FAIL %s:%d %s @%s\n", __FILE__, __LINE__, #cond, sc_time_stamp().to_string().c_str()); } } while (0)

// 对端：记录收到的每一帧，并可拒收接下来的若干帧
class Partner : public sc_module {
public:
    tlm_utils::simple_target_socket<Partner> in;
    struct Rec { sc_time t; uint16_t bits; bool sync; };  // 到达时刻，12位帧，是否SYNC图样
    std::vector<Rec> rec;       // 全部收到的帧，包括被拒收的
    unsigned reject_next = 0;   // 接下来拒收的帧数，拒收即返回错误

    Partner(sc_module_name n) : sc_module(n), in("in") { in.register_b_transport(this, &Partner::b_transport); }

    void b_transport(tlm_generic_payload& t, sc_time&) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);
        sn65lv1023a_frame* ext = nullptr;
        t.get_extension(ext);
        const uint16_t bits = uint16_t(t.get_data_ptr()[0] | (t.get_data_ptr()[1] << 8));
        rec.push_back({sc_time_stamp(), bits, ext != nullptr && ext->sync});
        if (reject_next > 0) {
            --reject_next;
            t.set_response_status(TLM_GENERIC_ERROR_RESPONSE);
        } else {
            t.set_response_status(TLM_OK_RESPONSE);
        }
    }
};

class Bench : public sc_module {
public:
    sc_signal<bool> den{"den"}, pwrdn_n{"pwrdn_n"}, sync1{"sync1"}, sync2{"sync2"};
    SN65LV1023A dut;
    Partner partner;
    tlm_utils::simple_initiator_socket<Bench> drv;  // 并行侧驱动源
    sc_time T;       // tTCP，取自模型
    sc_time first;   // 第一个采样沿：上升沿为0，下降沿为T/2
    sc_time lat;     // 采样沿到帧末位，取自模型；untimed时为0
    double mhz;      // TCLK频率，MHz，取自配置
    bool timed;      // 是否为定时运行
    double p_pwrdn_mw = 0;  // 测得的掉电功率，mW

    SC_HAS_PROCESS(Bench);
    Bench(sc_module_name n, const std::string& cfg, double mhz_cfg, bool timed_, bool falling)
        : sc_module(n), dut("dut", cfg), partner("partner"), drv("drv"), mhz(mhz_cfg), timed(timed_) {
        dut.den(den);
        dut.pwrdn_n(pwrdn_n);
        dut.sync1(sync1);
        dut.sync2(sync2);
        dut.dout.bind(partner.in);
        drv.bind(dut.din);
        T = dut.tclk_period();
        first = falling ? T * 0.5 : SC_ZERO_TIME;
        lat = dut.frame_latency();
        SC_THREAD(stimulus);
        SC_THREAD(host);
    }

    // 第k个采样沿与中点
    sc_time E(unsigned long k) const { return first + T * double(k); }
    sc_time M(unsigned long k) const { return E(k) + T * 0.5; }
    void until(sc_time t) { if (t > sc_time_stamp()) wait(t - sc_time_stamp()); }

    // 一次突发：words每个10位字2字节小端
    tlm_response_status burst(const std::vector<uint16_t>& words) {
        std::vector<uint8_t> bytes(2 * words.size());
        for (size_t i = 0; i < words.size(); ++i) {
            bytes[2 * i] = uint8_t(words[i] & 0xFF);
            bytes[2 * i + 1] = uint8_t(words[i] >> 8);
        }
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(0);
        t.set_data_ptr(bytes.data());
        t.set_data_length(unsigned(bytes.size()));
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        wave::transport(std::string(this->name()) + ".parallel", drv, t, delay);
        return t.get_response_status();
    }

    // 期望的有效功率：ICCD在10 MHz与66 MHz之间线性插值（数据手册典型值3.3 V，20/55 mA）
    double expected_active_mw() const { return 3.3 * (20.0 + 35.0 * (mhz - 10.0) / 56.0); }

    // 控制引脚与检查，时间与host线程独立
    void stimulus() {
        wait(SC_ZERO_TIME);  // 让仿真开始前写入的引脚初值生效
        CHECK(lat == (timed ? 2 * T + sc_time(2, SC_NS) : SC_ZERO_TIME));  // td(S)+一帧，p.10、p.4

        // 1. 上电：1026个TCLK周期后锁定（p.3、p.10）；有效功率
        until(M(10));
        CHECK(!dut.locked());
        CHECK(std::fabs(dut.power_now_mw() - expected_active_mw()) < 1e-9);
        std::printf("METRIC power_active_mw %.3f\n", dut.power_now_mw());
        until(M(1024));
        CHECK(!dut.locked());
        until(M(1025));
        CHECK(dut.locked());
        CHECK(partner.rec.empty());

        // 2. SYNC1高6个采样沿，E(2201)..E(2206)（p.4、p.6）
        until(M(2200));
        sync1.write(true);
        until(M(2206));
        sync1.write(false);

        // 3. DEN低：E(4002)..E(4009)的8个字高阻（p.5）
        until(M(4000));
        den.write(false);
        until(M(4010));
        den.write(true);

        // 4. DEN在两个采样沿之间拉低：正在送出和排队中的帧被切断
        until(M(5002));
        den.write(false);
        until(M(5006));
        den.write(true);

        // 5. 掉电：PLL停止、输出高阻、功耗降到ICCXD；退出后重新锁定1026个周期（p.5）
        until(M(7000));
        pwrdn_n.write(false);
        until(M(7005));
        CHECK(!dut.locked());
        p_pwrdn_mw = dut.power_now_mw();
        CHECK(std::fabs(p_pwrdn_mw - 3.3 * 0.2) < 1e-9);
        until(M(7010));
        pwrdn_n.write(true);
        until(M(8035));
        CHECK(!dut.locked());
        until(M(8036));
        CHECK(dut.locked());
        std::printf("METRIC power_pwrdn_mw %.3f\n", p_pwrdn_mw);

        // 6. 能耗：稳态下660个TCLK周期（约10 us，66 MHz）
        until(M(9000));
        const double e0 = dut.energy_nj();
        const sc_time t0 = sc_time_stamp();
        until(M(9000) + T * 660.0);
        const double de = dut.energy_nj() - e0;
        const double dt_s = (sc_time_stamp() - t0).to_seconds();
        if (timed) {
            const double expect_nj = expected_active_mw() * dt_s * 1e6;  // mW×s×1e6 = nJ
            CHECK(std::fabs(de - expect_nj) <= 1e-6 * expect_nj);
            std::printf("METRIC energy_10us_nj %.3f\n", de);
        } else {
            CHECK(de == 0.0);
        }

        std::printf("METRIC latency_ns %.3f\n", lat.to_seconds() * 1e9);
        sc_stop();
    }

    // 并行侧突发与串行帧检查
    void host() {
        // H1. 1024个字，覆盖全部取值；突发占用1024个TCLK周期（调用时刻为采样沿），逐帧核对时刻与内容
        until(E(1100));
        size_t base = partner.rec.size();
        unsigned long latched0 = dut.words_latched();
        sc_time t0 = sc_time_stamp();
        std::vector<uint16_t> w(1024);
        for (unsigned i = 0; i < 1024; ++i) w[i] = uint16_t(i);
        CHECK(burst(w) == TLM_OK_RESPONSE);
        CHECK(dut.words_latched() - latched0 == 1024);
        CHECK(sc_time_stamp() - t0 == T * 1024.0);
        until(E(2124) + lat + T);
        CHECK(partner.rec.size() - base == 1024);
        for (unsigned i = 0; i < 1024 && base + i < partner.rec.size(); ++i) {
            const Partner::Rec& r = partner.rec[base + i];
            CHECK(r.t == E(1101 + i) + lat);                    // 第i字在E(1101+i)采样，帧末位为采样沿+lat
            CHECK(!r.sync && r.bits == frame_of(i));       // 起始1、DIN0..9、停止0
        }

        // H2. SYNC期间的突发被忽略，返回错误；随后1031个SYNC帧（从第6拍起1026个）
        until(E(2200));
        base = partner.rec.size();
        unsigned long ignored0 = dut.words_ignored();
        t0 = sc_time_stamp();
        std::vector<uint16_t> s = {0x155, 0x2AA, 0x000, 0x3FF};
        CHECK(burst(s) == TLM_GENERIC_ERROR_RESPONSE);
        CHECK(dut.words_ignored() - ignored0 == 4);
        CHECK(sc_time_stamp() - t0 == T * 4.0);
        until(M(3300));
        unsigned nsync = 0, ndata = 0;
        for (size_t i = base; i < partner.rec.size(); ++i) {
            if (partner.rec[i].sync) {
                ++nsync;
                CHECK(partner.rec[i].bits == 0x03F);  // 6个1后跟6个0
            } else {
                ++ndata;
            }
        }
        CHECK(nsync == 1031);
        CHECK(ndata == 0);
        if (nsync == 1031) {
            CHECK(partner.rec[base].t == E(2201) + lat);
            CHECK(partner.rec[base + 1030].t == E(3231) + lat);
        }
        std::printf("METRIC sync_frames %u\n", nsync);

        // H3. SYNC结束后数据恢复
        until(E(3400));
        base = partner.rec.size();
        CHECK(burst(std::vector<uint16_t>{0x0AB, 0x1CD}) == TLM_OK_RESPONSE);
        until(E(3402) + lat + T);
        CHECK(partner.rec.size() - base == 2);
        if (partner.rec.size() - base == 2) {
            CHECK(partner.rec[base].t == E(3401) + lat && partner.rec[base].bits == frame_of(0x0AB));
            CHECK(partner.rec[base + 1].t == E(3402) + lat && partner.rec[base + 1].bits == frame_of(0x1CD));
        }

        // H4. DEN低：字照常锁存，帧计入frames_hiz且不送出；DEN恢复后数据继续
        until(E(4001));
        base = partner.rec.size();
        latched0 = dut.words_latched();
        unsigned long hiz0 = dut.frames_hiz();
        std::vector<uint16_t> h(8);
        for (unsigned i = 0; i < 8; ++i) h[i] = uint16_t(0x100 + i);
        CHECK(burst(h) == TLM_OK_RESPONSE);
        CHECK(dut.words_latched() - latched0 == 8);
        CHECK(dut.frames_hiz() - hiz0 == 8);
        until(M(4010) + lat + T);
        CHECK(partner.rec.size() == base);
        until(E(4200));
        base = partner.rec.size();
        CHECK(burst(std::vector<uint16_t>{0x2A5}) == TLM_OK_RESPONSE);
        until(E(4201) + lat + T);
        CHECK(partner.rec.size() - base == 1);
        if (partner.rec.size() - base == 1) CHECK(partner.rec[base].t == E(4201) + lat && partner.rec[base].bits == frame_of(0x2A5));

        // H5. DEN在采样沿之间拉低：排队和正在送出的帧被切断（定时）；untimed时前两帧已送出
        until(E(5000));
        unsigned long sent0 = dut.frames_sent(), hiz1 = dut.frames_hiz();
        CHECK(burst(std::vector<uint16_t>{0x011, 0x022, 0x033}) == TLM_OK_RESPONSE);
        until(M(5006) + lat + T);
        const unsigned long ds = dut.frames_sent() - sent0, dh = dut.frames_hiz() - hiz1;
        CHECK(ds + dh == 3);
        CHECK(timed ? ds == 0 : ds == 2);

        // H6. 接收方拒收前两帧：计为丢帧，其余帧正常送出
        until(E(6000));
        base = partner.rec.size();
        sent0 = dut.frames_sent();
        unsigned long lost0 = dut.frames_lost();
        partner.reject_next = 2;
        CHECK(burst(std::vector<uint16_t>{0x0F0, 0x10F, 0x3C3, 0x001}) == TLM_OK_RESPONSE);
        until(E(6004) + lat + T);
        CHECK(partner.rec.size() - base == 4);
        CHECK(dut.frames_lost() - lost0 == 2);
        CHECK(dut.frames_sent() - sent0 == 2);

        // H7. 掉电期间的突发被忽略并返回错误，且无帧送出
        until(E(7001));
        base = partner.rec.size();
        ignored0 = dut.words_ignored();
        t0 = sc_time_stamp();
        CHECK(burst(std::vector<uint16_t>{0x0AA, 0x055}) == TLM_GENERIC_ERROR_RESPONSE);
        CHECK(dut.words_ignored() - ignored0 == 2);
        CHECK(sc_time_stamp() - t0 == T * 2.0);
        until(E(7004));
        CHECK(partner.rec.size() == base);
    }
};

int sc_main(int argc, char* argv[]) {
    std::string config_file = "../../json/sn65lv1023a.json";
    bool timed = true, falling = false;
    double mhz = 0;  // 0表示使用json中的值
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else if (std::strcmp(argv[i], "--falling") == 0) falling = true;
        else if (std::strcmp(argv[i], "--mhz") == 0 && i + 1 < argc) mhz = std::atof(argv[++i]);
        else config_file = argv[i];
    }
    // 在配置副本上改参数；副本写入当前目录（ctest中即构建目录），不改动源码树中的json
    nlohmann::json cfg;
    {
        std::ifstream in(config_file);
        cfg = nlohmann::json::parse(in);
    }
    cfg["timing_enabled"]["value"] = timed;
    cfg["tclk_rf"]["value"] = !falling;
    if (mhz > 0) cfg["tclk_frequency"]["value"] = mhz * 1e6;
    const double mhz_used = cfg["tclk_frequency"]["value"].get<double>() / 1e6;
    const std::string run_file = "sn65lv1023a_run.json";
    std::ofstream(run_file) << cfg.dump(4);

    Bench bench("bench", run_file, mhz_used, timed, falling);
    bench.den.write(true);     // 输出使能
    bench.pwrdn_n.write(true); // 未掉电
    bench.sync1.write(false);
    bench.sync2.write(false);
    wave::SignalObserver wave_pins("wave_pins"); sc_start();
    std::printf("%s (%s, %s, %.1f MHz): %d checks, %d failures\n", failures ? "FAILED" : "PASSED",
                timed ? "timed" : "untimed", falling ? "falling" : "rising", mhz_used, checks, failures);
    return failures ? 1 : 0;
}
