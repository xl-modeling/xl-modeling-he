#include "wave_observer.h"
// SC18IS604模型测试平台
// 按手册第6章与第6.5节的报文格式逐条执行：寄存器与GPIO、I2C写／读／写后读／写后写、
// 地址与数据未应答、超时、字节数错误、缓冲边界、版本串、深度掉电与CS唤醒、复位打断，以及定时与功耗。
// 用法：sc18is604 [config.json] [--untimed]
//   --untimed：在配置副本中把timing_enabled改为false后运行，只检查功能
#include "sc18is604.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <nlohmann/json.hpp>

using namespace sc_core;
using namespace tlm;

static int failures = 0, checks = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; if (failures <= 50) \
    std::printf("FAIL %s:%d %s @%s\n", __FILE__, __LINE__, #cond, sc_time_stamp().to_string().c_str()); } } while (0)

// 8位按位反转，用于主机与器件位序不同时换算线上的字节
static uint8_t rev8(uint8_t b) {
    uint8_t r = 0;
    for (int i = 0; i < 8; ++i) { r = uint8_t((r << 1) | (b & 1)); b = uint8_t(b >> 1); }
    return r;
}

// I2C总线上的目标：0x28为带指针的存储器（第一个写字节为指针，其后的写字节与读字节从指针处顺序存取），
// 0x29为接收器（写入只记录，读回0xA5）。其他地址不应答。存储器初值为mem[i]=i。
class I2cBus : public sc_module {
public:
    struct Record { unsigned addr; bool write; std::vector<uint8_t> data; sc_time t; };  // 每条报文的记录
    tlm_utils::simple_target_socket<I2cBus> socket;  // 与器件的I2C发起套接字相连
    std::vector<Record> log;          // 报文记录，时刻为报文开始
    std::vector<uint8_t> mem;         // 0x28存储器，256字节
    uint8_t ptr = 0;                  // 0x28的当前指针
    double stretch_s = 0;             // 下一条报文拉低SCL的时间，s（时钟延展，用于超时）
    int nack_data_at = -1;            // 写数据第k个（0起）不应答；-1表示不发生
    bool nack_read_addr = false;      // 写后读时读地址不应答

    I2cBus(sc_module_name n) : sc_module(n), socket("socket"), mem(256) {
        for (unsigned i = 0; i < 256; ++i) mem[i] = uint8_t(i);
        socket.register_b_transport(this, &I2cBus::b_transport);
    }

private:
    uint8_t read_byte(unsigned addr) { return addr == 0x28 ? mem[ptr++] : 0xA5; }

    void b_transport(tlm_generic_payload& t, sc_time&) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);
        SC18IS604::I2cExtension* ext = t.get_extension<SC18IS604::I2cExtension>();
        const unsigned addr = unsigned(t.get_address());
        const bool wr = t.get_command() == TLM_WRITE_COMMAND;
        const unsigned len = t.get_data_length();
        uint8_t* p = t.get_data_ptr();
        log.push_back({addr, wr, std::vector<uint8_t>(p, p + (wr ? len : 0)), sc_time_stamp()});
        ext->stretch_s = stretch_s;
        ext->nack_at = -1;
        if (addr != 0x28 && addr != 0x29) {  // 没有这个地址：第一个地址字节不应答
            ext->nack_at = 0;
            t.set_response_status(TLM_ADDRESS_ERROR_RESPONSE);
            return;
        }
        const unsigned N = wr ? len : 0;
        if (wr && nack_data_at >= 0 && unsigned(nack_data_at) < N) {  // 第k个数据字节不应答，之前的字节不写入
            ext->nack_at = nack_data_at + 1;
            t.set_response_status(TLM_GENERIC_ERROR_RESPONSE);
            return;
        }
        if (wr && addr == 0x28 && N > 0) {  // 写阶段：第一个字节为指针，其余写入存储器
            ptr = p[0];
            for (unsigned i = 1; i < N; ++i) mem[ptr++] = p[i];
        }
        if (wr && ext->read_len > 0 && nack_read_addr) {  // 写后读：读地址不应答，位置是N+1
            ext->nack_at = int(N) + 1;
            t.set_response_status(TLM_ADDRESS_ERROR_RESPONSE);
            return;
        }
        if (!wr) {
            for (unsigned i = 0; i < len; ++i) p[i] = read_byte(addr);
        } else if (ext->read_len > 0) {  // 写后读：读字节填入扩展，从指针处顺序取
            ext->combined_handled = true;
            for (unsigned i = 0; i < ext->read_len; ++i) ext->rx[i] = read_byte(addr);
        }
        t.set_response_status(TLM_OK_RESPONSE);
    }
};

// 主机：通过SPI帧访问器件；另有复位发生器（唯一驱动reset_n以外的写入来自sc_main的初始值）
class Host : public sc_module {
public:
    tlm_utils::simple_initiator_socket<Host> spi;  // 与器件的SPI目标套接字相连
    SC18IS604& dut;
    I2cBus& bus;
    bool timed;
    sc_signal<bool>& int_n;
    sc_signal<bool, SC_MANY_WRITERS>& reset_n;
    sc_signal<bool>& cs_n;
    sc_signal<sc_dt::sc_uint<5>>& gpio_in;
    sc_signal<sc_dt::sc_uint<5>>& gpio_out;
    sc_signal<sc_dt::sc_uint<5>>& gpio_oe;
    sc_event reset_req;               // 请求复位发生器动作
    sc_time reset_after, reset_len;   // 请求后经过reset_after拉低reset_n，持续reset_len
    std::vector<uint8_t> miso;        // 最近一帧的MISO（主机视角）
    bool finished = false;            // 测试平台执行到结束

    SC_HAS_PROCESS(Host);
    Host(sc_module_name n, SC18IS604& d, I2cBus& b, bool t, sc_signal<bool>& intn, sc_signal<bool, SC_MANY_WRITERS>& rst,
         sc_signal<bool>& cs, sc_signal<sc_dt::sc_uint<5>>& gin, sc_signal<sc_dt::sc_uint<5>>& gout,
         sc_signal<sc_dt::sc_uint<5>>& goe)
        : sc_module(n), spi("spi"), dut(d), bus(b), timed(t), int_n(intn), reset_n(rst), cs_n(cs), gpio_in(gin),
          gpio_out(gout), gpio_oe(goe) {
        SC_THREAD(run);
        SC_THREAD(resetter);
    }

    // 发送一帧：mosi为主机的逻辑字节，host_lsb为主机位序；返回状态，MISO放入miso
    tlm_response_status frame(std::vector<uint8_t> mosi, double sclk = 1e6, bool host_lsb = false) {
        SC18IS604::SpiExtension ext;
        ext.mode = 3;  // SC18IS604 uses CPOL=1, CPHA=1.
        ext.lsb_first = host_lsb;
        ext.sclk_hz = sclk;
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(0);
        t.set_data_ptr(mosi.data());
        t.set_data_length(unsigned(mosi.size()));
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        t.set_extension(&ext);
        wave::transport(std::string(this->name()) + ".spi", spi, t, delay);
        t.clear_extension(&ext);
        miso = ext.miso;
        return t.get_response_status();
    }
    void wreg(uint8_t r, uint8_t v) { frame({0x20, r, v}); }
    uint8_t rreg(uint8_t r) { frame({0x21, r, 0x00}); return miso[2]; }  // 主机与器件位序相同时使用
    // 主机位序与器件不同时：线上字节按位反转，读回值也反转，返回器件寄存器的值
    uint8_t rreg_h(uint8_t r, bool host_lsb) {
        const bool f = host_lsb != dut.lsb_first();
        frame({f ? rev8(0x21) : uint8_t(0x21), f ? rev8(r) : r, 0x00}, 1e6, host_lsb);
        return f ? rev8(miso[2]) : miso[2];
    }

    void settle() { wait(SC_ZERO_TIME); wait(SC_ZERO_TIME); }  // 引脚经SC_METHOD在delta周期后更新
    void wait_int() { settle(); if (int_n.read()) wait(int_n.negedge_event()); settle(); }  // 等INT拉低
    static bool near_s(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }
    static double us(sc_time t) { return t.to_seconds() * 1e6; }

    void resetter() {
        while (true) {
            wait(reset_req);
            wait(reset_after);
            reset_n.write(false);
            wait(reset_len);
            reset_n.write(true);
        }
    }

    void run() {
        settle();
        sc_time fe, ti;  // fe：帧结束时刻；ti：INT拉低时刻

        // 0. 外部可读信息取自json
        CHECK(dut.get_name() == "sc18is604" && dut.get_version() == 0.1);
        CHECK(near_s(dut.get_latency(), 35000.0, 1e-9) && dut.get_area() == 32.0 && dut.get_power() == 6.93);
        std::printf("INFO name=%s version=%.1f latency=%.1f ns area=%.1f mm2 power=%.2f mW\n", dut.get_name().c_str(),
                    dut.get_version(), dut.get_latency(), dut.get_area(), dut.get_power());

        // 1. 复位后的状态：INT高，GPIO全部输入，寄存器为复位值，I2CStat为F0h（无中断）
        settle();
        CHECK(int_n.read() && gpio_oe.read().to_uint() == 0 && !dut.busy() && !dut.power_down() && !dut.lsb_first());
        CHECK(rreg(0x00) == 0x00 && rreg(0x02) == 0x19 && rreg(0x03) == 0x00 && rreg(0x05) == 0x00);
        CHECK(rreg(0x04) == 0xF0);
        CHECK(rreg(0x01) == 0x1F);  // 外部上拉为1，五个GPIO都读到1
        frame({0x77, 0x00});        // 未定义命令：给出警告，不执行，MISO为0
        CHECK(miso[0] == 0 && miso[1] == 0 && int_n.read());

        // 2. 寄存器：IOConfig、IOState（驱动与释放）、I2CClk、I2CTO、I2CAdr；I2CStat只读
        wreg(0x00, 0x4E);  // GPIO0推挽（10），GPIO1开漏（11），GPIO2输入（00），GPIO3输入（01）
        CHECK(rreg(0x00) == 0x4E);
        wreg(0x01, 0x1F);  // 锁存GPIO0–3为1；bit4写入无效
        settle();
        CHECK(gpio_oe.read().to_uint() == 1 && (gpio_out.read().to_uint() & 1) == 1);  // GPIO1开漏且锁存1：释放
        CHECK(rreg(0x01) == 0x1F);
        wreg(0x01, 0x00);  // 锁存为0：GPIO0推挽拉低，GPIO1开漏拉低
        settle();
        CHECK(gpio_oe.read().to_uint() == 3 && gpio_out.read().to_uint() == 0);
        CHECK(rreg(0x01) == 0x1C);
        wreg(0x01, 0x0F);
        settle();
        CHECK(gpio_oe.read().to_uint() == 1);
        gpio_in.write(0x1D);  // 外部把GPIO1拉低（GPIO1为释放状态）
        settle();
        CHECK(rreg(0x01) == 0x1D);
        gpio_in.write(0x1F);
        settle();
        wreg(0x00, 0x00);  // 全部输入
        settle();
        CHECK(gpio_oe.read().to_uint() == 0);
        wreg(0x02, 5);  // I2CClk=5：375 kHz
        CHECK(rreg(0x02) == 5 && near_s(dut.i2c_clock_hz(), 375000.0, 1e-6));
        wreg(0x03, 0x03);  // TE=1，TO[7:1]=1
        CHECK(rreg(0x03) == 0x03 && near_s(dut.i2c_timeout_s(), 409.6e-6, 1e-9));
        wreg(0x03, 0x00);
        wreg(0x05, 0xA0);
        CHECK(rreg(0x05) == 0xA0);
        wreg(0x04, 0x00);  // I2CStat只读，写无效
        CHECK(rreg(0x04) == 0xF0);
        wreg(0x06, 0x55);  // 未定义的地址，写无效
        wreg(0x02, 5);

        // 3. SPI位序：0x18设置LSB先发，主机与器件位序不同时线上字节按位反转（p.11）
        frame({0x18, 0x81});
        CHECK(dut.lsb_first());
        CHECK(rreg_h(0x02, false) == 5);  // 主机MSB，器件LSB：读回的值仍是寄存器值
        CHECK(rreg_h(0x02, true) == 5);   // 主机LSB，器件LSB：位序一致
        frame({0x18, 0x42});              // 0x42与0x18在线上按位反转后相同，因此两种位序都能收到
        CHECK(!dut.lsb_first());
        frame({0x18, 0x55});              // 未定义的配置值：警告，不改变设置
        CHECK(!dut.lsb_first());
        CHECK(rreg_h(0x02, true) == 5);   // 主机LSB，器件MSB：字节反转后读回正确
        CHECK(rreg(0x02) == 5);

        // 4. 写N字节（0x00）：地址LSB被忽略，第一个数据字节作为指针，目标写入存储器（p.9）
        frame({0x00, 0x04, 0x51, 0x10, 0xAA, 0xBB, 0xCC});
        fe = sc_time_stamp();
        CHECK(dut.busy() && dut.i2c_stat() == 0xF3 && int_n.read());  // 忙：F3h，无中断
        wait_int();
        ti = sc_time_stamp();
        if (timed) {
            CHECK(near_s((ti - fe).to_seconds(), 35e-6 + 9.0 * 5 / 375e3));  // td＋5字节，每字节9个SCL
            std::printf("METRIC write4_frame_end_to_int_us %.3f\n", us(ti - fe));
        }
        CHECK(!dut.busy() && dut.i2c_stat() == 0xF0 && !int_n.read());
        CHECK(!bus.log.empty() && bus.log.back().addr == 0x28 && bus.log.back().write);
        CHECK(!bus.log.empty() && bus.log.back().data == std::vector<uint8_t>({0x10, 0xAA, 0xBB, 0xCC}));
        CHECK(bus.mem[0x10] == 0xAA && bus.mem[0x11] == 0xBB && bus.mem[0x12] == 0xCC && bus.ptr == 0x13);
        CHECK(rreg(0x04) == 0xF0);  // 读I2CStat清INT
        settle();
        CHECK(int_n.read());

        // 5. 读N字节（0x01）：结果进入接收缓冲，读缓冲不消耗数据、不清INT（p.10–11）
        frame({0x01, 0x03, 0x51});
        fe = sc_time_stamp();
        wait_int();
        ti = sc_time_stamp();
        if (timed) CHECK(near_s((ti - fe).to_seconds(), 35e-6 + 9.0 * 4 / 375e3));  // 地址＋3字节
        CHECK(dut.i2c_stat() == 0xF0 && !bus.log.empty() && !bus.log.back().write);
        CHECK(dut.buffer_byte(0) == 0x13 && dut.buffer_byte(1) == 0x14 && dut.buffer_byte(2) == 0x15);
        frame({0x06, 0x00, 0x00, 0x00});
        CHECK(miso[1] == 0x13 && miso[2] == 0x14 && miso[3] == 0x15);  // 命令字节之后的时隙返回缓冲
        settle();
        CHECK(!int_n.read());  // 读缓冲不清INT
        frame({0x06, 0x00, 0x00, 0x00});
        CHECK(miso[1] == 0x13 && miso[3] == 0x15);  // 不消耗数据
        CHECK(rreg(0x04) == 0xF0);
        settle();
        CHECK(int_n.read());

        // 6. 写后读（0x02）：写阶段设置指针，读阶段取回3字节（一条报文，Sr，p.10）
        frame({0x02, 0x01, 0x03, 0x50, 0x20, 0x51});
        fe = sc_time_stamp();
        wait_int();
        ti = sc_time_stamp();
        if (timed) CHECK(near_s((ti - fe).to_seconds(), 35e-6 + 9.0 * 6 / 375e3));  // 地址＋1＋地址＋3字节
        CHECK(!bus.log.empty() && bus.log.back().write && bus.log.back().data == std::vector<uint8_t>({0x20}));
        frame({0x06, 0x00, 0x00, 0x00});
        CHECK(miso[1] == 0x20 && miso[2] == 0x21 && miso[3] == 0x22);
        CHECK(rreg(0x04) == 0xF0);
        settle();

        // 7. 写后写（0x03）：两条报文依次执行（p.11）
        frame({0x03, 0x02, 0x02, 0x50, 0x30, 0x77, 0x52, 0x12, 0x34});
        fe = sc_time_stamp();
        wait_int();
        ti = sc_time_stamp();
        if (timed) CHECK(near_s((ti - fe).to_seconds(), 35e-6 + 9.0 * 6 / 375e3));  // 两条报文各3字节
        CHECK(bus.mem[0x30] == 0x77 && bus.ptr == 0x31);
        CHECK(bus.log.size() >= 2 && bus.log[bus.log.size() - 1].addr == 0x29 &&
              bus.log[bus.log.size() - 1].data == std::vector<uint8_t>({0x12, 0x34}));
        CHECK(bus.log[bus.log.size() - 2].addr == 0x28 &&
              bus.log[bus.log.size() - 2].data == std::vector<uint8_t>({0x30, 0x77}));
        CHECK(dut.i2c_stat() == 0xF0);
        CHECK(rreg(0x04) == 0xF0);
        settle();

        // 8. 忙时的新I2C命令被忽略，I2CStat保持F3h（p.7）
        frame({0x01, 0x01, 0x51});  // 单字节读，进行中
        size_t n0 = bus.log.size();
        frame({0x00, 0x01, 0x51, 0x99});  // 忙时发出，被忽略
        CHECK(dut.busy() && dut.i2c_stat() == 0xF3);
        wait_int();
        CHECK(bus.log.size() == n0 + 1 && bus.log.back().write == false);  // 只有前一条读报文
        wait(1, SC_MS);
        CHECK(bus.log.size() == n0 + 1);  // 被忽略的命令不排队，之后也不执行
        CHECK(rreg(0x04) == 0xF0);
        settle();

        // 9. 超时（TE=1）：报文时间＋时钟延展超过超时时间时F8h（p.7–8）；TE=0时不超时
        if (timed) {
            wreg(0x03, 0x03);  // 超时时间 = 6/15 MHz × 1024 = 409.6 µs
            bus.stretch_s = 1e-3;
            frame({0x01, 0x01, 0x51});
            fe = sc_time_stamp();
            wait_int();
            ti = sc_time_stamp();
            CHECK(near_s((ti - fe).to_seconds(), 35e-6 + 409.6e-6, 1e-9));  // 在超时时刻结束
            CHECK(dut.i2c_stat() == 0xF8 && !dut.busy());
            std::printf("METRIC timeout_frame_end_to_int_us %.3f\n", us(ti - fe));
            CHECK(rreg(0x04) == 0xF8);
            settle();
            wreg(0x03, 0x02);  // TE=0
            frame({0x01, 0x01, 0x51});
            fe = sc_time_stamp();
            wait_int();
            ti = sc_time_stamp();
            CHECK(near_s((ti - fe).to_seconds(), 35e-6 + 9.0 * 2 / 375e3 + 1e-3));  // 不超时，时钟延展计入
            CHECK(dut.i2c_stat() == 0xF0);
            CHECK(rreg(0x04) == 0xF0);
            settle();
            bus.stretch_s = 0;
            wreg(0x03, 0x00);
        }

        // 10. 地址未应答与数据未应答（p.7）
        frame({0x00, 0x01, 0x60, 0xAA});  // 0x30没有目标
        fe = sc_time_stamp();
        wait_int();
        ti = sc_time_stamp();
        CHECK(dut.i2c_stat() == 0xF1);
        if (timed) CHECK(near_s((ti - fe).to_seconds(), 35e-6 + 9.0 / 375e3));  // 只到地址字节
        CHECK(rreg(0x04) == 0xF1);
        settle();
        bus.nack_data_at = 1;  // 第二个写数据字节不应答
        frame({0x00, 0x03, 0x50, 0x40, 0x01, 0x02});
        fe = sc_time_stamp();
        wait_int();
        ti = sc_time_stamp();
        CHECK(dut.i2c_stat() == 0xF2);
        if (timed) CHECK(near_s((ti - fe).to_seconds(), 35e-6 + 9.0 * 3 / 375e3));  // 地址、第1字节、第2字节
        CHECK(bus.mem[0x40] == 0x40);  // 失败的报文不写入目标
        bus.nack_data_at = -1;
        CHECK(rreg(0x04) == 0xF2);
        settle();
        const uint8_t b0 = dut.buffer_byte(0);
        bus.nack_read_addr = true;  // 写后读：读地址不应答
        frame({0x02, 0x01, 0x02, 0x50, 0x20, 0x51});
        fe = sc_time_stamp();
        wait_int();
        ti = sc_time_stamp();
        CHECK(dut.i2c_stat() == 0xF1);
        if (timed) CHECK(near_s((ti - fe).to_seconds(), 35e-6 + 9.0 * 3 / 375e3));  // 地址、数据、读地址
        CHECK(dut.buffer_byte(0) == b0);  // 失败的读不改变接收缓冲
        bus.nack_read_addr = false;
        CHECK(rreg(0x04) == 0xF1);
        settle();

        // 11. 字节数与命令声明不符：F9h，立即给出中断，不执行I2C（p.7）
        n0 = bus.log.size();
        frame({0x00, 0x05, 0x50, 0x01, 0x02});  // 声明5字节，实际2字节
        CHECK(dut.i2c_stat() == 0xF9 && !dut.busy());
        settle();
        CHECK(!int_n.read());
        CHECK(rreg(0x04) == 0xF9);
        settle();
        frame({0x01});  // 读命令缺少字节数与地址
        CHECK(dut.i2c_stat() == 0xF9);
        CHECK(rreg(0x04) == 0xF9);
        settle();
        if (timed) wait(1, SC_MS);
        CHECK(bus.log.size() == n0);

        // 12. 缓冲边界：255字节写（指针＋254字节写入存储器），255字节读，读缓冲超过255字节回绕
        std::vector<uint8_t> big(3 + 255, 0);
        big[0] = 0x00; big[1] = 255; big[2] = 0x50; big[3] = 0x00;
        for (std::size_t i = 4; i < big.size(); ++i) big[i] = uint8_t(i);
        frame(big);
        wait_int();
        CHECK(dut.i2c_stat() == 0xF0 && !bus.log.empty() && bus.log.back().data.size() == 255);
        CHECK(bus.mem[0] == big[4] && bus.mem[253] == big[257]);
        CHECK(rreg(0x04) == 0xF0);
        settle();
        const uint8_t p0 = bus.ptr;
        frame({0x01, 0xFF, 0x51});
        wait_int();
        bool rd_ok = dut.i2c_stat() == 0xF0;
        for (unsigned i = 0; i < 255; ++i) rd_ok = rd_ok && dut.buffer_byte(i) == bus.mem[uint8_t(p0 + i)];
        CHECK(rd_ok);
        CHECK(rreg(0x04) == 0xF0);
        settle();
        std::vector<uint8_t> rb(301, 0);
        rb[0] = 0x06;
        frame(rb);
        CHECK(miso[1] == dut.buffer_byte(0) && miso[255] == dut.buffer_byte(254));
        CHECK(miso[256] == dut.buffer_byte(0) && miso[301 - 1] == dut.buffer_byte(299 % 255));  // 超过255字节回绕（模型假设）
        n0 = bus.log.size();
        std::vector<uint8_t> tx(5 + 200 + 100, 0x33);  // 写后写：200＋100＝300字节超过发送缓冲
        tx[0] = 0x03; tx[1] = 200; tx[2] = 100; tx[3] = 0x50; tx[4 + 200] = 0x52;
        frame(tx);
        CHECK(dut.i2c_stat() == 0xF9);
        settle();
        CHECK(bus.log.size() == n0);
        CHECK(rreg(0x04) == 0xF9);
        settle();
        std::vector<uint8_t> ab(5 + 128 + 127, 0x44);  // 写后写：128＋127＝255字节，恰好可以执行
        ab[0] = 0x03; ab[1] = 128; ab[2] = 127; ab[3] = 0x50; ab[4] = 0x00; ab[4 + 128] = 0x52;
        frame(ab);
        wait_int();
        CHECK(dut.i2c_stat() == 0xF0 && bus.log.size() == n0 + 2);
        CHECK(rreg(0x04) == 0xF0);
        settle();

        // 13. 版本串（0xFE）：16字节含结束符写入接收缓冲，并置位INT（p.13）
        const uint8_t keep16 = dut.buffer_byte(16);
        frame({0xFE});
        settle();
        CHECK(!int_n.read());
        frame({0x06, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0});
        CHECK(std::memcmp(&miso[1], "SC18IS604 1.0.0", 16) == 0);
        CHECK(dut.buffer_byte(16) == keep16);  // 版本串之后的内容不变
        CHECK(rreg(0x04) == 0xF0);
        settle();
        CHECK(int_n.read());

        // 14. 深度掉电：必须恰好为0x30 0x5A 0xA5；掉电中SPI帧不响应；CS下降沿唤醒（p.13）
        frame({0x30, 0x5A});
        CHECK(!dut.power_down());
        frame({0x30, 0x5A, 0xA5, 0x00});
        CHECK(!dut.power_down());
        frame({0x30, 0x5A, 0xA5});
        CHECK(dut.power_down());
        frame({0x21, 0x02, 0x00});  // 掉电中的帧不响应
        CHECK(miso[2] == 0xFF && dut.power_down() && dut.reg(0x02) == 5);
        if (timed) {
            const double e0 = dut.energy_nj();
            wait(1, SC_MS);
            const double pd_mw = (dut.energy_nj() - e0) / 1e3;
            std::printf("METRIC power_down_mw %.5f\n", pd_mw);
            CHECK(near_s(pd_mw, 3.3 * 0.006, 1e-6));
        }
        cs_n.write(false);  // CS拉低唤醒
        settle();
        CHECK(!dut.power_down());
        cs_n.write(true);
        settle();
        CHECK(rreg(0x02) == 5);
        // 报文进行中的掉电命令被忽略（模型假设）
        frame({0x00, 0x10, 0x50, 0x00, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15});
        frame({0x30, 0x5A, 0xA5});
        CHECK(!dut.power_down());
        wait_int();
        CHECK(rreg(0x04) == 0xF0);
        settle();

        // 15. 功耗：空闲（IDD(idle)），I2C报文进行中（IDD(oper)）
        if (timed) {
            double e0 = dut.energy_nj();
            wait(1, SC_MS);
            const double idle_mw = (dut.energy_nj() - e0) / 1e3;
            std::printf("METRIC power idle_mw %.4f\n", idle_mw);
            CHECK(near_s(idle_mw, 3.3 * 1.3, 1e-6));
            frame({0x00, 0x10, 0x50, 0x00, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15});
            fe = sc_time_stamp();
            e0 = dut.energy_nj();
            wait_int();
            ti = sc_time_stamp();
            const double busy_mw = (dut.energy_nj() - e0) / ((ti - fe).to_seconds() * 1e6);
            std::printf("METRIC power oper_mw %.4f\n", busy_mw);
            CHECK(near_s(busy_mw, 3.3 * 2.1, 1e-6));
            CHECK(rreg(0x04) == 0xF0);
            settle();
            // 1.2 MHz：3字节帧 = 8×3/1.2 MHz＋2×8 µs = 36 µs
            const sc_time f0 = sc_time_stamp();
            frame({0x21, 0x02, 0x00}, 1.2e6);
            CHECK(near_s((sc_time_stamp() - f0).to_seconds(), 36e-6, 1e-9));
        }

        // 16. 复位打断（仅定时运行，时间相关）
        if (timed) {
            // 16a. 复位打断SPI帧：帧中途返回不响应，命令不执行，无报文
            n0 = bus.log.size();
            reset_after = sc_time(20, SC_US);
            reset_len = sc_time(5, SC_US);
            reset_req.notify();
            const tlm_response_status st = frame({0x00, 0x03, 0x50, 0x01, 0x02, 0x03});
            CHECK(st == TLM_GENERIC_ERROR_RESPONSE);
            wait(10, SC_US);
            CHECK(bus.log.size() == n0 && dut.i2c_stat() == 0xF0 && int_n.read() && !dut.busy());
            CHECK(dut.reg(0x02) == 0x19);  // 复位回到默认的I2CClk
            wreg(0x02, 5);
            // 16b. 复位打断td：I2C不发起，目标没有收到报文
            n0 = bus.log.size();
            frame({0x01, 0x01, 0x51});
            reset_after = sc_time(10, SC_US);
            reset_len = sc_time(5, SC_US);
            reset_req.notify();
            wait(40, SC_US);
            CHECK(bus.log.size() == n0 && !dut.busy() && dut.i2c_stat() == 0xF0 && int_n.read());
            // 16c. 复位打断I2C报文（目标在报文开始时已被调用，见说明）：状态回复位值，无INT
            n0 = bus.log.size();
            frame({0x00, 0x10, 0x50, 0x00, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15});
            reset_after = sc_time(150, SC_US);
            reset_len = sc_time(5, SC_US);
            reset_req.notify();
            wait(200, SC_US);
            CHECK(!dut.busy() && dut.i2c_stat() == 0xF0 && int_n.read());
            CHECK(bus.log.size() == n0 + 1);
            settle();
        }
        // 16d. 复位为低期间SPI帧不响应（定时与功能运行都检查）
        reset_after = sc_time(0, SC_US);
        reset_len = sc_time(1, SC_MS);
        reset_req.notify();
        wait(1, SC_US);
        const tlm_response_status st2 = frame({0x20, 0x02, 0x07});
        CHECK(st2 == TLM_GENERIC_ERROR_RESPONSE && miso[2] == 0xFF);
        CHECK(dut.reg(0x02) == 0x19);  // 写入未生效
        wait(1, SC_MS);
        wreg(0x02, 5);
        CHECK(rreg(0x02) == 5);

        finished = true;
        sc_stop();
    }
};

int sc_main(int argc, char* argv[]) {
    std::string config_file = "../../json/sc18is604.json";
    bool timed = true;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else config_file = argv[i];
    }
    if (!timed) {  // 功能运行：在配置副本中关闭timing_enabled
        std::ifstream in(config_file);
        nlohmann::json cfg = nlohmann::json::parse(in);
        cfg["timing_enabled"]["value"] = false;
        config_file = "sc18is604_untimed.json";
        std::ofstream(config_file) << cfg.dump(4);
    }
    sc_report_handler::set_actions(SC_WARNING, SC_DISPLAY);  // 未定义命令的警告只显示

    sc_signal<bool> int_n("int_n");
    sc_signal<bool, SC_MANY_WRITERS> reset_n("reset_n");
    sc_signal<bool> cs_n("cs_n");
    sc_signal<sc_dt::sc_uint<5>> gpio_in("gpio_in"), gpio_out("gpio_out"), gpio_oe("gpio_oe");
    SC18IS604 dut("sc18is604", config_file);
    I2cBus bus("i2c_bus");
    dut.int_n(int_n);
    dut.reset_n(reset_n);
    dut.cs_n(cs_n);
    dut.gpio_in(gpio_in);
    dut.gpio_out(gpio_out);
    dut.gpio_oe(gpio_oe);
    dut.i2c.bind(bus.socket);
    reset_n.write(true);
    cs_n.write(true);
    gpio_in.write(0x1F);  // 未驱动的引脚由外部上拉为高
    Host host("host", dut, bus, timed, int_n, reset_n, cs_n, gpio_in, gpio_out, gpio_oe);
    host.spi.bind(dut.spi);

    wave::SignalObserver wave_pins("wave_pins"); sc_start(sc_time(1, SC_SEC));  // 有限的仿真时长；测试平台正常结束时由sc_stop结束
    if (!host.finished) {
        ++failures;
        std::printf("FAIL testbench did not run to completion\n");
    }
    std::printf("%s (%s): %d checks, %d failures\n", failures ? "FAILED" : "PASSED",
                timed ? "timed" : "untimed", checks, failures);
    return failures ? 1 : 0;
}
