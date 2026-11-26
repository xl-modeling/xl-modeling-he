#ifndef AUDIO_EQ_FC_H
#define AUDIO_EQ_FC_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "utils/configurable.h"

// ============================================================
// 音频处理器芯粒（虚拟芯粒，处理-专用处理器-数字均衡器）
//   - 输入：16 位 PCM 立体声，48 kHz，交织排列（L,R,L,R,...），一个“帧”为一个立体声采样对
//   - 处理链（每帧，两声道相互独立）：
//       1. EQ：N 段（json: eq_sections，默认 5）级联双二阶节，第 s 段输出作为第 s+1 段输入
//       2. 主音量：Q1.15 增益
//       3. 硬限幅：幅值限制在 [-LIMIT, +LIMIT]
//     bypass 位置 1 时输出 = 输入（逐位透传），EQ/音量/限幅均不作用，滤波状态不更新
//   - 接口：一个 TLM-2.0 target socket（阻塞传输），按
//       "写系数 -> 写音量/限幅 -> 写输入帧 -> 写帧数 -> 启动 -> 等待完成 -> 读输出帧" 交互
//   - 时序：F 帧耗时 = F × latency（latency = cycles_per_frame / clock_frequency），
//           完成时刻 = 启动时刻 + F × latency；计算期间拒绝除 RESET 外的所有访问
//   - 对外提供 name / version / latency / power / area 读取接口（数值来自 json）
//
// ---------- 定点规则（逐位可复现，Python 参考实现与此一致）----------
//   系数 b0,b1,b2,a1,a2：int32，Q2.30（真值 = 整数 / 2^30），由主机写入。a0 已归一化为 1。
//   信号样本：int16（两声道输入、各段输出、音量输出、限幅输出均为 int16）。
//   sat16(x)：饱和到 [-32768, 32767]。
//   双二阶节 s（DF-I，每声道每段独立保存 4 个 int16 状态 x1, x2, y1, y2，复位后为 0）：
//       acc = b0*x0 + b1*x1 + b2*x2 - a1*y1 - a2*y2        （全部 int64 精确运算，无中间溢出）
//       y0  = sat16( (acc + 2^29) >> 30 )                    （round-half-up：加 2^29 后算术右移 30）
//       状态更新：x2 <- x1, x1 <- x0, y2 <- y1, y1 <- y0    （y 为饱和后的值）
//   音量 VOLUME（Q1.15，int16 有符号，真值 = 整数 / 2^15，范围 [-1, 1)）：
//       v = sat16( (y * VOLUME + 2^14) >> 15 )
//   限幅 LIMIT（int16，合法范围 0 ~ 32767）：
//       v = clamp(v, -LIMIT, +LIMIT)
//   “>>” 为算术右移（向负无穷取整）。
//
// 寄存器（偏移地址，控制/状态/参数寄存器均为 32 位小端，访问长度必须为 4）
//   0x0000 CONTROL     读写：bit0 START（写 1 启动，脉冲）、bit1 RESET（写 1 复位，脉冲）、
//                              bit2 BYPASS（粘滞位：每次写 CONTROL 都会更新，因此 START 写入须携带当前 BYPASS 值；
//                              计算中不可修改）
//   0x0004 STATUS      读：IDLE / READY / BUSY / DONE / ERROR，见 StatusBits
//   0x0008 FRAMES     读写：本次处理的帧数，范围 0 ~ max_frames；越界置 ERROR
//   0x000C VOLUME      读写：主音量 Q1.15（低 16 位有符号，读回符号扩展）
//   0x0010 LIMIT       读写：限幅阈值（0 ~ 32767）；越界时不写入并置 ERROR
//   0x0100 COEF        读写：系数数组，词地址 = COEF + ((ch * N + sec) * 5 + k) * 4，
//                              ch = 0(L)/1(R)，sec = 0..N-1，k = 0:b0 1:b1 2:b2 3:a1 4:a2
//                              共 2 × N × 5 个词（N = eq_sections）
//   0x1000 DATA_IN     写：输入帧缓冲区（交织 int16），偏移 2 字节对齐，长度为偶数，
//                              最大 max_frames × 4 字节，越界返回地址错误
//   0x2000 DATA_OUT    读：输出帧缓冲区（交织 int16，DONE 时有效），读取范围 F × 4 字节以内
//
// 控制/状态语义
//   - START：要求 STATUS = READY（已写入合法 FRAMES）；启动时清除“帧数已设置”标志。
//     非 READY 时写 START 被忽略；计算中写 START 返回地址错误。
//   - RESET：立即中止计算（计算中则结果丢弃），清空两声道滤波状态、输入/输出缓冲区、FRAMES 与 ERROR，
//     回到 IDLE；系数、音量、限幅、bypass 保持不变。
//   - ERROR：FRAMES 或 LIMIT 越界时置位（分别记录），对应寄存器的合法写入清除该项，RESET 清除全部；
//     ERROR 下 START 无效。
//   - 计算中（BUSY）只接受 RESET，其余写访问（系数、音量、限幅、FRAMES、CONTROL 的 START/BYPASS、DATA_IN）
//     与读 DATA_OUT 均返回地址错误；读 STATUS、FRAMES 等不受限制。
//   - 读 DATA_OUT 要求 DONE 状态，否则返回地址错误；DONE 状态下写 DATA_IN 不影响已完成的输出。
//   - 非法地址、长度非 4 的寄存器访问、越界缓冲区访问返回 TLM_ADDRESS_ERROR_RESPONSE；
//     带字节使能、空指针、零长度返回 TLM_GENERIC_ERROR_RESPONSE。
//   - 每次访问在返回的 delay 上累加 access_latency。
// ============================================================
class AudioEqFc
    : public sc_core::sc_module
    , public Configurable<AudioEqFc>
{
public:
    tlm_utils::simple_target_socket<AudioEqFc> target_socket;

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        unsigned sample_rate_hz;        // 采样率 (Hz)，仅记录
        unsigned eq_sections;           // 每声道 EQ 段数 N
        unsigned max_frames;            // 帧缓冲容量 (frame)
        double clock_frequency_mhz;     // 核心时钟 (MHz)
        unsigned cycles_per_frame;      // 每帧时钟周期数
        double access_latency_ns;       // 单次寄存器访问的总线延迟 (ns)
        double latency_ns;              // 每帧处理延迟 (ns)
        double power_mw;                // 功耗 (mW)
        double area_mm2;                // 面积 (mm²)
    );

    // json 为扁平格式（各字段 {type, value, unit, editable}），直接读取顶层字段
    CFGS_FUNC_DECLARE{
        std::ifstream f(json_path, std::ios::in);
        if (!f.is_open())
            throw std::runtime_error(std::string("Cannot open file: ") + json_path);

        nlohmann::json j = nlohmann::json::parse(f);
        configs cfgs;
        cfgs.module_name = j.at("name").at("value");
        cfgs.version = j.at("version").at("value");
        cfgs.category = j.at("category").at("value");
        cfgs.sample_rate_hz = j.at("sample_rate").at("value");
        cfgs.eq_sections = j.at("eq_sections").at("value");
        cfgs.max_frames = j.at("max_frames").at("value");
        cfgs.clock_frequency_mhz = j.at("clock_frequency").at("value");
        cfgs.cycles_per_frame = j.at("cycles_per_frame").at("value");
        cfgs.access_latency_ns = j.at("access_latency").at("value");
        cfgs.latency_ns = j.at("latency").at("value");
        cfgs.power_mw = j.at("power").at("value");
        cfgs.area_mm2 = j.at("area").at("value");
        return cfgs;
    }

    enum Registers : uint32_t {
        REG_CONTROL  = 0x0000,
        REG_STATUS   = 0x0004,
        REG_FRAMES   = 0x0008,
        REG_VOLUME   = 0x000C,
        REG_LIMIT    = 0x0010,
        REG_COEF     = 0x0100,
        REG_DATA_IN  = 0x1000,
        REG_DATA_OUT = 0x2000
    };

    enum ControlBits : uint32_t {
        CONTROL_START  = 0x01,    // 启动计算（脉冲）
        CONTROL_RESET  = 0x02,    // 复位（脉冲）
        CONTROL_BYPASS = 0x04     // 旁路（粘滞）
    };

    enum StatusBits : uint32_t {
        STATUS_IDLE  = 0x01,      // 空闲
        STATUS_READY = 0x02,      // 已写入合法帧数，等待启动
        STATUS_BUSY  = 0x04,      // 计算中
        STATUS_DONE  = 0x08,      // 输出帧可读
        STATUS_ERROR = 0x10       // 参数越界，需合法 FRAMES/LIMIT 写入或 RESET 清除
    };

    static constexpr unsigned CHANNELS = 2;
    static constexpr unsigned COEFS_PER_SECTION = 5;   // b0 b1 b2 a1 a2
    static constexpr unsigned SAMPLE_BYTES = 2;
    static constexpr unsigned FRAME_BYTES = CHANNELS * SAMPLE_BYTES;
    static constexpr unsigned MAX_SECTIONS = 16;
    static constexpr uint32_t WINDOW_BYTES = 0x1000;   // DATA_IN / DATA_OUT 窗口大小

    struct Biquad {
        int32_t b0, b1, b2, a1, a2;   // Q2.30
    };

    SC_HAS_PROCESS(AudioEqFc);
    AudioEqFc(sc_core::sc_module_name name, const configs& cfgs);
    AudioEqFc(sc_core::sc_module_name name, const std::string& config_file);

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }   // ns / 帧
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    const configs& get_configs() const { return m_cfgs; }

    // 纯定点算法实现，供测试台和其他模型复用
    static int16_t sat16(int64_t x);

private:
    struct SectionState {
        int16_t x1, x2, y1, y2;
    };

    configs m_cfgs;
    std::vector<Biquad> m_coef;            // [ch * N + sec]
    std::vector<SectionState> m_state;     // [ch * N + sec]
    std::vector<uint8_t> m_in;             // DATA_IN 缓冲区（字节）
    std::vector<uint8_t> m_out;            // DATA_OUT 缓冲区（字节）
    int16_t m_volume;
    int16_t m_limit;
    uint32_t m_frames;
    bool m_bypass;
    bool m_frames_set;
    bool m_busy, m_done, m_frames_err, m_limit_err;
    sc_core::sc_event m_start_event;
    sc_core::sc_event m_reset_event;

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);
    bool write_reg(uint64_t addr, const unsigned char* data, unsigned len);
    bool read_reg(uint64_t addr, unsigned char* data, unsigned len);
    uint32_t status() const;
    void process_frames(const int16_t* in, uint32_t frames, int16_t* out);
    void computation_thread();
    void reset();

    unsigned sections() const { return m_cfgs.eq_sections; }
    uint32_t coef_bytes() const { return CHANNELS * sections() * COEFS_PER_SECTION * 4; }
};

#endif // AUDIO_EQ_FC_H
