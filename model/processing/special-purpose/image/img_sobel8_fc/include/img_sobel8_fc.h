#ifndef IMG_SOBEL8_FC_H
#define IMG_SOBEL8_FC_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>

#include "utils/configurable.h"

// ============================================================
// IMG-SOBEL8-FC 图像边缘处理芯粒（处理类-专用处理器-图像）
//   - 功能：输入 3×3 灰度窗口（p0..p8，按行排列），计算 Gx、Gy 后输出 min(255, |Gx|+|Gy|)
//           Gx = -p0+p2-2p3+2p5-p6+p8，Gy = p0+2p1+p2-p6-2p7-p8，中心像素 p4 不参与梯度
//   - 接口：一个 TLM-2.0 target socket（阻塞传输）
//       WRITE 0x00  提交一个窗口（24 字节），每次有效提交推进一拍，返回时间累加 cycle_period_ns
//       READ  0x20  读取上一拍边沿前锁存的握手与结果（12 字节），不推进模型
//   - 时序：单级弹性结果寄存器，窗口接受后下一拍结果有效；持续 ready 时每周期一个窗口
//           latency = pipeline_cycles × cycle_period_ns = 25 ns
//   - 数据来源：功能与时序依据 IMG-SOBEL8-FC 产品数据手册（doc/img_sobel8_fc_datasheet.pdf）
//     第 2 页（Gx/Gy/幅值定义）、第 3 至 4 页（握手与时序）；核心实现沿用归档文件（doc/provenance.json）
//
// 输入字节（WRITE 0x00，24 字节，多字节小端）
//   0 reset_n  1 in_valid  2 out_ready  3 opcode（保留，取 0 至 3）  4-5 保留  6-7 保留  8-16 像素 p0..p8  17-23 保留写 0
// 输出字节（READ 0x20，12 字节）
//   0 in_ready  1 out_valid  2-3 保留读 0  4-11 result（小端 64 位，低 8 位为边缘强度）
// ============================================================
class ImgSobel8Fc final
    : public sc_core::sc_module
    , public Configurable<ImgSobel8Fc>
{
public:
    tlm_utils::simple_target_socket<ImgSobel8Fc, 32> target_socket{"target_socket"};

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        double cycle_period_ns;         // 时钟周期 (ns)，即每个有效提交推进的仿真时间
        unsigned pixel_bits;            // 像素位宽
        unsigned window_width;          // 窗口宽度 (pixel)
        unsigned window_height;         // 窗口高度 (pixel)
        unsigned result_bits;           // 输出强度位宽
        unsigned tlm_bus_width_bits;    // TLM 总线位宽
        unsigned pipeline_cycles;       // 窗口接受到结果有效的周期数
        double latency_ns;              // 单窗口延迟 (ns) = pipeline_cycles × cycle_period_ns
        double power_mw;                // 功耗 (mW)
        double area_mm2;                // 面积 (mm²)
    );

    // json 为扁平格式（各字段 {type, value, unit, editable, source}），直接读取顶层字段
    CFGS_FUNC_DECLARE{
        std::ifstream f(json_path, std::ios::in);
        if (!f.is_open())
            throw std::runtime_error(std::string("Cannot open file: ") + json_path);

        nlohmann::json j = nlohmann::json::parse(f);
        configs cfgs;
        cfgs.module_name = j.at("name").at("value");
        cfgs.version = j.at("version").at("value");
        cfgs.category = j.at("category").at("value");
        cfgs.cycle_period_ns = j.at("cycle_period_ns").at("value");
        cfgs.pixel_bits = j.at("pixel_bits").at("value");
        cfgs.window_width = j.at("window_width").at("value");
        cfgs.window_height = j.at("window_height").at("value");
        cfgs.result_bits = j.at("result_bits").at("value");
        cfgs.tlm_bus_width_bits = j.at("tlm_bus_width_bits").at("value");
        cfgs.pipeline_cycles = j.at("pipeline_cycles").at("value");
        cfgs.latency_ns = j.at("latency").at("value");
        cfgs.power_mw = j.at("power").at("value");
        cfgs.area_mm2 = j.at("area").at("value");
        return cfgs;
    }

    ImgSobel8Fc(sc_core::sc_module_name name, const configs& cfgs);
    ImgSobel8Fc(sc_core::sc_module_name name, const std::string& config_file);
    ~ImgSobel8Fc() override;

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }   // ns / 窗口
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    const configs& get_configs() const { return m_cfgs; }

private:
    struct Impl;
    configs m_cfgs;
    sc_core::sc_time cycle_period_;
    std::unique_ptr<Impl> impl_;

    void transport(tlm::tlm_generic_payload& payload, sc_core::sc_time& delay);
};

#endif // IMG_SOBEL8_FC_H
