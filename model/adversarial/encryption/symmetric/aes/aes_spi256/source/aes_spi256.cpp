#include "aes_spi256.h"

#include <cmath>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace {

using Block = std::array<uint8_t, 16>;
using Expanded = std::array<uint8_t, 240>;

constexpr const char* kModelRevision = "AES-SPI256-TLM-v1.1";

[[noreturn]] void config_error(const std::string& message) {
    throw std::runtime_error("CONFIG_ERROR: " + message);
}

// ---------------- AES 算法（FIPS 197） ----------------
uint8_t gf_mul(uint8_t a, uint8_t b) {
    uint8_t out = 0;
    for (int i = 0; i < 8; i++) {
        if (b & 1) out ^= a;
        const bool high = (a & 0x80) != 0;
        a = uint8_t(a << 1);
        if (high) a ^= 0x1b;
        b >>= 1;
    }
    return out;
}

uint8_t rotl8(uint8_t v, unsigned n) { return uint8_t((unsigned(v) << n) | (unsigned(v) >> (8 - n))); }

struct SBoxes {
    std::array<uint8_t, 256> s{};
    std::array<uint8_t, 256> inv{};
    SBoxes() {
        for (unsigned a = 0; a < 256; a++) {
            // 有限域求逆：a^254（a=0 时结果为 0）
            uint8_t v = 1;
            uint8_t b = uint8_t(a);
            unsigned p = 254;
            while (p) {
                if (p & 1) v = gf_mul(v, b);
                b = gf_mul(b, b);
                p >>= 1;
            }
            if (!a) v = 0;
            const uint8_t z = uint8_t(v ^ rotl8(v, 1) ^ rotl8(v, 2) ^ rotl8(v, 3) ^ rotl8(v, 4) ^ 0x63);
            s[a] = z;
            inv[z] = uint8_t(a);
        }
    }
};
const SBoxes boxes;

void add_round_key(Block& s, const Expanded& key, unsigned round) {
    for (unsigned i = 0; i < 16; i++) s[i] ^= key[round * 16 + i];
}

void sub_bytes(Block& s, bool enc) {
    for (auto& v : s) v = enc ? boxes.s[v] : boxes.inv[v];
}

void shift_rows(Block& s, bool enc) {
    const Block old = s;
    for (unsigned c = 0; c < 4; c++)
        for (unsigned r = 0; r < 4; r++)
            s[c * 4 + r] = old[((c + (enc ? r : 4 - r)) % 4) * 4 + r];
}

void mix_columns(Block& s, bool enc) {
    const uint8_t e[4] = {2, 3, 1, 1};
    const uint8_t d[4] = {14, 11, 13, 9};
    const Block old = s;
    for (unsigned c = 0; c < 4; c++)
        for (unsigned r = 0; r < 4; r++) {
            uint8_t v = 0;
            for (unsigned k = 0; k < 4; k++)
                v ^= gf_mul(old[c * 4 + k], enc ? e[(k + 4 - r) % 4] : d[(k + 4 - r) % 4]);
            s[c * 4 + r] = v;
        }
}

Expanded expand_key(const std::array<uint8_t, 32>& key, bool key256) {
    Expanded out{};
    const unsigned length = key256 ? 32 : 16;
    const unsigned total = key256 ? 240 : 176;
    for (unsigned i = 0; i < length; i++) out[i] = key[i];
    unsigned pos = length;
    uint8_t rcon = 1;
    while (pos < total) {
        std::array<uint8_t, 4> temp{};
        for (unsigned i = 0; i < 4; i++) temp[i] = out[pos - 4 + i];
        if (pos % length == 0) {
            const uint8_t first = temp[0];
            for (unsigned i = 0; i < 3; i++) temp[i] = boxes.s[temp[i + 1]];
            temp[3] = boxes.s[first];
            temp[0] ^= rcon;
            rcon = gf_mul(rcon, 2);
        } else if (key256 && pos % length == 16) {
            for (auto& v : temp) v = boxes.s[v];
        }
        for (unsigned i = 0; i < 4 && pos < total; i++, pos++) out[pos] = uint8_t(out[pos - length] ^ temp[i]);
    }
    return out;
}

Block cipher_block(Block s, const Expanded& key, bool key256, bool encrypt) {
    const unsigned rounds = key256 ? 14 : 10;
    if (encrypt) {
        add_round_key(s, key, 0);
        for (unsigned r = 1; r < rounds; r++) {
            sub_bytes(s, true);
            shift_rows(s, true);
            mix_columns(s, true);
            add_round_key(s, key, r);
        }
        sub_bytes(s, true);
        shift_rows(s, true);
        add_round_key(s, key, rounds);
    } else {
        add_round_key(s, key, rounds);
        for (unsigned r = rounds - 1; r > 0; r--) {
            shift_rows(s, false);
            sub_bytes(s, false);
            add_round_key(s, key, r);
            mix_columns(s, false);
        }
        shift_rows(s, false);
        sub_bytes(s, false);
        add_round_key(s, key, 0);
    }
    return s;
}

// ---------------- 严格 JSON 解析 ----------------
// nlohmann::json 解析时会静默保留最后一个重复键，这里用解析回调检查每个对象内的重复键
nlohmann::json parse_strict(const std::string& text) {
    std::vector<std::set<std::string>> objects;
    bool duplicate = false;
    std::string duplicate_key;
    auto callback = [&](int, nlohmann::json::parse_event_t event, nlohmann::json& parsed) {
        switch (event) {
        case nlohmann::json::parse_event_t::object_start:
            objects.emplace_back();
            break;
        case nlohmann::json::parse_event_t::object_end:
            objects.pop_back();
            break;
        case nlohmann::json::parse_event_t::key: {
            const std::string key = parsed.get<std::string>();
            if (!objects.back().insert(key).second && !duplicate) {
                duplicate = true;
                duplicate_key = key;
            }
            break;
        }
        default:
            break;
        }
        return true;
    };
    nlohmann::json j;
    try {
        j = nlohmann::json::parse(text, callback);
    } catch (const nlohmann::json::exception& e) {
        config_error(std::string("invalid JSON: ") + e.what());
    }
    if (duplicate) config_error("duplicate JSON key " + duplicate_key);
    return j;
}

// 读取 {"value": ...} 形式的字段，缺项或类型错误时报告 CONFIG_ERROR
template <typename T>
T field(const nlohmann::json& j, const char* key) {
    if (!j.contains(key) || !j.at(key).is_object() || !j.at(key).contains("value"))
        config_error(std::string("missing field ") + key);
    const auto& v = j.at(key).at("value");
    if constexpr (std::is_integral<T>::value) {
        // 整数字段：拒绝布尔值、小数与负数
        if (!v.is_number_integer() || v.is_boolean() || v.get<long long>() < 0)
            config_error(std::string("invalid integer ") + key);
    } else if constexpr (std::is_same<T, std::string>::value) {
        if (!v.is_string()) config_error(std::string("invalid string ") + key);
    } else {
        if (!v.is_number()) config_error(std::string("invalid number ") + key);
    }
    try {
        return v.get<T>();
    } catch (const nlohmann::json::exception&) {
        config_error(std::string("invalid value type ") + key);
    }
}

double finite_field(const nlohmann::json& j, const char* key) {
    const double v = field<double>(j, key);
    if (!std::isfinite(v)) config_error(std::string("non-finite value ") + key);
    return v;
}

double ranged_field(const nlohmann::json& j, const char* key, double lo, double hi) {
    const double v = finite_field(j, key);
    if (v < lo || v > hi) config_error(std::string(key) + " outside [1,1000] ns");
    return v;
}

const std::set<std::string> kKnownFields = {
    "name", "version", "category", "model_revision", "algorithm", "block_bits",
    "default_key_bits", "default_encrypt",
    "word_bytes", "ctrl_word", "status_word", "config_word", "key_word_base", "block_word_base", "result_word_base",
    "timing_scope", "init_latency", "latency",
    "power", "power_process_corner", "power_temperature", "power_core_vdd", "power_io_vddd",
    "power_core_clock", "power_spi_clock", "power_miso_load",
    "area", "dimensions", "ports"};

}  // namespace


AesSpi256::configs AesSpi256::from_json_text(const std::string& text) {
    return parse_configs(parse_strict(text));
}

AesSpi256::configs AesSpi256::parse_configs(const nlohmann::json& j) {
    if (!j.is_object()) config_error("top level must be an object");
    for (auto it = j.begin(); it != j.end(); ++it)
        if (!kKnownFields.count(it.key())) config_error("unknown field " + it.key());

    configs c;
    c.module_name = field<std::string>(j, "name");
    c.version = finite_field(j, "version");
    c.category = field<std::string>(j, "category");
    c.model_revision = field<std::string>(j, "model_revision");
    if (c.model_revision != kModelRevision) config_error("model revision mismatch");
    if (field<unsigned>(j, "block_bits") != 128) config_error("AES block must be 128 bits");
    if (field<std::string>(j, "timing_scope") != "event_order_only")
        config_error("uncalibrated model must retain event_order_only timing scope");

    c.default_key_bits = field<unsigned>(j, "default_key_bits");
    if (c.default_key_bits != 128 && c.default_key_bits != 256) config_error("unsupported default key length");
    c.default_encrypt = field<unsigned>(j, "default_encrypt");
    if (c.default_encrypt > 1) config_error("invalid default direction");

    // 寄存器映射为硬件固定值，只能核验，不能配置
    if (field<unsigned>(j, "word_bytes") != WORD_BYTES || field<unsigned>(j, "ctrl_word") != REG_CONTROL ||
        field<unsigned>(j, "status_word") != REG_STATUS || field<unsigned>(j, "config_word") != REG_CONFIG ||
        field<unsigned>(j, "key_word_base") != REG_KEY0 || field<unsigned>(j, "block_word_base") != REG_BLOCK0 ||
        field<unsigned>(j, "result_word_base") != REG_RESULT0)
        config_error("register map differs from fixed hardware specification");

    c.init_latency_ns = ranged_field(j, "init_latency", 1.0, 1000.0);
    c.latency_ns = ranged_field(j, "latency", 1.0, 1000.0);

    c.power_mw = finite_field(j, "power");
    if (c.power_mw <= 0) config_error("power must be positive");
    const auto& power_obj = j.at("power");
    if (!power_obj.contains("source") || !power_obj.at("source").is_string() || power_obj.at("source").get<std::string>().empty())
        config_error("power source must be stated");
    c.power_process_corner = field<std::string>(j, "power_process_corner");
    if (c.power_process_corner != "TT" && c.power_process_corner != "FF" && c.power_process_corner != "SS" &&
        c.power_process_corner != "FS" && c.power_process_corner != "SF")
        config_error("invalid power process corner");
    c.power_temperature_c = finite_field(j, "power_temperature");
    c.power_core_vdd_v = finite_field(j, "power_core_vdd");
    c.power_io_vddd_v = finite_field(j, "power_io_vddd");
    c.power_core_clock_mhz = finite_field(j, "power_core_clock");
    c.power_spi_clock_mhz = finite_field(j, "power_spi_clock");
    c.power_miso_load_pf = finite_field(j, "power_miso_load");
    if (c.power_core_vdd_v <= 0 || c.power_io_vddd_v <= 0 || c.power_core_clock_mhz <= 0 ||
        c.power_spi_clock_mhz <= 0 || c.power_miso_load_pf < 0)
        config_error("power condition out of range");

    c.area_mm2 = finite_field(j, "area");
    if (c.area_mm2 <= 0) config_error("area must be positive");
    return c;
}


AesSpi256::AesSpi256(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name)
    , target_socket("target_socket")
    , m_cfgs(cfgs)
{
    target_socket.register_b_transport(this, &AesSpi256::transport);
    SC_THREAD(worker);
    reset();
}

AesSpi256::AesSpi256(sc_core::sc_module_name name, const std::string& config_file)
    : AesSpi256(name, get_configs_from_json(config_file.c_str()))
{}


void AesSpi256::reset() {
    ++m_epoch;
    m_key.fill(0);
    m_block.fill(0);
    m_result.fill(0);
    m_expanded.fill(0);
    m_enc = m_cfgs.default_encrypt != 0;
    m_key256 = m_cfgs.default_key_bits == 256;
    m_expanded256 = false;
    m_initialized = false;
    m_busy = false;
    m_valid = false;
    m_operation = 0;
    m_reset_event.notify(sc_core::SC_ZERO_TIME);
    m_event.notify(sc_core::SC_ZERO_TIME);
}


void AesSpi256::transport(tlm::tlm_generic_payload& p, sc_core::sc_time& delay) {
    // 字节使能、空指针、数据长度或流宽不为 32 位：通用错误
    if (p.get_byte_enable_ptr() != nullptr || p.get_data_ptr() == nullptr ||
        p.get_data_length() != WORD_BYTES || p.get_streaming_width() < WORD_BYTES) {
        p.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
        return;
    }
    // 越界或非 4 字节对齐的地址：地址错误
    if (p.get_address() > 0x3fc || p.get_address() % WORD_BYTES != 0) {
        p.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
        return;
    }
    if (delay != sc_core::SC_ZERO_TIME) {
        wait(delay);
        delay = sc_core::SC_ZERO_TIME;
    }
    const unsigned word = static_cast<unsigned>(p.get_address() / WORD_BYTES);
    unsigned char* bytes = p.get_data_ptr();
    if (p.is_write()) {
        uint32_t value = 0;
        for (unsigned i = 0; i < WORD_BYTES; i++) value |= uint32_t(bytes[i]) << (8 * i);
        p.set_response_status(write(word, value) ? tlm::TLM_OK_RESPONSE : tlm::TLM_ADDRESS_ERROR_RESPONSE);
    } else if (p.is_read()) {
        const uint32_t value = read(word);
        for (unsigned i = 0; i < WORD_BYTES; i++) bytes[i] = uint8_t(value >> (8 * i));
        p.set_response_status(tlm::TLM_OK_RESPONSE);
    } else {
        p.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE);
    }
}


uint32_t AesSpi256::read(unsigned word) const {
    if (word == REG_NAME0) return 0x61657320;
    if (word == REG_NAME1) return 0x20202020;
    if (word == REG_VERSION) return 0x302e3630;
    if (word == REG_CONTROL) return (uint32_t(m_key256) << 3) | (uint32_t(m_enc) << 2);
    if (word == REG_STATUS) return uint32_t(!m_busy) | (uint32_t(m_valid) << 1);
    if (word >= REG_RESULT0 && word < REG_RESULT0 + 4) {
        const unsigned i = (word - REG_RESULT0) * 4;
        return (uint32_t(m_result[i]) << 24) | (uint32_t(m_result[i + 1]) << 16) |
               (uint32_t(m_result[i + 2]) << 8) | uint32_t(m_result[i + 3]);
    }
    return 0;
}


bool AesSpi256::write(unsigned word, uint32_t value) {
    const bool key_reg = word >= REG_KEY0 && word < REG_KEY0 + 8;
    const bool block_reg = word >= REG_BLOCK0 && word < REG_BLOCK0 + 4;
    const bool writable = word == REG_CONTROL || word == REG_CONFIG || key_reg || block_reg;
    if (m_busy && writable) return false;           // 运算中拒绝写入可写寄存器

    if (key_reg) {
        m_key[word - REG_KEY0] = value;
    } else if (block_reg) {
        m_block[word - REG_BLOCK0] = value;
    } else if (word == REG_CONFIG) {
        m_enc = (value & 1) != 0;
        m_key256 = (value & 2) != 0;
    } else if (word == REG_CONTROL) {
        const uint32_t cmd = value & 3;
        if (cmd == 3) return false;                                   // INIT 与 NEXT 不能同时置位
        if ((cmd & CONTROL_NEXT) && (!m_initialized || m_key256 != m_expanded256)) return false;  // 无匹配的展开密钥
        if (cmd != 0) {
            m_operation = (cmd & CONTROL_INIT) ? 1 : 2;
            m_busy = true;
            m_valid = false;
            m_event.notify(sc_core::SC_ZERO_TIME);
        }
    }
    // 其余为只读或未定义地址，写入被忽略
    return true;
}


void AesSpi256::worker() {
    while (true) {
        if (!m_busy) {
            wait(m_event);
            continue;
        }
        const unsigned epoch = m_epoch;
        const int op = m_operation;
        const bool key256 = m_key256;
        const bool encrypt = m_enc;
        std::array<uint8_t, 32> key{};
        Block block{};
        for (unsigned i = 0; i < 32; i++) key[i] = uint8_t(m_key[i / 4] >> (24 - (i % 4) * 8));
        for (unsigned i = 0; i < 16; i++) block[i] = uint8_t(m_block[i / 4] >> (24 - (i % 4) * 8));

        // 按事件延迟计时；复位立即中止本次计时，之后的新运算不被旧截止时刻推迟
        wait(sc_core::sc_time(op == 1 ? m_cfgs.init_latency_ns : m_cfgs.latency_ns, sc_core::SC_NS), m_reset_event);
        if (epoch != m_epoch) continue;

        if (op == 1) {
            m_expanded = expand_key(key, key256);
            m_expanded256 = key256;
            m_initialized = true;
        } else {
            Block out = cipher_block(block, m_expanded, key256, encrypt);
            m_result = out;
            m_valid = true;
        }
        m_busy = false;
        m_operation = 0;
    }
}
