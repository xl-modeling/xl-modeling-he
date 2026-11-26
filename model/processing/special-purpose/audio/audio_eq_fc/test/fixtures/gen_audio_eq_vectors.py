#!/usr/bin/env python3
"""audio_eq_fc 测试向量生成脚本（独立 Python 整数参考实现，不依赖被测 C++ 代码）。

用法: python3 -I gen_audio_eq_vectors.py [输出文件]
默认输出 gen_audio_eq_vectors.py 同目录下的 audio_eq_vectors.txt。

定点规则（与 include/audio_eq_fc.h 文件头注释一致）：
  系数 Q2.30 int32；样本 int16；
  双二阶 DF-I：acc = b0*x + b1*x1 + b2*x2 - a1*y1 - a2*y2，y = sat16((acc + 2^29) >> 30)；
  音量 Q1.15：v = sat16((y*VOL + 2^14) >> 15)；限幅：v = clamp(v, -LIMIT, LIMIT)；
  bypass：输出 = 输入，状态不更新。
  “>>” 为 Python 整数算术右移（向负无穷取整），与 C++ int64 算术右移一致。

文件格式（空白分隔，逐行）：
  SAMPLE_RATE 48000
  CASE <name>
  COEF <ch> <sec> <b0> <b1> <b2> <a1> <a2>      （每声道每段一行，Q2.30 整数）
  VOL <int16>
  LIMIT <0..32767>
  BYPASS <0|1>
  BLOCK <frames>
  IN  <2*frames 个整数，交织 L,R>
  OUT <2*frames 个整数，交织 L,R，参考输出>
  AMP <ch> <freq_Hz> <expected_peak_amplitude>  （可选，测试台对最后 480 帧做 DFT 幅度比对）
  ENDCASE
"""
import math
import os
import sys

import numpy as np

FS = 48000
N = 5            # 每声道 EQ 段数
CH = 2
ONE = 1 << 30
SHIFT = 30
VOL_SHIFT = 15
WIN = 480        # 幅度测量窗口（帧），取 200 Hz 与 8 kHz 的整数倍周期
ROUND_30 = 1 << 29
ROUND_15 = 1 << 14


def sat16(x):
    return max(-32768, min(32767, x))


def q230(x):
    v = int(round(x * ONE))
    assert -(1 << 31) <= v < (1 << 31), "系数超出 int32 Q2.30 范围"
    return v


IDENTITY = (ONE, 0, 0, 0, 0)


# ---------------------------------------------------------------- RBJ 双二阶设计（归一化 a0=1，再量化）
def _rbj(kind, f0, q, gain_db=0.0):
    w0 = 2 * math.pi * f0 / FS
    cw, sw = math.cos(w0), math.sin(w0)
    alpha = sw / (2 * q)
    if kind == "lp":
        b0, b1, b2 = (1 - cw) / 2, 1 - cw, (1 - cw) / 2
        a0, a1, a2 = 1 + alpha, -2 * cw, 1 - alpha
    elif kind == "hp":
        b0, b1, b2 = (1 + cw) / 2, -(1 + cw), (1 + cw) / 2
        a0, a1, a2 = 1 + alpha, -2 * cw, 1 - alpha
    elif kind == "peak":
        A = 10 ** (gain_db / 40)
        b0, b1, b2 = 1 + alpha * A, -2 * cw, 1 - alpha * A
        a0, a1, a2 = 1 + alpha / A, -2 * cw, 1 - alpha / A
    else:
        raise ValueError(kind)
    return (q230(b0 / a0), q230(b1 / a0), q230(b2 / a0), q230(a1 / a0), q230(a2 / a0))


def lp(f0, q=0.7071):
    return _rbj("lp", f0, q)


def hp(f0, q=0.7071):
    return _rbj("hp", f0, q)


def peak(f0, q, g):
    return _rbj("peak", f0, q, g)


def make_coefs(per_ch):
    """per_ch: {ch: [biquad_tuple,...]}，不足 N 段的补直通段。"""
    out = {}
    for c in range(CH):
        secs = list(per_ch.get(c, []))
        assert len(secs) <= N
        secs += [IDENTITY] * (N - len(secs))
        out[c] = secs
    return out


# ---------------------------------------------------------------- 参考实现
class Ref:
    def __init__(self, coefs, vol, limit, bypass):
        self.coefs = coefs
        self.vol = vol
        self.limit = limit
        self.bypass = bypass
        self.state = {(c, s): [0, 0, 0, 0] for c in range(CH) for s in range(N)}  # x1 x2 y1 y2

    def run(self, samples):
        """samples: 交织 int 列表，返回交织输出列表，并更新状态（跨 START 连续）。"""
        out = []
        for i in range(0, len(samples), CH):
            for c in range(CH):
                x = samples[i + c]
                if self.bypass:
                    out.append(x)
                    continue
                for s in range(N):
                    b0, b1, b2, a1, a2 = self.coefs[c][s]
                    st = self.state[(c, s)]
                    acc = b0 * x + b1 * st[0] + b2 * st[1] - a1 * st[2] - a2 * st[3]
                    y = sat16((acc + ROUND_30) >> SHIFT)
                    st[1], st[0] = st[0], x
                    st[3], st[2] = st[2], y
                    x = y
                v = sat16((x * self.vol + ROUND_15) >> VOL_SHIFT)
                v = max(-self.limit, min(self.limit, v))
                out.append(v)
        return out


def sine(freq, amp, frames):
    return [int(round(amp * math.sin(2 * math.pi * freq * k / FS))) for k in range(frames)]


def theory_gain(coefs_ch, freq):
    """numpy 解析频响：按量化后的系数（真值 = 整数 / 2^30）求级联 |H(e^jw)|。"""
    w = 2 * np.pi * freq / FS
    z1 = np.exp(-1j * w)
    h = np.ones((), dtype=complex)
    for (b0, b1, b2, a1, a2) in coefs_ch:
        b = np.array([b0, b1, b2], dtype=float) / ONE
        a = np.array([1.0, a1 / ONE, a2 / ONE])
        num = b[0] + b[1] * z1 + b[2] * z1 ** 2
        den = a[0] + a[1] * z1 + a[2] * z1 ** 2
        h = h * num / den
    return float(np.abs(h))


# ---------------------------------------------------------------- 用例
def case(name, coefs, vol, limit, bypass, blocks, amps=None):
    """blocks: [(L_list, R_list)]；amps: 每块的 [(ch, freq, expected_peak)] 列表。"""
    ref = Ref(coefs, vol, limit, bypass)
    text = [f"CASE {name}"]
    for c in range(CH):
        for s in range(N):
            text.append("COEF %d %d %s" % (c, s, " ".join(str(v) for v in coefs[c][s])))
    text.append(f"VOL {vol}")
    text.append(f"LIMIT {limit}")
    text.append(f"BYPASS {1 if bypass else 0}")
    for bi, (lch, rch) in enumerate(blocks):
        frames = len(lch)
        assert len(rch) == frames
        inter = []
        for l, r in zip(lch, rch):
            inter += [l, r]
        out = ref.run(inter)
        text.append(f"BLOCK {frames}")
        text.append("IN " + " ".join(map(str, inter)))
        text.append("OUT " + " ".join(map(str, out)))
        if amps and bi < len(amps):
            for ch, freq, peak_amp in amps[bi]:
                text.append(f"AMP {ch} {freq} {peak_amp:.6f}")
    text.append("ENDCASE")
    return text


def random_block(rng, frames, amp):
    return ([int(v) for v in rng.integers(-amp, amp + 1, frames)],
            [int(v) for v in rng.integers(-amp, amp + 1, frames)])


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    out_path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, "audio_eq_vectors.txt")
    rng = np.random.default_rng(20261126)
    lines = [f"SAMPLE_RATE {FS}"]

    # 1. 冲激响应：L 为 LP+峰值+直通，R 为 HP+直通（左右独立）
    coefs = make_coefs({0: [lp(2000), peak(500, 1.0, 6.0)], 1: [hp(300)]})
    imp_l = [16384] + [0] * 63
    imp_r = [-8192] + [0] * 63
    lines += case("impulse_eq", coefs, 32767, 32767, False, [(imp_l, imp_r)])

    # 2. 随机多段 EQ，两块连续处理（验证状态跨 START 保持）
    coefs = make_coefs({
        0: [lp(3000, 0.9), peak(1000, 2.0, -4.0), hp(80), peak(6000, 1.2, 5.0), lp(12000, 0.6)],
        1: [peak(250, 1.5, 3.0), lp(700, 0.8), hp(2500, 0.7), peak(9000, 2.5, -6.0), lp(18000, 0.5)],
    })
    blk1 = random_block(rng, 512, 16000)
    blk2 = random_block(rng, 512, 16000)
    lines += case("random_eq_stream", coefs, 20000, 20000, False, [blk1, blk2])

    # 3. 饱和：b0 = 1.5 的段使 EQ 输出饱和，音量与限幅后仍逐位一致
    coefs = make_coefs({0: [(q230(1.5), 0, 0, 0, 0)], 1: [(q230(-1.5), 0, 0, 0, 0)]})
    blk = random_block(rng, 256, 30000)
    lines += case("saturation", coefs, 32767, 32767, False, [blk])

    # 4. 音量极值：VOL = -1.0（-32768），含 -32768 输入的饱和
    coefs = make_coefs({})
    vals = [-32768, 32767, 0, 1, -1, 16384, -16384, 12345]
    lines += case("volume_extremes", coefs, -32768, 32767, False, [(vals, list(reversed(vals)))])

    # 5. 限幅：阈值 8000，EQ 直通，音量接近 1
    coefs = make_coefs({})
    blk = random_block(rng, 256, 30000)
    lines += case("limit", coefs, 32767, 8000, False, [blk])

    # 6. bypass：即使 EQ 和限幅、音量设置激进，输出仍逐位等于输入
    coefs = make_coefs({0: [lp(1000)], 1: [peak(2000, 1.0, 9.0)]})
    blk = random_block(rng, 256, 30000)
    lines += case("bypass", coefs, 8000, 1000, True, [blk])

    # 7. 正弦与幅频响应：块1 L=200Hz(LP 作用)、R=8kHz(直通)；块2 L=8kHz、R=200Hz
    coefs = make_coefs({0: [lp(2000)]})
    A = 16000
    l1, r1 = sine(200, A, 1024), sine(8000, A, 1024)
    l2, r2 = sine(8000, A, 1024), sine(200, A, 1024)
    gv = 32767 / 32768   # 音量增益（Q1.15 最大正值）
    amps = [
        [(0, 200, A * theory_gain(coefs[0], 200) * gv), (1, 8000, A * theory_gain(coefs[1], 8000) * gv)],
        [(0, 8000, A * theory_gain(coefs[0], 8000) * gv), (1, 200, A * theory_gain(coefs[1], 200) * gv)],
    ]
    lines += case("sine_lowpass", coefs, 32767, 32767, False, [(l1, r1), (l2, r2)], amps)

    # 8. 满帧（1024 帧）的一块，用于时序与缓冲区边界
    coefs = make_coefs({0: [lp(4000, 0.8)], 1: [peak(1500, 1.0, 4.0)]})
    blk = random_block(rng, 1024, 12000)
    lines += case("full_buffer", coefs, 16384, 32767, False, [blk])

    # 9. 声道独立：两声道参数相同，仅 L 输入随机信号、R 输入全零，R 输出必须全零
    coefs = make_coefs({0: [lp(2000), peak(800, 1.0, 6.0)], 1: [lp(2000), peak(800, 1.0, 6.0)]})
    lch = [int(v) for v in rng.integers(-20000, 20001, 512)]
    lines += case("channel_isolation", coefs, 32767, 32767, False, [(lch, [0] * 512)])

    with open(out_path, "w", encoding="ascii") as f:
        f.write("\n".join(lines) + "\n")
    print(f"wrote {out_path}: {sum(1 for l in lines if l.startswith('CASE'))} cases")


if __name__ == "__main__":
    main()
