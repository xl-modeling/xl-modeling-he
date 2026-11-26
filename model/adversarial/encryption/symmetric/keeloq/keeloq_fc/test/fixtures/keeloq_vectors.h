// 由 gen_keeloq_vectors.py 生成，勿手工修改。
// 字段：名称, 方向(ENC/DEC), 密钥(8B hex, 大端), 输入(hex), 期望输出(hex)
// 向量来源：本脚本的独立 Python 参考实现（两种写法互校、加解密往返通过），未找到可核实的公开向量。
#ifndef KEELOQ_VECTORS_H
#define KEELOQ_VECTORS_H

struct KeeloqVector { const char* name; const char* dir; const char* key; const char* in; const char* out; };

static const KeeloqVector kKeeloqVectors[] = {
    {"zero_key_zero_block", "ENC", "0000000000000000",
     "00000000",
     "00000000"},
    {"zero_key_zero_block", "DEC", "0000000000000000",
     "00000000",
     "00000000"},
    {"all_ones", "ENC", "FFFFFFFFFFFFFFFF",
     "FFFFFFFF",
     "FFFFFFFF"},
    {"all_ones", "DEC", "FFFFFFFFFFFFFFFF",
     "FFFFFFFF",
     "FFFFFFFF"},
    {"pattern_a", "ENC", "0123456789ABCDEF",
     "01234567",
     "09029507"},
    {"pattern_a", "DEC", "0123456789ABCDEF",
     "09029507",
     "01234567"},
    {"pattern_b", "ENC", "0F1E2D3C4B5A6978",
     "A5A5A5A5",
     "26105E58"},
    {"pattern_b", "DEC", "0F1E2D3C4B5A6978",
     "26105E58",
     "A5A5A5A5"},
    {"key_bit0_only", "ENC", "0000000000000001",
     "00000000",
     "388CE0AF"},
    {"key_bit0_only", "DEC", "0000000000000001",
     "388CE0AF",
     "00000000"},
    {"key_bit63_only", "ENC", "8000000000000000",
     "00000001",
     "86049758"},
    {"key_bit63_only", "DEC", "8000000000000000",
     "86049758",
     "00000001"},
    {"ecb_8blocks", "ENC", "0123456789ABCDEF",
     "011325370124476A0135699D01468BD00157AE030168D0360179F269018B149C",
     "B7B7C8E15D04B77F78DC40C27DC0EC8FF195058767B42765CE8518165BC8DE9D"},
    {"ecb_8blocks", "DEC", "0123456789ABCDEF",
     "B7B7C8E15D04B77F78DC40C27DC0EC8FF195058767B42765CE8518165BC8DE9D",
     "011325370124476A0135699D01468BD00157AE030168D0360179F269018B149C"},
};

#endif // KEELOQ_VECTORS_H
