#!/usr/bin/env python3
"""把一个用例的终端输出（log.txt）画成一张终端截图 PNG，供 run.sh 的汇总展示。

用法：python3 log2png.py <log.txt> <输出.png> <标题>
依赖：Pillow（>=7.0），只用白名单中的库；没有中文字体时中文显示为方框，不影响运行。
"""
import sys
import unicodedata

from PIL import Image, ImageDraw, ImageFont

MAX_LINES = 40          # 超过时保留首尾，中间写省略行数
MAX_COLS = 150          # 单行最多字符宽度
SIZE = 20
MONO = ["/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
        "/usr/share/fonts/dejavu/DejaVuSansMono.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationMono-Regular.ttf"]
CJK = ["/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
       "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
       "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
       "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf"]


def load(paths):
    for p in paths:
        try:
            return ImageFont.truetype(p, SIZE)
        except OSError:
            continue
    return None


def width_cells(s):
    return sum(2 if unicodedata.east_asian_width(c) in "WF" else 1 for c in s)


def main():
    log, out, title = sys.argv[1], sys.argv[2], sys.argv[3]
    with open(log, encoding="utf-8", errors="replace") as f:
        lines = [l.rstrip().replace("\t", "    ") for l in f]
    while lines and not lines[-1]:
        lines.pop()
    if len(lines) > MAX_LINES:
        head, tail = lines[: MAX_LINES // 2], lines[-(MAX_LINES // 2 - 1):]
        lines = head + ["... (省略 %d 行)" % (len(lines) - len(head) - len(tail))] + tail
    lines = ["$ " + title] + [l if width_cells(l) <= MAX_COLS else l[:MAX_COLS - 3] + "..." for l in lines]

    mono = load(MONO) or ImageFont.load_default()
    cjk = load(CJK) or mono
    try:
        cw = mono.getbbox("M")[2]            # Pillow >= 8
    except AttributeError:
        cw = mono.getsize("M")[0]            # Pillow 7
    lh = SIZE + 7
    w = max(80, max(width_cells(l) for l in lines)) * cw + 40
    img = Image.new("RGB", (w, len(lines) * lh + 30), (31, 31, 31))
    d = ImageDraw.Draw(img)
    for i, l in enumerate(lines):
        color = (220, 220, 220)
        if l.startswith(("$", "PASSED")) or '"failed":0' in l.replace(" ", ""):
            color = (80, 200, 120)
        elif l.startswith(("FAIL", "ERROR", "Error")) or "FAILED" in l:
            color = (240, 90, 90)
        elif l.startswith("METRIC"):
            color = (110, 180, 240)
        x = 0                                   # 逐字符排布：中文用中文字体、占两格，其余用等宽字体
        for c in l:
            wide = unicodedata.east_asian_width(c) in "WF"
            d.text((20 + x * cw, 15 + i * lh), c, font=cjk if wide else mono, fill=color)
            x += 2 if wide else 1
    img.save(out, "PNG")


if __name__ == "__main__":
    main()
