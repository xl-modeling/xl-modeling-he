#!/usr/bin/env bash
# model-type: systemc
# requires-python: matplotlib Pillow
#
# run.sh —— 芯粒模型统一运行入口（《模型统一运行规范》草案 v0.5 模型：convertchip）
# 用法：./run.sh            不接受参数。运行本模型的 SystemC 测试（一个场景）：编译 → 依次运行各用例 → 打印汇总
# 环境变量：SYSTEMC_HOME（必需）；PYTHON（可选，默认 python3）
# 输出：build/（编译产物）；results/<用例>/（各用例的图片、波形、数据、日志）
# 退出码：0 全部用例通过，非 0 失败
set -uo pipefail

# ========================== 模型自定义部分（每个模型改这里） ==========================
MODEL=convertchip
MODEL_TYPE=systemc                   # systemc 或 systemc-ams，与第 2 行一致

# 用例：“编号|名称”，按顺序执行。前两个用例把模型输出与 test/golden/ 中的 RTL 黄金轨迹逐项比对
CASES=(
  "timed|定时运行：与 RTL 黄金轨迹逐项比对（11 个场景文件）"
  "untimed|零时间运行：与 RTL 黄金轨迹逐项比对"
  "contract|接口约定（I²C 100 kHz／400 kHz 等）"
  "config|配置校验（1 个合法、12 个非法配置）"
)

# 运行一个用例。当前目录已切到 results/<用例>/，模型的比对结果（json）写在当前目录
run_case() {
  local exe="$MODEL_DIR/build/${MODEL}_tb"
  case "$1" in
    timed)    "$exe" --output . ;;
    untimed)  "$exe" --untimed --output . ;;
    contract) "$exe" --contract --output . ;;
    config)   "${PYTHON:-python3}" "$MODEL_DIR/test/check_config.py" "$exe" "$MODEL_DIR/json/$MODEL.json" . ;;
  esac
}

# 由日志判断是否通过（返回 0 为通过），并把一句话结论写入 BRIEF。
# 本模型的结果行为 json：TOTAL {"failed":0,…,"passed":N}，或 {"passed": N, "failed": 0, …}
judge_case() {   # $1 日志  $2 程序退出码
  local line p f e
  line=$(grep -E '"failed": ?[0-9]+' "$1" | tail -1)
  p=$(echo "$line" | grep -oE '"passed": ?[0-9]+' | grep -oE '[0-9]+$')
  f=$(echo "$line" | grep -oE '"failed": ?[0-9]+' | grep -oE '[0-9]+$')
  e=$(echo "$line" | grep -oE '"max_timing_error_cycles": ?[0-9.eE+-]+' | grep -oE '[0-9.eE+-]+$')
  BRIEF="通过 ${p:-?} 项，失败 ${f:-?} 项${e:+，最大时序误差 $(printf '%.3f' "$e") 个时钟}"
  [ "$2" -eq 0 ] && [ "${f:-1}" = 0 ]
}

# 用例结束后按实际观测记录生成 PNG/VCD；无仿真的配置检查保留日志图片。
post_case() {
  if [ -s waveform.csv ]; then
    "${PYTHON:-python3}" "$MODEL_DIR/tools/plot_waveform.py" "$MODEL" "$1"
  else
    "${PYTHON:-python3}" "$MODEL_DIR/tools/log2png.py" log.txt "$1.png" "$MODEL 用例 $1"
  fi
}

# 汇总末尾的说明（如何查看波形等），每项一行；没有就留空
NOTES=(
  "波形 PNG/VCD 来自实际引脚与 TLM 调用记录；active 表示调用持续区间；零时间用例的 PNG 按事件顺序显示。"
  "可在 GTKWave 中打开 results/<用例>/waveform.vcd，并加载同目录 waveform.gtkw；CSV 保留同一时刻的事件顺序。"
  "RTL 仿真（可选，需要 verilator）：bash rtl/run_rtl_sim.sh，输出在 build/rtl/"
)
# ============================== 以下为通用部分，不需修改 ==============================

[ $# -eq 0 ] || { echo "run.sh 不接受参数" >&2; exit 2; }
MODEL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="$MODEL_DIR/results"; BUILD="$MODEL_DIR/build"
rm -rf "$OUT"; mkdir -p "$OUT/build"
FAIL=0; BUILD_OK=false; BUILD_BRIEF=""; IDS=(); NAMES=(); OKS=(); BRIEFS=()

kind_of() {   # 按扩展名归类输出文件
  case "${1,,}" in
    *.vcd|*.fst) echo wave ;;   *.png|*.svg|*.jpg) echo image ;;
    *.csv|*.tsv|*.dat|*.json|*.jsonl) echo data ;;   */log.txt|*.log) echo log ;;   *) echo other ;;
  esac
}
kind_cn() { case "$1" in wave) echo 波形;; image) echo 图片;; data) echo 数据;; log) echo 日志;; *) echo 其他;; esac; }

# 列出一个用例目录的输出：每行“类型<TAB>相对 results/ 的路径<TAB>GTKWave 设置文件”。
# 顺序：图片、波形、数据、日志、其他；.gtkw 并入同名波形
list_outputs() {
  local d=$1 f k g
  find "$OUT/$d" -type f ! -name '*.gtkw' | sort | while read -r f; do
    k=$(kind_of "$f"); g=""
    if [ "$k" = wave ] && [ -f "${f%.*}.gtkw" ]; then g="${f%.*}.gtkw"; g="${g#$OUT/}"; fi
    printf '%s\t%s\t%s\t%s\n' "$(case $k in image) echo 1;; wave) echo 2;; data) echo 3;; log) echo 4;; *) echo 5;; esac)" "$k" "${f#$OUT/}" "$g"
  done | sort -k1,1n -k3 | cut -f2-
}

summary() {
  local i n=${#IDS[@]} pass=0 k p g note last cnt total
  for ((i = 0; i < n; i++)); do [ "${OKS[$i]}" = true ] && pass=$((pass + 1)); done
  echo
  echo "================ 运行汇总：$MODEL（$MODEL_TYPE）SystemC 测试 ================"
  echo "编译：$([ $BUILD_OK = true ] && echo 通过 || echo 失败)（$BUILD_BRIEF）  日志 results/build/build.log"
  [ $BUILD_OK = true ] && echo "用例：$n 个，通过 $pass，失败 $((n - pass))" || echo "用例：未运行"
  for ((i = 0; i < n; i++)); do
    printf '  %d. %-10s %s  %s\n' $((i + 1)) "${IDS[$i]}" "$([ "${OKS[$i]}" = true ] && echo 通过 || echo 失败)" "${BRIEFS[$i]}"
    last=""; cnt=0
    while IFS=$'\t' read -r k p g; do            # 每类最多列 3 个，其余只计数
      [ "$k" != "$last" ] && { last=$k; cnt=0; total=$(list_outputs "${IDS[$i]}" | grep -c "^$k	"); }
      cnt=$((cnt + 1))
      if [ $cnt -le 3 ]; then
        printf '         %s  results/%s%s\n' "$(kind_cn "$k")" "$p" "${g:+（GTKWave 设置 ${g##*/}）}"
      elif [ $cnt = 4 ]; then
        printf '         %s  另有 %d 个，见 results/%s/\n' "$(kind_cn "$k")" $((total - 3)) "${IDS[$i]}"
      fi
    done < <(list_outputs "${IDS[$i]}")
  done
  for note in "${NOTES[@]}"; do echo "说明：$note"; done
  echo "RESULT $MODEL $([ $FAIL = 0 ] && echo PASS || echo FAIL)"
  exit $FAIL
}

# 1. 编译
echo "== 编译 $MODEL"
LOG="$OUT/build/build.log"
if [ -z "${SYSTEMC_HOME:-}" ] || [ ! -d "$SYSTEMC_HOME" ]; then
  echo "未设置 SYSTEMC_HOME 或目录不存在" > "$LOG"; BUILD_BRIEF="未设置 SYSTEMC_HOME 或目录不存在"; FAIL=1; summary
fi
# 模型目录被复制或移动后，build/ 里的 CMake 缓存仍指向原路径，此时清掉重建
if [ -f "$BUILD/CMakeCache.txt" ] && ! grep -qxF "CMAKE_HOME_DIRECTORY:INTERNAL=$MODEL_DIR/test" "$BUILD/CMakeCache.txt"; then
  rm -rf "$BUILD"
fi
{ cmake -S "$MODEL_DIR/test" -B "$BUILD" -DSYSTEMC_HOME="$SYSTEMC_HOME" && cmake --build "$BUILD"; } >"$LOG" 2>&1; rc=$?
ERR=$(grep -c 'error:' "$LOG"); WARN=$(grep -c 'warning:' "$LOG")
BUILD_BRIEF="错误 $ERR 个，告警 $WARN 个"
[ $rc = 0 ] || BUILD_BRIEF="CMake 或编译未完成（退出码 $rc），$BUILD_BRIEF"
if [ $rc = 0 ] && [ "$ERR" = 0 ] && [ "$WARN" = 0 ]; then BUILD_OK=true; else FAIL=1; summary; fi

# 2. 各用例
for c in "${CASES[@]}"; do
  IFS='|' read -r id name <<< "$c"
  echo "== 用例 $id：$name"
  mkdir -p "$OUT/$id"
  ( cd "$OUT/$id" && run_case "$id" ) >"$OUT/$id/log.txt" 2>&1; rc=$?
  if judge_case "$OUT/$id/log.txt" $rc; then ok=true; else ok=false; FAIL=1; fi
  # 用例后处理（如生成图片）；失败不影响判定，输出留在 post.log
  if declare -F post_case >/dev/null; then
    ( cd "$OUT/$id" && post_case "$id" ) >"$OUT/$id/post.log" 2>&1 || echo "   提示：用例 $id 的后处理未完成，见 results/$id/post.log"
    [ -s "$OUT/$id/post.log" ] || rm -f "$OUT/$id/post.log"
  fi
  IDS+=("$id"); NAMES+=("$name"); OKS+=("$ok"); BRIEFS+=("$BRIEF")
done
summary
