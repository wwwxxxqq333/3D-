#!/usr/bin/env bash
# 记录一个命令的耗时 + 真实峰值内存（采样整棵进程树的 RSS 之和 + 记录 swap 抖动）
# 用法: ./measure.sh <logfile> -- <cmd...>
set -uo pipefail
LOG="$1"; shift; [[ "${1:-}" == "--" ]] && shift
PEAKFILE="$(mktemp)"
"$@" 2>&1 | tee "$LOG" &
CMDPID=$!
(
  peak=0
  while kill -0 "$CMDPID" 2>/dev/null; do
    total=0
    for p in $(pgrep -P "$CMDPID" 2>/dev/null; pgrep -d' ' -f "cc1plus|g\+\+|ld\b|cmake" 2>/dev/null); do
      r=$(awk '/VmRSS/{print $2}' "/proc/$p/status" 2>/dev/null)
      [[ -n "$r" ]] && total=$((total + r))
    done
    [[ $total -gt $peak ]] && peak=$total
    echo "$peak" > "$PEAKFILE"
    sleep 0.5
  done
) &
MON=$!
START=$(date +%s)
wait "$CMDPID"; RC=$?
END=$(date +%s)
kill "$MON" 2>/dev/null; wait "$MON" 2>/dev/null
PEAK=$(cat "$PEAKFILE" 2>/dev/null || echo 0)
rm -f "$PEAKFILE"
echo "---- measure ----" | tee -a "$LOG"
echo "exit_code: $RC" | tee -a "$LOG"
echo "elapsed_sec: $((END - START))" | tee -a "$LOG"
echo "peak_tree_rss_mib: $((PEAK / 1024))" | tee -a "$LOG"
echo "swap: $(free -m | awk '/Swap/{print $3" MiB used"}')" | tee -a "$LOG"
exit $RC
