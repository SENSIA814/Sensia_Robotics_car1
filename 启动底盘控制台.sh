#!/usr/bin/env bash
set -eo pipefail
ht_task_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ht_mode="${1:-demo}"
if [[ $# -gt 0 ]]; then shift; fi
ht_options=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --seconds)
      if [[ $# -lt 2 || ! "$2" =~ ^[0-9]+$ ]]; then
        printf '%s\n' '--seconds 后需要整数秒数。' >&2; exit 2
      fi
      ht_options+=(--seconds "$2");shift 2 ;;
    --help|-h) ht_options+=(--help);shift ;;
    --bms-11-low-speed)
      if [[ "$ht_mode" != drive && "$ht_mode" != demo ]]; then
        printf '%s\n' 'BMS 试验例外只能用于 drive 或 demo，不能用于只读预检。' >&2;exit 2
      fi
      ht_options+=(--bms-11-low-speed);shift ;;
    *) printf '此入口不接受参数：%s\n' "$1" >&2;exit 2 ;;
  esac
done
case "$ht_mode" in
  demo) exec bash "$ht_task_root/tools/run_ht_experiment.sh" --demo "${ht_options[@]}" ;;
  monitor) exec bash "$ht_task_root/tools/run_ht_experiment.sh" "${ht_options[@]}" ;;
  check) exec bash "$ht_task_root/tools/run_ht_experiment.sh" --preflight --seconds 10 "${ht_options[@]}" ;;
  drive) exec bash "$ht_task_root/tools/run_ht_experiment.sh" --enable-motion "${ht_options[@]}" ;;
  *)
    printf '%s\n' '用法：bash 启动底盘控制台.sh [demo|monitor|check|drive] [--seconds 秒数]'
    printf '%s\n' 'demo 默认离线演练；monitor 真机只读；check 零发送预检；drive 真机控制（仍需人工使能）。'
    exit 2 ;;
esac
