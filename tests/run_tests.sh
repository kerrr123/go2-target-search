#!/usr/bin/env bash
# go2 自动化回归测试入口（纯本地单元测试，无副作用）。
#
# 测试用 stub 替代 rclpy 与消息类型，不创建 ROS 节点、不占 DDS 话题、
# 不加载检测模型、不启动/停止任何服务、不触发任何运动。
#
# 用法（WSL）：
#   bash /mnt/d/project/ros/go2/tests/run_tests.sh
# 脚本会自动进入仓库根目录运行，退出码即测试结果。

set -o pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

source_if_present() {
  local file="$1"
  local label="$2"
  if [ -f "${file}" ]; then
    # shellcheck disable=SC1090
    if source "${file}"; then
      echo "[run_tests] 已 source ${label}: ${file}"
    else
      echo "[run_tests] WARN: source ${label} 失败，继续（测试使用 stub，不依赖 ROS 运行时）" >&2
    fi
  else
    echo "[run_tests] WARN: 未找到 ${label}: ${file}（跳过）" >&2
  fi
}

# 按任务要求加载 ROS 2 Humble 与 go2 install；缺失时仅告警、不失败。
source_if_present "/opt/ros/humble/setup.bash" "ROS 2 Humble"
source_if_present "${HOME}/go2/install/setup.bash" "go2 install"

cd "${REPO_ROOT}" || exit 1

# 测试加载生产模块但不希望往 scripts/ 写入 __pycache__。
export PYTHONDONTWRITEBYTECODE=1

if ! command -v python3 >/dev/null 2>&1; then
  echo "[run_tests] ERROR: 找不到 python3" >&2
  exit 127
fi

if python3 -m pytest --version >/dev/null 2>&1; then
  echo "[run_tests] 使用 pytest 运行 tests/（纯本地 stub，不启动任何节点）"
  python3 -m pytest tests -v -p no:cacheprovider
else
  echo "[run_tests] pytest 不可用，改用 unittest discover 运行 tests/"
  python3 -m unittest discover -s tests -p 'test_*.py' -v
fi
status=$?
exit "${status}"
