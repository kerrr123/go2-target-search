#!/usr/bin/env bash
# ============================================================================
# deploy_sync.sh — Go2 语言指令目标搜索：可重复、可校验的部署同步脚本
#
# 用法（在 WSL 里运行；Windows 侧可用 wsl -e bash 调用）：
#   bash scripts/deploy_sync.sh                    # 默认 dry-run，只读
#   bash scripts/deploy_sync.sh --apply            # 真正同步并构建（all）
#   bash scripts/deploy_sync.sh --only scripts --apply
#   bash scripts/deploy_sync.sh --only scripts,web --apply
#   bash scripts/deploy_sync.sh --only detector --apply
#   bash scripts/deploy_sync.sh --only bringup --apply
#   bash scripts/deploy_sync.sh --only jetson --apply
#   bash scripts/deploy_sync.sh --help
#
# 范围（--only，默认 all；可逗号分隔多个）：
#   scripts   仓库 scripts/*.py、scripts/*.sh（不含 web/） -> WSL ~/go2/
#   web       scripts/web/{index.html,server.py,API.md}   -> WSL ~/go2/web/
#   detector  src/go2_detector/ 整个包源码                 -> WSL ~/go2/src/go2_detector/
#             然后 WSL colcon build --packages-select go2_detector（Humble）
#   bringup   src/go2_bringup/ 整个包 -> WSL ~/go2/src/go2_bringup/ 与
#             Jetson ~/go2dev/ws/src/go2_bringup/；有变更时分别在 WSL(Humble)
#             和 Jetson(Foxy) colcon build --packages-select go2_bringup。
#             与 jetson 同时启用时，Jetson 侧由 jetson 分组统一处理，不重复。
#   jetson    src/{go2_interfaces,d435i_camera,go2_servo,go2_bridge,go2_debug_stream,go2_bringup}/
#             -> Jetson ~/go2dev/ws/src/<pkg>/
#             Jetson 侧脚本（白名单见 JETSON_SCRIPTS） -> Jetson ~/go2_docker/
#             然后只在 Jetson 上 colcon build --packages-select <变更包>（Foxy）
#   all       以上全部（scripts,web,detector,bringup,jetson）
#
# 环境变量（都有当前环境的默认值，可用前缀覆盖）：
#   REPO_DIR            仓库根（默认：本脚本所在目录的上一级）
#   WSL_GO2_HOME        默认 $HOME/go2
#   JETSON_HOST         默认 unitree@192.168.123.18
#   JETSON_PASS         Jetson SSH 密码（通过 sshpass -e 的环境变量传递，不上命令行）
#   JETSON_PORT         默认 22
#   JETSON_WS           默认 ~/go2dev/ws（远端家目录下的工作空间）
#   JETSON_DOCKER_DIR   默认 ~/go2_docker
#   JETSON_LOCAL_ROOT   仅测试用：设置后不 ssh，把 Jetson 目标映射到
#                       $JETSON_LOCAL_ROOT/{go2dev/ws,go2_docker}，并跳过
#                       Jetson colcon build
#
# 安全边界（本脚本只做「比较 -> 复制/rsync -> sha256 校验 -> colcon build」）：
#   * 默认 dry-run：不加 --apply 不写任何目标、不执行构建；
#   * 不启动/停止/重启任何服务，不运行 start_search.sh，不启停
#     bridge/servo/mux/web/detector/nav2，不触发搜索，不发任何 ROS 话题；
#   * 不删除目标上的任何文件；只按仓库里显式列出的文件清单新增/覆盖。
#     运行中的 waypoints.txt、test_parse_tmp.py 等不在清单内，永不触碰；
#     Jetson 上的 run.sh 等不在仓库清单内的文件同样不会被触碰；
#   * 文件清单以 git 已跟踪文件为准（新增文件请先 git add，无需 commit），
#     避免把临时脚本带上目标；非 git 仓库时回退为按目录列举；
#   * 同步后逐文件 sha256 校验；任何比较/复制/rsync/校验/构建失败都会打印
#     原因并以非零退出码结束。
# ============================================================================

set -u -o pipefail

# ---------------------------------------------------------------------------
# 可覆盖的环境变量默认值
# ---------------------------------------------------------------------------
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="${REPO_DIR:-$(cd -- "$SCRIPT_DIR/.." && pwd)}"
WSL_GO2_HOME="${WSL_GO2_HOME:-$HOME/go2}"
JETSON_HOST="${JETSON_HOST:-unitree@192.168.123.18}"
JETSON_PASS="${JETSON_PASS:-}"
JETSON_PORT="${JETSON_PORT:-22}"
JETSON_WS="${JETSON_WS:-~/go2dev/ws}"
JETSON_DOCKER_DIR="${JETSON_DOCKER_DIR:-~/go2_docker}"
JETSON_LOCAL_ROOT="${JETSON_LOCAL_ROOT:-}"

# Jetson 侧用到的仓库脚本白名单（只有这些会被同步到 ~/go2_docker/）。
# 不在本清单里的文件（例如 Jetson 本地独有的 run.sh）永远不碰。
# 注：dds_env.sh / env.sh / stop_bridge.sh / sport_cmd.py 经核对在仓库初始提交里
# 已跟踪，且与 Jetson 现有文件 sha256 一致；脚本只写「内容不同」的文件，
# 这类文件当前不会被覆盖。若希望它们完全不参与同步，从下面的白名单删除即可。
JETSON_SCRIPTS=(
  jetson_stream.sh
  run_cam_compressed.sh
  run_bridge.sh
  run_servo.sh
  run_jetson_stack.sh
  dds_env.sh
  env.sh
  stop_bridge.sh
  stop_servo.sh
  check_go2_state.py
  check_sport.sh
  check_target.sh
  cmd_vel_send.py
  fake_target.py
  sport.sh
  sport_cmd.py
  verify_target.py
)

JETSON_PKGS=(
  go2_interfaces
  d435i_camera
  go2_servo
  go2_bridge
  go2_debug_stream
  go2_bringup
)

# ---------------------------------------------------------------------------
# 运行期状态
# ---------------------------------------------------------------------------
APPLY=0
ONLY_SPEC="all"
SKIP_BUILD=0
FORCE_BUILD=0
SCOPES=""
USE_GIT=0

declare -a GROUP_IDS=()
declare -A G_KIND=()
declare -A G_LABEL=()
declare -A G_SRC_ROOT=()
declare -A G_DST_ROOT=()
declare -A G_RELS=()
declare -A G_CHANGED=()
declare -A REMOTE_HASHES=()

TOTAL_NEW=0
TOTAL_DIFF=0
TOTAL_SAME=0
LAST_GROUP_ID=""
DET_GROUP_ID=""
BRINGUP_WSL_GROUP_ID=""
JETSON_WS_GROUP_ID=""
JETSON_DOCKER_GROUP_ID=""
JETSON_HOME=""
JETSON_WS_ABS=""
JETSON_DOCKER_ABS=""
JETSON_SSH_READY=0
JETSON_WS_PKGS=()
BUILD_PKGS=()
PKG_FILES=()
WORK_TMP=""

cleanup() {
  if [ -n "${WORK_TMP:-}" ] && [ -d "$WORK_TMP" ]; then
    case "$WORK_TMP" in
      "${TMPDIR:-/tmp}"/go2_deploy_sync.*) rm -rf -- "$WORK_TMP" ;;
    esac
  fi
}
trap cleanup EXIT

die() {
  echo "错误: $*" >&2
  exit 1
}

usage() {
  cat <<'EOF'
用法:
  bash scripts/deploy_sync.sh [选项]

选项:
  --apply              真正写入目标并按需构建；不加时默认 dry-run（只读）
  --dry-run            显式 dry-run（默认行为）
  --only RANGES        同步范围，默认 all；多个用逗号分隔：
                       scripts | web | detector | bringup | jetson | all
                       all = scripts,web,detector,bringup,jetson
  --skip-build         只同步/校验，不执行任何 colcon build
  --force-build        即使没有文件变更也构建所选范围
  -h, --help           显示本帮助

范围说明:
  scripts   仓库 scripts/*.py、scripts/*.sh（不含 scripts/web/） -> WSL ~/go2/
  web       scripts/web/{index.html,server.py,API.md}           -> WSL ~/go2/web/
  detector  src/go2_detector/ 整个包                             -> WSL ~/go2/src/go2_detector/
            随后 WSL colcon build --packages-select go2_detector（Humble）
  bringup   src/go2_bringup/ 整个包 -> WSL ~/go2/src/go2_bringup/ 与
            Jetson ~/go2dev/ws/src/go2_bringup/；有变更时分别在 WSL(Humble)
            和 Jetson(Foxy) colcon build --packages-select go2_bringup。
            与 jetson 同时启用时，Jetson 侧由 jetson 分组统一处理，不重复。
  jetson    src/{go2_interfaces,d435i_camera,go2_servo,go2_bridge,go2_debug_stream,go2_bringup}/
            -> Jetson ~/go2dev/ws/；Jetson 脚本白名单 -> ~/go2_docker/
            随后只在 Jetson 上 colcon build --packages-select 变更包（Foxy）
  all       以上全部（默认）

环境变量（默认值）:
  REPO_DIR            仓库根（默认脚本上一级）
  WSL_GO2_HOME        $HOME/go2
  JETSON_HOST         unitree@192.168.123.18
  JETSON_PASS         通过环境变量设置（sshpass -e 环境变量传递）
  JETSON_PORT         22
  JETSON_WS           ~/go2dev/ws
  JETSON_DOCKER_DIR   ~/go2_docker
  JETSON_LOCAL_ROOT   （空；仅测试）非空时不 ssh，映射 Jetson 目标到
                      $JETSON_LOCAL_ROOT/{go2dev/ws,go2_docker}，并跳过 Jetson 构建

文件范围约定:
  * 文件清单来自仓库已跟踪文件（git ls-files）；新增文件请先 git add（无需 commit）。
  * scripts 范围只同步顶层 *.py/*.sh，不同步 waypoints.txt、test_parse_tmp.py 等。
  * JETSON_SCRIPTS 是 Jetson 脚本白名单；Jetson 本地独有文件（如 run.sh）不在清单内。
  * 同步前逐个显示 [新增]/[不同]/[相同跳过]，同步后逐文件 sha256 校验。

安全边界:
  本脚本只做文件同步与 colcon build；不启动/停止/重启任何服务，不运行
  start_search.sh，不启停 bridge/servo/mux/web/detector/nav2，不触发搜索，
  不发任何 ROS 话题。结束时会打印建议的后续手动命令。

示例:
  # 只看计划（只读；默认 all 时会用 ssh 只读读取 Jetson 文件哈希）
  bash scripts/deploy_sync.sh
  # 只同步 WSL 脚本与网页
  bash scripts/deploy_sync.sh --only scripts,web --apply
  # 同步检测包并在 WSL 构建
  bash scripts/deploy_sync.sh --only detector --apply
  # 同步 go2_bringup 到 WSL 与 Jetson，并分别在两机构建
  bash scripts/deploy_sync.sh --only bringup --apply
  # 同步 6 个 Jetson 包 + Jetson 脚本，并在 Jetson 构建需要重建的包
  bash scripts/deploy_sync.sh --only jetson --apply
  # 只同步不构建
  bash scripts/deploy_sync.sh --only all --skip-build --apply
EOF
}

# ---------------------------------------------------------------------------
# 基础工具
# ---------------------------------------------------------------------------
add_scope() {
  case " $SCOPES " in
    *" $1 "*) ;;
    *) SCOPES="${SCOPES:+$SCOPES }$1" ;;
  esac
}

scope_enabled() {
  case " $SCOPES " in
    *" $1 "*) return 0 ;;
    *) return 1 ;;
  esac
}

parse_only() {
  local spec="$1" p
  local IFS=','
  for p in $spec; do
    p="${p//[[:space:]]/}"
    [ -n "$p" ] || continue
    case "$p" in
      all)
        add_scope scripts
        add_scope web
        add_scope detector
        add_scope bringup
        add_scope jetson
        ;;
      scripts|web|detector|bringup|jetson)
        add_scope "$p"
        ;;
      *)
        die "未知范围: $p（可选：scripts|web|detector|bringup|jetson|all）"
        ;;
    esac
  done
}

local_sha() {
  local out
  if ! out="$(sha256sum -- "$1" 2>/dev/null)"; then
    return 1
  fi
  printf '%s' "${out%% *}"
}

normalize_local_dir() {
  local p="$1"
  while [ "${#p}" -gt 1 ] && [ "${p%/}" != "$p" ]; do
    p="${p%/}"
  done
  printf '%s' "$p"
}

detect_git() {
  if command -v git >/dev/null 2>&1 &&
     git -C "$REPO_DIR" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    USE_GIT=1
  else
    USE_GIT=0
  fi
}

# 仓库相对文件的 NUL 分隔列表（调用方用 mapfile -d '' 读取）
git_files() {
  git -C "$REPO_DIR" ls-files -z -- "$@"
}

# ---------------------------------------------------------------------------
# Jetson SSH / 远端读取辅助
# ---------------------------------------------------------------------------
SSH_OPTS=()
SSH_OPTS_STR=""

remote_ssh() {
  SSHPASS="$JETSON_PASS" sshpass -e ssh "${SSH_OPTS[@]}" "$JETSON_HOST" "$@"
}

resolve_remote_path() {
  local p="$1"
  case "$p" in
    '~')
      printf '%s\n' "$JETSON_HOME"
      ;;
    '~/'*)
      printf '%s/%s\n' "$JETSON_HOME" "${p#\~/}"
      ;;
    /*)
      printf '%s\n' "$p"
      ;;
    *)
      printf '%s/%s\n' "$JETSON_HOME" "$p"
      ;;
  esac
}

prepare_remote() {
  if [ "$JETSON_SSH_READY" -eq 1 ]; then
    return 0
  fi
  local c out rc=0
  for c in sshpass ssh rsync sha256sum; do
    if ! command -v "$c" >/dev/null 2>&1; then
      die "本地缺少命令: $c（Jetson 同步需要 sshpass / ssh / rsync）"
    fi
  done
  [[ "$JETSON_PORT" =~ ^[0-9]+$ ]] || die "JETSON_PORT 不是数字: $JETSON_PORT"

  out="$(remote_ssh 'printf "%s\n" "$HOME"' 2>&1)" || rc=$?
  if [ "$rc" -ne 0 ]; then
    echo "$out" >&2
    die "SSH 连接 Jetson 失败: $JETSON_HOST（退出码 $rc）"
  fi
  out="${out//$'\r'/}"
  case "$out" in
    /*) ;;
    *)
      die "无法解析 Jetson HOME（输出: $out）"
      ;;
  esac
  JETSON_HOME="$out"
  JETSON_WS_ABS="$(resolve_remote_path "$JETSON_WS")"
  JETSON_DOCKER_ABS="$(resolve_remote_path "$JETSON_DOCKER_DIR")"
  JETSON_WS_ABS="$(normalize_local_dir "$JETSON_WS_ABS")"
  JETSON_DOCKER_ABS="$(normalize_local_dir "$JETSON_DOCKER_ABS")"

  rc=0
  out="$(remote_ssh 'command -v rsync >/dev/null 2>&1 || { echo NO_RSYNC; exit 41; }; command -v sha256sum >/dev/null 2>&1 || { echo NO_SHA256SUM; exit 42; }; command -v bash >/dev/null 2>&1 || { echo NO_BASH; exit 43; }; true' 2>&1)" || rc=$?
  if [ "$rc" -ne 0 ]; then
    echo "$out" >&2
    die "Jetson 缺少必要命令（rsync / sha256sum / bash）: $JETSON_HOST"
  fi

  JETSON_SSH_READY=1
  echo "[预检] SSH 可用: $JETSON_HOST（HOME=$JETSON_HOME）"
  echo "       ws=$JETSON_WS_ABS  docker=$JETSON_DOCKER_ABS"
  echo "       Jetson 侧 rsync / sha256sum / bash 可用"
}

# 读取远端 base 目录下若干相对路径的 sha256；不存在/目录不存在不算错误。
# 结果写入全局关联数组 REMOTE_HASHES，键为 "$base|$rel"。
collect_remote_hashes() {
  local base="$1"
  shift
  local out line h p rc=0
  out="$(
    remote_ssh bash -s -- "$base" "$@" <<'REMOTE_SHA' 2>&1
set -u
if [ ! -d "$1" ]; then
  exit 0
fi
cd -- "$1" || exit 3
shift
for f in "$@"; do
  if [ -f "$f" ]; then
    sha256sum -- "$f" || exit 4
  fi
done
exit 0
REMOTE_SHA
  )" || rc=$?
  if [ "$rc" -ne 0 ]; then
    echo "  [错误] 读取远端 sha256 失败（退出码 $rc）: $out" >&2
    return 1
  fi
  while IFS= read -r line; do
    [ -n "$line" ] || continue
    h="${line%% *}"
    p="${line#*  }"
    if [[ ! "$h" =~ ^[0-9a-f]{64}$ ]] || [ "$p" = "$line" ]; then
      echo "  [错误] 无法解析远端 sha256 输出: $line" >&2
      return 1
    fi
    REMOTE_HASHES["$base|$p"]="$h"
  done <<< "$out"
  return 0
}

ensure_remote_dir() {
  local dir="$1" out rc=0
  out="$(
    remote_ssh bash -s -- "$dir" <<'REMOTE_MKDIR' 2>&1
mkdir -p -- "$1" || exit 1
REMOTE_MKDIR
  )" || rc=$?
  if [ "$rc" -ne 0 ]; then
    echo "$out" >&2
    echo "  [错误] 无法在 Jetson 创建目录: $dir" >&2
    return 1
  fi
  return 0
}

# ---------------------------------------------------------------------------
# 计划阶段（全程只读）
# ---------------------------------------------------------------------------
plan_group() {
  local kind="$1" label="$2" src_root="$3" dst_root="$4"
  shift 4
  local -a rels=("$@")
  local -a rels_check=("$@")
  local id="g${#GROUP_IDS[@]}"
  local rel src dst state h_src="" h_dst="" rc rels_str="" changed=""
  local n_new=0 n_diff=0 n_same=0

  if [ "${#rels_check[@]}" -eq 0 ]; then
    echo "  [错误] 范围 $label 没有可同步文件" >&2
    return 1
  fi

  if [ "$kind" = "remote" ]; then
    echo "[$label] $src_root -> $JETSON_HOST:$dst_root"
  else
    echo "[$label] $src_root -> $dst_root"
  fi

  for rel in "${rels[@]}"; do
    src="$src_root/$rel"
    dst="$dst_root/$rel"
    rels_str+="$rel"$'\n'

    if [ ! -f "$src" ]; then
      echo "  [错误] 源文件缺失: $src" >&2
      return 1
    fi

    if [ "$kind" = "local" ]; then
      if [ -d "$dst" ]; then
        echo "  [错误] 目标路径是目录，无法写入文件: $dst" >&2
        return 1
      fi
      if [ ! -e "$dst" ]; then
        state=NEW
        h_src="$(local_sha "$src")" || {
          echo "  [错误] 无法计算 sha256: $src" >&2
          return 1
        }
        h_dst=""
      else
        rc=0
        cmp -s -- "$src" "$dst" || rc=$?
        if [ "$rc" -eq 0 ]; then
          state=SAME
        elif [ "$rc" -eq 1 ]; then
          state=DIFF
          h_src="$(local_sha "$src")" || {
            echo "  [错误] 无法计算 sha256: $src" >&2
            return 1
          }
          h_dst="$(local_sha "$dst")" || {
            echo "  [错误] 无法计算目标 sha256: $dst" >&2
            return 1
          }
        else
          echo "  [错误] 无法比较文件: $src <-> $dst" >&2
          return 1
        fi
      fi
    else
      h_src="$(local_sha "$src")" || {
        echo "  [错误] 无法计算 sha256: $src" >&2
        return 1
      }
      h_dst="${REMOTE_HASHES["$dst_root|$rel"]:-}"
      if [ -z "$h_dst" ]; then
        state=NEW
      elif [ "$h_src" = "$h_dst" ]; then
        state=SAME
      else
        state=DIFF
      fi
    fi

    case "$state" in
      NEW)
        n_new=$((n_new + 1))
        changed+="$rel"$'\n'
        echo "  [新增] $rel  (sha256 ${h_src:0:12}…)"
        ;;
      DIFF)
        n_diff=$((n_diff + 1))
        changed+="$rel"$'\n'
        echo "  [不同] $rel  (源 ${h_src:0:12}… / 目标 ${h_dst:0:12}…)"
        ;;
      SAME)
        n_same=$((n_same + 1))
        echo "  [相同跳过] $rel"
        ;;
    esac
  done

  G_KIND[$id]="$kind"
  G_LABEL[$id]="$label"
  G_SRC_ROOT[$id]="$src_root"
  G_DST_ROOT[$id]="$dst_root"
  G_RELS[$id]="$rels_str"
  G_CHANGED[$id]="$changed"
  GROUP_IDS+=("$id")
  LAST_GROUP_ID="$id"

  echo "  小计: 新增 $n_new / 不同 $n_diff / 相同跳过 $n_same"
  TOTAL_NEW=$((TOTAL_NEW + n_new))
  TOTAL_DIFF=$((TOTAL_DIFF + n_diff))
  TOTAL_SAME=$((TOTAL_SAME + n_same))
  return 0
}

# 生成 scripts 范围文件清单（顶层 .py/.sh，排除 web/）
build_script_list() {
  local -a raw=()
  local f name
  SCRIPT_FILES=()
  if [ "$USE_GIT" -eq 1 ]; then
    mapfile -d '' -t raw < <(git_files scripts)
  else
    mapfile -d '' -t raw < <(
      find "$REPO_DIR/scripts" -maxdepth 1 -type f \
        \( -name '*.py' -o -name '*.sh' \) -printf 'scripts/%f\0' |
        LC_ALL=C sort -z
    )
  fi
  for f in "${raw[@]}"; do
    name="${f#scripts/}"
    case "$name" in
      */*) continue ;;
      *.py|*.sh) SCRIPT_FILES+=("$name") ;;
    esac
  done
  [ "${#SCRIPT_FILES[@]}" -gt 0 ] || die "scripts 范围没有找到 .py/.sh 文件"
}

# 生成 web 范围文件清单，校验三个文件在仓库清单内
build_web_list() {
  local f rel
  WEB_FILES=()
  for f in scripts/web/index.html scripts/web/server.py scripts/web/API.md; do
    if [ "$USE_GIT" -eq 1 ]; then
      if ! git -C "$REPO_DIR" ls-files --error-unmatch -- "$f" >/dev/null 2>&1; then
        die "web 文件不在 git 仓库清单中: $f（先 git add）"
      fi
    else
      [ -f "$REPO_DIR/$f" ] || die "web 源文件缺失: $REPO_DIR/$f"
    fi
    rel="${f#scripts/web/}"
    WEB_FILES+=("$rel")
  done
}

# 生成单个 ROS 包 src/<pkg>/ 的文件清单（仓库相对路径 src/<pkg>/...），结果放 PKG_FILES
build_pkg_files() {
  local pkg="$1"
  local -a raw=()
  local f
  PKG_FILES=()
  [ -d "$REPO_DIR/src/$pkg" ] || die "缺少目录: $REPO_DIR/src/$pkg"
  if [ "$USE_GIT" -eq 1 ]; then
    mapfile -d '' -t raw < <(git_files "src/$pkg")
  else
    mapfile -d '' -t raw < <(
      find "$REPO_DIR/src/$pkg" -type f \
        -not -path '*/__pycache__/*' -not -name '*.pyc' -not -name '*.pyo' \
        -not -path '*/.git/*' -printf "src/$pkg/%P\0" |
        LC_ALL=C sort -z
    )
  fi
  for f in "${raw[@]}"; do
    case "$f" in
      *__pycache__*|*.pyc|*.pyo) continue ;;
    esac
    PKG_FILES+=("$f")
  done
  [ "${#PKG_FILES[@]}" -gt 0 ] || die "src/$pkg 下没有可同步文件"
}

# 生成检测包文件清单（仓库相对路径 src/go2_detector/...）
build_detector_list() {
  build_pkg_files go2_detector
  DET_FILES=("${PKG_FILES[@]}")
}

# 生成 bringup 的 WSL 侧文件清单（仓库相对路径 src/go2_bringup/...）
build_bringup_wsl_list() {
  build_pkg_files go2_bringup
  BRINGUP_WSL_FILES=("${PKG_FILES[@]}")
}

# 生成 Jetson 侧包文件清单（仓库相对路径 src/<pkg>/...）。
# 调用前需设置 JETSON_WS_PKGS：jetson 范围是 JETSON_PKGS 全部，
# 仅 bringup 范围时只包含 go2_bringup。
build_jetson_ws_list() {
  local -a raw=()
  local -a pathspecs=()
  local pkg f
  JETSON_WS_FILES=()
  [ "${#JETSON_WS_PKGS[@]}" -gt 0 ] || die "Jetson 侧包清单为空"
  for pkg in "${JETSON_WS_PKGS[@]}"; do
    [ -d "$REPO_DIR/src/$pkg" ] || die "缺少目录: $REPO_DIR/src/$pkg"
    pathspecs+=("src/$pkg")
  done
  if [ "$USE_GIT" -eq 1 ]; then
    mapfile -d '' -t raw < <(git_files "${pathspecs[@]}")
  else
    for pkg in "${JETSON_WS_PKGS[@]}"; do
      while IFS= read -r -d '' f; do
        raw+=("$f")
      done < <(
        find "$REPO_DIR/src/$pkg" -type f \
          -not -path '*/__pycache__/*' -not -name '*.pyc' -not -name '*.pyo' \
          -not -path '*/.git/*' -printf "src/$pkg/%P\0"
      )
    done
  fi
  for f in "${raw[@]}"; do
    case "$f" in
      *__pycache__*|*.pyc|*.pyo) continue ;;
    esac
    JETSON_WS_FILES+=("$f")
  done
  [ "${#JETSON_WS_FILES[@]}" -gt 0 ] || die "Jetson 包没有可同步文件"
}

build_jetson_script_list() {
  local f
  JETSON_SCRIPT_FILES=()
  for f in "${JETSON_SCRIPTS[@]}"; do
    if [ "$USE_GIT" -eq 1 ]; then
      if ! git -C "$REPO_DIR" ls-files --error-unmatch -- "scripts/$f" >/dev/null 2>&1; then
        die "Jetson 脚本不在 git 仓库清单中: scripts/$f（先 git add，或更新 JETSON_SCRIPTS）"
      fi
    else
      [ -f "$REPO_DIR/scripts/$f" ] || die "Jetson 脚本缺失: $REPO_DIR/scripts/$f"
    fi
    JETSON_SCRIPT_FILES+=("$f")
  done
}

# ---------------------------------------------------------------------------
# 应用阶段
# ---------------------------------------------------------------------------
prepare_work_tmp() {
  if [ -z "$WORK_TMP" ]; then
    WORK_TMP="$(mktemp -d "${TMPDIR:-/tmp}/go2_deploy_sync.XXXXXX")" ||
      die "无法创建临时目录（${TMPDIR:-/tmp}）"
  fi
  return 0
}

copy_local_file() {
  local src="$1" dst="$2" rel="$3"
  local mode dir tmp
  case "$rel" in
    *.sh|*.py) mode=0755 ;;
    *) mode=0644 ;;
  esac
  dir="$(dirname -- "$dst")" || return 1
  if ! mkdir -p -- "$dir"; then
    echo "  [错误] 无法创建目录: $dir" >&2
    return 1
  fi
  tmp="${dst}.deploy_sync_tmp.$$"
  if ! install -m "$mode" -- "$src" "$tmp"; then
    rm -f -- "$tmp" 2>/dev/null
    echo "  [错误] 无法写入: $dst" >&2
    return 1
  fi
  if ! mv -f -- "$tmp" "$dst"; then
    rm -f -- "$tmp" 2>/dev/null
    echo "  [错误] 无法替换目标文件: $dst" >&2
    return 1
  fi
  return 0
}

apply_local_group() {
  local id="$1"
  local label="${G_LABEL[$id]}"
  local src_root="${G_SRC_ROOT[$id]}"
  local dst_root="${G_DST_ROOT[$id]}"
  local changed="${G_CHANGED[$id]:-}"
  local rels="${G_RELS[$id]}"
  local rel src dst hs hd
  local n_changed=0 n_verified=0

  echo "[$label] 写入/校验 -> $dst_root"

  if [ -n "$changed" ]; then
    while IFS= read -r rel; do
      [ -n "$rel" ] || continue
      src="$src_root/$rel"
      dst="$dst_root/$rel"
      copy_local_file "$src" "$dst" "$rel" || return 1
      n_changed=$((n_changed + 1))
    done <<< "$changed"
  fi

  while IFS= read -r rel; do
    [ -n "$rel" ] || continue
    src="$src_root/$rel"
    dst="$dst_root/$rel"
    if [ ! -f "$dst" ]; then
      echo "  [校验失败] 目标文件缺失: $dst" >&2
      return 1
    fi
    hs="$(local_sha "$src")" || {
      echo "  [校验失败] 无法计算源 sha256: $src" >&2
      return 1
    }
    hd="$(local_sha "$dst")" || {
      echo "  [校验失败] 无法计算目标 sha256: $dst" >&2
      return 1
    }
    if [ "$hs" != "$hd" ]; then
      echo "  [校验失败] $rel sha256 不一致（源 ${hs:0:12}… / 目标 ${hd:0:12}…）" >&2
      return 1
    fi
    case $'\n'"$changed" in
      *$'\n'"$rel"$'\n'*)
        echo "  [校验通过] $rel  sha256=${hs:0:12}…"
        ;;
    esac
    n_verified=$((n_verified + 1))
  done <<< "$rels"

  echo "  [完成] 写入 $n_changed 个；sha256 校验 $n_verified/$n_verified 个通过"
  return 0
}

apply_remote_group() {
  local id="$1"
  local label="${G_LABEL[$id]}"
  local src_root="${G_SRC_ROOT[$id]}"
  local dst_root="${G_DST_ROOT[$id]}"
  local changed="${G_CHANGED[$id]:-}"
  local rels="${G_RELS[$id]}"
  local rel src hs hd n_changed=0 n_verified=0 list chmod_opt
  local exec_list data_list
  local -a all_rels=()

  prepare_work_tmp || return 1
  exec_list="$WORK_TMP/${id}_exec.txt"
  data_list="$WORK_TMP/${id}_data.txt"
  : > "$exec_list" || return 1
  : > "$data_list" || return 1

  echo "[$label] 写入/校验 -> $JETSON_HOST:$dst_root"

  while IFS= read -r rel; do
    [ -n "$rel" ] || continue
    case "$rel" in
      *.sh|*.py) printf '%s\n' "$rel" >> "$exec_list" ;;
      *) printf '%s\n' "$rel" >> "$data_list" ;;
    esac
    n_changed=$((n_changed + 1))
  done <<< "$changed"

  if [ "$n_changed" -gt 0 ]; then
    ensure_remote_dir "$dst_root" || return 1
    for list in "$exec_list" "$data_list"; do
      [ -s "$list" ] || continue
      if [ "$list" = "$exec_list" ]; then
        chmod_opt="Du=rwx,Dg=rx,Do=rx,Fu=rwx,Fg=rx,Fo=rx"
      else
        chmod_opt="Du=rwx,Dg=rx,Do=rx,Fu=rw,Fg=r,Fo=r"
      fi
      echo "  [rsync] $(wc -l < "$list") 个文件 -> $JETSON_HOST:$dst_root"
      if ! SSHPASS="$JETSON_PASS" sshpass -e rsync -a --checksum \
           --chmod="$chmod_opt" --files-from="$list" \
           -e "$SSH_OPTS_STR" "$src_root/" "$JETSON_HOST:$dst_root/"; then
        echo "  [错误] rsync 失败: $src_root -> $JETSON_HOST:$dst_root" >&2
        return 1
      fi
    done
  fi

  mapfile -t all_rels < <(printf '%s' "$rels")
  collect_remote_hashes "$dst_root" "${all_rels[@]}" || return 1

  while IFS= read -r rel; do
    [ -n "$rel" ] || continue
    src="$src_root/$rel"
    hs="$(local_sha "$src")" || {
      echo "  [校验失败] 无法计算源 sha256: $src" >&2
      return 1
    }
    hd="${REMOTE_HASHES["$dst_root|$rel"]:-}"
    if [ -z "$hd" ]; then
      echo "  [校验失败] 远端文件缺失: $dst_root/$rel" >&2
      return 1
    fi
    if [ "$hs" != "$hd" ]; then
      echo "  [校验失败] $rel sha256 不一致（源 ${hs:0:12}… / 远端 ${hd:0:12}…）" >&2
      return 1
    fi
    case $'\n'"$changed" in
      *$'\n'"$rel"$'\n'*)
        echo "  [校验通过] $rel  sha256=${hs:0:12}…"
        ;;
    esac
    n_verified=$((n_verified + 1))
  done <<< "$rels"

  echo "  [完成] 写入 $n_changed 个；sha256 校验 $n_verified/$n_verified 个通过"
  return 0
}

apply_all_groups() {
  local id
  for id in "${GROUP_IDS[@]}"; do
    case "${G_KIND[$id]}" in
      local) apply_local_group "$id" || return 1 ;;
      remote) apply_remote_group "$id" || return 1 ;;
      *)
        echo "  [错误] 未知同步类型: ${G_KIND[$id]:-}" >&2
        return 1
        ;;
    esac
  done
  return 0
}

# ---------------------------------------------------------------------------
# 构建
# ---------------------------------------------------------------------------
# 在 WSL 工作空间构建单个包（Humble）
build_wsl_pkg() {
  local pkg="$1"
  local log rc=0
  log="$(mktemp "${TMPDIR:-/tmp}/go2_deploy_${pkg}_build.XXXXXX")" || {
    echo "  [错误] 无法创建构建日志" >&2
    return 1
  }
  echo "[构建] WSL $pkg（Humble）：cd $WSL_GO2_HOME && colcon build --packages-select $pkg --base-paths src"
  (
    set +u
    if ! source /opt/ros/humble/setup.bash; then
      echo "[错误] 无法 source /opt/ros/humble/setup.bash" >&2
      exit 10
    fi
    export PATH="$HOME/.local/bin:/usr/local/bin:$PATH"
    command -v colcon >/dev/null 2>&1 || {
      echo "[错误] 找不到 colcon" >&2
      exit 11
    }
    cd -- "$WSL_GO2_HOME" || {
      echo "[错误] 无法进入 $WSL_GO2_HOME" >&2
      exit 12
    }
    colcon build --packages-select "$pkg" --base-paths src
  ) >"$log" 2>&1 || rc=$?
  if [ "$rc" -ne 0 ]; then
    echo "  [失败] $pkg 构建失败（退出码 $rc），日志: $log" >&2
    tail -n 80 "$log" >&2
    return 1
  fi
  echo "  [完成] 构建成功（日志 $log）"
  tail -n 15 "$log"
  return 0
}

build_detector_wsl() { build_wsl_pkg go2_detector; }
build_bringup_wsl() { build_wsl_pkg go2_bringup; }

determine_jetson_build_pkgs() {
  BUILD_PKGS=()
  local changed="${G_CHANGED[$JETSON_WS_GROUP_ID]:-}"
  local rel pkg p
  local -A seen=()
  while IFS= read -r rel; do
    [ -n "$rel" ] || continue
    pkg="${rel#src/}"
    pkg="${pkg%%/*}"
    seen["$pkg"]=1
  done <<< "$changed"

  if [ "$FORCE_BUILD" -eq 1 ] || [ -n "${seen[go2_interfaces]:-}" ]; then
    # 接口变更时所有依赖包一起重建；--force-build 也构建范围内全部包。
    # JETSON_WS_PKGS 已按 --only 限定：仅 bringup 时只有 go2_bringup。
    BUILD_PKGS=("${JETSON_WS_PKGS[@]}")
    return 0
  fi
  for pkg in "${JETSON_WS_PKGS[@]}"; do
    if [ -n "${seen[$pkg]:-}" ]; then
      BUILD_PKGS+=("$pkg")
    fi
  done
  return 0
}

build_jetson_remote() {
  local -a pkgs=("$@")
  local log rc=0 rscript
  [ "${#pkgs[@]}" -gt 0 ] || return 0
  prepare_work_tmp || return 1
  rscript="$WORK_TMP/jetson_build.sh"
  log="$(mktemp "${TMPDIR:-/tmp}/go2_deploy_jetson_build.XXXXXX")" || {
    echo "  [错误] 无法创建构建日志" >&2
    return 1
  }
  cat > "$rscript" <<'REMOTE_BUILD'
set +u
if ! source /opt/ros/foxy/setup.bash; then
  echo "[错误] 无法 source /opt/ros/foxy/setup.bash" >&2
  exit 10
fi
export PATH="$HOME/.local/bin:/usr/local/bin:$PATH"
command -v colcon >/dev/null 2>&1 || {
  echo "[错误] 找不到 colcon" >&2
  exit 11
}
cd -- "$1" || {
  echo "[错误] 无法进入工作空间: $1" >&2
  exit 12
}
shift
colcon build --packages-select "$@" --base-paths src
REMOTE_BUILD
  echo "[构建] Jetson（Foxy）：cd $JETSON_WS_ABS && colcon build --packages-select ${pkgs[*]} --base-paths src"
  SSHPASS="$JETSON_PASS" sshpass -e ssh "${SSH_OPTS[@]}" "$JETSON_HOST" \
    bash -s -- "$JETSON_WS_ABS" "${pkgs[@]}" <"$rscript" >"$log" 2>&1 || rc=$?
  if [ "$rc" -ne 0 ]; then
    echo "  [失败] Jetson 构建失败（退出码 $rc），日志: $log" >&2
    tail -n 100 "$log" >&2
    return 1
  fi
  echo "  [完成] 构建成功（日志 $log）"
  tail -n 20 "$log"
  return 0
}

wsl_pkg_build_needed() {
  local group_id="$1"
  [ "$SKIP_BUILD" -eq 0 ] || return 1
  if [ "$FORCE_BUILD" -eq 1 ]; then
    return 0
  fi
  [ -n "$group_id" ] && [ -n "${G_CHANGED[$group_id]:-}" ]
}

build_detector_needed() { wsl_pkg_build_needed "$DET_GROUP_ID"; }
build_bringup_needed() { wsl_pkg_build_needed "$BRINGUP_WSL_GROUP_ID"; }

print_build_plan() {
  if scope_enabled detector; then
    if [ "$SKIP_BUILD" -eq 1 ]; then
      echo "[计划] detector: --skip-build，跳过构建"
    elif build_detector_needed; then
      echo "[计划] (cd $WSL_GO2_HOME && source /opt/ros/humble/setup.bash && colcon build --packages-select go2_detector --base-paths src)"
    else
      echo "[计划] go2_detector: 无文件变更，跳过构建（--force-build 可强制）"
    fi
  fi
  if scope_enabled bringup; then
    if [ "$SKIP_BUILD" -eq 1 ]; then
      echo "[计划] bringup(WSL): --skip-build，跳过构建"
    elif build_bringup_needed; then
      echo "[计划] (cd $WSL_GO2_HOME && source /opt/ros/humble/setup.bash && colcon build --packages-select go2_bringup --base-paths src)"
    else
      echo "[计划] go2_bringup(WSL): 无文件变更，跳过构建（--force-build 可强制）"
    fi
  fi
  if [ -n "$JETSON_WS_GROUP_ID" ]; then
    if [ -n "$JETSON_LOCAL_ROOT" ]; then
      echo "[计划] jetson: JETSON_LOCAL_ROOT 本地模拟模式，不执行 ssh/colcon build"
    elif [ "$SKIP_BUILD" -eq 1 ]; then
      echo "[计划] jetson: --skip-build，跳过构建"
    else
      determine_jetson_build_pkgs
      if [ "${#BUILD_PKGS[@]}" -eq 0 ]; then
        echo "[计划] jetson: 无包变更，跳过构建（--force-build 可强制）"
      else
        echo "[计划] ssh $JETSON_HOST: source /opt/ros/foxy/setup.bash && cd $JETSON_WS_ABS && colcon build --packages-select ${BUILD_PKGS[*]} --base-paths src"
      fi
    fi
  fi
}

run_builds() {
  if scope_enabled detector; then
    if [ "$SKIP_BUILD" -eq 1 ]; then
      echo "[构建] detector: --skip-build，跳过构建"
    elif build_detector_needed; then
      build_detector_wsl || return 1
    else
      echo "[构建] go2_detector: 无文件变更，跳过构建（--force-build 可强制）"
    fi
  fi
  if scope_enabled bringup; then
    if [ "$SKIP_BUILD" -eq 1 ]; then
      echo "[构建] bringup(WSL): --skip-build，跳过构建"
    elif build_bringup_needed; then
      build_bringup_wsl || return 1
    else
      echo "[构建] go2_bringup(WSL): 无文件变更，跳过构建（--force-build 可强制）"
    fi
  fi
  if [ -n "$JETSON_WS_GROUP_ID" ]; then
    if [ -n "$JETSON_LOCAL_ROOT" ]; then
      echo "[构建] jetson: JETSON_LOCAL_ROOT 本地模拟模式，跳过 ssh/colcon build"
    elif [ "$SKIP_BUILD" -eq 1 ]; then
      echo "[构建] jetson: --skip-build，跳过构建"
    else
      determine_jetson_build_pkgs
      if [ "${#BUILD_PKGS[@]}" -eq 0 ]; then
        echo "[构建] jetson: 无包变更，跳过构建（--force-build 可强制）"
      else
        build_jetson_remote "${BUILD_PKGS[@]}" || return 1
      fi
    fi
  fi
  return 0
}

# ---------------------------------------------------------------------------
# 结束提示
# ---------------------------------------------------------------------------
print_followup() {
  local home="${WSL_GO2_HOME%/}"
  echo "===== 建议的后续命令（本脚本不会执行，请手动确认后运行）====="
  echo "# 运行中的旧进程不会热加载新代码，需要按改动范围手动重启："
  if scope_enabled detector || scope_enabled scripts; then
    echo "#   WSL detector: bash $home/wsl_stop_detector.sh && bash $home/wsl_detector.sh"
  fi
  if scope_enabled scripts || scope_enabled web; then
    echo "#   WSL mux/search_manager/web: 先结束对应旧进程，再运行 $home/run_mux.sh / run_search.sh / run_web.sh"
  fi
  if scope_enabled bringup; then
    echo "#   WSL 分层 launch: bash $home/run_wsl_stack.sh（或整体重启 start_search.sh）"
  fi
  echo "#   或整体重启（清空词表，不会自动触发搜索）: bash $home/start_search.sh"
  if scope_enabled jetson || scope_enabled bringup; then
    echo "#   Jetson 分层 launch: ssh $JETSON_HOST 'bash $JETSON_DOCKER_DIR/run_jetson_stack.sh'（停止: stop_bridge.sh、stop_servo.sh）"
    echo "#   或按需单独运行 $JETSON_DOCKER_DIR/run_bridge.sh、run_servo.sh、run_cam_compressed.sh、jetson_stream.sh"
    echo "#   相机/推流同样需手动重启；本脚本未启停任何 Jetson 服务。"
  fi
}

# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------
while [ $# -gt 0 ]; do
  case "$1" in
    --apply)
      APPLY=1
      ;;
    --dry-run)
      APPLY=0
      ;;
    --only)
      [ $# -ge 2 ] || {
        echo "错误: --only 需要参数（scripts|web|detector|bringup|jetson|all）" >&2
        exit 2
      }
      ONLY_SPEC="$2"
      shift
      ;;
    --only=*)
      ONLY_SPEC="${1#--only=}"
      ;;
    --skip-build)
      SKIP_BUILD=1
      ;;
    --force-build)
      FORCE_BUILD=1
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "错误: 未知参数: $1（用 --help 查看用法）" >&2
      exit 2
      ;;
  esac
  shift
done

parse_only "$ONLY_SPEC"
[ -n "$SCOPES" ] || die "未选择任何同步范围"

[ -d "$REPO_DIR" ] || die "REPO_DIR 不存在: $REPO_DIR"
REPO_DIR="$(cd -- "$REPO_DIR" && pwd)" || die "无法进入 REPO_DIR: $REPO_DIR"
for d in scripts scripts/web src; do
  [ -d "$REPO_DIR/$d" ] || die "仓库结构不完整，缺少目录: $REPO_DIR/$d"
done

WSL_GO2_HOME="$(normalize_local_dir "$WSL_GO2_HOME")"
detect_git
if [ "$USE_GIT" -eq 1 ]; then
  echo "文件清单: git 已跟踪文件（新增文件请先 git add）"
else
  echo "文件清单: 非 git 仓库，按目录列举（请自行确认目录内没有临时文件）"
fi

[[ "$JETSON_PORT" =~ ^[0-9]+$ ]] || die "JETSON_PORT 不是数字: $JETSON_PORT"
SSH_OPTS=(-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null
          -o ConnectTimeout=10 -o LogLevel=ERROR -p "$JETSON_PORT")
SSH_OPTS_STR="ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=10 -o LogLevel=ERROR -p $JETSON_PORT"

echo "===== Go2 部署同步 ====="
echo "仓库 : $REPO_DIR"
echo "范围 : $SCOPES"
if [ "$APPLY" -eq 1 ]; then
  echo "模式 : APPLY（同步 + 构建；不启停任何服务）"
else
  echo "模式 : DRY-RUN（只读；加 --apply 才写入/构建）"
fi
echo "WSL  : $WSL_GO2_HOME"
if scope_enabled jetson || scope_enabled bringup; then
  if [ -n "$JETSON_LOCAL_ROOT" ]; then
    echo "Jetson: 本地模拟 $JETSON_LOCAL_ROOT（不 ssh、不构建）"
  else
    echo "Jetson: $JETSON_HOST（ws=$JETSON_WS，docker=$JETSON_DOCKER_DIR）"
  fi
fi
echo

# ---------- 计划阶段（只读） ----------
if scope_enabled scripts; then
  build_script_list
  plan_group local "scripts" "$REPO_DIR/scripts" "$WSL_GO2_HOME" "${SCRIPT_FILES[@]}" ||
    die "scripts 范围计划失败"
fi

if scope_enabled web; then
  build_web_list
  plan_group local "web" "$REPO_DIR/scripts/web" "$WSL_GO2_HOME/web" "${WEB_FILES[@]}" ||
    die "web 范围计划失败"
fi

if scope_enabled detector; then
  build_detector_list
  plan_group local "detector" "$REPO_DIR" "$WSL_GO2_HOME" "${DET_FILES[@]}" ||
    die "detector 范围计划失败"
  DET_GROUP_ID="$LAST_GROUP_ID"
fi

if scope_enabled bringup; then
  build_bringup_wsl_list
  plan_group local "bringup:wsl" "$REPO_DIR" "$WSL_GO2_HOME" "${BRINGUP_WSL_FILES[@]}" ||
    die "bringup:wsl 范围计划失败"
  BRINGUP_WSL_GROUP_ID="$LAST_GROUP_ID"
fi

if scope_enabled jetson || scope_enabled bringup; then
  if scope_enabled jetson; then
    JETSON_WS_PKGS=("${JETSON_PKGS[@]}")
  else
    # 仅 bringup 范围：Jetson 侧只同步/构建 go2_bringup，不碰其余包
    JETSON_WS_PKGS=(go2_bringup)
  fi

  if [ -n "$JETSON_LOCAL_ROOT" ]; then
    local_ws_root="${JETSON_LOCAL_ROOT%/}"
    [ -n "$local_ws_root" ] || local_ws_root="/"
    JETSON_WS_ABS="${local_ws_root}/go2dev/ws"
    JETSON_DOCKER_ABS="${local_ws_root}/go2_docker"
    echo "[预检] JETSON_LOCAL_ROOT=$JETSON_LOCAL_ROOT -> 本地模拟：ws=$JETSON_WS_ABS docker=$JETSON_DOCKER_ABS"
    JETSON_WS_KIND=local
  else
    prepare_remote || die "Jetson 预检失败"
    JETSON_WS_KIND=remote
  fi

  build_jetson_ws_list
  if scope_enabled jetson; then
    build_jetson_script_list
  else
    JETSON_SCRIPT_FILES=()
  fi

  if [ "$JETSON_WS_KIND" = "remote" ]; then
    collect_remote_hashes "$JETSON_WS_ABS" "${JETSON_WS_FILES[@]}" ||
      die "读取 Jetson 工作空间文件哈希失败"
  fi
  plan_group "$JETSON_WS_KIND" "jetson:ws" "$REPO_DIR" "$JETSON_WS_ABS" "${JETSON_WS_FILES[@]}" ||
    die "jetson:ws 范围计划失败"
  JETSON_WS_GROUP_ID="$LAST_GROUP_ID"

  if scope_enabled jetson; then
    if [ "$JETSON_WS_KIND" = "remote" ]; then
      collect_remote_hashes "$JETSON_DOCKER_ABS" "${JETSON_SCRIPT_FILES[@]}" ||
        die "读取 Jetson 脚本哈希失败"
    fi
    plan_group "$JETSON_WS_KIND" "jetson:docker" "$REPO_DIR/scripts" "$JETSON_DOCKER_ABS" "${JETSON_SCRIPT_FILES[@]}" ||
      die "jetson:docker 范围计划失败"
    JETSON_DOCKER_GROUP_ID="$LAST_GROUP_ID"
  fi
fi

echo
echo "===== 计划摘要 ====="
echo "新增: $TOTAL_NEW / 不同: $TOTAL_DIFF / 相同跳过: $TOTAL_SAME"
echo
echo "===== 构建计划 ====="
print_build_plan
echo

if [ "$APPLY" -eq 0 ]; then
  print_followup
  echo
  echo "[dry-run] 只读结束：未写入任何目标，未执行构建。加 --apply 才会同步/构建。"
  exit 0
fi

# ---------- 写入 + 校验 ----------
echo "===== 写入并校验 ====="
apply_all_groups || die "同步/校验失败（已有部分文件可能已写入；请修复后重跑 --apply）"
echo
echo "===== 构建 ====="
run_builds || die "构建失败（文件已同步并通过 sha256 校验；可修复后重跑，或先 --skip-build 只同步）"

echo
echo "===== 完成 ====="
echo "新增: $TOTAL_NEW / 不同: $TOTAL_DIFF / 相同跳过: $TOTAL_SAME"
echo "sha256 校验: 全部通过"
echo "服务未启停；运行中的进程仍是旧代码，请手动重启相关服务后再验证。"
echo
print_followup
echo
echo "[完成] 部署同步结束（未启动/停止/重启任何服务，未发送任何 ROS 话题）。"
exit 0
