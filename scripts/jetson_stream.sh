#!/bin/bash
# Jetson 侧：起调试推流（Flask，1314）并等待健康。可重复执行。
#
# 依赖相机节点已在发 /d435i/color/image_raw（流为空时 /status 仍返回 200，但 fps=0）。
# 必须在容器里跑（Flask + cv2 在那边的环境里）；--network host 才会监听 0.0.0.0:1314。
#
# 行为：
#   1. 清掉旧容器 dbgstream（以及宿主上残留的 stream_node）
#   2. 后台起容器，stdout/stderr 写 /tmp/stream_dbg.log
#   3. 最多等 60s 让 http://127.0.0.1:1314/status 返回 200；容器提前退出则立刻停止等待
#   4. 打印监听、各路由自检、最后几行日志；失败时输出容器状态和日志并 exit 1
#
# 只影响 1314 推流，不动相机/bridge/servo/nav2 等其它进程。
set +e

PORT=1314
NAME=dbgstream
IMAGE=go2/dev:v4
LOG=/tmp/stream_dbg.log

if ! command -v docker >/dev/null 2>&1; then
  echo "ERROR: docker 不可用（检查当前用户是否在 docker 组）"
  exit 1
fi
if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  echo "ERROR: 镜像 $IMAGE 不存在（docker images 里确认）"
  exit 1
fi

# 清理旧容器（宿主机上残留的 stream_node 也顺手清掉；容器里的进程随 docker rm 结束）
pkill -f stream_node 2>/dev/null
docker rm -f "$NAME" >/dev/null 2>&1
sleep 1
: > "$LOG"

# 后台起容器：setsid 使其脱离当前会话，nohup 忽略 SIGHUP，stdin 接 /dev/null 防 ssh 挂住。
# 容器参数保持原样（两边都挂 ws 是为了容器里按宿主路径找到 install 的 ament 索引）。
setsid nohup docker run --rm --name "$NAME" \
  --network host --ipc host -u unitree -e HOME=/home/unitree \
  -w /home/unitree/go2dev/ws/test \
  -v /home/unitree/go2dev/ws:/ws \
  -v /home/unitree/go2dev/ws:/home/unitree/go2dev/ws \
  -v /home/unitree/go2_docker:/etc/go2:ro \
  "$IMAGE" bash -c 'source /etc/go2/env.sh 2>/dev/null; exec ros2 launch go2_debug_stream stream.launch.py enable_inference:=false' \
  > "$LOG" 2>&1 < /dev/null &
echo "container start requested ($NAME -> $IMAGE)"

# 最多等 60s：既看 /status 是否 200，也提前发现容器已退出/未创建
healthy=0
last_code=000
for i in $(seq 1 30); do
  sleep 2
  last_code=$(curl -s -o /dev/null -w '%{http_code}' --max-time 2 \
    "http://127.0.0.1:$PORT/status" 2>/dev/null)
  if [ "$last_code" = "200" ]; then
    healthy=1
    echo "healthy: /status 200 after $((i*2))s"
    break
  fi
  state=$(docker inspect -f '{{.State.Status}}' "$NAME" 2>/dev/null)
  case "$state" in
    exited|dead)
      echo "container state=$state at $((i*2))s, stop waiting"
      break
      ;;
    "")
      # 刚发起的前几秒容器可能还没创建，给 3 轮宽限
      if [ "$i" -ge 3 ]; then
        echo "container not created after $((i*2))s (docker daemon/权限?), stop waiting"
        break
      fi
      ;;
  esac
done

if [ "$healthy" != "1" ]; then
  echo "ERROR: debug stream not healthy (last /status HTTP ${last_code:-000})"
  echo "== 容器状态 =="
  docker ps -a --filter "name=$NAME" --format '{{.Names}}  {{.Status}}' 2>&1
  echo "== 监听 $PORT =="
  ss -tlnp 2>/dev/null | grep ":$PORT" || echo "(未监听 $PORT)"
  echo "== 最近日志 =="
  grep -v -E "Deprecation|pkg_resources|deprecated element" "$LOG" 2>/dev/null | tail -30
  exit 1
fi

echo "== 容器 =="
docker ps --filter "name=$NAME" --format '{{.Names}}  {{.Status}}' 2>/dev/null
echo "== 监听 =="
ss -tlnp 2>/dev/null | grep ":$PORT" || echo "(ss 未显示监听，但 /status 已通)"
echo "== 本机 /status =="
curl -s --max-time 5 "http://127.0.0.1:$PORT/status"; echo
echo "== 路由自检（/video、/stream 是无限 MJPEG，只取响应头，最多等 2 秒）=="
for ep in / /video /stream /snapshot /status; do
  printf '%-10s ' "$ep"
  curl -s -o /dev/null --max-time 2 \
    -w 'HTTP %{http_code}  %{content_type}\n' "http://127.0.0.1:$PORT$ep"
done
echo "== 用网卡地址 =="
curl -s --max-time 5 -o /dev/null -w 'HTTP %{http_code}\n' \
  "http://192.168.123.18:$PORT/status"
echo "== 日志 =="
grep -v -E "Deprecation|pkg_resources|deprecated element" "$LOG" 2>/dev/null | tail -6
