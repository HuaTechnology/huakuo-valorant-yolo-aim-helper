#!/bin/bash
# run_mac.sh — Mac 侧启动脚本（可被 SSH 远程调用）
#
#   v2 入口（推荐）
#     ./run_mac.sh v2            真机跑引擎（等价 python -m dma.cli run）
#     ./run_mac.sh v2-dry        真机但不写串口（安全联调）
#     ./run_mac.sh v2-gui        PySide6 控制台
#     ./run_mac.sh v2-sim        合成画面演示（无需硬件）
#     ./run_mac.sh v2-doctor     环境/模型/串口体检
#     ./run_mac.sh v2-bench      仿真回归门禁
#
#   v1 入口（保留，回滚用）
#     check | gui | tune | tune-demo | headless | stop
#
set -u

PROJ="$HOME/dma"
VENV="$PROJ/.venv/bin/python"
MODE="${1:-v2}"
shift 2>/dev/null || true
LOG_DIR="$PROJ/out/logs"
mkdir -p "$LOG_DIR" || exit 1
export PYTHONPATH="$PROJ/src"
export ORT_DISABLE_TELEMETRY=1
cd "$PROJ" || { echo "!! 无法进入 $PROJ"; exit 1; }

run_in_aqua() {
  if sudo -n true 2>/dev/null; then
    sudo launchctl asuser "$(id -u)" sudo -u "$USER" "$@"
  elif [ -n "${MAC_PW:-}" ]; then
    printf '%s\n' "$MAC_PW" | sudo -S -p '' launchctl asuser "$(id -u)" sudo -u "$USER" "$@"
  else
    echo "!! gui 模式需要 sudo 密码 (launchctl asuser 需 root)"
    echo "   例如: MAC_PW='你的密码' ./run_mac.sh v2-gui"
    return 1
  fi
}

need_serial() {
  PORTS=$(ls /dev/cu.usbmodem* /dev/cu.wchusbserial* /dev/tty.usbmodem* 2>/dev/null)
  if [ -z "$PORTS" ]; then
    echo "!! 没找到 ESP32 串口 (/dev/cu.usbmodem* 或 /dev/cu.wchusbserial*)"
    echo "   仅调算法可先用: ./run_mac.sh v2-sim"
    return 1
  fi
  echo "串口候选:"; echo "$PORTS" | sed 's/^/    /'
}

case "$MODE" in
  v2)
    need_serial || exit 2
    exec "$VENV" -m dma.cli run --aim "$@" 2>&1 | tee -a "$LOG_DIR/run_$(date +%Y%m%d).log"
    ;;
  v2-dry)
    exec "$VENV" -m dma.cli run --aim --dry-run "$@" 2>&1 | tee -a "$LOG_DIR/run_$(date +%Y%m%d).log"
    ;;
  v2-gui)
    exec run_in_aqua /usr/bin/env "PYTHONPATH=$PROJ/src" ORT_DISABLE_TELEMETRY=1 \
      /usr/bin/caffeinate -dimsu "$VENV" -m dma.desktop.app "$@"
    ;;
  v2-sim)
    exec "$VENV" -m dma.cli run --sim --aim --dry-run --record "$@"
    ;;
  v2-doctor)
    exec "$VENV" -m dma.cli doctor --probe "$@"
    ;;
  v2-bench)
    exec "$VENV" -m dma.cli bench "$@"
    ;;

  # ---------------- v1 兼容模式 ----------------
  check)
    "$VENV" - <<'EOF'
import os, sys, glob, time
print("python  :", sys.version.split()[0], "| venv:", sys.prefix)
print("cwd     :", os.getcwd())
try:
    from dma.vision import VisionDetector
    t = time.time(); d = VisionDetector(); print("模型    : OK  %.2fs" % (time.time()-t))
except Exception as e:
    print("模型    : FAIL", type(e).__name__, e); sys.exit(1)
try:
    import serial
    p = sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/cu.wchusbserial*"))[0]
    s = serial.Serial(p, 921600, timeout=0.01, write_timeout=0.05); s.close()
    print("串口    : OK ", p, "@921600")
except Exception as e:
    print("串口    : FAIL", type(e).__name__, e)
EOF
    ;;
  gui)
    run_in_aqua /usr/bin/env "PYTHONPATH=$PROJ/src" ORT_DISABLE_TELEMETRY=1 \
      /usr/bin/caffeinate -dimsu "$VENV" -u "$PROJ/src/dma/main.py" 2>&1 | tee -a "$LOG_DIR/run.log"
    ;;
  tune)
    run_in_aqua /usr/bin/env "PYTHONPATH=$PROJ/src" ORT_DISABLE_TELEMETRY=1 \
      /usr/bin/caffeinate -dimsu "$VENV" -u "$PROJ/src/dma/gui.py" 2>&1 | tee -a "$LOG_DIR/run.log"
    ;;
  tune-demo)
    /usr/bin/caffeinate -dimsu "$VENV" -u "$PROJ/src/dma/gui.py" --demo 2>&1 | tee -a "$LOG_DIR/run.log"
    ;;
  headless)
    /usr/bin/caffeinate -dimsu "$VENV" -u -c '
import cv2, runpy, sys
cv2.imshow = lambda *a, **k: None
cv2.waitKey = lambda *a, **k: -1
cv2.destroyAllWindows = lambda *a, **k: None
sys.argv = ["main.py"]
runpy.run_path("'"$PROJ"'/src/dma/main.py", run_name="__main__")
' 2>&1 | tee -a "$LOG_DIR/run.log"
    ;;
  stop)
    pkill -f "dma.cli run" && echo "已结束 v2 引擎"
    pkill -f "dma/main.py" && echo "已结束 v1 主程序"
    exit 0
    ;;
  *)
    echo "用法: $0 [v2|v2-dry|v2-gui|v2-sim|v2-doctor|v2-bench|check|gui|tune|tune-demo|headless|stop]"
    exit 64
    ;;
esac
