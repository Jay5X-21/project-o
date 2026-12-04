#!/usr/bin/env bash
# Build in Docker; flash and monitor from the Mac (Docker can't see USB ports).
#
#   ./idf.sh menuconfig          set Wi-Fi, GCS IP, drone ID, image options
#   ./idf.sh build
#   ./idf.sh flash PORT          e.g. /dev/cu.usbmodem101 (ls /dev/cu.usbmodem*)
#   ./idf.sh monitor PORT        serial log; Ctrl-] quits
#   ./idf.sh ARGS...             any other idf.py command, e.g. fullclean, size
set -euo pipefail
cd "$(dirname "$0")"

usage() { sed -n '2,8p' "$0" | sed 's/^# \{0,1\}//'; exit "${1:-1}"; }
need_port() {
  [[ -n "${2:-}" ]] && return
  echo "usage: ./idf.sh $1 PORT   ports: $(ls /dev/cu.usbmodem* 2>/dev/null | tr '\n' ' ')" >&2
  exit 1
}
[[ $# -gt 0 ]] || usage

case "$1" in
  flash)
    need_port "$@"
    port=$2
    [[ -f build/flash_args ]] || { echo "nothing built yet: run ./idf.sh build" >&2; exit 1; }
    cd build
    exec python3 -m esptool --chip esp32s3 --port "$port" --baud 460800 write-flash @flash_args
    ;;
  monitor)
    need_port "$@"
    port=$2
    exec python3 -m serial.tools.miniterm --raw --dtr 0 --rts 0 "$port" 115200
    ;;
  -h|--help|help)
    usage 0
    ;;
  *)
    docker info >/dev/null 2>&1 || { echo "Docker isn't running: start Docker Desktop" >&2; exit 1; }
    tty_flag=""
    [[ -t 0 && -t 1 ]] || tty_flag="-T"   # no terminal (CI, scripts): don't ask for a TTY
    exec docker compose run --rm $tty_flag camera idf.py "$@"
    ;;
esac
