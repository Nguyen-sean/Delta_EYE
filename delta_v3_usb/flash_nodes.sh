#!/bin/bash
# Nạp firmware USB cho mọi node đang cắm. Chạy trên Pi (không cần sudo):  ./flash_nodes.sh
cd "$(dirname "$(readlink -f "$0")")" || exit 1
MPR="$HOME/.mpremote-venv/bin/mpremote"
if [ ! -x "$MPR" ]; then
    python3 -m venv "$HOME/.mpremote-venv" && "$HOME/.mpremote-venv/bin/pip" install -q mpremote || exit 1
fi
shopt -s nullglob
if [ "$1" = imu ]; then              # ./flash_nodes.sh imu /dev/ttyACMx  (chỉ đúng cổng được chỉ định)
    p=$2
    [ -e "$p" ] || { echo "Dùng: ./flash_nodes.sh imu /dev/ttyACMx"; exit 1; }
    # "resume": không soft reset, cần thiết vì node IMU gửi dữ liệu liên tục
    mac=$("$MPR" connect "$p" resume exec "import machine; print(':'.join('%02X' % b for b in machine.unique_id()))" | tr -d '\r' | tail -1)
    [[ "$mac" =~ ^([0-9A-F]{2}:){5}[0-9A-F]{2}$ ]] || { echo "Không đọc được MAC (board đã có MicroPython chưa?)"; exit 1; }
    grep -qi "$mac" firmware/proto3.py firmware/proto4.py && { echo "MAC $mac là node động cơ hoặc master, KHÔNG nạp IMU"; exit 1; }
    dir="backup/${mac//:/}"
    if [ ! -d "$dir" ]; then
        mkdir -p "$dir.tmp"
        for f in $("$MPR" connect "$p" resume exec "import os; print(' '.join(f for f in os.listdir() if f.endswith(('.py','.json'))))" | tr -d '\r'); do
            "$MPR" connect "$p" resume cp ":$f" "$dir.tmp/$f" || { echo "Sao lưu lỗi, KHÔNG nạp"; exit 1; }
        done
        mv "$dir.tmp" "$dir"
    fi
    "$MPR" connect "$p" resume cp firmware/imu_node.py :main.py && "$MPR" connect "$p" resume resume reset && echo "OK: node IMU $mac"
    exit
fi
ports=(/dev/ttyACM*)
[ ${#ports[@]} -eq 0 ] && { echo "Không thấy board nào (/dev/ttyACM*)"; exit 1; }
failed=0

for p in "${ports[@]}"; do
    echo "=== $p"
    mac=$("$MPR" connect "$p" exec "import network; w=network.WLAN(network.STA_IF); w.active(True); print(':'.join('%02X' % b for b in w.config('mac')))" | tr -d '\r' | tail -1)
    # chỉ nạp board có MAC trong NODE_MACS (tránh ghi nhầm master hay board khác)
    ver=""
    for v in 3 4; do
        [ -n "$mac" ] && grep -qiE "'$mac': *[1-6]," firmware/proto$v.py && ver=$v
    done
    [ -n "$ver" ] || { echo "Bỏ qua: MAC '$mac' không phải node"; failed=1; continue; }
    echo "MAC $mac -> V$ver"
    dir="backup/${mac//:/}"
    if [ ! -d "$dir" ]; then          # chỉ sao lưu lần đầu, để không ghi đè bản gốc
        mkdir -p "$dir.tmp"
        ok=1
        for f in $("$MPR" connect "$p" exec "import os; print(' '.join(f for f in os.listdir() if f.endswith(('.py','.json'))))" | tr -d '\r'); do
            "$MPR" connect "$p" cp ":$f" "$dir.tmp/$f" || ok=0
        done
        [ $ok = 1 ] || { echo "Sao lưu lỗi, KHÔNG nạp board này"; failed=1; continue; }
        mv "$dir.tmp" "$dir"
        echo "Đã sao lưu vào $dir"
    fi
    if "$MPR" connect "$p" cp firmware/proto$ver.py :proto$ver.py \
        && "$MPR" connect "$p" cp firmware/node$ver.py :node$ver.py \
        && "$MPR" connect "$p" cp firmware/node_usb.py :main.py \
        && "$MPR" connect "$p" reset; then
        echo "OK: $mac"
    else
        echo "LỖI khi nạp $mac"; failed=1
    fi
done
exit $failed
