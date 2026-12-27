#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
points="${1:-4}"

if car_ip="$(bash "${script_dir}/find_car_ip.sh")"; then
    echo "【无射击 50 分保底版】已自动找到小车：$car_ip"
else
    previous_ip="10.54.101.129"
    read -r -p "【无射击 50 分保底版】自动查找失败，请手动输入小车当前 IP [${previous_ip}]：" car_ip
    car_ip="${car_ip:-$previous_ip}"
fi

exec bash "${script_dir}/car_control.sh" "$car_ip" 50pt "$points"
