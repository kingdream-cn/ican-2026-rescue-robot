#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"

if car_ip="$(bash "${script_dir}/find_car_ip.sh")"; then
    echo "已自动找到小车：$car_ip（紧急停车命令：bash ~/ros2_ws/src/ican_bringup/scripts/kill_hard.sh）"
else
    previous_ip="10.54.101.129"
    read -r -p "自动查找失败，请手动输入小车当前 IP [${previous_ip}]：" car_ip
    car_ip="${car_ip:-$previous_ip}"
fi

exec ssh -o ConnectTimeout=8 -o ServerAliveInterval=5 -o ServerAliveCountMax=2 -o StrictHostKeyChecking=accept-new "ubuntu@${car_ip}"
