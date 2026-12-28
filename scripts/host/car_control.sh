#!/usr/bin/env bash
set -euo pipefail

show_usage() {
    cat <<'EOF'
用法（在电脑终端的项目目录运行）：
  bash tools/car_control.sh <小车IP|auto> live [1|4]   运行射击版（~/field2_live）
  bash tools/car_control.sh <小车IP|auto> 50pt [1|4]   运行无射击 50 分保底版（~/field2_50pt）
  bash tools/car_control.sh <小车IP|auto> stop         跑完回起点后收车清理
  bash tools/car_control.sh <小车IP|auto> log          查看实时运行日志
  bash tools/car_control.sh <小车IP|auto> check        校验车端两套独立目录完整性

兼容旧用法：
  bash tools/car_control.sh <小车IP|auto> run [1|4]    等同于 live [1|4]
EOF
}

if [[ $# -lt 2 || $# -gt 3 ]]; then
    show_usage
    exit 2
fi

script_dir="$(cd -- "$(dirname -- "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
car_ip="$1"
action="$2"
argument="${3:-}"

if [[ "$car_ip" == "auto" ]]; then
    car_ip="$(bash "${script_dir}/find_car_ip.sh")"
    echo "已自动锁定小车 IP：$car_ip" >&2
fi

if [[ ! "$car_ip" =~ ^[0-9]+(\.[0-9]+){3}$ ]]; then
    echo "小车 IP 格式不正确：$car_ip" >&2
    exit 2
fi

ssh_options=(
    -o ConnectTimeout=8
    -o ServerAliveInterval=5
    -o ServerAliveCountMax=2
    -o StrictHostKeyChecking=accept-new
)
remote_host="ubuntu@${car_ip}"

case "$action" in
    live|run)
        if [[ -z "$argument" ]]; then
            argument=4
        fi
        case "$argument" in
            1|4) ;;
            *) echo 'live 只支持 1 或 4 个点' >&2; exit 2 ;;
        esac
        exec ssh -t "${ssh_options[@]}" "$remote_host" "bash ~/field2_live/run.sh $argument"
        ;;
    50pt)
        if [[ -z "$argument" ]]; then
            argument=4
        fi
        case "$argument" in
            1|4) ;;
            *) echo '50pt 只支持 1 或 4 个点' >&2; exit 2 ;;
        esac
        exec ssh -t "${ssh_options[@]}" "$remote_host" "bash ~/field2_50pt/run.sh $argument"
        ;;
    log)
        [[ -z "$argument" ]] || { echo 'log 不需要额外参数' >&2; exit 2; }
        exec ssh "${ssh_options[@]}" "$remote_host" 'exec tail -n 30 -F "$HOME/icar_logs/match_team.log"'
        ;;
    stop)
        [[ -z "$argument" ]] || { echo 'stop 不需要额外参数' >&2; exit 2; }
        exec ssh "${ssh_options[@]}" "$remote_host" 'if [[ -f ~/field2_live/run.sh ]]; then bash ~/field2_live/run.sh stop; else bash ~/field2_run/run.sh stop; fi'
        ;;
    check)
        [[ -z "$argument" ]] || { echo 'check 不需要额外参数' >&2; exit 2; }
        exec ssh "${ssh_options[@]}" "$remote_host" '
set -e
check_dir() {
    local dir="$1" label="$2" expected="$3"
    [[ -d "$dir" ]] || { echo "[FAIL] missing $dir"; exit 1; }
    (
        cd "$dir"
        manifest=$(sha256sum SHA256SUMS | cut -d " " -f1)
        [[ "$manifest" == "$expected" ]] || { echo "[FAIL] $label manifest mismatch: $manifest"; exit 1; }
        sha256sum --quiet -c SHA256SUMS
        [[ -f ws/.built && -f ws/install/setup.bash ]] || { echo "[FAIL] $label not built"; exit 1; }
        echo "[OK] $label ($dir) verified"
    )
}
check_dir "$HOME/field2_live" "shooting version" "a45814a850e419a1436eea30cf6f991c1fa1a1f554c3bdce87c6a13c386523dc"
check_dir "$HOME/field2_50pt" "50-point backup version" "f8a4ec4905c4b788163ed54ffb81169e9bb4dba9cae77e1b4b70029c91c29cc2"
if [[ -d "$HOME/field2_run" ]]; then
    (cd "$HOME/field2_run" && sha256sum --quiet -c SHA256SUMS && echo "[OK] legacy ~/field2_run intact")
fi
echo "dual_deployment_verified"
'
        ;;
    *)
        echo "不支持的操作：$action" >&2
        show_usage
        exit 2
        ;;
esac
