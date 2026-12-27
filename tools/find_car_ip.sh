#!/usr/bin/env bash
set -euo pipefail

CAR_MAC="${ICAN_CAR_MAC:-dc:a6:32:ea:04:df}"
DEFAULT_IP="10.54.101.129"
CACHE_FILE="${HOME}/.cache/ican_last_car_ip"

mac_lower="$(printf '%s' "$CAR_MAC" | tr '[:upper:]' '[:lower:]')"

port22_open() {
    local ip="$1"
    timeout 1 bash -c "exec 3<>/dev/tcp/${ip}/22" >/dev/null 2>&1
}

neigh_ip_by_mac() {
    ip -4 neigh show 2>/dev/null | awk -v mac="$mac_lower" '
        tolower($0) ~ mac && $NF != "FAILED" && $NF != "INCOMPLETE" { print $1; exit }
    '
}

confirm_ip() {
    local ip="$1"
    [[ "$ip" =~ ^[0-9]+(\.[0-9]+){3}$ ]] || return 1
    ping -c 1 -W 1 "$ip" >/dev/null 2>&1 || true
    local seen_mac
    seen_mac="$(ip -4 neigh show "$ip" 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="lladdr"){print tolower($(i+1)); exit}}')"
    if [[ "$seen_mac" == "$mac_lower" ]] && port22_open "$ip"; then
        mkdir -p "$(dirname "$CACHE_FILE")"
        printf '%s\n' "$ip" > "$CACHE_FILE"
        printf '%s\n' "$ip"
        return 0
    fi
    return 1
}

# 1. Fast path: already in local ARP table
if ip_hit="$(neigh_ip_by_mac)" && [[ -n "$ip_hit" ]]; then
    if confirm_ip "$ip_hit"; then
        exit 0
    fi
fi

# 2. Try cached IP and default IP
candidates=()
if [[ -f "$CACHE_FILE" ]]; then
    cached="$(tr -d '[:space:]' < "$CACHE_FILE" 2>/dev/null || true)"
    [[ -n "$cached" ]] && candidates+=("$cached")
fi
candidates+=("$DEFAULT_IP")

for cand in "${candidates[@]}"; do
    if confirm_ip "$cand"; then
        exit 0
    fi
done

# 3. Scan active local /24 Wi-Fi/LAN subnets (~1.2s)
echo "上次 IP 未命中，正在按 MAC (${mac_lower}) 扫描当前热点网段..." >&2
prefixes="$(ip -4 -o addr show scope global 2>/dev/null | awk '
    $2 !~ /^(lo|docker|br-|virbr|veth|tailscale|tun)/ {
        split($4, a, "/")
        split(a[1], b, ".")
        print b[1]"."b[2]"."b[3]
    }
' | sort -u)"

for prefix in $prefixes; do
    for host in $(seq 1 254); do
        ping -c 1 -W 1 "${prefix}.${host}" >/dev/null 2>&1 &
    done
done
wait

if ip_hit="$(neigh_ip_by_mac)" && [[ -n "$ip_hit" ]]; then
    if confirm_ip "$ip_hit"; then
        exit 0
    fi
fi

echo "未在当前热点自动搜到小车 (MAC: ${mac_lower})，请确认小车和电脑已连同一热点。" >&2
exit 1
