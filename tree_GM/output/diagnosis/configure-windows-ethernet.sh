#!/usr/bin/env bash
set -euo pipefail
export LC_ALL=C

nic=eth0
peer=192.168.77.2
address=192.168.77.1/30
profile=Jetson-Windows-direct
# 串行执行名称检查和新建，避免在两个终端同时运行时创建同名连接。
exec 9<"${BASH_SOURCE[0]}"
flock 9
nmcli -t -f STATE general status >/dev/null
if [[ $(cat "/sys/class/net/$nic/carrier") != 1 ]]; then
    echo "请插好 $nic 的网线后再运行。" >&2
    exit 1
fi

# 已有网络可能通过更大的网段访问这个地址，检查两端地址是否与其他网卡的明确路由重叠。
for endpoint in "${address%/*}" "$peer"; do
    conflict=$(ip -4 route show table main match "$endpoint/32" |
        awk -v nic="$nic" '$1 != "default" {for (i=1;i<NF;i++) if ($i=="dev" && $(i+1)!=nic) print}')
    if [[ -n $conflict ]]; then
        echo "地址 $endpoint 与已有路由冲突，请保留当前配置：$conflict" >&2
        exit 1
    fi
done

settings=(connection.autoconnect yes connection.autoconnect-priority 20
          ipv4.method manual ipv4.addresses "$address" ipv4.never-default yes ipv4.ignore-auto-dns yes
          ipv6.method link-local ipv6.never-default yes ipv6.ignore-auto-dns yes)
# NetworkManager 1.22 在新建时自动分配 UUID。用专用连接名识别重试，只更新绑定到 eth0 的配置。
count=$(nmcli -t -f NAME connection show | awk -v name="$profile" '$0 == name {n++} END {print n+0}')
case "$count" in
    0) sudo nmcli connection add type ethernet ifname "$nic" con-name "$profile" "${settings[@]}" ;;
    1)
        if [[ $(nmcli -g connection.interface-name connection show id "$profile") != "$nic" ]]; then
            echo "同名连接未绑定到 $nic，请核对已有配置。" >&2
            exit 1
        fi
        sudo nmcli connection modify id "$profile" "${settings[@]}" ipv4.gateway "" ipv4.dns "" ipv4.routes ""
        ;;
    *) echo "存在多个名为 $profile 的连接，请核对后再运行。" >&2; exit 1 ;;
esac
sudo nmcli --wait 20 connection up id "$profile" ifname "$nic"

echo 'Jetson 有线地址'
ip -brief -4 address show dev "$nic"
wired_route=$(ip -4 route get "$peer")
echo "到 Windows：$wired_route"
if [[ " $wired_route " != *" dev $nic "* || " $wired_route " != *" src ${address%/*} "* ]]; then
    echo '实际选出的网卡或源地址与直连配置不符。' >&2
    exit 1
fi
if [[ -n $(ip -4 route show default dev "$nic") || -n $(ip -6 route show default dev "$nic") ]]; then
    echo "$nic 仍有默认路由，请检查终端输出。" >&2
    exit 1
fi
# route get 只问内核会怎样选路，不向公网发包。
if internet_route=$(ip -4 route get 1.1.1.1); then
    echo "到公网：$internet_route"
    if [[ " $internet_route " != *" dev wlan0 "* ]]; then
        echo '当前公网选路与预期的 wlan0 不同，请核对上面显示的接口。'
    fi
else
    echo '当前没有可用的 IPv4 公网路由，请检查 Wi-Fi 连接。'
fi
if ping -n -I "$nic" -c 2 -W 1 "$peer"; then
    echo "已验证：Jetson 通过网线收到 Windows 地址 $peer 的回复。"
else
    echo "Jetson 有线配置已生效，尚未收到 $peer 的 ping 回复。"
    echo '请核对 Windows 有线地址和入站 ICMP 设置。当前邻居记录如下。'
    ip -4 neigh show to "$peer" dev "$nic"
fi
