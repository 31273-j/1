#!/usr/bin/env bash
# 在板端缓存中重试；已完成的对象批次保留到下一次运行。
set -eu
for delay in 0 3 9 20; do
    if ((delay)); then
        echo "Git 下载失败，等待 ${delay} 秒后重试。" >&2
        sleep "$delay"
    fi
    if git -c protocol.version=2 -c gc.auto=0 -c http.version=HTTP/1.1 \
        -c http.lowSpeedLimit=128 -c http.lowSpeedTime=120 "$@"; then
        exit 0
    else
        status=$?
    fi
done
exit "$status"
