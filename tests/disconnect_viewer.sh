#!/bin/sh
# 模拟已就绪并接收到状态的窗口进程意外退出，不发送正常关窗通知。
set -eu
printf R >&0
dd bs=1 count=1 of=/dev/null 2>/dev/null
exit 1
