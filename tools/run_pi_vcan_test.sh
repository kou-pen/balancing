#!/usr/bin/env bash
# 管理者操作は新しいネットワーク名前空間の準備だけ。実CANには触れない。
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
(( EUID != 0 )) || { echo "Run as a normal user; sudo is invoked for isolated vcan setup." >&2; exit 2; }
[[ $# == 0 ]] || { echo "No interface or other arguments accepted." >&2; exit 2; }
[[ -r /opt/ros/jazzy/setup.bash && -r "$ROOT/build/pi-ros/install/setup.bash" ]] ||
    { echo "Build the Pi ROS packages first." >&2; exit 2; }
sudo modprobe vcan
# unshare失敗時は子コマンドを実行しない。既存インターフェースを移動・変更しない。
# 名前空間は試験プロセス終了時に破棄。テスト本体は元のユーザーへ権限を落とす。
sudo unshare --net --fork --kill-child bash -eu -c '
    ip link set lo up multicast on
    ip link add dev vcanbaltest type vcan
    ip link set vcanbaltest up
    exec runuser -u "$1" -- bash -c '"'"'
        set -eo pipefail
        cd "$1"
        source /opt/ros/jazzy/setup.bash
        source build/pi-ros/install/setup.bash
        exec /usr/bin/python3 tests/test_pi_vcan_integration.py
    '"'"' bash "$2"
' bash "$(id -un)" "$ROOT"
