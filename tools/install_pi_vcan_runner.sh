#!/usr/bin/env bash
# VM通常端末で一度実行。固定のsystemdユニットだけを管理者権限で設置する。
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
[[ "$(id -un)" == dev-admin && "$ROOT" == /home/dev-admin/chatgpt-workspace/balancing-bench-operation ]] ||
    { echo "This installer is for the Balancing VM checkout, run as dev-admin." >&2; exit 2; }
[[ $# == 0 ]] || exit 2
DIR="$ROOT/build/pi-vcan-runner"
umask 077
mkdir -p "$DIR"
[[ -e "$DIR/status" ]] || printf 'idle\n' > "$DIR/status"
sudo install -o root -g root -m 0644 "$ROOT/tools/pi_vcan_runner/balancing-vcan-test.service" /etc/systemd/system/balancing-vcan-test.service
sudo install -o root -g root -m 0644 "$ROOT/tools/pi_vcan_runner/balancing-vcan-test.path" /etc/systemd/system/balancing-vcan-test.path
sudo systemctl daemon-reload
sudo systemctl enable --now balancing-vcan-test.path
systemctl is-active balancing-vcan-test.path
echo "Installed. Run: bash tools/request_pi_vcan_test.sh"
