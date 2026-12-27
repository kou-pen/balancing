#!/usr/bin/env bash
# VM通常端末で一度だけ移行。既存のMCP許可リストは変更しない。
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
[[ "$(id -un)" == dev-admin && "$ROOT" == /home/dev-admin/chatgpt-workspace/balancing-vcan-runner && $# == 0 ]] ||
    { echo "Run as dev-admin from the dedicated balancing-vcan-runner checkout." >&2; exit 2; }
dirty="$(git -C "$ROOT" status --porcelain --untracked-files=normal)"
[[ -z "$dirty" && "$(git -C "$ROOT" rev-parse --abbrev-ref HEAD)" == HEAD ]] ||
    { echo "Dedicated checkout must be clean." >&2; exit 2; }
DIR="$ROOT/build/pi-vcan-runner"
OLD=/home/dev-admin/chatgpt-workspace/balancing-bench-operation/build/pi-vcan-runner
umask 077
mkdir -p "$DIR"
# 移行中の要求を防ぎ、旧サービスの実行中には上書きしない。
exec 9>"$DIR/request.lock"
flock -n 9 || exit 2
if [[ -d "$OLD" ]]; then
    exec 8>"$OLD/request.lock"
    flock -n 8 || { echo "Legacy runner is busy." >&2; exit 2; }
fi
for state_dir in "$OLD" "$DIR"; do
    if [[ -e "$state_dir/request" ]] ||
       [[ -f "$state_dir/status" && "$(cat "$state_dir/status")" =~ ^(queued|running)$ ]]; then
        echo "A test is pending; migration refused." >&2
        exit 2
    fi
done
state="$(systemctl show -p ActiveState --value balancing-vcan-test.service)"
[[ "$state" == inactive || "$state" == failed ]] || { echo "Runner service is busy: $state" >&2; exit 2; }
if systemctl is-active --quiet balancing-vcan-test.path; then
    sudo systemctl stop balancing-vcan-test.path
fi
[[ -e "$DIR/status" ]] || printf 'idle\n' > "$DIR/status"
# 固定のroot所有スクリプトをrunuser後に実行する。対象HEADを変えても制御部は変わらない。
sudo install -d -o root -g root -m 0755 /usr/local/libexec/balancing-vcan-runner
sudo install -o root -g root -m 0644 "$ROOT/tools/pi_vcan_runner/job.sh" /usr/local/libexec/balancing-vcan-runner/job.sh
sudo install -o root -g root -m 0644 "$ROOT/tools/request_pi_vcan_test.sh" /usr/local/libexec/balancing-vcan-runner/request.sh
sudo install -o root -g root -m 0755 "$ROOT/tools/pi_vcan_runner/command.sh" /usr/local/bin/balancing-vcan-test
sudo install -o root -g root -m 0644 "$ROOT/tools/pi_vcan_runner/balancing-vcan-test.service" /etc/systemd/system/balancing-vcan-test.service
sudo install -o root -g root -m 0644 "$ROOT/tools/pi_vcan_runner/balancing-vcan-test.path" /etc/systemd/system/balancing-vcan-test.path
sudo systemctl daemon-reload
sudo systemctl enable --now balancing-vcan-test.path
systemctl is-active balancing-vcan-test.path
echo "Installed. Stage a clean commit and run: balancing-vcan-test"
