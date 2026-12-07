#!/usr/bin/env bash
# 非特権で固定試験を要求し、結果・ログを返す。コマンドやCAN名は渡せない。
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
DIR="$ROOT/build/pi-vcan-runner"
[[ $# == 0 ]] || exit 2
[[ -f "$DIR/status" ]] ||
    { echo "Install the VM test runner once using tools/install_pi_vcan_runner.sh." >&2; exit 2; }
exec 9>"$DIR/request.lock"
flock -n 9 || { echo "A test request is already in progress." >&2; exit 2; }
[[ ! -e "$DIR/request" ]] || { echo "A test request is already queued." >&2; exit 2; }
case "$(cat "$DIR/status")" in
    queued|running) echo "A test is pending. Check status and latest.log." >&2; exit 2 ;;
    idle|pass|fail) ;;
    *) echo "Unknown test status." >&2; exit 2 ;;
esac
tmp="$(mktemp "$DIR/status.XXXXXX")"
printf 'queued\n' > "$tmp"
mv -fT -- "$tmp" "$DIR/status"
# 空ファイルの存在だけを検出する。内容を読むサービスは存在しない。
: > "$DIR/request"
deadline=$((SECONDS + 180))
while (( SECONDS < deadline )); do
    case "$(cat "$DIR/status")" in
        pass) cat "$DIR/latest.log"; exit 0 ;;
        fail) cat "$DIR/latest.log" >&2; exit 1 ;;
    esac
    sleep 0.2
done
echo "Test result not confirmed. Check balancing-vcan-test.service and $DIR/latest.log." >&2
exit 1
