#!/usr/bin/env bash
# 固定checkoutのコミットを要求時に記録する。コマンドやCAN名は渡せない。
set -euo pipefail
(( EUID != 0 )) || { echo "Refusing root request" >&2; exit 2; }
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "${1:-}" == --installed ]]; then
    ROOT=/home/dev-admin/chatgpt-workspace/balancing-vcan-runner
    shift
fi
DIR="$ROOT/build/pi-vcan-runner"
[[ $# == 0 ]] || exit 2
[[ -f "$DIR/status" ]] ||
    { echo "Install the VM test runner once using tools/install_pi_vcan_runner.sh." >&2; exit 2; }
cd "$ROOT"
exec 9>"$DIR/request.lock"
flock -n 9 || { echo "A test request or target update is already in progress." >&2; exit 2; }
[[ ! -e "$DIR/request" ]] || { echo "A test request is already queued." >&2; exit 2; }
case "$(cat "$DIR/status")" in
    queued|running) echo "A test is pending. Check status and latest.log." >&2; exit 2 ;;
    idle|pass|fail) ;;
    *) echo "Unknown test status." >&2; exit 2 ;;
esac
dirty="$(git status --porcelain --untracked-files=normal)"
[[ -z "$dirty" ]] ||
    { echo "Test checkout must be clean; commit changes first." >&2; exit 2; }
sha="$(git rev-parse HEAD)"
tmp="$(mktemp "$DIR/target.XXXXXX")"
printf '%s\n' "$sha" > "$tmp"
mv -fT -- "$tmp" "$DIR/target.sha"
tmp="$(mktemp "$DIR/status.XXXXXX")"
printf 'queued\n' > "$tmp"
mv -fT -- "$tmp" "$DIR/status"
# 空ファイルを検出するだけ。root側に任意の引数を渡さない。
: > "$DIR/request"
deadline=$((SECONDS + 660))
while (( SECONDS < deadline )); do
    case "$(cat "$DIR/status")" in
        pass) [[ "$(cat "$DIR/target.sha")" == "$sha" ]] || exit 1
              cat "$DIR/latest.log"; exit 0 ;;
        fail) cat "$DIR/latest.log" >&2; exit 1 ;;
    esac
    sleep 0.2
done
echo "Test result not confirmed. Check balancing-vcan-test.service and $DIR/latest.log." >&2
exit 1
