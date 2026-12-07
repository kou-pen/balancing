#!/usr/bin/env bash
# systemdからrunuserした後だけ実行。sudoも物理CAN設定も扱わない。
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
DIR="$ROOT/build/pi-vcan-runner"
(( EUID != 0 )) || { echo "Refusing root test job" >&2; exit 2; }
cd "$ROOT"
umask 077

status() {
    local tmp
    tmp="$(mktemp "$DIR/status.XXXXXX")"
    printf '%s\n' "$1" > "$tmp"
    mv -fT -- "$tmp" "$DIR/status"
}

case "${1:-}" in
    begin)
        [[ $# == 1 ]] || exit 2
        [[ -f "$DIR/request" && "$(cat "$DIR/status")" == queued ]] || exit 2
        : > "$DIR/latest.log"
        rm -f -- "$DIR/request"
        status running
        ;;
    run)
        [[ $# == 1 ]] || exit 2
        exec >> "$DIR/latest.log" 2>&1
        source /opt/ros/jazzy/setup.bash
        source build/pi-ros/install/setup.bash
        # Pythonのpreflightが隔離netnsとvcan種別を再検査する。
        exec /usr/bin/python3 tests/test_pi_vcan_integration.py
        ;;
    finish)
        [[ $# == 3 ]] || exit 2
        # beginの失敗時にも残った要求を取り除く。
        rm -f -- "$DIR/request"
        if [[ "$2" == success && "$3" == 0 ]] &&
           grep -Fxq 'VCAN integration PASS' "$DIR/latest.log"; then
            status pass
        else
            printf '\nservice result=%s exit=%s\n' "$2" "$3" >> "$DIR/latest.log"
            status fail
        fi
        ;;
    *) exit 2 ;;
esac
