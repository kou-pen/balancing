#!/usr/bin/env bash
# rootでは実行しない。インストール済み制御スクリプトと試験対象を分離する。
set -eo pipefail
(( EUID != 0 )) || { echo "Refusing root test job" >&2; exit 2; }
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
if [[ "${1:-}" == --installed ]]; then
    ROOT=/home/dev-admin/chatgpt-workspace/balancing-vcan-runner
    shift
fi
DIR="$ROOT/build/pi-vcan-runner"
cd "$ROOT"
umask 077

status() {
    local tmp
    tmp="$(mktemp "$DIR/status.XXXXXX")"
    printf '%s\n' "$1" > "$tmp"
    mv -fT -- "$tmp" "$DIR/status"
}

verify_target() {
    # 要求時と同じコミット・未変更の追跡ファイルでのみ実行する。
    # SHA単位のoverlayを使い、別コミットの生成物を混用しない。
    local head dirty
    head="$(git rev-parse HEAD)" || return 1
    dirty="$(git status --porcelain --untracked-files=normal)" || return 1
    [[ -f "$DIR/target.sha" && -n "$head" &&
        "$head" == "$(cat "$DIR/target.sha")" && -z "$dirty" ]]
}

case "${1:-}" in
    begin)
        [[ $# == 1 ]] || exit 2
        [[ -f "$DIR/request" && "$(cat "$DIR/status")" == queued ]] || exit 2
        : > "$DIR/latest.log"
        rm -f -- "$DIR/request"
        status running
        verify_target || { echo "Target changed before start" >> "$DIR/latest.log"; exit 2; }
        ;;
    run)
        [[ $# == 1 ]] || exit 2
        exec >> "$DIR/latest.log" 2>&1
        verify_target || { echo "Target changed before build"; exit 2; }
        SHA="$(cat "$DIR/target.sha")"
        echo "VCAN target commit $SHA"
        # ビルド前にも隔離を確認。通常の名前空間でrunを直接起動しても進めない。
        /usr/bin/python3 -c 'import sys; sys.path.insert(0, "tests"); from test_pi_vcan_integration import preflight; preflight()'
        # buildも試験も隔離netns内で通常ユーザーとして実行。依存の導入はしない。
        source /opt/ros/jazzy/setup.bash
        ROS_BUILD="$DIR/ros/$SHA"
        colcon --log-base "$ROS_BUILD/log" build --base-paths raspberry_pi/src \
            --build-base "$ROS_BUILD/build" --install-base "$ROS_BUILD/install" --executor sequential
        source "$ROS_BUILD/install/setup.bash"
        verify_target || { echo "Target changed during build"; exit 2; }
        # Pythonのpreflightが隔離netnsとvcan種別を再検査する。
        /usr/bin/python3 tests/test_pi_vcan_integration.py
        verify_target || { echo "Target changed during test"; exit 2; }
        ;;
    finish)
        [[ $# == 3 ]] || exit 2
        rm -f -- "$DIR/request"
        if [[ "$2" == success && "$3" == 0 ]] &&
           verify_target &&
           grep -Fxq 'VCAN integration PASS' "$DIR/latest.log"; then
            status pass
        else
            printf '\nservice result=%s exit=%s\n' "$2" "$3" >> "$DIR/latest.log"
            status fail
        fi
        ;;
    *) exit 2 ;;
esac
