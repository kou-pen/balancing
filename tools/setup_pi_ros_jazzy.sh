#!/usr/bin/env bash
# Ubuntu 24.04 (noble), amd64/arm64 専用。実機を起動しない環境構築。
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_SETUP=/opt/ros/jazzy/setup.bash
BUILD_ROOT="$ROOT/build/pi-ros"
# 公式 ros-apt-source release asset。更新時はバージョンとSHA256を同時に確認する。
SOURCE_VERSION=1.3.0
SOURCE_SHA256=f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296
SOURCE_FILE="ros2-apt-source_${SOURCE_VERSION}.noble_all.deb"
SOURCE_URL="https://github.com/ros-infrastructure/ros-apt-source/releases/download/${SOURCE_VERSION}/${SOURCE_FILE}"

SYSTEM_PACKAGES=(
  ca-certificates curl software-properties-common
  build-essential cmake git doxygen iproute2 can-utils
  python3-venv python3-pytest python3-flask
)
ROS_PACKAGES=(
  python3-colcon-common-extensions python3-rosdep
  ros-jazzy-ros-base ros-jazzy-ament-cmake
  ros-jazzy-rclcpp ros-jazzy-rclpy ros-jazzy-launch-ros
  ros-jazzy-rosidl-default-generators ros-jazzy-rosidl-default-runtime
  ros-jazzy-builtin-interfaces ros-jazzy-geometry-msgs
  ros-jazzy-rmw-zenoh-cpp ros-jazzy-ros2-socketcan
  ros-jazzy-ros2-socketcan-msgs ros-jazzy-can-msgs
  ros-jazzy-twist-mux ros-jazzy-rosbag2
  ros-jazzy-rosbag2-py ros-jazzy-rosbag2-storage-mcap
)

usage() {
  cat <<'EOF'
Usage: bash tools/setup_pi_ros_jazzy.sh [--plan | --check | --build | --help]
  (no option)  Install dependencies and check the resulting environment.
  --build      Install, check, and colcon-build the repository's Pi packages.
  --plan       Print the installation plan; do not change the machine.
  --check      Check installed dependencies only; no sudo or network.
  --help       Show this help.

Run as a normal user on Ubuntu 24.04 (amd64 or arm64).
The install modes use sudo for APT and rosdep init only.
No CAN device configuration, ROS launch, robot operation or shell startup edits.
EOF
}
die() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

mode=install
if (( $# > 1 )); then usage >&2; exit 2; fi
case "${1:-}" in
  '') ;;
  --plan) mode=plan ;;
  --check) mode=check ;;
  --build) mode=build ;;
  --help|-h) usage; exit 0 ;;
  *) usage >&2; exit 2 ;;
esac

# OS/architectureを先に確認。誤ったディストリビューションへAPTを追加しない。
[[ -r /etc/os-release ]] || die "Cannot read /etc/os-release"
# shellcheck disable=SC1091
source /etc/os-release
[[ "${ID:-}" == ubuntu && "${VERSION_CODENAME:-}" == noble && "${VERSION_ID:-}" == 24.04 ]] ||
  die "Ubuntu 24.04 (noble) required"
arch="$(dpkg --print-architecture)"
case "$arch" in amd64|arm64) ;; *) die "Unsupported architecture: $arch" ;; esac

installed() {
  [[ "$(dpkg-query -W -f='${Status}' "$1" 2>/dev/null || true)" == 'install ok installed' ]]
}

# ROS setupスクリプトは未定義の環境変数を参照する場合がある。
# nounsetを一時解除し、sourceの終了コードは失わない。
source_setup() {
  local rc=0
  set +u
  # shellcheck disable=SC1090
  source "$1" || rc=$?
  set -u
  return "$rc"
}

check_environment() {
  local missing=0 pkg
  for pkg in "${SYSTEM_PACKAGES[@]}" "${ROS_PACKAGES[@]}" ros2-apt-source; do
    if ! installed "$pkg"; then
      printf 'MISSING: %s\n' "$pkg" >&2
      missing=1
    fi
  done
  (( missing == 0 )) || return 1
  [[ -r "$ROS_SETUP" ]] || die "Missing $ROS_SETUP"
  source_setup "$ROS_SETUP"
  export RMW_IMPLEMENTATION=rmw_zenoh_cpp
  command -v ros2 >/dev/null
  command -v colcon >/dev/null
  command -v rosdep >/dev/null
  command -v candump >/dev/null
  for pkg in rmw_zenoh_cpp ros2_socketcan ros2_socketcan_msgs can_msgs twist_mux rosbag2_transport rosbag2_py rosbag2_storage_mcap; do
    ros2 pkg prefix "$pkg"
  done
  # importのみ。ROSノードを作成せず、CANポートやネットワークを開かない。
  /usr/bin/python3 -c 'import rclpy, rosbag2_py, flask; from geometry_msgs.msg import Twist; from can_msgs.msg import Frame'
  printf 'PASS: installed packages and ROS/Python imports (no live communication test)\n'
}

if [[ "$mode" == plan ]]; then
  printf 'Target: Ubuntu 24.04 / %s / ROS 2 Jazzy\n' "$arch"
  printf 'APT source: %s\nSHA256: %s\n' "$SOURCE_URL" "$SOURCE_SHA256"
  printf 'System packages:\n'; printf '  %s\n' "${SYSTEM_PACKAGES[@]}"
  printf 'ROS packages:\n'; printf '  %s\n' "${ROS_PACKAGES[@]}"
  printf 'Build output (--build): %s\n' "$BUILD_ROOT"
  printf 'Install enables Ubuntu universe, adds the official signed ROS APT source if absent, installs packages, initializes/updates rosdep, and checks imports.\n'
  printf 'No system-wide upgrade, CAN configuration, ROS launch, or .bashrc edits.\n'
  exit 0
fi

if [[ "$mode" == check ]]; then
  check_environment
  exit 0
fi

# rootで全処理を実行すると、colcon/rosdepキャッシュまでroot所有になる。
(( EUID != 0 )) || die "Run as a normal user, not sudo bash; the script invokes sudo where needed"
[[ -z "${ROS_DISTRO:-}" || "$ROS_DISTRO" == jazzy ]] ||
  die "Use a fresh shell without another ROS distribution sourced"
sudo -v
sudo apt-get update -o APT::Update::Error-Mode=any
sudo apt-get install -y --no-remove software-properties-common
sudo add-apt-repository -y --no-update universe
sudo apt-get update -o APT::Update::Error-Mode=any
sudo apt-get install -y --no-remove "${SYSTEM_PACKAGES[@]}"

if ! installed ros2-apt-source; then
  # 外部配布のAPT設定パッケージは固定版を取得し、ハッシュ・パッケージ名を検査する。
  tmp="$(mktemp -d)"
  trap 'rm -rf -- "$tmp"' EXIT
  curl --fail --show-error --silent --location --retry 3 --connect-timeout 15 \
    --proto '=https' --proto-redir '=https' "$SOURCE_URL" -o "$tmp/$SOURCE_FILE"
  printf '%s  %s\n' "$SOURCE_SHA256" "$tmp/$SOURCE_FILE" | sha256sum -c -
  [[ "$(dpkg-deb -f "$tmp/$SOURCE_FILE" Package)" == ros2-apt-source ]] ||
    die "Unexpected APT source package"
  # aptのサンドボックスユーザーが読めるよう、一時ディレクトリの通過を許可する。
  chmod 755 "$tmp"
  chmod 644 "$tmp/$SOURCE_FILE"
  sudo apt-get install -y --no-remove "$tmp/$SOURCE_FILE"
else
  printf 'ROS APT source already installed; retaining existing version.\n'
fi
# aptの署名検証は既定のまま。更新失敗を無視せず停止する。
sudo apt-get update -o APT::Update::Error-Mode=any
sudo apt-get install -y --no-remove "${ROS_PACKAGES[@]}"

if [[ ! -e /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update --rosdistro jazzy
check_environment

if [[ "$mode" == build ]]; then
  # システムROSをunderlayに使い、成果物を既存のgitignore対象build/内に隔離。
  # ノード起動、vcan作成やcan0設定は実施しない。
  colcon --log-base "$BUILD_ROOT/log" build \
    --base-paths "$ROOT/raspberry_pi/src" \
    --build-base "$BUILD_ROOT/build" --install-base "$BUILD_ROOT/install" \
    --symlink-install
  source_setup "$BUILD_ROOT/install/setup.bash"
  /usr/bin/python3 -c 'from balancing_interfaces.msg import PowerStatus, RobotStatus, OperationResult; from balancing_interfaces.srv import Operate'
  ros2 interface show balancing_interfaces/srv/Operate
  printf 'PASS: Pi packages built and generated Python interface imported\n'
fi

printf '\nUse in a new shell:\n  source /opt/ros/jazzy/setup.bash\n  export RMW_IMPLEMENTATION=rmw_zenoh_cpp\n'
if [[ "$mode" == build ]]; then
  printf '  source %q\n' "$BUILD_ROOT/install/setup.bash"
fi
printf 'Installation complete. No robot or CAN interface was started.\n'
