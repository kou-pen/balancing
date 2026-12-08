cmake_minimum_required(VERSION 3.16)
project(balancing_can LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(can_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(balancing_interfaces REQUIRED)
# リポジトリ内の既存HAL非依存Codecを共用。ワイヤ実装を複製しない。
set(SHARED_APP "${CMAKE_CURRENT_SOURCE_DIR}/../../../firmware/f446/balancing_f446/App")
add_library(balancing_pi_can_peer STATIC
    src/CanPeer.cpp
    src/PeerState.cpp
    src/OperationGate.cpp
    src/MotionCandidate.cpp
    ${SHARED_APP}/Src/balancing/communication/can/PowerBoardCodec.cpp
    ${SHARED_APP}/Src/balancing/communication/can/RemoteControlCodec.cpp
    ${SHARED_APP}/Src/balancing/communication/can/DiagnosticsCodec.cpp
    ${SHARED_APP}/Src/balancing/communication/can/ProtocolId.cpp
    ${SHARED_APP}/Src/balancing/communication/can/ProtocolPayload.cpp)
target_include_directories(balancing_pi_can_peer PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include" "${SHARED_APP}/Inc")
target_compile_features(balancing_pi_can_peer PUBLIC cxx_std_17)
target_compile_options(balancing_pi_can_peer PRIVATE -Wall -Wextra -Wpedantic -Werror)
# 通常は受信のみ。明示した試験モードに限り操作候補を発行する。
add_executable(balancing_can_receive src/CanReceiveNode.cpp)
target_link_libraries(balancing_can_receive balancing_pi_can_peer)
ament_target_dependencies(balancing_can_receive rclcpp rcl_interfaces can_msgs geometry_msgs balancing_interfaces)
target_compile_options(balancing_can_receive PRIVATE -Wall -Wextra -Wpedantic -Werror)
install(TARGETS balancing_can_receive DESTINATION lib/${PROJECT_NAME})
ament_package()
