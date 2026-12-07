cmake_minimum_required(VERSION 3.16)
project(balancing_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

# CANワイヤのバイト表現ではなく、ROSノード間の型を生成する。
# 物理量の単位・状態コードは既存CAN仕様から変えない。
rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/PowerStatus.msg"
    "msg/RobotStatus.msg"
    "msg/AttitudeAngle.msg"
    "msg/AttitudeRate.msg"
    "msg/YawRate.msg"
    "msg/ChassisState.msg"
    "msg/WheelState.msg"
    "msg/LegState.msg"
    "msg/ControlTarget.msg"
    "srv/Operate.srv"
    "msg/OperationResult.msg"
    DEPENDENCIES builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
