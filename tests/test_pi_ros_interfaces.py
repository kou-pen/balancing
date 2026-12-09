#!/usr/bin/env python3
"""ROS未導入のホストでも、Piのインターフェース契約の逸脱を検出する。"""

import re
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "raspberry_pi/src/balancing_interfaces"
CODEC = ROOT / "firmware/f446/balancing_f446/App/Inc/balancing/communication/can"


def sections(relative):
    """コメントを除き、要求/応答を順序付きで分離する。構文解析はrosidlの責務。"""
    text = (PACKAGE / relative).read_text(encoding="utf-8")
    parts = [[]]
    for line in text.splitlines():
        line = line.split("#", 1)[0].strip()
        if line == "---":
            parts.append([])
        elif line:
            parts[-1].append(" ".join(line.split()))
    return parts


def fields(lines):
    return [line for line in lines if not re.search(r"\s\w+=",line)]


def constants(lines):
    return {name: int(value) for name, value in
            re.findall(r"^uint8 ([A-Z][A-Z_0-9]*)=(\d+)$", "\n".join(lines), re.M)}


def cpp_enum(file, name):
    """既存Codecの明示列挙値を読んでROS定数の転記ミスを検出する。"""
    text = (CODEC / file).read_text(encoding="utf-8")
    body = re.search(r"enum class " + name + r"\s*:[^{]+\{([^}]+)\}", text, re.S)
    if body is None:
        raise AssertionError(f"missing C++ enum {name}")
    return {k: int(v) for k, v in re.findall(r"(\w+)\s*=\s*(\d+)", body.group(1))}


class TestInterfaces(unittest.TestCase):
    def test_package_and_generation(self):
        # 生成リストに漏れた型はC++/Pythonからimportできない。ソース一覧と厳密照合。
        xml = ET.parse(PACKAGE / "package.xml").getroot()
        self.assertEqual(xml.findtext("name"), "balancing_interfaces")
        self.assertEqual(xml.findtext("buildtool_depend"), "ament_cmake")
        self.assertIn("rosidl_default_generators", [e.text for e in xml.findall("build_depend")])
        self.assertIn("rosidl_default_runtime", [e.text for e in xml.findall("exec_depend")])
        self.assertIn("builtin_interfaces", [e.text for e in xml.findall("depend")])
        self.assertEqual(xml.findtext("member_of_group"), "rosidl_interface_packages")
        cmake = (PACKAGE / "CMakeLists.txt").read_text(encoding="utf-8")
        actual = sorted(str(p.relative_to(PACKAGE)) for pattern in ("msg/*.msg", "srv/*.srv")
                        for p in PACKAGE.glob(pattern))
        self.assertEqual(sorted(re.findall(r'"((?:msg|srv)/[^"]+)"', cmake)), actual)
        self.assertEqual(len(actual), 11)
        self.assertIn("DEPENDENCIES builtin_interfaces", cmake)

    def test_status_contract(self):
        # 受理応答を状態報告として使えないよう、二つの状態型を独立させる。
        common = ["builtin_interfaces/Time stamp", "bool has_sample", "bool fresh",
                  "uint64 sample_age_us", "bool request_pending"]
        power, = sections("msg/PowerStatus.msg")
        robot, = sections("msg/RobotStatus.msg")
        self.assertEqual(fields(power), common +
                         ["uint8 state", "uint8 flags", "uint16 fault_bits", "uint16 sequence"])
        self.assertEqual(fields(robot), common +
                         ["uint8 state", "uint8 source", "uint16 flags", "uint16 fault_bits",
                          "uint16 validity"])
        self.assertEqual(constants(power),
                         {k.upper(): v for k, v in cpp_enum("PowerBoardCodec.hpp", "WirePowerState").items()})
        expect = {k.upper(): v for k, v in cpp_enum("RemoteControlCodec.hpp", "WireRobotState").items()}
        sources = cpp_enum("RemoteControlCodec.hpp", "WireInputSource")
        expect.update(USB_DUALSENSE=sources["UsbDualSense"], CAN_REMOTE=sources["CanRemote"])
        self.assertEqual(constants(robot), expect)

    def test_observation_contract(self):
        # 独立CAN報告を擬似的な同時刻の姿勢・Odometryにまとめない。
        observations = {
            "AttitudeAngle": ["pitch_rad", "roll_rad"],
            "AttitudeRate": ["pitch_rad_s", "roll_rad_s"],
            "YawRate": ["yaw_rad_s"],
            "ChassisState": ["position_m", "velocity_mps"],
            "WheelState": ["left_rad_s", "right_rad_s"],
            "LegState": ["length_m", "angle_rad"],
            "ControlTarget": ["velocity_mps", "yaw_rate_rad_s"],
        }
        for name, names in observations.items():
            with self.subTest(name=name):
                lines, = sections(f"msg/{name}.msg")
                self.assertEqual(lines, ["builtin_interfaces/Time stamp", "uint64 sample_age_us"] +
                                 ["float32 " + n for n in names])

    def test_operation_contract(self):
        # 操作番号はROS専用。ユーザー側からワイヤ要求番号や生CANを注入しない。
        request, response = sections("srv/Operate.srv")
        self.assertEqual(fields(request), ["uint8 operation", "uint8 source", "string<=32 correlation_id"])
        self.assertEqual(constants(request), dict(POWER_ON=1, POWER_OFF=2, ARM=3, DISARM=4,
                                                  CLEAR_FAULT=5, SELECT_SOURCE=6, EMERGENCY_STOP=7,
                                                  USB_DUALSENSE=0, CAN_REMOTE=1))
        self.assertEqual(fields(response), ["uint8 submission", "uint16 request_id", "string detail"])
        self.assertEqual(constants(response), dict(REJECTED=0, SUBMITTED=1, SUBMITTED_UNTRACKED=2))
        result, = sections("msg/OperationResult.msg")
        self.assertEqual(fields(result), ["builtin_interfaces/Time stamp", "uint8 operation",
                                          "uint16 request_id", "string<=32 correlation_id", "uint8 completion", "uint8 wire_result"])
        expect = {re.sub(r"(?<!^)(?=[A-Z])", "_", k).upper(): v
                  for k, v in cpp_enum("ProtocolPayload.hpp", "ResultCode").items()}
        expect.update(MATCHED=1, TIMEOUT=2, CANCELLED=3, TRANSPORT_ERROR=4)
        self.assertEqual(constants(result), expect)


if __name__ == "__main__":
    unittest.main(verbosity=2)
