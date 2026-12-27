"""Regression tests for STM32CubeIDE-generated C++ build metadata."""

from __future__ import annotations

import os
import re
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from tools.sync_cubeide_cpp import PROJECT, cxx_metadata
from tools.verify_f446_build import (SOURCES, verify_configuration, verify_mode_symbols,
                                     NORMAL_SYMBOLS, BENCH_SYMBOLS, FORBIDDEN_SYMBOLS, NORMAL_DRIVE_SYMBOLS)


class CubeIdeMetadataTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.project = (PROJECT / ".project").read_text(encoding="utf-8")
        cls.cproject = (PROJECT / ".cproject").read_text(encoding="utf-8")

    def test_main_startup_failure_guards_and_order(self) -> None:
        # 静的確認：CubeMXのUSER CODEに失敗分岐と起動順が残る。
        # 実機mainやHALの実行試験ではない。
        main = (PROJECT / "Core/Src/main.c").read_text(encoding="utf-8")
        startup = main.split("/* USER CODE BEGIN 2 */", 1)[1].split("/* USER CODE END 2 */", 1)[0]
        for call in ("!balancing_app_init()", "!balancing_f446_can_start(&hcan1, &hcan2)",
                     "!balancing_f446_bench_start(&hcan1, &hcan2)",
                     "!balancing_f446_imu_start(&hi2c1)",
                     "!balancing_f446_usb_start(&hhcd_USB_OTG_HS)",
                     "HAL_TIM_Base_Start_IT(&htim7) != HAL_OK",
                     "balancing_f446_watchdog_start() == BF446_WATCHDOG_FAILED"):
            self.assertIn("if (" + call + ")", startup)
            self.assertRegex(startup, re.escape("if (" + call + ")") + r"\s*\{\s*Error_Handler\(\);\s*\}")
        order = [startup.index(x) for x in ("balancing_app_init()", "balancing_f446_can_start(",
                  "balancing_f446_imu_start(", "balancing_f446_usb_start(",
                  "HAL_TIM_Base_Start_IT(", "balancing_f446_watchdog_start(")]
        self.assertEqual(order, sorted(order))
        self.assertIn("#ifdef BALANCING_BENCH_BUILD", startup)
        self.assertNotIn("startF446UsbHost", startup)

    def test_both_configurations_explicitly_select_gnupp17(self) -> None:
        self.assertEqual(
            self.cproject.count(
                "com.st.stm32cube.ide.mcu.gnu.managedbuild.tool.cpp.compiler."
                "option.languagestandard.value.gnupp17"
            ),
            3,
        )
        self.assertEqual(cxx_metadata(self.project, self.cproject)[1], self.cproject)

    def assert_app_includes(self, cproject: str) -> None:
        root = ET.fromstring(cproject)
        prefix = "com.st.stm32cube.ide.mcu.gnu.managedbuild.tool."
        for language in ("c", "cpp"):
            compiler = prefix + language + ".compiler"
            tools = root.findall(f'.//tool[@superClass="{compiler}"]')
            self.assertEqual(len(tools), 3)
            for tool in tools:
                with self.subTest(tool=tool.get("id")):
                    option = tool.find(f'./option[@superClass="{compiler}.option.includepaths"]')
                    self.assertIsNotNone(option)
                    if option is not None:
                        self.assertEqual(
                            [entry.get("value") for entry in option].count("../App/Inc"), 1
                        )

    def test_c_and_cpp_compilers_have_app_headers(self) -> None:
        self.assert_app_includes(self.cproject)
        self.assertEqual(cxx_metadata(self.project, self.cproject)[1], self.cproject)

    def test_missing_app_include_is_repaired(self) -> None:
        stale = self.cproject.replace('<listOptionValue builtIn="false" value="../App/Inc"/>', "")
        repaired = cxx_metadata(self.project, stale)[1]
        self.assert_app_includes(repaired)
        self.assertEqual(cxx_metadata(self.project, repaired)[1], repaired)

    def test_missing_cpp_include_option_is_repaired(self) -> None:
        # CubeIDE can preserve the existing C option while dropping just G++'s.
        option = (
            r'\s*<option\b(?=[^>]*superClass="[^"]+\.cpp\.compiler\.option\.includepaths")'
            r'[^>]*>.*?</option>'
        )
        stale, count = re.subn(option, "", self.cproject, flags=re.DOTALL)
        self.assertEqual(count, 3)
        repaired = cxx_metadata(self.project, stale)[1]
        self.assert_app_includes(repaired)
        self.assert_cpp_hal_options(repaired)
        self.assertEqual(cxx_metadata(self.project, repaired)[1], repaired)

    def assert_cpp_hal_options(self, cproject: str) -> None:
        root = ET.fromstring(cproject)
        compiler = "com.st.stm32cube.ide.mcu.gnu.managedbuild.tool.cpp.compiler"
        tools = root.findall(f'.//tool[@superClass="{compiler}"]')
        self.assertEqual(len(tools), 3)
        expected = {
            "includepaths": {
                "../Core/Inc",
                "../Drivers/STM32F4xx_HAL_Driver/Inc",
                "../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy",
                "../Drivers/CMSIS/Device/ST/STM32F4xx/Include",
                "../Drivers/CMSIS/Include",
            },
            "definedsymbols": {"USE_HAL_DRIVER", "STM32F446xx"},
        }
        for tool in tools:
            for option, values in expected.items():
                with self.subTest(tool=tool.get("id"), option=option):
                    entry = tool.find(f'./option[@superClass="{compiler}.option.{option}"]')
                    self.assertIsNotNone(entry)
                    if entry is not None:
                        self.assertLessEqual(values, {child.get("value") for child in entry})

    def test_regeneration_repairs_cpp_hal_flags(self) -> None:
        self.assert_cpp_hal_options(self.cproject)
        option = (
            r'\s*<option\b(?=[^>]*superClass="[^"]+\.cpp\.compiler\.option\.definedsymbols")'
            r'[^>]*>.*?</option>'
        )
        stale, count = re.subn(option, "", self.cproject, flags=re.DOTALL)
        self.assertEqual(count, 3)
        repaired = cxx_metadata(self.project, stale)[1]
        self.assert_cpp_hal_options(repaired)
        self.assertEqual(cxx_metadata(self.project, repaired)[1], repaired)

    def test_firmware_sources_live_inside_cubeide_project(self) -> None:
        root = PROJECT.parents[2]
        for old_path in (
            "firmware/core",
            "firmware/f446/include",
            "firmware/f446/src",
            "firmware/examples",
        ):
            with self.subTest(old_path=old_path):
                self.assertFalse(any(item.is_file() for item in (root / old_path).rglob("*")))

        for filename in SOURCES:
            with self.subTest(filename=filename):
                self.assertTrue((PROJECT / "App" / "Src" / filename).is_file())
        # All hand-written translation units belong under the agreed module root.
        self.assertFalse(list((PROJECT / "App" / "Src").glob("*.c")))
        self.assertFalse(list((PROJECT / "App" / "Src").glob("*.cpp")))

    def test_public_headers_mirror_source_modules(self) -> None:
        expected = (
            "balancing/bench/MotorBench.hpp",
            "balancing/communication/Rs06Codec.hpp",
            "balancing/communication/C620Codec.hpp",
            "balancing/communication/can/CanTxScheduler.hpp",
            "balancing/control/controller/BalanceControl.hpp",
        )
        inc = PROJECT / "App" / "Inc"
        self.assertTrue((inc / "balancing_app_bridge.h").is_file())
        for relative in expected:
            with self.subTest(header=relative):
                self.assertTrue((inc / relative).is_file())
                self.assertFalse((inc / Path(relative).name).exists())

    def test_both_cpp_linkers_explicitly_link_math_library(self) -> None:
        self.assertEqual(self.cproject.count('<listOptionValue builtIn="false" value="m"/>'), 3)
        self.assertEqual(cxx_metadata(self.project, self.cproject)[1], self.cproject)

    def test_regeneration_loss_of_math_library_is_repaired(self) -> None:
        stale = self.cproject.replace('<listOptionValue builtIn="false" value="m"/>', "")
        repaired = cxx_metadata(self.project, stale)[1]
        self.assertEqual(repaired.count('value="m"'), 3)
        self.assertEqual(cxx_metadata(self.project, repaired)[1], repaired)

    def test_regeneration_loss_is_repaired(self) -> None:
        option_pattern = (
            r"\s*<option\b(?=[^>]*superClass=\""
            r"com\.st\.stm32cube\.ide\.mcu\.gnu\.managedbuild\.tool\.cpp\."
            r"compiler\.option\.languagestandard\")[^>]*/>"
        )
        regenerated, count = re.subn(option_pattern, "", self.cproject)
        self.assertEqual(count, 3)
        repaired = cxx_metadata(self.project, regenerated)[1]
        self.assertEqual(repaired.count("value.gnupp17"), 3)
        self.assertEqual(cxx_metadata(self.project, repaired)[1], repaired)

    def test_previous_gnupp14_setting_is_repaired(self) -> None:
        stale = self.cproject.replace("value.gnupp17", "value.gnupp14")
        self.assertNotEqual(stale, self.cproject)
        repaired = cxx_metadata(self.project, stale)[1]
        self.assertEqual(repaired, self.cproject)


    def test_bench_mode_is_exclusive_and_restorable(self) -> None:
        blocks = ET.fromstring(self.cproject).findall(".//cconfiguration")
        for block in blocks:
            cfg=block.find(".//configuration")
            name=cfg.get("name")
            symbols=[v.get("value") for v in block.findall(".//listOptionValue")]
            self.assertEqual(symbols.count("BALANCING_BENCH_BUILD"),2 if name=="BenchDebug" else 0)
            if name=="BenchDebug":
                self.assertEqual(cfg.get("artifactName"),"balancing_f446_bench")
        missing=self.cproject.replace('<listOptionValue builtIn="false" value="BALANCING_BENCH_BUILD"/>',"")
        repaired=cxx_metadata(self.project,missing)[1]
        self.assertEqual(repaired.count('value="BALANCING_BENCH_BUILD"'),2)
        blocks=re.findall(r'<cconfiguration\b[^>]*>.*?</cconfiguration>',self.cproject,re.S)
        bench=next(b for b in blocks if 'name="BenchDebug"' in b)
        restored=cxx_metadata(self.project,self.cproject.replace(bench,""))[1]
        self.assertEqual(restored.count('name="BenchDebug"'),2)
        self.assertIn('version="4.0.0"',restored)
        normal=next(b for b in blocks if 'name="Release"' in b)
        bad=normal.replace('value="USE_HAL_DRIVER"','value="BALANCING_BENCH_BUILD"',1)
        with self.assertRaises(ValueError):
            cxx_metadata(self.project,self.cproject.replace(normal,bad))

    def assert_optimization_ndebug_and_cpp_fpu_flags(self, cproject: str) -> None:
        root = ET.fromstring(cproject)
        expected_flags = {"-fno-math-errno", "-Wdouble-promotion", "-fsingle-precision-constant"}
        for block in root.findall(".//cconfiguration"):
            name = block.find(".//configuration").get("name")
            target_opt = "o2" if name == "Release" else "og"
            for language in ("c", "cpp"):
                compiler = f"com.st.stm32cube.ide.mcu.gnu.managedbuild.tool.{language}.compiler"
                tool = block.find(f'.//tool[@superClass="{compiler}"]')
                self.assertIsNotNone(tool)
                opt = tool.find(f'./option[@superClass="{compiler}.option.optimization.level"]')
                self.assertIsNotNone(opt)
                self.assertEqual(opt.get("value"), f"{compiler}.option.optimization.level.value.{target_opt}")
                syms = tool.find(f'./option[@superClass="{compiler}.option.definedsymbols"]')
                values = {v.get("value") for v in syms}
                if name == "Release":
                    self.assertIn("NDEBUG", values)
                else:
                    self.assertNotIn("NDEBUG", values)
                if language == "cpp":
                    other = tool.find(f'./option[@superClass="{compiler}.option.otherflags"]')
                    self.assertIsNotNone(other)
                    self.assertLessEqual(expected_flags, {v.get("value") for v in other})

    def test_optimization_ndebug_and_cpp_fpu_flags(self) -> None:
        self.assert_optimization_ndebug_and_cpp_fpu_flags(self.cproject)
        stale = self.cproject.replace('<listOptionValue builtIn="false" value="NDEBUG"/>', "")
        stale = stale.replace("value.o2", "value.os").replace("value.og", "value.o0")
        stale = stale.replace('<listOptionValue builtIn="false" value="-Wdouble-promotion"/>', "")
        repaired = cxx_metadata(self.project, stale)[1]
        self.assert_optimization_ndebug_and_cpp_fpu_flags(repaired)
        self.assertEqual(cxx_metadata(self.project, repaired)[1], repaired)


class CubeIdeModeSymbolTests(unittest.TestCase):
    def test_symbol_isolation(self) -> None:
        normal="\n".join("08000000 T "+x for x in NORMAL_SYMBOLS)+"\n"
        bench="\n".join("08000000 T "+x for x in BENCH_SYMBOLS)+"\n"
        self.assertEqual(verify_mode_symbols(normal,"Debug"),[])
        self.assertEqual(verify_mode_symbols(normal,"Release"),[])
        self.assertEqual(verify_mode_symbols(bench,"BenchDebug"),[])
        self.assertTrue(verify_mode_symbols(normal+bench,"BenchDebug"))
        self.assertTrue(verify_mode_symbols(normal+bench,"Debug"))
        # 単軸開始処理はBenchDebugだけに許容。通常FWへ混入させない。
        pulse="08000000 T balancing::MotorBench::requestPulse(float, unsigned long long)\n"
        self.assertTrue(verify_mode_symbols(normal+pulse,"Debug"))
        self.assertTrue(verify_mode_symbols(normal+pulse,"Release"))
        self.assertEqual(verify_mode_symbols(bench+pulse,"BenchDebug"),[])
        for x in FORBIDDEN_SYMBOLS:
            self.assertTrue(verify_mode_symbols(bench+"08000000 T "+x,"BenchDebug"))
            self.assertTrue(verify_mode_symbols(normal+"08000000 T "+x,"Debug"))
            self.assertTrue(verify_mode_symbols(normal+"08000000 T "+x,"Release"))
        for x in NORMAL_DRIVE_SYMBOLS:
            self.assertTrue(verify_mode_symbols(bench+"08000000 T "+x,"BenchDebug"))
            self.assertEqual(verify_mode_symbols(normal+"08000000 T "+x,"Debug"),[])
            self.assertEqual(verify_mode_symbols(normal+"08000000 T "+x,"Release"),[])
        self.assertTrue(verify_mode_symbols("","BenchDebug"))
        self.assertTrue(verify_mode_symbols(bench.replace(" T balancing_f446_bench_start"," T _GLOBAL__sub_I_balancing_f446_bench_start"),"BenchDebug"))


class CubeIdeBuildArtifactTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.project = Path(self.temp.name)
        app_src = self.project / "App" / "Src"
        build = self.project / "Debug"
        app_src.mkdir(parents=True)
        build.mkdir(parents=True)
        (self.project / ".cproject").write_text("metadata", encoding="utf-8")
        generated_by_folder: dict[Path, list[str]] = {}
        object_list: list[str] = []
        for name in SOURCES:
            relative = Path(name)
            source = app_src / relative
            source.parent.mkdir(parents=True, exist_ok=True)
            source.write_text("/* simulated source */", encoding="utf-8")
            generated = build / "App" / "Src" / relative.parent
            generated.mkdir(parents=True, exist_ok=True)
            (generated / f"{relative.stem}.o").write_bytes(b"test object")
            generated_by_folder.setdefault(generated, []).append(f"../App/Src/{name}")
            object_list.append(f"./App/Src/{relative.with_suffix('.o').as_posix()}")
        for folder, entries in generated_by_folder.items():
            (folder / "subdir.mk").write_text(chr(10).join(entries), encoding="utf-8")
        (build / "objects.list").write_text(chr(10).join(object_list), encoding="utf-8")
        self.elf = build / "balancing_f446.elf"
        self.elf.write_bytes(
            bytes.fromhex("7f 45 4c 46 01 01") + bytes(12) + bytes.fromhex("28 00")
        )

    def test_complete_fresh_arm_build_is_accepted(self) -> None:
        self.assertEqual(verify_configuration(self.project, "Debug"), [])

    def test_future_app_c_source_cannot_be_silently_omitted(self) -> None:
        new_source = self.project / "App/Src/balancing/communication/future_scheduler.c"
        new_source.write_text("/* new C implementation */", encoding="utf-8")
        errors = verify_configuration(self.project, "Debug")
        self.assertTrue(
            any(
                "generated makefile omits" in error and "future_scheduler.c" in error
                for error in errors
            )
        )
        self.assertTrue(
            any("objects.list omits" in error and "future_scheduler.o" in error for error in errors)
        )

    def test_future_cpp_source_cannot_be_silently_omitted(self) -> None:
        new_source = self.project / "App/Src/balancing/app/future_adapter.cpp"
        new_source.write_text("/* new C++ implementation */", encoding="utf-8")
        errors = verify_configuration(self.project, "Debug")
        self.assertTrue(
            any(
                "generated makefile omits" in error and "future_adapter.cpp" in error
                for error in errors
            )
        )

    def test_missing_generated_nested_makefile_is_rejected(self) -> None:
        future = self.project / "App/Src/balancing/control/filter/future_filter.c"
        future.parent.mkdir(parents=True)
        future.write_text("/* future filter */", encoding="utf-8")
        errors = verify_configuration(self.project, "Debug")
        self.assertTrue(any("balancing/control/filter/subdir.mk" in error for error in errors))

    def test_orphan_source_at_old_app_root_is_rejected(self) -> None:
        (self.project / "App/Src/orphan.c").write_text("/* source */", encoding="utf-8")
        errors = verify_configuration(self.project, "Debug")
        self.assertTrue(any("Debug/App/Src/subdir.mk" in error for error in errors))

    def test_missing_mandatory_source_is_rejected(self) -> None:
        (self.project / "App/Src/balancing/control/controller/BalanceControl.cpp").unlink()
        errors = verify_configuration(self.project, "Debug")
        self.assertTrue(
            any("missing:" in error and "BalanceControl.cpp" in error for error in errors)
        )

    def test_stale_makefile_is_detected_even_with_elf(self) -> None:
        mk = self.project / "Debug/App/Src/balancing/control/controller/subdir.mk"
        mk.write_text("../App/Src/balancing/app/application.cpp\\n", encoding="utf-8")
        errors = verify_configuration(self.project, "Debug")
        self.assertTrue(any("omits" in error and "BalanceControl.cpp" in error for error in errors))

    def test_stale_object_is_rejected(self) -> None:
        obj = self.project / "Debug/App/Src/balancing/control/controller/BalanceControl.o"
        os.utime(obj, ns=(1, 1))
        self.assertTrue(
            any(
                "stale object" in error and "BalanceControl.o" in error
                for error in verify_configuration(self.project, "Debug")
            )
        )

    def test_non_arm_elf_is_rejected(self) -> None:
        self.elf.write_bytes(b"not an ARM ELF")
        self.assertTrue(
            any(
                "not an ARM ELF32" in error for error in verify_configuration(self.project, "Debug")
            )
        )

    def test_stale_elf_is_rejected(self) -> None:
        os.utime(self.elf, ns=(1, 1))
        self.assertTrue(
            any("ELF is older" in error for error in verify_configuration(self.project, "Debug"))
        )


class CubeIdeManagedRegenerationTests(unittest.TestCase):
    def test_dry_run_generates_two_clean_build_commands_without_launching(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            launcher = root / "headless-build.sh"
            launcher.write_text("#!/bin/sh\\nexit 99\\n", encoding="utf-8")
            workspace = root / "workspaces"
            script = Path(__file__).resolve().parents[1] / "tools" / "regenerate_cubeide_f446.py"
            result = subprocess.run(
                [
                    sys.executable,
                    str(script),
                    "--dry-run",
                    "--headless",
                    str(launcher),
                    "--workspace-root",
                    str(workspace),
                ],
                check=True,
                capture_output=True,
                text=True,
            )
            self.assertIn("-cleanBuild balancing_f446/Debug", result.stdout)
            self.assertIn("-cleanBuild balancing_f446/Release", result.stdout)
            self.assertIn("-cleanBuild balancing_f446/BenchDebug", result.stdout)
            self.assertIn("DRY RUN: CubeIDE not started", result.stdout)
            self.assertFalse(workspace.exists())


if __name__ == "__main__":
    unittest.main()
