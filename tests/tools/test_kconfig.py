#!/usr/bin/env python3
"""Check menu selections against real CMake configuration and compiler flags."""

import importlib.util
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.dont_write_bytecode = True

REPO_DIR = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location("configure", REPO_DIR / "scripts/configure.py")
FRONTEND = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(FRONTEND)


class KconfigTests(unittest.TestCase):
    @classmethod
    def setUpClass(CLS):
        CLS.KCONFIGLIB = FRONTEND.load_kconfiglib()

    def setUp(SELF):
        SELF.TEMP = tempfile.TemporaryDirectory(prefix="formal-eskf-config-")
        SELF.addCleanup(SELF.TEMP.cleanup)
        SELF.ROOT = Path(SELF.TEMP.name)
        SELF.CONFIG_FILE = SELF.ROOT / ".config"
        SELF.BUILD_DIR = SELF.ROOT / "build"

    def read_config(SELF, TEXT=""):
        SELF.CONFIG_FILE.write_text(TEXT, encoding="utf-8")
        return FRONTEND.load_config(SELF.KCONFIGLIB, SELF.CONFIG_FILE)

    def run_configure(SELF, *ARGS):
        RESULT = subprocess.run(
            [sys.executable, str(REPO_DIR / "scripts/configure.py"), "configure",
             "--config", str(SELF.CONFIG_FILE), "--build-dir", str(SELF.BUILD_DIR), "--", *ARGS],
            text=True, capture_output=True,
        )
        SELF.assertEqual(RESULT.returncode, 0, RESULT.stdout + RESULT.stderr)

    def cache(SELF, BUILD_DIR):
        return dict(LINE.split("=", 1) for LINE in (BUILD_DIR / "CMakeCache.txt").read_text().splitlines()
                    if "=" in LINE and not LINE.startswith(("//", "#")))

    def test_defaults_match_direct_cmake(SELF):
        SELF.run_configure()
        DIRECT_DIR = SELF.ROOT / "direct"
        subprocess.run(["cmake", "-S", str(REPO_DIR), "-B", str(DIRECT_DIR)],
                       check=True, stdout=subprocess.DEVNULL)
        CONFIG = FRONTEND.load_config(SELF.KCONFIGLIB, SELF.CONFIG_FILE)
        MENU_CACHE, DIRECT_CACHE = SELF.cache(SELF.BUILD_DIR), SELF.cache(DIRECT_DIR)
        for NAME, (TYPE, _) in FRONTEND.cmake_settings(CONFIG, SELF.KCONFIGLIB).items():
            if NAME == "FORMAL_ESKF_REPLAY_BACKEND" and f"{NAME}:{TYPE}" not in DIRECT_CACHE:
                # The examples subdirectory registers this setting only when enabled.
                SELF.assertEqual(DIRECT_CACHE["FORMAL_ESKF_BUILD_EXAMPLES:BOOL"], "OFF")
                continue
            SELF.assertEqual(MENU_CACHE[f"{NAME}:{TYPE}"], DIRECT_CACHE[f"{NAME}:{TYPE}"], NAME)

    def test_mode_changes_replace_cache_and_compiler_flags(SELF):
        for APPROX, TILT, BOOL, BIT, TILT_BIT in (("y", "n", "ON", "1", "0"), ("n", "y", "OFF", "0", "1")):
            PREDICTION = "APPROX" if APPROX == "y" else "EXACT"
            SELF.read_config(f"CONFIG_ESKF_QUAT_{PREDICTION}=y\n"
                             f"CONFIG_ESKF_RESET_{PREDICTION}=y\nCONFIG_ESKF_MAG_TILT={TILT}\n"
                             f"CONFIG_ESKF_CODEGEN={TILT}\nCONFIG_ESKF_ZUPT={TILT}\n")
            SELF.run_configure("-DCMAKE_EXPORT_COMPILE_COMMANDS=ON")
            CACHE = SELF.cache(SELF.BUILD_DIR)
            SELF.assertEqual(CACHE["ESKF_QUAT_APPROX:BOOL"], BOOL)
            SELF.assertEqual(CACHE["ESKF_RESET_APPROX:BOOL"], BOOL)
            COMMANDS = json.loads((SELF.BUILD_DIR / "compile_commands.json").read_text())
            CORE_COMMANDS = [ENTRY["command"] for ENTRY in COMMANDS if "ESKF_QUAT_APPROX" in ENTRY["command"]]
            SELF.assertTrue(CORE_COMMANDS)
            for COMMAND in CORE_COMMANDS:
                SELF.assertIn(f"-DESKF_QUAT_APPROX={BIT}", COMMAND)
                SELF.assertIn(f"-DESKF_RESET_APPROX={BIT}", COMMAND)
                SELF.assertIn(f"-DESKF_MAG_TILT={TILT_BIT}", COMMAND)
                SELF.assertIn(f"-DESKF_CODEGEN={TILT_BIT}", COMMAND)
            RUNTIME_COMMANDS = [ENTRY["command"] for ENTRY in COMMANDS if "runtime/session/" in ENTRY["file"]]
            SELF.assertTrue(RUNTIME_COMMANDS)
            for COMMAND in RUNTIME_COMMANDS:
                SELF.assertIn(f"-DESKF_ZUPT={TILT_BIT}", COMMAND)
            SELF.assertIn(f"#define ESKF_CFG_ZUPT {TILT_BIT}\n", FRONTEND.px4_header(SELF.read_config(SELF.CONFIG_FILE.read_text()), SELF.KCONFIGLIB))

    def test_direct_cmake_unknown_selection(SELF):
        RESULT = subprocess.run(["cmake", "-S", str(REPO_DIR), "-B", str(SELF.ROOT / "unknown"),
                                 "-DESKF_ZUPTT:BOOL=OFF"], capture_output=True, text=True)
        SELF.assertNotEqual(RESULT.returncode, 0)
        SELF.assertIn("Unknown or inactive project setting: ESKF_ZUPTT", RESULT.stdout + RESULT.stderr)

    def test_direct_cmake_invalid_boolean(SELF):
        RESULT = subprocess.run(["cmake", "-S", str(REPO_DIR), "-B", str(SELF.ROOT / "boolean"),
                                 "-DESKF_ZUPT=enabled"], capture_output=True, text=True)
        SELF.assertNotEqual(RESULT.returncode, 0)
        SELF.assertIn("Invalid boolean project setting: ESKF_ZUPT", RESULT.stderr)

    def test_invalid_requests_are_rejected(SELF):
        for TEXT in (
            "CONFIG_UNKNOWN=y\n",
            "CONFIG_ESKF_QUAT_APPROX=maybe\n",
            "CONFIG_ESKF_QUAT_APPROX=y\nCONFIG_ESKF_QUAT_APPROX=n\n",
            "CONFIG_ESKF_QUAT_EXACT=y\nCONFIG_ESKF_QUAT_APPROX=y\n",
            "CONFIG_ESKF_RESET_EXACT=y\nCONFIG_ESKF_RESET_APPROX=y\n",
            "CONFIG_FORMAL_ESKF_BUILD_EIGEN_BACKEND=n\nCONFIG_FORMAL_ESKF_BUILD_EXAMPLES=y\n",
            "CONFIG_FORMAL_ESKF_BUILD_EXAMPLES=y\nCONFIG_REPLAY_PX4_MATRIX=y\n",
        ):
            with SELF.subTest(TEXT=TEXT), SELF.assertRaises(ValueError):
                FRONTEND.cmake_settings(SELF.read_config(TEXT), SELF.KCONFIGLIB)

    def test_px4_replay_choice_and_literal_include_paths(SELF):
        INCLUDES = str(SELF.ROOT / "PX4 headers/${literal}") + ";" + str(SELF.ROOT / "generated]=]")
        SELF.read_config(
            "CONFIG_FORMAL_ESKF_BUILD_EIGEN_BACKEND=n\n"
            "CONFIG_FORMAL_ESKF_BUILD_PX4_MATRIX_BACKEND=y\n"
            f'CONFIG_FORMAL_ESKF_PX4_INCLUDE_DIRS="{INCLUDES}"\n'
            "CONFIG_FORMAL_ESKF_BUILD_EXAMPLES=y\nCONFIG_REPLAY_PX4_MATRIX=y\n"
        )
        SELF.run_configure()
        CACHE = SELF.cache(SELF.BUILD_DIR)
        SELF.assertEqual(CACHE["FORMAL_ESKF_REPLAY_BACKEND:STRING"], "px4_matrix")
        SELF.assertEqual(CACHE["FORMAL_ESKF_PX4_INCLUDE_DIRS:STRING"], INCLUDES)

    def test_conflicting_cmake_arguments_are_rejected(SELF):
        CONFIG = SELF.read_config()
        for ARGS in (("-DESKF_QUAT_APPROX=ON",), ("-D", "ESKF_MAG_TILT:BOOL=OFF")):
            with SELF.subTest(ARGS=ARGS), SELF.assertRaisesRegex(ValueError, "menu-managed"):
                FRONTEND.configure(CONFIG, SELF.KCONFIGLIB, SELF.BUILD_DIR, ARGS)

    def test_px4_defaults_and_consumers(SELF):
        CONFIG = SELF.read_config()
        HEADER = FRONTEND.px4_header(CONFIG, SELF.KCONFIGLIB)
        MODULE = REPO_DIR / "apps/px4/module"
        SELF.assertEqual(HEADER, (MODULE / "DeploymentConfig.hpp").read_text())
        SOURCES = "\n".join(FILE.read_text() for FILE in MODULE.glob("*")
                            if FILE.suffix in (".cpp", ".hpp") and FILE.name != "DeploymentConfig.hpp")
        for SYMBOL in CONFIG.unique_defined_syms:
            if SYMBOL.name.startswith("PX4_"):
                NAME = SYMBOL.name[4:]
                if NAME.startswith(("ACCEL_VARIANCE_", "GYRO_VARIANCE_")):
                    NAME = NAME.rsplit("_", 1)[0]
                SELF.assertIn("ESKF_CFG_" + NAME, SOURCES, SYMBOL.name)

    def test_gnss_fusion_choices(SELF):
        for MASK in range(8):
            SETTINGS = "".join(f"CONFIG_PX4_GNSS_{NAME}={'y' if MASK & (1 << BIT) else 'n'}\n"
                               for BIT, NAME in enumerate(("POSITION", "HEIGHT", "VELOCITY")))
            HEADER = FRONTEND.px4_header(SELF.read_config(SETTINGS), SELF.KCONFIGLIB)
            for BIT, NAME in enumerate(("POSITION", "HEIGHT", "VELOCITY")):
                SELF.assertIn(f"#define ESKF_CFG_GNSS_{NAME} {int(bool(MASK & (1 << BIT)))}\n", HEADER)

    def test_imu_accumulation_profile(SELF):
        DEFAULT = FRONTEND.px4_header(SELF.read_config(), SELF.KCONFIGLIB)
        SELF.assertIn("#define ESKF_CFG_IMU_ACCUMULATION 0\n", DEFAULT)
        with SELF.assertRaisesRegex(ValueError, "variance"):
            FRONTEND.px4_header(SELF.read_config("CONFIG_PX4_IMU_ACCUMULATION=y\n"), SELF.KCONFIGLIB)
        CONFIG = SELF.read_config('CONFIG_PX4_IMU_ACCUMULATION=y\n'
                                 'CONFIG_PX4_AGG_ACCEL_VARIANCE="0.8"\n'
                                 'CONFIG_PX4_AGG_GYRO_VARIANCE="0.002"\n')
        HEADER = FRONTEND.px4_header(CONFIG, SELF.KCONFIGLIB)
        SELF.assertIn("#define ESKF_CFG_IMU_ACCUMULATION 1\n", HEADER)
        SELF.assertIn("#define ESKF_CFG_AGG_ACCEL_VARIANCE 0.8\n", HEADER)
        SELF.assertIn("#define ESKF_CFG_AGG_GYRO_VARIANCE 0.002\n", HEADER)
        with SELF.assertRaises(ValueError):
            CONFIG = SELF.read_config("CONFIG_ESKF_QUAT_APPROX=y\nCONFIG_PX4_IMU_ACCUMULATION=y\n")
            FRONTEND.px4_header(CONFIG, SELF.KCONFIGLIB)

    def test_direct_rate_profiles(SELF):
        for RATE in (400, 500):
            with SELF.assertRaisesRegex(ValueError, "explicit per-sample variance"):
                FRONTEND.px4_header(SELF.read_config(f"CONFIG_PX4_INPUT_{RATE}=y\n"), SELF.KCONFIGLIB)
            TEXT = (REPO_DIR / f"tests/integration/px4/configs/test-{RATE}hz.config").read_text()
            for VALUE in ("-1", "nan", "1e-1000"):
                INVALID = SELF.read_config(TEXT)
                INVALID.syms[f"PX4_GYRO_VARIANCE_{RATE}"].set_value(VALUE)
                with SELF.assertRaisesRegex(ValueError, f"PX4_GYRO_VARIANCE_{RATE}"):
                    FRONTEND.px4_header(INVALID, SELF.KCONFIGLIB)
            HEADER = FRONTEND.px4_header(SELF.read_config(TEXT), SELF.KCONFIGLIB)
            SELF.assertIn(f"#define ESKF_CFG_INPUT_{RATE} 1\n", HEADER)
            SELF.assertIn("#define ESKF_CFG_MODULE_BUDGET_BYTES 131072\n", HEADER)
            # Faster selection alone does not raise the existing object budget.
            DEFAULT_BUDGET = FRONTEND.px4_header(SELF.read_config(
                TEXT.replace("CONFIG_PX4_MODULE_BUDGET_BYTES=131072\n", "")), SELF.KCONFIGLIB)
            SELF.assertIn("#define ESKF_CFG_MODULE_BUDGET_BYTES 73728\n", DEFAULT_BUDGET)
            with SELF.assertRaises(ValueError):
                FRONTEND.px4_header(SELF.read_config(TEXT + 'CONFIG_PX4_IMU_ACCUMULATION=y\n'), SELF.KCONFIGLIB)

    def test_saved_rates_do_not_inherit_another_noise_pair(SELF):
        CONFIG = SELF.read_config()
        DEFAULT = FRONTEND.px4_header(CONFIG, SELF.KCONFIGLIB)

        def reload_config():
            CONFIG.write_config(str(SELF.CONFIG_FILE))
            return FRONTEND.load_config(SELF.KCONFIGLIB, SELF.CONFIG_FILE)

        CONFIG = reload_config()
        for RATE in (400, 500):
            CONFIG.syms[f"PX4_INPUT_{RATE}"].set_value(2)
            CONFIG = reload_config()
            for NAME, VALUE in (("ACCEL", "1.0"), ("GYRO", "0.0025")):
                with SELF.assertRaisesRegex(ValueError, f"PX4_{NAME}_VARIANCE_{RATE}"):
                    FRONTEND.px4_header(CONFIG, SELF.KCONFIGLIB)
                # Equal numerical values are valid when supplied for this rate.
                CONFIG.syms[f"PX4_{NAME}_VARIANCE_{RATE}"].set_value(VALUE)
                CONFIG = reload_config()
            HEADER = FRONTEND.px4_header(CONFIG, SELF.KCONFIGLIB)
            SELF.assertIn("#define ESKF_CFG_ACCEL_VARIANCE 1.0\n", HEADER)
            SELF.assertIn("#define ESKF_CFG_GYRO_VARIANCE 0.0025\n", HEADER)
            SELF.assertNotIn("VARIANCE_400", HEADER)
            SELF.assertNotIn("VARIANCE_500", HEADER)
        CONFIG.syms["PX4_INPUT_250"].set_value(2)
        SELF.assertEqual(FRONTEND.px4_header(reload_config(), SELF.KCONFIGLIB), DEFAULT)

    def test_experimental_packages_use_only_the_selected_pair(SELF):
        for RATE, ACCEL, GYRO in ((400, "1.6", "0.004"), (500, "2.0", "0.005")):
            PACKAGE = SELF.ROOT / str(RATE)
            CONFIG = REPO_DIR / f"tests/integration/px4/configs/test-{RATE}hz.config"
            subprocess.run([sys.executable, str(REPO_DIR / "apps/px4/scripts/install.py"),
                            "--export", str(PACKAGE), "--config", str(CONFIG)], check=True, capture_output=True)
            HEADER = (PACKAGE / "overlay/src/modules/formal_eskf/DeploymentConfig.hpp").read_text()
            SELF.assertIn(f"#define ESKF_CFG_INPUT_{RATE} 1\n", HEADER)
            SELF.assertIn(f"#define ESKF_CFG_ACCEL_VARIANCE {ACCEL}\n", HEADER)
            SELF.assertIn(f"#define ESKF_CFG_GYRO_VARIANCE {GYRO}\n", HEADER)

    def test_ground_effect_choices(SELF):
        DEFAULT = FRONTEND.px4_header(SELF.read_config(), SELF.KCONFIGLIB)
        SELF.assertIn("#define ESKF_CFG_GROUND_EFFECT 0\n", DEFAULT)
        ENABLED = FRONTEND.px4_header(SELF.read_config('CONFIG_PX4_GROUND_EFFECT=y\nCONFIG_PX4_GROUND_DEADZONE="0"\n'), SELF.KCONFIGLIB)
        SELF.assertIn("#define ESKF_CFG_GROUND_EFFECT 1\n", ENABLED)
        SELF.assertIn("#define ESKF_CFG_GROUND_DEADZONE 0.0\n", ENABLED)
        for VALUE in ('-1', 'nan', 'inf'):
            with SELF.subTest(VALUE=VALUE), SELF.assertRaises(ValueError):
                FRONTEND.px4_header(SELF.read_config(f'CONFIG_PX4_GROUND_DEADZONE="{VALUE}"\n'), SELF.KCONFIGLIB)
        for VALUE in ('0', '2147483648'):
            with SELF.subTest(VALUE=VALUE), SELF.assertRaises(ValueError):
                FRONTEND.px4_header(SELF.read_config(f'CONFIG_PX4_GROUND_HOLD_MS={VALUE}\n'), SELF.KCONFIGLIB)

    def test_px4_invalid_numbers_and_dependencies(SELF):
        for TEXT in (
            'CONFIG_PX4_MAG_GATE="nan"\n',
            'CONFIG_PX4_MAG_GATE="1e200"\n',
            'CONFIG_PX4_MAG_GATE="1e-200"\n',
            'CONFIG_PX4_ACCEL_VARIANCE="-1"\n',
            'CONFIG_PX4_ACCEL_VARIANCE="1e-1000"\n',
            'CONFIG_PX4_MAG_HEADING_NOISE="4"\n',
            'CONFIG_PX4_GNSS_MIN_POS_NOISE="11"\n',
            'CONFIG_PX4_GNSS_MAX_HDRIFT="1e153"\n',
            'CONFIG_PX4_GNSS_MIN_HEIGHT_NOISE="11"\n',
            'CONFIG_PX4_WMM=n\nCONFIG_PX4_MAG_REQUIRE_WMM=y\n',
            'CONFIG_PX4_GNSS_HEALTH_MS=0\n',
            'CONFIG_PX4_MAG_INTERVAL_MS=2147483648\n',
        ):
            with SELF.subTest(TEXT=TEXT), SELF.assertRaises(ValueError):
                FRONTEND.px4_header(SELF.read_config(TEXT), SELF.KCONFIGLIB)

    def test_px4_configured_package(SELF):
        CONFIG = SELF.read_config('CONFIG_PX4_WMM=n\nCONFIG_PX4_GROUND_EFFECT=n\nCONFIG_PX4_BAROMETER=n\n'
                                 'CONFIG_PX4_MAG_GATE="4.5"\nCONFIG_PX4_MAG_HEALTH_MS=0\n'
                                 'CONFIG_PX4_GNSS_TIMEOUT_MS=004000\nCONFIG_ESKF_RESET_APPROX=y\nCONFIG_ESKF_CODEGEN=n\n')
        PACKAGE = SELF.ROOT / "package"
        RESULT = subprocess.run([sys.executable, str(REPO_DIR / "apps/px4/scripts/install.py"),
                                 "--export", str(PACKAGE), "--config", str(SELF.CONFIG_FILE)],
                                text=True, capture_output=True)
        SELF.assertEqual(RESULT.returncode, 0, RESULT.stdout + RESULT.stderr)
        MODULE = PACKAGE / "overlay/src/modules/formal_eskf"
        HEADER = (MODULE / "DeploymentConfig.hpp").read_text()
        ORIGINAL = FRONTEND.px4_header(CONFIG, SELF.KCONFIGLIB)
        HASH = hashlib.sha256(ORIGINAL.encode()).hexdigest()
        SELF.assertEqual(HEADER, ORIGINAL + f"\n#define ESKF_CFG_CONFIGURATION_ID 0x{HASH[:16]}ULL\n")
        SELF.assertIn("#define ESKF_CFG_WMM 0\n", HEADER)
        SELF.assertIn("#define ESKF_CFG_GROUND_EFFECT 0\n", HEADER)
        SELF.assertIn("#define ESKF_CFG_BAROMETER 0\n", HEADER)
        SELF.assertIn("#define ESKF_CFG_MAG_GATE 4.5\n", HEADER)
        SELF.assertIn("#define ESKF_CFG_GNSS_TIMEOUT_MS 4000\n", HEADER)
        SELF.assertIn("#define ESKF_CFG_RESET_APPROX 1\n", HEADER)
        SELF.assertIn("#define ESKF_CFG_CODEGEN 0\n", HEADER)
        SELF.assertEqual((MODULE / "configuration.config").read_bytes(), SELF.CONFIG_FILE.read_bytes())
        MANIFEST = json.loads((PACKAGE / "manifest.json").read_text())
        SELF.assertEqual(MANIFEST["configuration_sha256"], HASH)
        SELF.assertEqual(MANIFEST["configuration_id"], HASH[:16])
        SELF.assertIn("src/modules/formal_eskf/DeploymentConfig.hpp", MANIFEST["files"])
        SELF.assertIn("src/modules/formal_eskf/configuration.config", MANIFEST["files"])
        RELOCATED = SELF.ROOT / "relocated"
        subprocess.run([sys.executable, str(PACKAGE / "install.py"), "--export", str(RELOCATED)],
                       check=True, stdout=subprocess.DEVNULL)
        SELF.assertEqual(json.loads((RELOCATED / "manifest.json").read_text()), MANIFEST)


if __name__ == "__main__":
    unittest.main()
