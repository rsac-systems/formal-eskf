#!/usr/bin/env python3
"""Exercise package installation in disposable checkouts of the pinned PX4 commit."""

import argparse
import hashlib
import json
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

REPO_DIR = Path(__file__).resolve().parents[3]
APP_DIR = REPO_DIR / "apps/px4"
sys.dont_write_bytecode = True
sys.path.insert(0, str(APP_DIR / "scripts"))
from install import BOARD, MODULE, PX4_COMMIT, RECEIPT


SCRIPT_DIR = APP_DIR / "scripts"
HOST_FILES = tuple(re.findall(r"^\+\+\+ b/(.+)$", (APP_DIR / "patches/px4-v1.16.2.patch").read_text(), re.MULTILINE))

BUILD_DIR = None


def references_checkout(ARG, DIRECTORY, PX4):
    """Check source paths and include paths relative to the compiler's working directory."""
    PATH = ARG.removeprefix("-I")
    if PATH.startswith("-"):
        return str(REPO_DIR) in ARG

    FILE = (DIRECTORY / PATH).resolve()
    if PX4.is_relative_to(REPO_DIR) and FILE.is_relative_to(PX4):
        return False
    return FILE.is_relative_to(REPO_DIR)


class PackageTests(unittest.TestCase):
    @classmethod
    def setUpClass(CLS):
        CLS.TEMP = tempfile.TemporaryDirectory(prefix="formal-eskf-package-")
        CLS.ROOT = Path(CLS.TEMP.name)
        CLS.PACKAGE = CLS.ROOT / "portable-package"
        subprocess.run([sys.executable, str(SCRIPT_DIR / "install.py"), "--export", str(CLS.PACKAGE)],
                       check=True, capture_output=True)

    @classmethod
    def tearDownClass(CLS):
        CLS.TEMP.cleanup()

    def setUp(SELF):
        SELF.PX4 = SELF.ROOT / SELF._testMethodName
        # Alternates also work for a shallow source; git clone may copy its full pack.
        subprocess.run(["git", "init", "--quiet", str(SELF.PX4)], check=True)
        OBJECTS = subprocess.check_output(
            ["git", "-C", str(PX4_SOURCE), "rev-parse", "--path-format=absolute", "--git-path", "objects"],
            text=True).strip()
        (SELF.PX4 / ".git/objects/info/alternates").write_text(OBJECTS + "\n")
        subprocess.run(["git", "-C", str(SELF.PX4), "update-ref", "HEAD", PX4_COMMIT], check=True)
        subprocess.run(["git", "-C", str(SELF.PX4), "checkout", PX4_COMMIT, "--", *HOST_FILES],
                       check=True, capture_output=True)

    def install(SELF, *ARGS, PACKAGE=None, SUCCESS=True):
        RESULT = subprocess.run([sys.executable, str((PACKAGE or SELF.PACKAGE) / "install.py"),
                                 "--px4", str(SELF.PX4), *ARGS], capture_output=True, text=True)
        if SUCCESS:
            SELF.assertEqual(RESULT.returncode, 0, RESULT.stdout + RESULT.stderr)
        else:
            SELF.assertNotEqual(RESULT.returncode, 0)
        return RESULT

    def snapshot(SELF):
        return {str(FILE.relative_to(SELF.PX4)): FILE.read_bytes()
                for FILE in SELF.PX4.rglob("*") if FILE.is_file() and ".git" not in FILE.parts}

    def test_standalone_install_and_repeat(SELF):
        SELF.assertFalse((SELF.PACKAGE.parent / "formal-eskf").exists())
        UNRELATED = SELF.PX4 / "local-note.txt"
        UNRELATED.write_text("Preserve unrelated work.\n")
        SELF.install()
        MANIFEST = json.loads((SELF.PX4 / RECEIPT).read_text())
        for NAME, HASH in MANIFEST["files"].items():
            SELF.assertEqual(hashlib.sha256((SELF.PX4 / NAME).read_bytes()).hexdigest(), HASH)
        SELF.assertIn("core/include", (SELF.PX4 / MODULE / "CMakeLists.txt").read_text())
        SELF.assertNotIn("FORMAL_ESKF_ROOT", (SELF.PX4 / MODULE / "CMakeLists.txt").read_text())
        BUFFER = "include/formal_eskf/runtime/history/ring_buffer.hpp"
        SELF.assertEqual((SELF.PX4 / MODULE / "core" / BUFFER).read_bytes(),
                         (REPO_DIR / BUFFER).read_bytes())
        BEFORE = SELF.snapshot()
        SELF.install()
        SELF.install("--check")
        SELF.assertEqual(SELF.snapshot(), BEFORE)
        SELF.assertEqual(UNRELATED.read_text(), "Preserve unrelated work.\n")

    def test_check_separates_receipt_and_file_differences(SELF):
        SELF.install()
        MARKER = SELF.PX4 / RECEIPT
        ORIGINAL = json.loads(MARKER.read_text())
        DIFFERENT = dict(ORIGINAL, formal_eskf_commit="old", formal_eskf_dirty=not ORIGINAL["formal_eskf_dirty"],
                         configuration_sha256="old", extra=True)
        for METADATA, CONTENT in ((True, False), (False, True), (True, True)):
            with SELF.subTest(metadata=METADATA, content=CONTENT):
                MARKER.write_text(json.dumps(DIFFERENT if METADATA else ORIGINAL))
                if CONTENT:
                    (SELF.PX4 / BOARD).unlink(missing_ok=True)
                    (SELF.PX4 / HOST_FILES[0]).write_bytes(b"local edit")
                BEFORE = SELF.snapshot()
                ERROR = SELF.install("--check", SUCCESS=False).stderr
                for KEY in ("formal_eskf_commit", "formal_eskf_dirty", "configuration_sha256", "extra"):
                    SELF.assertEqual(f"receipt {KEY}" in ERROR, METADATA)
                SELF.assertEqual(f"payload {BOARD}" in ERROR, CONTENT)
                SELF.assertEqual(f"host {HOST_FILES[0]}" in ERROR, CONTENT)
                SELF.assertEqual(SELF.snapshot(), BEFORE)

    def test_local_edits_are_preserved(SELF):
        SELF.install()
        for NAME in (f"{MODULE}/FormalEskf.cpp", BOARD):
            FILE = SELF.PX4 / NAME
            ORIGINAL = FILE.read_bytes()
            FILE.write_bytes(ORIGINAL + b"\n// Local change\n")
            BEFORE = SELF.snapshot()
            SELF.install(SUCCESS=False)
            SELF.assertEqual(SELF.snapshot(), BEFORE)
            FILE.write_bytes(ORIGINAL)

    def test_host_patch_with_temporary_directory_in_checkout(SELF):
        with mock.patch.dict("os.environ", TMPDIR=str(SELF.PX4)):
            SELF.install()
            SELF.install("--check")

        # Verify the actual host tree independently of the installer's receipt.
        subprocess.run(["git", "-C", str(SELF.PX4), "apply", "--reverse", "--check",
                        str(APP_DIR / "patches/px4-v1.16.2.patch")], check=True, capture_output=True)

    def test_nested_build_still_rejects_checkout_dependencies(SELF):
        PX4 = REPO_DIR / "output/px4"
        BUILD = PX4 / "build"
        SELF.assertFalse(references_checkout(f"-I{PX4}/src", BUILD, PX4))
        SELF.assertFalse(references_checkout("../src/module.cpp", BUILD, PX4))
        SELF.assertTrue(references_checkout(f"-I{REPO_DIR}/include", BUILD, PX4))
        SELF.assertTrue(references_checkout("-I../../../include", BUILD, PX4))
        SELF.assertTrue(references_checkout(f"{PX4}-other/module.cpp", BUILD, PX4))

    def test_conflicting_host_patch_preserves_all_files(SELF):
        FILE = SELF.PX4 / HOST_FILES[0]
        FILE.write_text(FILE.read_text().replace("# state estimator selection", "# Custom estimator selection"))
        BEFORE = SELF.snapshot()
        SELF.install(SUCCESS=False)
        SELF.assertEqual(SELF.snapshot(), BEFORE)

    def test_host_patch_upgrade_preserves_edits_and_checks_all_files(SELF):
        SELF.install()
        FILE = SELF.PX4 / HOST_FILES[0]
        EXPECTED = FILE.read_bytes()
        # Model a previous package-owned revision with its recorded content hash.
        PREVIOUS = EXPECTED + b"\n# Previous package revision\n"
        FILE.write_bytes(PREVIOUS)
        RECEIPT_PATH = SELF.PX4 / RECEIPT
        MANIFEST = json.loads(RECEIPT_PATH.read_text())
        MANIFEST["host_files"][HOST_FILES[0]] = hashlib.sha256(PREVIOUS).hexdigest()
        RECEIPT_PATH.write_text(json.dumps(MANIFEST))
        SELF.install("--check", SUCCESS=False)
        # An unrelated local edit in another host file must block the entire upgrade.
        OTHER = SELF.PX4 / HOST_FILES[-1]
        ORIGINAL = OTHER.read_bytes()
        OTHER.write_bytes(ORIGINAL + b"\n// Local host edit\n")
        BEFORE = SELF.snapshot()
        SELF.install(SUCCESS=False)
        SELF.assertEqual(BEFORE, SELF.snapshot())
        OTHER.write_bytes(ORIGINAL)
        SELF.install()
        SELF.assertEqual(FILE.read_bytes(), EXPECTED)
        SELF.install("--check")

    def test_unknown_module_file_is_preserved(SELF):
        FILE = SELF.PX4 / MODULE / "local.cpp"
        FILE.parent.mkdir(parents=True)
        FILE.write_text("// Local implementation\n")
        BEFORE = SELF.snapshot()
        SELF.install(SUCCESS=False)
        SELF.assertEqual(SELF.snapshot(), BEFORE)

    def test_tampered_export_is_rejected(SELF):
        PACKAGE = SELF.ROOT / "tampered-package"
        shutil.copytree(SELF.PACKAGE, PACKAGE)
        FILE = PACKAGE / "overlay" / MODULE / "FormalEskf.cpp"
        FILE.write_text(FILE.read_text() + "\n// Modified after export\n")
        BEFORE = SELF.snapshot()
        SELF.install(PACKAGE=PACKAGE, SUCCESS=False)
        SELF.assertEqual(SELF.snapshot(), BEFORE)

    def test_export_excludes_editor_files(SELF):
        REPO = SELF.ROOT / "source-with-editor-files"
        SOURCE = REPO / "apps/px4"
        SOURCE.mkdir(parents=True)
        for NAME in ("scripts", "configs", "patches", "module"):
            shutil.copytree(APP_DIR / NAME, SOURCE / NAME)
        FIXTURE_DIR = REPO / "tests/integration/px4"
        FIXTURE_DIR.mkdir(parents=True)
        for FILE in (REPO_DIR / "tests/integration/px4").iterdir():
            if FILE.suffix in (".hpp", ".cpp"):
                shutil.copy2(FILE, FIXTURE_DIR / FILE.name)
        shutil.copytree(REPO_DIR / "tests/support", REPO / "tests/support")
        shutil.copytree(REPO_DIR / "include", REPO / "include")
        shutil.copy2(REPO_DIR / "LICENSE", REPO / "LICENSE")
        (SOURCE / "module/.FormalEskf.cpp.swp").write_bytes(b"Editor scratch data\x00")
        (REPO / "include/formal_eskf/.eskf.hpp.swp").write_bytes(b"Editor scratch data\x00")
        PACKAGE = REPO / "export"
        subprocess.run([sys.executable, str(SOURCE / "scripts/install.py"), "--export", str(PACKAGE)],
                       check=True, capture_output=True)
        EXPECTED = json.loads((SELF.PACKAGE / "manifest.json").read_text())["files"]
        ACTUAL = json.loads((PACKAGE / "manifest.json").read_text())["files"]
        SELF.assertEqual(ACTUAL, EXPECTED)

    def test_owned_update_and_removed_file(SELF):
        SELF.install()
        PACKAGE = SELF.ROOT / "updated-package"
        shutil.copytree(SELF.PACKAGE, PACKAGE)
        MANIFEST = json.loads((PACKAGE / "manifest.json").read_text())
        NAME = f"{MODULE}/FormalEskf.cpp"
        FILE = PACKAGE / "overlay" / NAME
        FILE.write_text(FILE.read_text() + "\n// Updated package version\n")
        MANIFEST["files"][NAME] = hashlib.sha256(FILE.read_bytes()).hexdigest()
        REMOVED = f"{MODULE}/core/include/formal_eskf/linalg/backend/eigen.hpp"
        SELF.assertIn(REMOVED, MANIFEST["files"])
        del MANIFEST["files"][REMOVED]
        (PACKAGE / "overlay" / REMOVED).unlink()
        (PACKAGE / "manifest.json").write_text(json.dumps(MANIFEST))
        SELF.install(PACKAGE=PACKAGE)
        SELF.install("--check", PACKAGE=PACKAGE)
        SELF.assertEqual((SELF.PX4 / NAME).read_bytes(), FILE.read_bytes())
        SELF.assertFalse((SELF.PX4 / REMOVED).exists())

    def test_wrong_revision_is_rejected(SELF):
        # Create an empty local child commit without touching the real PX4 repository.
        TREE = subprocess.check_output(["git", "-C", str(SELF.PX4), "rev-parse", "HEAD^{tree}"], text=True).strip()
        NEW_HEAD = subprocess.check_output([
            "git", "-C", str(SELF.PX4), "-c", "user.name=Package Test", "-c", "user.email=test@example.invalid",
            "commit-tree", TREE, "-p", PX4_COMMIT, "-m", "Disposable package test fixture"], text=True).strip()
        subprocess.run(["git", "-C", str(SELF.PX4), "update-ref", "HEAD", NEW_HEAD], check=True)
        BEFORE = SELF.snapshot()
        RESULT = SELF.install(SUCCESS=False)
        SELF.assertIn("PX4 must be at", RESULT.stderr)
        SELF.assertEqual(SELF.snapshot(), BEFORE)


class BuiltPackageTests(unittest.TestCase):
    """Optional real-build checks, distinct from the disposable installation tests."""

    @classmethod
    def setUpClass(CLS):
        if BUILD_DIR is None:
            raise unittest.SkipTest("supply --build-dir to build and inspect the installed PX4 package")
        CLS.MODULE_DIR = PX4_SOURCE / MODULE
        CLS.MANIFEST = json.loads((PX4_SOURCE / RECEIPT).read_text())
        for NAME, HASH in CLS.MANIFEST["files"].items():
            FILE = PX4_SOURCE / NAME
            if FILE.is_symlink() or hashlib.sha256(FILE.read_bytes()).hexdigest() != HASH:
                raise AssertionError(f"Installed package differs from its manifest: {NAME}")
        subprocess.run(["cmake", "-S", str(PX4_SOURCE), "-B", str(BUILD_DIR),
                        "-DCONFIG=px4_sitl_formal_eskf", "-DFORMAL_ESKF_MODULE_TESTS=ON",
                        "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON"], check=True)
        subprocess.run(["cmake", "--build", str(BUILD_DIR), "--target", "px4",
                        "formal_eskf_module_test", "formal_eskf_scheduling_test", "--parallel", "2"], check=True)

    def test_translation_units_use_the_packaged_profile(SELF):
        HEADER = (SELF.MODULE_DIR / "DeploymentConfig.hpp").read_text()
        OPTIONS = ("CODEGEN", "QUAT_APPROX", "RESET_APPROX", "MAG_TILT", "ZUPT")
        EXPECTED = {NAME: re.search(rf"^#define ESKF_CFG_{NAME} ([01])$", HEADER, re.M).group(1)
                    for NAME in OPTIONS}
        COMMANDS = json.loads((BUILD_DIR / "compile_commands.json").read_text())
        ENTRIES = [ENTRY for ENTRY in COMMANDS if Path(ENTRY["file"]).is_relative_to(SELF.MODULE_DIR)
                   and Path(ENTRY["file"]).suffix == ".cpp"]
        SOURCES = {str(Path(ENTRY["file"]).relative_to(SELF.MODULE_DIR)) for ENTRY in ENTRIES}
        SELF.assertTrue({"FormalEskf.cpp", "FormalEskfOutput.cpp", "tests/ModuleTest.cpp",
                         "tests/ConfigurationTest.cpp", "tests/SchedulingTest.cpp",
                         "tests/SchedulingProbe.cpp"}.issubset(SOURCES))
        for ENTRY in ENTRIES:
            with SELF.subTest(source=ENTRY["file"]):
                ARGS = ENTRY.get("arguments") or shlex.split(ENTRY["command"])
                for NAME, VALUE in EXPECTED.items():
                    SELF.assertEqual([ARG for ARG in ARGS if ARG.startswith(f"-DESKF_{NAME}=")],
                                     [f"-DESKF_{NAME}={VALUE}"])
                SELF.assertIn(next(ARG for ARG in reversed(ARGS) if ARG.startswith("-std=")),
                              ("-std=c++20", "-std=gnu++20"))
                for ENABLE, DISABLE in (("-ffast-math", "-fno-fast-math"),
                                        ("-fexceptions", "-fno-exceptions"), ("-frtti", "-fno-rtti")):
                    SELF.assertEqual([ARG for ARG in ARGS if ARG in (ENABLE, DISABLE)][-1], DISABLE)
                SELF.assertEqual([ARG for ARG in ARGS if ARG.startswith("-ffp-contract=")][-1], "-ffp-contract=off")
                SELF.assertIn("-Werror", ARGS)
                SELF.assertNotIn("-Wno-error", ARGS)
                for ARG in ARGS:
                    SELF.assertFalse(references_checkout(ARG, Path(ENTRY["directory"]), PX4_SOURCE),
                                     f"build depends on original checkout: {ARG}")
                SCHEDULER = any("formal_eskf_scheduling_test.dir" in ARG for ARG in ARGS)
                if SCHEDULER:
                    SELF.assertIn("-finstrument-functions", ARGS)
                if not SCHEDULER and not Path(ENTRY["file"]).is_relative_to(SELF.MODULE_DIR / "tests"):
                    SELF.assertNotIn("-fno-access-control", ARGS)

    def test_scheduler_registration_matches_allocation(SELF):
        LISTED = subprocess.check_output([str(BUILD_DIR / "formal_eskf_scheduling_test"), "--list"], text=True)
        EXPECTED = {"formal_eskf.scheduler." + PARTS[0].removeprefix("PX4.scheduler.")
                    for LINE in LISTED.splitlines() if (PARTS := LINE.split())[2] == "default"}
        REGISTERED = json.loads(subprocess.check_output(
            ["ctest", "--test-dir", str(BUILD_DIR / "src/modules/formal_eskf"),
             "--show-only=json-v1"], text=True))["tests"]
        ACTUAL = {ENTRY["name"] for ENTRY in REGISTERED if ENTRY["name"].startswith("formal_eskf.scheduler.")}
        SELF.assertEqual(ACTUAL, EXPECTED)

    def test_flight_binary_excludes_test_objects(SELF):
        # The symbol check inspects the linked artifact; the Ninja graph checks
        # that stripping/dead-code elimination cannot hide a test-link dependency.
        SYMBOLS = subprocess.check_output(["nm", "-C", str(BUILD_DIR / "bin/px4")], text=True)
        SELF.assertIn("FormalEskf::Run()", SYMBOLS)
        SELF.assertNotIn("formal_eskf::testing::", SYMBOLS)
        GRAPH = subprocess.check_output(["ninja", "-C", str(BUILD_DIR), "-t", "graph", "px4"], text=True)
        SELF.assertNotIn("formal_eskf_module_test", GRAPH)
        SELF.assertNotIn("ModuleTest.cpp", GRAPH)
        SELF.assertNotIn("formal_eskf_scheduling_test", GRAPH)
        SELF.assertNotIn("SchedulingTest.cpp", GRAPH)
        SELF.assertNotIn("__cyg_profile_func_enter", SYMBOLS)
        SELF.assertTrue((BUILD_DIR / "formal_eskf_scheduling_test").is_file())
        SELF.assertTrue((BUILD_DIR / "formal_eskf_module_test").is_file())


if __name__ == "__main__":
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("--px4", required=True, type=Path, help="Local pinned PX4 checkout; source files are read only")
    PARSER.add_argument("--build-dir", type=Path,
                        help="Also configure/build the installed package here and inspect actual compiler/link inputs")
    ARGS = PARSER.parse_args()
    PX4_SOURCE = ARGS.px4.resolve()
    BUILD_DIR = ARGS.build_dir.resolve() if ARGS.build_dir else None
    HEAD = subprocess.check_output(["git", "-C", str(PX4_SOURCE), "rev-parse", "HEAD"], text=True).strip()
    if HEAD != PX4_COMMIT:
        PARSER.error(f"PX4 source must be at {PX4_COMMIT}")
    unittest.main(argv=[sys.argv[0]], verbosity=2)
