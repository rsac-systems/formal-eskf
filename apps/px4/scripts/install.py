#!/usr/bin/env python3
"""Copy a self-contained formal-eskf module into pinned PX4, or export a package."""

import argparse
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import shutil
import subprocess
import sys
import tempfile


PX4_COMMIT = "54f0455ffcd755534539a7cf33a09a20bf71d29d"
MODULE = "src/modules/formal_eskf"
BOARD = "boards/px4/sitl/formal_eskf.px4board"
RECEIPT = f"{MODULE}/package-manifest.json"
SCRIPT_DIR = Path(__file__).resolve().parent
MODULE_FILES = (
    "CMakeLists.txt", "FormalEskf.cpp", "FormalEskf.hpp",
    "FormalEskfOutput.cpp", "DeploymentProfile.hpp",
    "DeploymentConfig.hpp",
    "InnovationRatio.hpp",
    "Kconfig", "formal_eskf_params.c",
)
HEADER_SUFFIXES = (".h", ".hpp", ".hxx", ".inl", ".tpp")


def digest(DATA):
    return hashlib.sha256(DATA).hexdigest()


def git(PX4, *ARGS, INPUT=None):
    return subprocess.run(["git", "-C", str(PX4), *ARGS], input=INPUT, capture_output=True)


def owned_path(NAME):
    PARTS = PurePosixPath(NAME)
    if (PARTS.is_absolute() or ".." in PARTS.parts or str(PARTS) != NAME
            or not (NAME.startswith(MODULE + "/") or NAME == BOARD)
            or NAME == RECEIPT):
        raise ValueError(f"Invalid package path: {NAME}")
    return NAME


def load_exported_package():
    """Validate an export before using its payload or host patch."""
    PATCH = (SCRIPT_DIR / "px4-v1.16.2.patch").read_bytes()
    MANIFEST = json.loads((SCRIPT_DIR / "manifest.json").read_text())
    if MANIFEST["schema_version"] != 1 or MANIFEST["px4_commit"] != PX4_COMMIT:
        raise ValueError("Unsupported package version or PX4 revision")
    FILES = {owned_path(NAME): (SCRIPT_DIR / "overlay" / NAME).read_bytes()
             for NAME in MANIFEST["files"]}
    if any(digest(DATA) != MANIFEST["files"][NAME] for NAME, DATA in FILES.items()):
        raise ValueError("Exported package content does not match its manifest")
    if digest(PATCH) != MANIFEST["patch_sha256"]:
        raise ValueError("Exported PX4 patch does not match its manifest")
    return MANIFEST, FILES, PATCH


def configure_module(REPO_DIR, CONFIG_DATA):
    """Generate a deployment header from a stable snapshot of the selected config."""
    with tempfile.TemporaryDirectory(prefix="formal-eskf-config-") as TEMP:
        SNAPSHOT = Path(TEMP) / ".config"
        SNAPSHOT.write_bytes(CONFIG_DATA)
        RESULT = subprocess.run(
            [sys.executable, str(REPO_DIR / "scripts/configure.py"), "px4-header", "--config", str(SNAPSHOT)],
            capture_output=True,
        )
    if RESULT.returncode:
        raise ValueError(RESULT.stderr.decode().strip())
    return RESULT.stdout


def collect_sources(CONFIG):
    """Map repository sources to their installed PX4 paths."""
    APP_DIR = SCRIPT_DIR.parent
    REPO_DIR = APP_DIR.parents[1]
    PATCH = (APP_DIR / "patches/px4-v1.16.2.patch").read_bytes()
    FILES = {f"{MODULE}/{NAME}": (APP_DIR / "module" / NAME).read_bytes() for NAME in MODULE_FILES}
    for NAME in (
        "ModuleTest.cpp", "ModuleTest.hpp", "ConsumerTest.cpp", "ConfigurationTest.cpp", "LifecycleTest.cpp",
        "InputTest.cpp", "TimingTest.cpp", "ImuTest.cpp", "ProfileTest.cpp", "GnssTest.cpp", "HeightTest.cpp",
        "MagneticTest.cpp", "GravityTest.cpp", "DiagnosticsTest.cpp", "FailureTest.cpp",
        "SchedulingTest.cpp", "SchedulingProbe.cpp", "SchedulingProbe.hpp",
    ):
        FILES[f"{MODULE}/tests/{NAME}"] = (REPO_DIR / "tests/integration/px4" / NAME).read_bytes()
    FILES[f"{MODULE}/tests/support/test_support.hpp"] = (REPO_DIR / "tests/support/test_support.hpp").read_bytes()
    if CONFIG is not None:
        CONFIG_DATA = CONFIG.read_bytes()
        FILES[f"{MODULE}/DeploymentConfig.hpp"] = configure_module(REPO_DIR, CONFIG_DATA)
        FILES[f"{MODULE}/configuration.config"] = CONFIG_DATA
    PROFILE_HASH = digest(FILES[f"{MODULE}/DeploymentConfig.hpp"])
    PROFILE_ID = PROFILE_HASH[:16]
    FILES[f"{MODULE}/DeploymentConfig.hpp"] += (
        f"\n#define ESKF_CFG_CONFIGURATION_ID 0x{PROFILE_ID}ULL\n".encode())
    for FILE in sorted((REPO_DIR / "include/formal_eskf").rglob("*")):
        if FILE.is_file() and FILE.suffix in HEADER_SUFFIXES and not FILE.name.startswith("."):
            FILES[f"{MODULE}/core/include/{FILE.relative_to(REPO_DIR / 'include').as_posix()}"] = FILE.read_bytes()
    FILES[f"{MODULE}/core/LICENSE"] = (REPO_DIR / "LICENSE").read_bytes()
    FILES[BOARD] = (APP_DIR / "configs/formal_eskf.px4board").read_bytes()
    REVISION = git(REPO_DIR, "rev-parse", "HEAD")
    STATUS = git(REPO_DIR, "status", "--porcelain")
    MANIFEST = {
        "schema_version": 1,
        "px4_commit": PX4_COMMIT,
        "formal_eskf_commit": REVISION.stdout.decode().strip() if REVISION.returncode == 0 else None,
        "formal_eskf_dirty": bool(STATUS.stdout) if STATUS.returncode == 0 else None,
        "patch_sha256": digest(PATCH),
        "configuration_sha256": PROFILE_HASH,
        "configuration_id": PROFILE_ID,
        "files": {NAME: digest(DATA) for NAME, DATA in sorted(FILES.items())},
    }
    return MANIFEST, FILES, PATCH


def source_package(CONFIG=None):
    if (SCRIPT_DIR / "manifest.json").exists():
        if CONFIG is not None:
            raise ValueError("Configure the package in the source repository before export")
        return load_exported_package()
    return collect_sources(CONFIG)


def json_bytes(VALUE):
    return (json.dumps(VALUE, indent=2, sort_keys=True) + "\n").encode()


def export_package(OUTPUT, MANIFEST, FILES, PATCH):
    # A fresh directory prevents overwriting a source checkout or previous export.
    OUTPUT.mkdir(parents=True, exist_ok=False)
    for NAME, DATA in FILES.items():
        DEST = OUTPUT / "overlay" / NAME
        DEST.parent.mkdir(parents=True, exist_ok=True)
        DEST.write_bytes(DATA)
    (OUTPUT / "manifest.json").write_bytes(json_bytes(MANIFEST))
    (OUTPUT / "px4-v1.16.2.patch").write_bytes(PATCH)
    shutil.copy2(Path(__file__), OUTPUT / "install.py")
    (OUTPUT / "README.txt").write_text(
        "Self-contained formal-eskf PX4 package\n\n"
        "Requires PX4 v1.16.2 at " + PX4_COMMIT + ".\n"
        "Install: python3 install.py --px4 /path/to/PX4-Autopilot\n"
        "Build: make -C /path/to/PX4-Autopilot px4_sitl_formal_eskf -j2\n"
        "The original formal-eskf checkout is not required.\n"
    )
    print(f"Exported {len(FILES)} files to {OUTPUT}")


def destination(PX4, NAME):
    DEST = PX4 / NAME
    for PART in (DEST, *DEST.parents):
        if PART == PX4:
            break
        if PART.is_symlink():
            raise ValueError(f"Refusing a symlink in destination: {PART}")
    if DEST.exists() and not DEST.is_file():
        raise ValueError(f"Expected a regular file: {DEST}")
    return DEST


def validate_checkout(PX4):
    TOP = git(PX4, "rev-parse", "--show-toplevel")
    HEAD = git(PX4, "rev-parse", "HEAD")
    if TOP.returncode or Path(TOP.stdout.decode().strip()).resolve() != PX4:
        raise ValueError("--px4 must name the root of a PX4 Git checkout")
    if HEAD.stdout.decode().strip() != PX4_COMMIT:
        raise ValueError(f"PX4 must be at {PX4_COMMIT}; existing work was preserved")


def check_owned_files(PX4, MANIFEST, FILES, CHECK=False):
    """Preflight every managed destination before any mutation."""
    MARKER = destination(PX4, RECEIPT)
    PREVIOUS = json.loads(MARKER.read_text()) if MARKER.exists() else {"files": {}}
    OLD_FILES = {owned_path(NAME): HASH for NAME, HASH in PREVIOUS["files"].items()}
    # Only previously managed files may be replaced or removed. Preserve edits.
    for NAME in set(FILES) | set(OLD_FILES):
        DEST = destination(PX4, NAME)
        if not CHECK and DEST.exists():
            CURRENT = digest(DEST.read_bytes())
            if CURRENT not in (OLD_FILES.get(NAME), MANIFEST["files"].get(NAME)):
                raise ValueError(f"Local changes or unowned file at {DEST}; move or reconcile it first")
    for FILE in (PX4 / MODULE).rglob("*"):
        NAME = FILE.relative_to(PX4).as_posix()
        if FILE.is_symlink() or (FILE.is_file() and NAME not in FILES and NAME not in OLD_FILES and NAME != RECEIPT):
            raise ValueError(f"Unmanaged file in module: {FILE}")

    return MARKER, PREVIOUS, OLD_FILES


def prepare_host_files(PX4, PATCH, PREVIOUS, CHECK=False):
    """Build the exact patched baseline and preserve local edits on package upgrades."""
    LIST = git(PX4, "apply", "--numstat", "-", INPUT=PATCH)
    if LIST.returncode:
        raise ValueError("Invalid PX4 host patch: " + LIST.stderr.decode())
    NAMES = [LINE.split("\t", 2)[2] for LINE in LIST.stdout.decode().splitlines()]
    FILES = {}
    with tempfile.TemporaryDirectory(prefix="formal-eskf-host-patch-") as TEMP:
        ROOT = Path(TEMP)
        BASELINES = {}
        for NAME in NAMES:
            PARTS = PurePosixPath(NAME)
            if PARTS.is_absolute() or ".." in PARTS.parts or str(PARTS) != NAME:
                raise ValueError(f"Invalid host patch path: {NAME}")
            BASE = git(PX4, "show", f"{PX4_COMMIT}:{NAME}")
            if BASE.returncode:
                raise ValueError(f"Host patch must modify an existing pinned file: {NAME}")
            BASELINES[NAME] = BASE.stdout
            FILE = ROOT / NAME
            FILE.parent.mkdir(parents=True, exist_ok=True)
            FILE.write_bytes(BASE.stdout)
        # Inside a checkout, git apply silently skips paths outside the current
        # subdirectory. Treat the scratch tree as the root even with a local TMPDIR.
        ENV = dict(os.environ, GIT_CEILING_DIRECTORIES=str(ROOT.resolve().parent))
        RESULT = subprocess.run(["git", "apply", "-"], cwd=ROOT, env=ENV, input=PATCH, capture_output=True)
        if RESULT.returncode:
            raise ValueError("PX4 host patch does not match the pin: " + RESULT.stderr.decode())
        for NAME in NAMES:
            DATA = (ROOT / NAME).read_bytes()
            if DATA == BASELINES[NAME]:
                raise ValueError(f"PX4 host patch left the pinned file unchanged: {NAME}")
            DEST = destination(PX4, NAME)
            ALLOWED = (digest(BASELINES[NAME]), digest(DATA), PREVIOUS.get("host_files", {}).get(NAME))
            if not CHECK and (not DEST.is_file() or digest(DEST.read_bytes()) not in ALLOWED):
                raise ValueError(f"Local changes or conflicting PX4 host patch at {NAME}; existing work was preserved")
            FILES[NAME] = DATA
    if PREVIOUS.get("host_files", {}).keys() - FILES.keys():
        raise ValueError("Removing a previously managed host patch requires explicit reconciliation")
    return FILES


def install_package(PX4, MANIFEST, FILES, PATCH, CHECK):
    validate_checkout(PX4)
    MARKER, PREVIOUS, OLD_FILES = check_owned_files(PX4, MANIFEST, FILES, CHECK)
    HOST_FILES = prepare_host_files(PX4, PATCH, PREVIOUS, CHECK)
    RECEIPT_DATA = {**MANIFEST, "host_files": {NAME: digest(DATA) for NAME, DATA in HOST_FILES.items()}}
    if CHECK:
        DIFFERENCES = []
        if not MARKER.exists():
            DIFFERENCES.append("missing installation receipt")
        else:
            for KEY in sorted(PREVIOUS.keys() | RECEIPT_DATA.keys()):
                if KEY not in PREVIOUS or KEY not in RECEIPT_DATA or PREVIOUS[KEY] != RECEIPT_DATA[KEY]:
                    DIFFERENCES.append(f"receipt {KEY}")
        for GROUP, EXPECTED in (("payload", FILES), ("host", HOST_FILES)):
            for NAME, DATA in sorted(EXPECTED.items()):
                DEST = PX4 / NAME
                if not DEST.is_file() or DEST.read_bytes() != DATA:
                    DIFFERENCES.append(f"{GROUP} {NAME}")
        if DIFFERENCES:
            raise ValueError("Installed package differs from this source/export:\n  " + "\n  ".join(DIFFERENCES))
        print(f"Verified {len(FILES)} installed files and PX4 host patch")
        return

    for NAME, DATA in HOST_FILES.items():
        if (PX4 / NAME).read_bytes() != DATA:
            (PX4 / NAME).write_bytes(DATA)
    for NAME in OLD_FILES.keys() - FILES.keys():
        (PX4 / NAME).unlink(missing_ok=True)
    for NAME, DATA in FILES.items():
        DEST = PX4 / NAME
        if not DEST.exists() or DEST.read_bytes() != DATA:
            DEST.parent.mkdir(parents=True, exist_ok=True)
            DEST.write_bytes(DATA)
    MARKER.write_bytes(json_bytes(RECEIPT_DATA))
    print(f"Installed {len(FILES)} files into {PX4}")
    print(f"Build: make -C {PX4} px4_sitl_formal_eskf -j2")


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    TARGET = PARSER.add_mutually_exclusive_group(required=True)
    TARGET.add_argument("--px4", type=Path, help="Pinned PX4 Git checkout to install into")
    TARGET.add_argument("--export", type=Path, help="New directory for a relocatable package")
    PARSER.add_argument("--check", action="store_true", help="Verify an existing --px4 installation without writing")
    PARSER.add_argument("--config", type=Path, help="Apply a menuconfig .config when packaging from the source repository")
    ARGS = PARSER.parse_args()
    if ARGS.check and not ARGS.px4:
        PARSER.error("--check requires --px4")
    try:
        MANIFEST, FILES, PATCH = source_package(ARGS.config.resolve() if ARGS.config else None)
        if ARGS.export:
            export_package(ARGS.export.resolve(), MANIFEST, FILES, PATCH)
        else:
            install_package(ARGS.px4.resolve(), MANIFEST, FILES, PATCH, ARGS.check)
    except (OSError, ValueError, KeyError) as ERROR:
        print(f"error: {ERROR}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
