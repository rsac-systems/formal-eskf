"""Pin reviewed benchmark files and reproduce the S-02 assessment offline."""

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCORER = HERE.parent / "system/px4/analyze.py"


def digest(FILE):
    return hashlib.sha256(FILE.read_bytes()).hexdigest()


def inventory(ROOT, PROFILE, TOOLS):
    FILES = {}
    for FILE in sorted(ROOT.rglob("*")):
        if FILE.is_symlink():
            raise ValueError(f"Linked benchmark artifact: {FILE}")
        if FILE.is_file() and FILE != ROOT / "manifest.json":
            FILES[str(FILE.relative_to(ROOT))] = digest(FILE)
    if not FILES:
        raise ValueError("Empty benchmark")
    return {"profile": PROFILE, "files": FILES, "tools": {T.name: digest(T) for T in (Path(__file__), *TOOLS)}}


def seal(ROOT, PROFILE, TOOLS):
    RECORD = inventory(ROOT, PROFILE, TOOLS)
    MANIFEST = ROOT / "manifest.json"
    with MANIFEST.open("x") as OUT:
        json.dump(RECORD, OUT, indent=2, sort_keys=True)
        OUT.write("\n")
    return digest(MANIFEST)


def verify(ROOT, PIN, PROFILE, TOOLS):
    MANIFEST = ROOT / "manifest.json"
    if MANIFEST.is_symlink() or digest(MANIFEST) != PIN:
        raise ValueError("Manifest differs from the external SHA-256 pin")
    if json.loads(MANIFEST.read_bytes()) != inventory(ROOT, PROFILE, TOOLS):
        raise ValueError("Benchmark files or evaluator differ from the pinned inventory")


def assess_s02(SOURCE, OUTPUT):
    FLIGHT = json.loads((SOURCE / "flight.json").read_bytes())
    if FLIGHT["scenario_id"] != "S-02" or FLIGHT["scenario"] != "gnss-recovery" or len(FLIGHT["ulogs"]) != 1:
        raise ValueError("Expected one S-02 GNSS recovery flight")
    LOG = Path(FLIGHT["ulogs"][0])
    if LOG.is_absolute() or ".." in LOG.parts or LOG.suffix != ".ulg":
        raise ValueError("Invalid flight log path")
    for NAME in (Path("flight.json"), Path("provenance.json"), LOG):
        if not (SOURCE / NAME).resolve().is_relative_to(SOURCE.resolve()):
            raise ValueError("Input outside flight directory")
        (OUTPUT / NAME).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(SOURCE / NAME, OUTPUT / NAME)
    # Never trust a saved verdict or overwrite the original flight assessment.
    subprocess.run([sys.executable, str(SCORER), str(OUTPUT)], check=True, stdout=subprocess.DEVNULL)
    RESULT = json.loads((OUTPUT / "analysis.json").read_bytes())
    if (
        RESULT["result"] != "pass"
        or not RESULT["checks"]
        or not all(RESULT["checks"].values())
        or RESULT["analyzer_sha256"] != digest(SCORER)
    ):
        raise ValueError("Unqualified S-02 result")
    # Plot rendering depends on host fonts and is not part of the numerical oracle.
    (OUTPUT / "flight.png").unlink()


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    ACTIONS = PARSER.add_subparsers(dest="action", required=True)
    FREEZE = ACTIONS.add_parser("freeze", help="Copy and reassess a flight in a fresh directory")
    FREEZE.add_argument("flight", type=Path)
    FREEZE.add_argument("baseline", type=Path)
    CHECK = ACTIONS.add_parser("check", help="Verify a separately retained pin and rescore its inputs")
    CHECK.add_argument("baseline", type=Path)
    CHECK.add_argument("--sha256", required=True)
    ARGS = PARSER.parse_args()
    ROOT = ARGS.baseline
    if ARGS.action == "freeze":
        ROOT.mkdir(parents=True)
        assess_s02(ARGS.flight, ROOT)
        print(seal(ROOT, "S-02", [SCORER]))
        return

    verify(ROOT, ARGS.sha256, "S-02", [SCORER])
    with tempfile.TemporaryDirectory() as TEMP:
        assess_s02(ROOT, Path(TEMP))
        if digest(Path(TEMP) / "analysis.json") != digest(ROOT / "analysis.json"):
            raise ValueError("S-02 result differs from the pinned assessment")
    print("[Pass] S-02 inputs, scorer and assessment reproduced")


if __name__ == "__main__":
    try:
        main()
    except (KeyError, OSError, ValueError, subprocess.CalledProcessError) as ERROR:
        sys.exit(f"[Fail] {ERROR}")
