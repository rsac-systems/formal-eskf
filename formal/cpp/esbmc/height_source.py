#!/usr/bin/env python3
"""Prepare pinned HeightAiding source for compositional verification.

Current producer proofs substitute qualified standard-library model names only.
The historical caller mode retains its separate conditional-reference boundary.
Neither mode changes production files or supplies automated refinement proof.
"""

import argparse
import hashlib
import json
from pathlib import Path
import sys

REPO_DIR = Path(__file__).resolve().parents[3]
PINS = {
    "include/formal_eskf/runtime/sensors/height/height_aiding.hpp": "3f3042740a2f2689c083e66ba9a8ace713ba4d9b8fb23419280935a4cd325c93",
}

# Current process producers need only qualified library-name substitution. The
# historical caller extraction retains its old pin until that caller is migrated.
MODEL_PINS = {
    "include/formal_eskf/runtime/sensors/height/height_aiding.hpp": "4a682dda2f56d7ee9447f277e5521e767297427f3466c904bfcaeff813c14ab1",
}


def library_models(TEXT):
    ORIGINAL = TEXT
    RENAMES = (("std::max", "std::formal_eskf_proof_max", 3),
               ("std::min", "std::formal_eskf_proof_min", 3),
               ("std::any_of", "std::formal_eskf_proof_any_of", 1))
    for BEFORE, AFTER, COUNT in RENAMES:
        if TEXT.count(BEFORE) != COUNT or AFTER in TEXT:
            raise ValueError(f"library binding changed: {BEFORE}")
        TEXT = TEXT.replace(BEFORE, AFTER)
    REVERSED = TEXT
    for BEFORE, AFTER, _ in RENAMES:
        REVERSED = REVERSED.replace(AFTER, BEFORE)
    if REVERSED != ORIGINAL:
        raise ValueError("library substitution changed another source token")
    return TEXT


def sha256(DATA):
    return hashlib.sha256(DATA).hexdigest()


def replace_once(TEXT, BEFORE, AFTER):
    if TEXT.count(BEFORE) != 1:
        raise ValueError(f"unexpected source fragment: {BEFORE}")
    return TEXT.replace(BEFORE, AFTER)


def generate(OUTPUT_DIR, LIBRARY_ONLY=False):
    SELECTED_PINS = MODEL_PINS if LIBRARY_ONLY else PINS
    for DIRECTORY in ("include", "integrations", "formal", "tests", "scripts", "configs"):
        if OUTPUT_DIR.resolve().is_relative_to((REPO_DIR / DIRECTORY).resolve()):
            raise ValueError("verification output must not replace source files")
    SOURCES = {}
    for NAME, EXPECTED in SELECTED_PINS.items():
        DATA = (REPO_DIR / NAME).read_bytes()
        if sha256(DATA) != EXPECTED:
            raise ValueError(f"source changed; review the verification boundary: {NAME}")
        SOURCES[Path(NAME).name] = DATA.decode()

    HEIGHT = SOURCES["height_aiding.hpp"]
    if LIBRARY_ONLY:
        HEIGHT = library_models(HEIGHT)
    else:
        HEIGHT = replace_once(HEIGHT, "source == Source::barometer ? barometer : gnss",
                              "selected_sample(source, barometer, gnss)")
        HELPER = """    static Sample const & selected_sample(Source source, Sample const & barometer, Sample const & gnss)
    {
        if (source == Source::barometer)
        {
            return barometer;
        }
        return gnss;
    }
"""
        ANCHOR = "    static constexpr std::size_t index(Source source)"
        HEIGHT = replace_once(HEIGHT, ANCHOR, HELPER + ANCHOR)

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    OUTPUTS = {"HeightAiding.hpp": HEIGHT}
    for NAME in [*OUTPUTS, "manifest.json"]:
        if (OUTPUT_DIR / NAME).is_symlink():
            raise ValueError("verification output must not follow file symlinks")
    for NAME, TEXT in OUTPUTS.items():
        (OUTPUT_DIR / NAME).write_text(TEXT)
    MANIFEST = {
        "claim": "Actual source caller with independently checked producer contracts and reviewed correspondence.",
        "source_sha256": SELECTED_PINS,
        "generator_sha256": sha256(Path(__file__).read_bytes()),
        "generated_sha256": {NAME: sha256(TEXT.encode()) for NAME, TEXT in OUTPUTS.items()},
        "transformation": (
            "Substitute only the qualified std::min/max/any_of names with scoped library models. No caller body is rewritten."
            if LIBRARY_ONLY else
            "Select the same borrowed sample through explicit returns. Keep all fields, settings, other bodies and evaluation order."
        ),
    }
    (OUTPUT_DIR / "manifest.json").write_text(json.dumps(MANIFEST, indent=2) + "\n")


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("output_dir", type=Path)
    PARSER.add_argument("--library-only", action="store_true", help="prepare current process/library bindings only")
    ARGS = PARSER.parse_args()
    try:
        generate(ARGS.output_dir, ARGS.library_only)
    except (OSError, ValueError, IndexError) as ERROR:
        print(f"error: {ERROR}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
