#!/usr/bin/env python3
"""Join a fresh Clang inventory to the versioned portable-library review baseline."""

import argparse
import csv
from itertools import product
import json
import sys
from pathlib import Path

import inventory_cpp as ast
from output_paths import check_outputs

ROOT = Path(__file__).resolve().parents[1]
REVIEW = ROOT / "formal/agent-review"
BASELINE = REVIEW / "function-map.tsv"
TRACE = REVIEW / "traceability-map.json"
COLUMNS = ["header", "name", "identity", "role", "requirements"]
ROLES = {"direct", "supporting", "infrastructure", "excluded", "unclassified"}


def catalog():
    TRACE_MAP = json.loads(TRACE.read_text())
    MAPPED = {ROW["id"] for ROW in TRACE_MAP["requirements"]}
    OUTSIDE = {KEY for IDS in TRACE_MAP["outside_review"].values() for KEY in IDS}
    return MAPPED, OUTSIDE


def read_bindings(PATH, IDS):
    BINDINGS = {}
    with PATH.open(encoding="utf-8", newline="") as FILE:
        ROWS = csv.DictReader(FILE, delimiter="\t")
        if ROWS.fieldnames != COLUMNS:
            raise ValueError("invalid function map columns")
        for ROW in ROWS:
            KEY, ROLE = ROW["identity"], ROW["role"]
            if None in ROW or not all(ROW.values()) or ROLE not in ROLES or KEY in BINDINGS:
                raise ValueError(f"invalid or duplicate binding at {PATH}:{ROWS.line_num}")
            if ROLE in {"excluded", "unclassified"}:
                ROW["reason"] = ROW["requirements"].strip()
                if not ROW["reason"] or ROW["reason"].split()[0] in IDS:
                    raise ValueError(f"expected a disposition reason for {KEY}")
                ROW["requirements"] = []
            else:
                LINKS = ROW["requirements"].split()
                if not LINKS or len(LINKS) != len(set(LINKS)) or set(LINKS) - IDS:
                    raise ValueError(f"invalid requirements for {KEY}: {LINKS}")
                ROW["requirements"] = LINKS
            BINDINGS[KEY] = ROW
    return BINDINGS


def join(INVENTORY, BINDINGS, IDS):
    UNITS = {U["id"]: U for U in INVENTORY["translation_units"]}
    REVERSE = {ID: [] for ID in sorted(IDS)}
    FUNCTIONS = {}
    for ITEM in INVENTORY["functions"]:
        KEY = ast.digest(ITEM["id"].encode())[:20]
        if KEY in FUNCTIONS:
            raise ValueError(f"duplicate or colliding identity: {KEY}")
        DECLS = ITEM["declarations"]
        LOCATION = next((D for D in DECLS if D["definition"]), DECLS[0])
        HEADER = str(Path(LOCATION["file"]).relative_to("include/formal_eskf").with_suffix(""))
        NAME = ITEM["name"].split("<")[0]
        ROW = BINDINGS.get(KEY)
        if not ROW or (ROW["header"], ROW["name"]) != (HEADER, NAME):
            raise ValueError(f"unbound or moved function: {KEY} {HEADER} {NAME}")
        PROFILES = sorted({ID for D in DECLS for ID in D["translation_units"]})
        if not PROFILES or not set(PROFILES).issubset(UNITS):
            raise ValueError(f"missing translation unit for {KEY}")
        FUNCTIONS[KEY] = dict(ROW, id=ITEM["id"], signature=ITEM["signatures"],
                              file=LOCATION["file"], line=LOCATION["line"], profiles=PROFILES)
        for ID in ROW["requirements"]:
            REVERSE[ID].append(KEY)
    STALE = BINDINGS.keys() - FUNCTIONS.keys()
    if STALE:
        raise ValueError(f"{len(STALE)} missing identities, first: {min(STALE)}")
    return FUNCTIONS, REVERSE


def layer_gaps(REFERENCES, PATH=REVIEW / "open-layers.tsv"):
    MISSING = {(ID, LAYER) for ID, LAYERS in REFERENCES.items()
               for LAYER in ("spec", "cpp", "lean", "esbmc") if not LAYERS[LAYER]}
    with PATH.open(encoding="utf-8", newline="") as FILE:
        READER = csv.DictReader(FILE, delimiter="\t")
        if READER.fieldnames != ["requirement", "layer", "applicability", "obligation"]:
            raise ValueError("invalid layer disposition columns")
        ROWS = list(READER)
    for ROW in ROWS:
        KEY = ROW["requirement"], ROW["layer"]
        if (None in ROW or not all(ROW.values()) or KEY not in MISSING
                or ROW["applicability"] not in ("required", "pending")
                or not ROW["obligation"].strip()):
            raise ValueError(f"invalid or duplicate layer disposition: {KEY}")
        MISSING.remove(KEY)
    if MISSING:
        raise ValueError(f"missing layer disposition: {min(MISSING)}")
    return ROWS


def check_profiles(PROFILES):
    CORE = ("ESKF_QUAT_APPROX", "ESKF_RESET_APPROX", "ESKF_MAG_TILT", "ESKF_CODEGEN")
    SWITCHES = {"-D" + K for K in (*CORE, "ESKF_ZUPT")}
    COMBINATIONS = set(product("01", repeat=4))
    SEQUENCES, SESSIONS = {}, {}
    for U in PROFILES.values():
        SOURCE = U["file"]
        if SOURCE != "tests/core/test_sequence.cpp" and not SOURCE.startswith("tests/runtime/session/"):
            continue
        # Only the controlled switches may differ. Retain backend, compiler,
        # target, include order and floating-point flags in the comparison.
        FLAGS = tuple(A for A in U["arguments"] if A.partition("=")[0] not in SWITCHES)
        BUILD = (U["compiler"], FLAGS)
        BITS = tuple(U["macros"][K] for K in CORE)
        if BITS not in COMBINATIONS:
            continue
        if SOURCE == "tests/core/test_sequence.cpp":
            SEQUENCES.setdefault(BUILD, set()).add(BITS)
        else:
            SESSIONS.setdefault((BUILD, SOURCE, BITS), set()).add(U["macros"]["ESKF_ZUPT"])
    for (BUILD, _, _), VALUES in SESSIONS.items():
        if {"0", "1"} <= VALUES and SEQUENCES.get(BUILD) == COMBINATIONS:
            return
    raise ValueError("need all core algorithm combinations and both ZUPT settings for one session source "
                     "under the same build flags and compiler")


def queue(PATH):
    INVENTORY = json.loads(PATH.read_text())
    ast.validate_snapshot(ROOT, INVENTORY)
    if INVENTORY["version"] != 1 or not all(F["parsed"] for F in INVENTORY["files"]):
        raise ValueError("need a complete AST of the portable headers")
    MAPPED, OUTSIDE = catalog()
    BINDINGS = read_bindings(BASELINE, MAPPED | OUTSIDE)
    FUNCTIONS, REVERSE = join(INVENTORY, BINDINGS, MAPPED | OUTSIDE)
    PROFILES = {U["id"]: {K: U[K] for K in ("file", "macros", "arguments", "compiler")}
                for U in INVENTORY["translation_units"]}
    check_profiles(PROFILES)
    REFERENCES = {R["id"]: R["references"] for R in json.loads(TRACE.read_text())["requirements"]}
    FILES = {REF["file"] for LAYERS in REFERENCES.values() for REFS in LAYERS.values() for REF in REFS}
    FILES.update(F["file"] for F in FUNCTIONS.values())
    RESULT = {"version": 2, "open_layers": layer_gaps(REFERENCES),
              "evidence": {P: ast.digest((ROOT / P).read_bytes()) for P in sorted(FILES)},
              "references": REFERENCES, "inventory": INVENTORY["fingerprint"], "profiles": PROFILES,
              "functions": FUNCTIONS, "requirements": REVERSE, "outside_review": sorted(OUTSIDE),
              "traceability": ast.digest(TRACE.read_bytes())}
    RESULT["fingerprint"] = ast.digest(ast.canonical(RESULT))
    return RESULT


def unique_fields(PAIRS):
    RECORD = dict(PAIRS)
    if len(RECORD) != len(PAIRS):
        raise ValueError("duplicate function report field")
    return RECORD


def validate_report(QUEUE, REPORT):
    if REPORT["fingerprint"] != QUEUE["fingerprint"]:
        raise ValueError("stale function review")
    REMAINING = dict(QUEUE["functions"])
    # Adapter-owned obligations can have no portable declaration. An
    # all-PASS function list must not erase their open method decisions.
    STATUS = 2 if QUEUE["open_layers"] else 0
    for ROW in REPORT["reviews"]:
        RESULT = ROW["result"]
        if RESULT not in {"PASS", "NUMERICAL", "GAP", "MISMATCH"} or not ROW["reason"].strip():
            raise ValueError("missing disposition or reason")
        CITATIONS = ROW["evidence"]
        if (not isinstance(CITATIONS, list) or len(set(CITATIONS)) != len(CITATIONS)
                or set(CITATIONS) - QUEUE["evidence"].keys()):
            raise ValueError("invalid review evidence")
        if not isinstance(ROW["functions"], list) or not ROW["functions"]:
            raise ValueError("empty function group")
        for KEY in ROW["functions"]:
            ITEM = REMAINING.pop(KEY, None)
            if not ITEM:
                raise ValueError(f"unknown or duplicate function: {KEY}")
            if ROW["profiles"] != ITEM["profiles"] or ROW["requirements"] != ITEM["requirements"]:
                raise ValueError(f"incorrect profiles or requirements for {KEY}")
            if ITEM["file"] not in CITATIONS:
                raise ValueError(f"missing source citation for {KEY}")
            if RESULT in {"PASS", "NUMERICAL"}:
                if not ITEM["requirements"]:
                    raise ValueError(f"no reviewed obligation for {KEY}")
                for ID in ITEM["requirements"]:
                    LAYERS = QUEUE["references"].get(ID)
                    if not LAYERS or any(not any(R["file"] in CITATIONS for R in LAYERS[L])
                                         for L in ("cpp", "spec", "lean", "esbmc")):
                        raise ValueError(f"missing mapped layer for {KEY} {ID}")
        if RESULT == "MISMATCH":
            STATUS = 1
        elif RESULT != "PASS" and STATUS == 0:
            STATUS = 2
    if REMAINING:
        raise ValueError(f"missing review for {len(REMAINING)} functions, first: {min(REMAINING)}")
    return STATUS


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("--inventory", required=True, type=Path)
    ACTION = PARSER.add_mutually_exclusive_group(required=True)
    ACTION.add_argument("--output", type=Path)
    ACTION.add_argument("--report", type=Path)
    ARGS = PARSER.parse_args()
    RESULT = queue(ARGS.inventory)
    if ARGS.report:
        STATUS = validate_report(RESULT, json.loads(ARGS.report.read_text(), object_pairs_hook=unique_fields))
        print(f"Open method obligations: {len(RESULT['open_layers'])}")
        print("Function review coverage complete. Result:", {0: "PASS", 1: "MISMATCH", 2: "INCOMPLETE"}[STATUS])
        return STATUS
    check_outputs(ROOT, [ARGS.output], "ast")
    ast.write_output(ARGS.output, RESULT)
    print(f"Mapped {len(RESULT['functions'])} identities in {len(RESULT['profiles'])} translation units")
    print(f"Queue: {ARGS.output}")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as ERROR:
        sys.exit(f"error: {ERROR}")
