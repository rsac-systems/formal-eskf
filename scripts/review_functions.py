#!/usr/bin/env python3
"""Join a fresh Clang inventory to the versioned portable-library review baseline."""

import argparse
import csv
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
    RESULT = {"version": 1, "inventory": INVENTORY["fingerprint"], "profiles": PROFILES,
              "functions": FUNCTIONS, "requirements": REVERSE, "outside_review": sorted(OUTSIDE),
              "traceability": ast.digest(TRACE.read_bytes())}
    RESULT["fingerprint"] = ast.digest(ast.canonical(RESULT))
    return RESULT


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("--inventory", required=True, type=Path)
    PARSER.add_argument("--output", required=True, type=Path)
    ARGS = PARSER.parse_args()
    RESULT = queue(ARGS.inventory)
    check_outputs(ROOT, [ARGS.output], "ast")
    ast.write_output(ARGS.output, RESULT)
    print(f"Mapped {len(RESULT['functions'])} identities in {len(RESULT['profiles'])} translation units")
    print(f"Queue: {ARGS.output}")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError, TypeError) as ERROR:
        sys.exit(f"error: {ERROR}")
