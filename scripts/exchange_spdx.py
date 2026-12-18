#!/usr/bin/env python3
"""Build a one-way SPDX view of a verified archive. The archive remains authoritative."""

import argparse
from pathlib import Path
import re
import sys
from urllib.parse import quote

from rdflib import Literal, Namespace

from export_spdx import CORE, SAFETY, Document, serialize
import release_evidence as archive
import run_evidence
import verify_docs
import verify_tests


def source(DOC, ROOT, NAME):
    FILE = ROOT / NAME
    if Path(NAME).is_absolute() or ".." in Path(NAME).parts or not FILE.is_file():
        raise ValueError(f"missing snapshot artifact: {NAME}")
    return DOC.artifact("source/" + quote(NAME), run_evidence.digest(FILE))


def requirements(DOC, ROOT, TEXTS):
    ERRORS = []
    IDS = verify_docs.check_requirements(TEXTS, ERRORS)
    verify_docs.check_test_families(TEXTS, ERRORS)
    MAP = archive.read(ROOT / verify_docs.MAP_FILE)
    verify_docs.check_bindings(MAP, TEXTS, IDS, ERRORS)
    if ERRORS:
        raise ValueError(ERRORS[0])
    BY_PATH = {PATH: ID for ID, PATH in IDS.items()}
    DISPOSITION = {ID: GROUP for GROUP, MEMBERS in MAP["outside_review"].items() for ID in MEMBERS}
    BINDINGS = source(DOC, ROOT, verify_docs.MAP_FILE)
    for ID, PATH in IDS.items():
        TEXT = TEXTS[PATH]
        NODE = DOC.element(ID, CORE.Requirement, ID)
        DOC.graph.add((NODE, CORE.requirementStatement, Literal(TEXT)))
        SCOPE = DISPOSITION.get(ID, "mapped for review")
        DOC.graph.add((NODE, CORE.comment, Literal("Review scope: " + SCOPE)))
        DOC.link(NODE, "hasDocumentation", source(DOC, ROOT, PATH), BINDINGS)
        PARENTS = verify_docs.links(verify_docs.field(TEXT, "Parent"))
        if not PARENTS:
            DOC.graph.add((DOC.doc, CORE.rootElement, NODE))
        for LINK in PARENTS:
            PARENT = BY_PATH[verify_docs.destination(PATH, LINK)[0]]
            DOC.link(DOC.node[PARENT], "tracedToDetail", NODE)
        for LINK in verify_docs.links(verify_docs.field(TEXT, "Uses")):
            DEPENDENCY = BY_PATH[verify_docs.destination(PATH, LINK)[0]]
            DOC.link(NODE, "dependsOn", DOC.node[DEPENDENCY])

    # Bind files at their recorded layer. Symbols and premises stay in the map and
    # source artifacts. A theorem or harness declaration supplies no execution.
    for ROW in MAP["requirements"]:
        ID = ROW["id"]
        for LAYER, REFS in ROW["references"].items():
            if LAYER not in ("cpp", "spec", "lean", "esbmc"):
                raise ValueError(f"unknown binding layer: {LAYER}")
            if not REFS:
                continue
            FILES = {}
            for REF in REFS:
                PATH = REF["file"]
                if PATH not in FILES:
                    FILES[PATH] = source(DOC, ROOT, PATH)
                    if PATH not in TEXTS:
                        TEXTS[PATH] = (ROOT / PATH).read_text()
                if not REF["symbol"] or REF["symbol"] not in TEXTS[PATH]:
                    raise ValueError(f"stale binding: {ID} {PATH}")
            if LAYER in ("lean", "esbmc"):
                NAME = ID + "/" + LAYER
                DEF = definition(DOC, ID, NAME, "analysis", "Declared bindings only. See map for symbols and limits.")
                DOC.link(DEF, "hasDocumentation", BINDINGS, *FILES.values())
            else:
                for PATH, ARTIFACT in FILES.items():
                    IMPLEMENTS = LAYER == "cpp" and PATH.startswith(("include/", "apps/", "examples/"))
                    DOC.link(DOC.node[ID], "implementedBy" if IMPLEMENTS else "hasDocumentation", ARTIFACT)
    return IDS


def definition(DOC, ID, NAME, METHOD, SCOPE):
    DEF = DOC.element("definition/" + NAME, SAFETY.RequirementVerification, NAME)
    DOC.graph.add((DEF, SAFETY.verificationMethod, SAFETY["VerificationType/" + METHOD]))
    DOC.graph.add((DEF, SAFETY.verificationRationale, Literal(SCOPE)))
    DOC.link(DOC.node[ID], "verifiedBy", DEF)
    return DEF


def test_design(DOC, ROOT, TEXTS, IDS):
    BASE = "docs/spec/verification/tests"
    INDEX = BASE + "/README.md"
    SECTION = TEXTS[INDEX].split("## Requirement and case allocation", 1)[-1].split("## What completeness")[0]
    ALLOCATIONS = {}
    for PATH, OWNERS in re.findall(r"^\| \[[^\]]+\]\(([^)]+\.md)\) \| (.+) \|", SECTION, re.M):
        NAME = verify_docs.destination(INDEX, PATH)[0]
        if NAME in ALLOCATIONS:
            raise ValueError(f"duplicate allocation: {NAME}")
        ALLOCATIONS[NAME] = set(re.findall(r"[A-Z0-9-]+", OWNERS))
    METHODS = {"Native": "test", "Partial": "test", "Analysis": "analysis", "Delegated": "other"}
    PLAN = verify_tests.read_plan(ROOT / BASE, ROOT)
    for CASE, ITEM in PLAN.items():
        PATH = ITEM["design"]
        # The longest canonical prefix distinguishes e.g. E-PRED-INS from E-PRED.
        OWNER = max((ID for ID in IDS if (CASE + "-").startswith("TC-" + ID + "-")), key=len, default=None)
        if OWNER not in ALLOCATIONS.get(PATH, set()):
            raise ValueError(f"unallocated case: {CASE}")
        ROW, = (LINE for LINE in TEXTS[PATH].splitlines() if LINE.startswith(f"| {CASE} |"))
        CLAUSE, INPUTS, EXPECTED = (X.strip() for X in ROW.split("|")[3:6])
        if not CLAUSE or not INPUTS or not EXPECTED:
            raise ValueError(f"incomplete design: {CASE}")
        DEF = definition(DOC, OWNER, CASE, METHODS[ITEM["kind"]],
                         ITEM["name"] + "\n" + CLAUSE + "\n" + ITEM["binding"])
        DOC.graph.add((DEF, SAFETY.verificationPrecondition, Literal(INPUTS)))
        DOC.graph.add((DEF, SAFETY.verificationPostcondition, Literal(EXPECTED)))
        DOC.link(DEF, "hasDocumentation", source(DOC, ROOT, PATH), source(DOC, ROOT, INDEX))
        for TEST in ITEM["sources"]:
            DOC.link(DEF, "hasTestCase", source(DOC, ROOT, TEST))
    return PLAN


def exchange(ROOT, INDEX, DIGEST, CREATED):
    EXPORTER = archive.fingerprint({NAME: run_evidence.digest(Path(__file__).with_name(NAME))
                                    for NAME in ("exchange_spdx.py", "export_spdx.py", "verify_docs.py",
                                                 "release_evidence.py", "run_evidence.py", "verify_tests.py")})
    NODE = Namespace(f"https://github.com/rsac-systems/formal-eskf#spdx/bundle/{DIGEST}/{EXPORTER}/{CREATED}/")
    DOC = Document(NODE, CREATED, EXPORTER, "formal-eskf verification records")
    DOC.graph.add((DOC.doc, CORE.comment, Literal("Source revision " + INDEX["revision"])))
    TEXTS = {F.relative_to(ROOT).as_posix(): F.read_text() for F in ROOT.rglob("*.md")}
    IDS = requirements(DOC, ROOT, TEXTS)
    test_design(DOC, ROOT, TEXTS, IDS)
    return DOC.graph


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("archive", type=Path)
    PARSER.add_argument("digest", help="independently retained index SHA-256")
    PARSER.add_argument("model", type=Path)
    PARSER.add_argument("created", help="UTC document time, YYYY-MM-DDTHH:MM:SSZ")
    PARSER.add_argument("--check", type=Path)
    ARGS = PARSER.parse_args()
    with archive.verified(ARGS.archive, ARGS.digest) as (INDEX, ROOT):
        GRAPH = exchange(ROOT, INDEX, ARGS.digest, ARGS.created)
    DATA = serialize(GRAPH, ARGS.model)
    if ARGS.check:
        if DATA != ARGS.check.read_bytes():
            raise ValueError("exchange differs from verified archive")
        print("Exchange matches the archived definitions and pinned model.")
    else:
        sys.stdout.buffer.write(DATA)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, TypeError) as ERROR:
        sys.exit(f"error: {ERROR}")
