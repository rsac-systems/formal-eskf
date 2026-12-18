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


def fault_tree_inputs(ROOT, BASE, BASELINE, CASES):
    EVALUATOR = ".agents/skills/analyze-fta/scripts/check_fta.py"
    MODEL = BASE + "/model.json"
    REPORT = BASE + "/evaluation.json"
    TREES = archive.read(ROOT / MODEL)
    EVALUATION = archive.read(ROOT / REPORT)
    IDS = [TREE["id"] for TREE in TREES["trees"]]
    if (TREES["baseline_commit"] != BASELINE or sorted(IDS) != sorted(CASES)
            or EVALUATION["trees"].keys() != CASES or EVALUATION["truncated"] is not False
            or EVALUATION["model_sha256"] != run_evidence.digest(ROOT / MODEL)
            or EVALUATION["evaluator_sha256"] != run_evidence.digest(ROOT / EVALUATOR)):
        raise ValueError("fault tree evaluation differs from model, evaluator, cases or baseline")
    return [MODEL, REPORT, EVALUATOR]


def safety_records(DOC, ROOT, TEXTS, IDS):
    # Link explicit case references only. Family membership gives no mitigation credit.
    BY_PATH = {PATH: ID for ID, PATH in IDS.items()}
    for GROUP in ("fha", "fmea", "fta"):
        BASE = "docs/analysis/" + GROUP
        INVENTORY = "docs/analysis/scenarios/" + GROUP + ".md"
        INPUTS = BASE + "/inputs.json"
        ACTIONS = BASE + "/actions.md"
        BASELINE = archive.read(ROOT / INPUTS)["baseline_commit"]
        if not re.fullmatch("[0-9a-f]{40}", BASELINE):
            raise ValueError(f"invalid {GROUP} assessment baseline")
        PATHS = [P for P in TEXTS if P.startswith(BASE + "/cases/")]
        CASES = {Path(PATH).stem.upper(): PATH for PATH in PATHS}
        if len(CASES) != len(PATHS):
            raise ValueError(f"duplicate {GROUP} case")
        SHARED = [BASE + "/README.md", INPUTS, ACTIONS, INVENTORY, "docs/analysis/scenarios/baseline.md"]
        if GROUP == "fta":
            SHARED.extend(fault_tree_inputs(ROOT, BASE, BASELINE, CASES.keys()))
        RECORDS = [source(DOC, ROOT, PATH) for PATH in SHARED]
        FAMILIES = set(re.findall(r'<a id="(' + GROUP + r'-c\d+)">', TEXTS[INVENTORY]))
        COVERED = set()
        for ID, PATH in sorted(CASES.items()):
            TEXT = TEXTS[PATH]
            LINKS = [verify_docs.destination(PATH, L) for L in verify_docs.links(TEXT)]
            REFS = {BY_PATH[P] for P, _ in LINKS if P in BY_PATH}
            TASKS = {A for P, A in LINKS if P == ACTIONS and A}
            MATCH = re.fullmatch("(" + GROUP + r"-c[0-9]+)(?:-[0-9]+)?", ID.lower())
            if not MATCH:
                raise ValueError(f"invalid {GROUP} case: {ID}")
            FAMILY = MATCH[1]
            STATUS = re.search(r"^\*\*Status:\*\* (.+)$", TEXT, re.M)
            if (not TEXT.startswith("# " + ID + ":") or not STATUS or not REFS or not TASKS
                    or not TASKS <= verify_docs.anchors(TEXTS[ACTIONS])
                    or (INVENTORY, FAMILY) not in LINKS):
                raise ValueError(f"missing or inconsistent safety lineage: {ID}")
            COVERED.add(FAMILY)
            CASE = source(DOC, ROOT, PATH)
            NOTE = f"{ID} at assessment baseline {BASELINE}. {STATUS[1]} Actions: {', '.join(sorted(TASKS))}"
            DOC.graph.add((CASE, CORE.comment, Literal(NOTE)))
            DOC.link(CASE, "hasDocumentation", *RECORDS)
            for REQ in REFS:
                DOC.link(DOC.node[REQ], "hasDocumentation", CASE)
        if not FAMILIES or COVERED != FAMILIES:
            raise ValueError(f"inconsistent {GROUP} case families")


def observations(DOC, ARCHIVE, INDEX, DIGEST, PLAN):
    RUN = ARCHIVE / "run"
    HASHES = archive.read(RUN / "manifest.json")["artifacts"]

    def artifact(NAME):
        return DOC.artifact("run/" + NAME, HASHES[NAME])

    RECORD = DOC.artifact("index.json", DIGEST)
    MANIFEST = DOC.artifact("run/manifest.json", INDEX["manifest"])
    DOC.link(DOC.doc, "hasDocumentation", RECORD)
    DOC.graph.add((RECORD, CORE.comment, Literal(
        f"Recorded {INDEX['kind']} run: {INDEX['result']}, exit {INDEX['exit_code']}, {INDEX['elapsed_ns']} ns.")))
    COMMON = [RECORD, MANIFEST, artifact("source.json"), artifact("tools.json")]
    DOC.link(RECORD, "hasDocumentation", *COMMON[1:])
    if INDEX["kind"] == "review":
        for STEP in INDEX["stages"]:
            LOG = artifact(STEP["log"])
            DOC.link(RECORD, "hasDocumentation", LOG)
            DOC.graph.add((LOG, CORE.comment, Literal(f"Exit {STEP['exit_code']}, {STEP['elapsed_seconds']} s.")))
        for NAME in ("steps.jsonl", "audit.json", "review.json", "expected-executions.tsv", "actual-executions.tsv"):
            if NAME in HASHES:
                DOC.link(RECORD, "hasDocumentation", artifact(NAME))
        return
    if "cases" not in INDEX:
        return

    REPORT = archive.read(RUN / "report.json")
    COMMON.extend(artifact(K) for K in ("native.json", "report.json", "selection.json", "ctest.json",
                                        "build.json", "configuration/CMakeCache.txt", "configuration/compile_commands.json"))
    if REPORT["additional_ctest"]:
        for NAME in ("ctest.log", "ctest.xml"):
            if NAME in HASHES:
                DOC.link(RECORD, "hasDocumentation", artifact(NAME))
    for N, (ROW, OUTCOME) in enumerate(zip(REPORT["results"], INDEX["cases"], strict=True)):
        ID = ROW["id"]
        if ID not in PLAN or PLAN[ID]["kind"] not in ("Native", "Partial"):
            raise ValueError(f"no executable definition: {ID}")
        NAME = f"{ID} {ROW['target']} {ROW['profile']}"
        NODE = DOC.element("result/" + str(N), SAFETY.EvaluationResult, NAME)
        VALUE = {"pass": "pass", "fail": "fail", "incomplete": "inconclusive"}[OUTCOME]
        DOC.graph.add((NODE, SAFETY.evaluationBasedOn, DOC.node["definition/" + ID]))
        DOC.graph.add((NODE, SAFETY.evaluation, SAFETY["EvaluationResultType/" + VALUE]))
        DETAIL = f"Native case only. Recorded {OUTCOME}, exit {ROW['exit_code']}. See case log and profile."
        DOC.graph.add((NODE, SAFETY.evaluationRationale, Literal(DETAIL)))
        DOC.link(NODE, "hasEvidence", *COMMON, artifact(Path(ROW["log"]).name))


def exchange(ARCHIVE, ROOT, INDEX, DIGEST, CREATED):
    EXPORTER = archive.fingerprint({NAME: run_evidence.digest(Path(__file__).with_name(NAME))
                                    for NAME in ("exchange_spdx.py", "export_spdx.py", "verify_docs.py",
                                                 "release_evidence.py", "run_evidence.py", "verify_tests.py")})
    NODE = Namespace(f"https://github.com/rsac-systems/formal-eskf#spdx/bundle/{DIGEST}/{EXPORTER}/{CREATED}/")
    DOC = Document(NODE, CREATED, EXPORTER, "formal-eskf verification records")
    DOC.graph.add((DOC.doc, CORE.comment, Literal("Source revision " + INDEX["revision"])))
    TEXTS = {F.relative_to(ROOT).as_posix(): F.read_text() for F in ROOT.rglob("*.md")}
    IDS = requirements(DOC, ROOT, TEXTS)
    PLAN = test_design(DOC, ROOT, TEXTS, IDS)
    safety_records(DOC, ROOT, TEXTS, IDS)
    observations(DOC, ARCHIVE, INDEX, DIGEST, PLAN)
    return DOC.graph


def compare(EXPECTED, RECEIVED, INDEX):
    if EXPECTED != RECEIVED:
        raise ValueError("exchange differs from verified archive")
    return 0 if INDEX["result"] == "pass" else 2


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("archive", type=Path)
    PARSER.add_argument("digest", help="independently retained index SHA-256")
    PARSER.add_argument("model", type=Path)
    PARSER.add_argument("created", help="UTC document time, YYYY-MM-DDTHH:MM:SSZ")
    PARSER.add_argument("--check", type=Path)
    ARGS = PARSER.parse_args()
    with archive.verified(ARGS.archive, ARGS.digest) as (INDEX, ROOT):
        GRAPH = exchange(ARGS.archive, ROOT, INDEX, ARGS.digest, ARGS.created)
    DATA = serialize(GRAPH, ARGS.model)
    if ARGS.check:
        STATUS = compare(DATA, ARGS.check.read_bytes(), INDEX)
        print(f"Exchange matches the verified archive. Recorded result: {INDEX['result']}")
        sys.exit(STATUS)
    else:
        sys.stdout.buffer.write(DATA)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, TypeError) as ERROR:
        sys.exit(f"error: {ERROR}")
