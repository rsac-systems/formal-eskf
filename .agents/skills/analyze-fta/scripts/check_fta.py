#!/usr/bin/env python3
"""Validate qualitative graphs and check or regenerate their derived records."""

import argparse
import hashlib
import itertools
import json
from pathlib import Path
import re
import sys
import textwrap

MAX_LEAVES = 18
MAX_TERMS = 100000


def load_model(PATH):
    def UNIQUE(PAIRS):
        RESULT = {}
        for KEY, VALUE in PAIRS:
            if KEY in RESULT:
                raise ValueError(f"duplicate JSON key: {KEY}")
            RESULT[KEY] = VALUE
        return RESULT

    return json.loads(PATH.read_text(), object_pairs_hook=UNIQUE)


def validate(MODEL):
    if MODEL.get("format_version") != 1 or MODEL.get("status") != "Draft":
        raise ValueError("expected format version 1 and Draft analysis")
    EVENTS = MODEL["events"]
    VISITING, VISITED = set(), set()

    def VISIT(ID):
        if ID not in EVENTS:
            raise ValueError(f"unknown event: {ID}")
        if ID in VISITING:
            raise ValueError(f"cyclic graph at {ID}")
        if ID in VISITED:
            return
        if not re.fullmatch(r"[A-Z][A-Z0-9-]+", ID):
            raise ValueError(f"invalid event ID: {ID}")
        NODE = EVENTS[ID]
        for KEY in ("label", "predicate"):
            if not isinstance(NODE.get(KEY), str) or not NODE[KEY].strip():
                raise ValueError(f"{ID}: missing {KEY}")
        VISITING.add(ID)
        if NODE["kind"] == "gate":
            INPUTS = NODE.get("inputs", [])
            if NODE.get("op") not in ("AND", "OR"):
                raise ValueError(f"{ID}: unsupported gate")
            if len(INPUTS) < 2 or len(INPUTS) != len(set(INPUTS)):
                raise ValueError(f"{ID}: expected distinct gate inputs")
            if not NODE.get("rationale"):
                raise ValueError(f"{ID}: missing gate rationale")
            for CHILD in INPUTS:
                VISIT(CHILD)
        elif NODE["kind"] in ("undeveloped", "condition"):
            if "inputs" in NODE or "op" in NODE:
                raise ValueError(f"{ID}: leaf cannot have a gate")
            if not NODE.get("owner") or not NODE.get("limit"):
                raise ValueError(f"{ID}: missing leaf boundary")
        else:
            raise ValueError(f"{ID}: unsupported event kind")
        VISITING.remove(ID)
        VISITED.add(ID)

    TREE_IDS = set()
    if not MODEL.get("trees"):
        raise ValueError("empty analysis")
    for TREE in MODEL["trees"]:
        ID = TREE["id"]
        if not re.fullmatch(r"FTA-C\d{3}", ID) or ID in TREE_IDS:
            raise ValueError(f"invalid or duplicate tree: {ID}")
        TREE_IDS.add(ID)
        for KEY in ("title", "context", "top_event", "interpretation",
                    "negative_review", "limits", "requirements", "actions",
                    "fmea_reconciliation"):
            if not TREE.get(KEY):
                raise ValueError(f"{ID}: missing {KEY}")
        VISIT(TREE["root"])
        if EVENTS[TREE["root"]]["kind"] != "gate":
            raise ValueError(f"{ID}: root must be a developed gate")
    if VISITED != set(EVENTS):
        raise ValueError(f"unreachable events: {sorted(set(EVENTS) - VISITED)}")


def reachable(EVENTS, ROOT):
    RESULT = set()

    def VISIT(ID):
        if ID not in RESULT:
            RESULT.add(ID)
            for CHILD in EVENTS[ID].get("inputs", []):
                VISIT(CHILD)

    VISIT(ROOT)
    return RESULT


def absorb(TERMS):
    RESULT = []
    for TERM in sorted(set(TERMS), key=lambda X: (len(X), sorted(X))):
        if not any(OTHER <= TERM for OTHER in RESULT):
            RESULT.append(TERM)
    return RESULT


def minimal_sets(EVENTS, ROOT):
    CACHE = {}

    def EXPAND(ID):
        if ID in CACHE:
            return CACHE[ID]
        NODE = EVENTS[ID]
        if NODE["kind"] != "gate":
            RESULT = [frozenset([ID])]
        elif NODE["op"] == "OR":
            TERMS = []
            for CHILD in NODE["inputs"]:
                TERMS.extend(EXPAND(CHILD))
                if len(TERMS) > MAX_TERMS:
                    raise ValueError("cut-set expansion limit; no complete result")
            RESULT = absorb(TERMS)
        else:
            RESULT = [frozenset()]
            for CHILD in NODE["inputs"]:
                RIGHT = EXPAND(CHILD)
                if len(RESULT) * len(RIGHT) > MAX_TERMS:
                    raise ValueError("cut-set expansion limit; no complete result")
                RESULT = absorb(A | B for A in RESULT for B in RIGHT)
        CACHE[ID] = RESULT
        return RESULT

    return EXPAND(ROOT)


def boolean_value(EVENTS, ROOT, TRUE):
    # Direct gate evaluation; does not use the cut-set expansion.
    NODE = EVENTS[ROOT]
    if NODE["kind"] != "gate":
        return ROOT in TRUE
    VALUES = (boolean_value(EVENTS, CHILD, TRUE) for CHILD in NODE["inputs"])
    return all(VALUES) if NODE["op"] == "AND" else any(VALUES)


def evaluate(EVENTS, ROOT):
    IDS = reachable(EVENTS, ROOT)
    LEAVES = sorted(ID for ID in IDS if EVENTS[ID]["kind"] != "gate")
    if len(LEAVES) > MAX_LEAVES:
        raise ValueError(f"{ROOT}: exhaustive check needs {len(LEAVES)} leaves; limit {MAX_LEAVES}")
    SETS = minimal_sets(EVENTS, ROOT)
    for TERM in SETS:
        if not boolean_value(EVENTS, ROOT, TERM):
            raise ValueError(f"{ROOT}: insufficient term")
        if any(boolean_value(EVENTS, ROOT, TERM - {ID}) for ID in TERM):
            raise ValueError(f"{ROOT}: nonminimal term")
    for BITS in itertools.product((False, True), repeat=len(LEAVES)):
        TRUE = {ID for ID, BIT in zip(LEAVES, BITS) if BIT}
        if boolean_value(EVENTS, ROOT, TRUE) != any(TERM <= TRUE for TERM in SETS):
            raise ValueError(f"{ROOT}: graph/cut-set mismatch")
    return {"nodes": len(IDS), "leaves": len(LEAVES),
            "assignments_checked": 2 ** len(LEAVES),
            "minimal_sets": [sorted(TERM) for TERM in SETS]}


def check_references(MODEL, REPO):
    REQUIREMENTS = {}
    for PATH in (REPO / "docs/spec/requirements").rglob("*.md"):
        MATCH = re.search(r"^\*\*ID:\*\*\s*`([^`]+)`", PATH.read_text(), re.M)
        if MATCH:
            REQUIREMENTS[MATCH[1]] = PATH.relative_to(REPO).as_posix()
    ACTIONS = {ROW["id"] for ROW in MODEL["actions"]}
    if len(ACTIONS) != len(MODEL["actions"]):
        raise ValueError("duplicate action IDs")
    for ROW in MODEL["actions"]:
        if not re.fullmatch(r"FTA-A\d{2}", ROW["id"]):
            raise ValueError("invalid action ID")
        if any(not ROW.get(KEY) for KEY in ("owner", "work", "closure", "related")):
            raise ValueError(f"{ROW['id']}: incomplete action")
    INVENTORY = {}
    for LINE in (REPO / "docs/analysis/scenarios/fta.md").read_text().splitlines():
        if LINE.startswith("| <a"):
            CELLS = LINE.split("|")
            ID = re.search(r"FTA-C\d{3}", CELLS[1])[0]
            INVENTORY[ID] = set(re.findall(r"FMEA-C\d{3}", CELLS[4]))
    if {T["id"] for T in MODEL["trees"]} != set(INVENTORY):
        raise ValueError("tree inventory does not match the recorded FTA families")
    for TREE in MODEL["trees"]:
        for ID in TREE["requirements"]:
            if ID not in REQUIREMENTS:
                raise ValueError(f"{TREE['id']}: unknown requirement {ID}")
        for ID in TREE["fha"]:
            if not (REPO / "docs/analysis/fha/cases" / (ID.lower() + ".md")).is_file():
                raise ValueError(f"{TREE['id']}: absent FHA {ID}")
        if not set(TREE["actions"]) <= ACTIONS:
            raise ValueError(f"{TREE['id']}: unknown action")
        IDS = reachable(MODEL["events"], TREE["root"])
        FAMILIES = [ROW["id"] for ROW in TREE["fmea_reconciliation"]]
        if len(FAMILIES) != len(set(FAMILIES)) or set(FAMILIES) != INVENTORY[TREE["id"]]:
            raise ValueError(f"{TREE['id']}: incomplete/duplicate contributor accounting")
        for ROW in TREE["fmea_reconciliation"]:
            if not set(ROW["nodes"]) <= IDS or not (ROW["nodes"] or ROW["disposition"]):
                raise ValueError(f"{TREE['id']}: invalid contributor disposition")
            if not re.fullmatch(r"FMEA-C\d{3}", ROW["id"]):
                raise ValueError("invalid FMEA family")
    return REQUIREMENTS


def format_markdown(LINES):
    RESULT, FENCED = [], False
    for LINE in LINES:
        if LINE.startswith("```"):
            FENCED = not FENCED
        if not FENCED and LINE and not LINE.startswith(("|", "```", "#", "<!--", "- ")):
            LINE = textwrap.fill(LINE, width=92, break_long_words=False, break_on_hyphens=False)
        RESULT.append(LINE)
    return "\n".join(RESULT)


def render_case(TREE, EVENTS, RESULT, REQUIREMENTS):
    ID = TREE["id"]
    LINES = [f"# {ID}: {TREE['title']}", "",
             "<!-- Generated from ../model.json by check_fta.py; edit the canonical model. -->",
             "", "**Status:** Draft. [Scope, inputs and claim limits](../README.md).", "",
             f"**Inventory:** [{ID}](../../scenarios/fta.md#{ID.lower()}).", "",
             "## Context and top event", "", TREE["context"], "",
             "**Top event:** " + TREE["top_event"], "", "## Fault logic", "",
             "```mermaid", "flowchart TD"]
    IDS = reachable(EVENTS, TREE["root"])
    def MERMAID_ID(VALUE):
        return VALUE.replace("-", "_")
    for NODE_ID in sorted(IDS):
        NODE = EVENTS[NODE_ID]
        SUFFIX = NODE.get("op", NODE["kind"])
        LABEL = f"{NODE_ID}: {NODE['label']} ({SUFFIX})"
        LINES.append(f"    {MERMAID_ID(NODE_ID)}[{json.dumps(LABEL)}]")
    for NODE_ID in sorted(IDS):
        for CHILD in EVENTS[NODE_ID].get("inputs", []):
            LINES.append(f"    {MERMAID_ID(NODE_ID)} --> {MERMAID_ID(CHILD)}")
    LINES.extend(["```", "", "### Predicates and gate reasoning", "",
                  "| Event | Definition / rationale |", "|---|---|"])
    for NODE_ID in sorted(IDS):
        NODE = EVENTS[NODE_ID]
        DETAIL = NODE["predicate"]
        if NODE["kind"] == "gate":
            DETAIL += f" **{NODE['op']}:** " + NODE["rationale"]
        else:
            DETAIL += f" **{NODE['kind']}; owner:** {NODE['owner']}. " + NODE["limit"]
        LINES.append(f"| `{NODE_ID}` | {DETAIL.replace('|', '&#124;')} |")
    LINES.extend(["", "## Qualitative evaluation", "",
                  f"{len(RESULT['minimal_sets'])} minimal sets over {RESULT['leaves']} leaf predicates; "
                  f"all {RESULT['assignments_checked']} Boolean assignments checked.", "",
                  "Sets retain ordinary enabling conditions and undeveloped events. They are",
                  "not counts of independent component failures or validated physical trajectories.", ""])
    for TERM in RESULT["minimal_sets"]:
        LINES.append("- { " + ", ".join(f"`{ITEM}`" for ITEM in TERM) + " }")
    LINES.extend(["", TREE["interpretation"], "", "## Negative and containment review", "",
                  TREE["negative_review"], "", "These are planned physical/consumer checks, not credited executions.",
                  "", "## Limits and traceability", "", TREE["limits"], "", "Functional/interface requirements:", ""])
    for REQ in TREE["requirements"]:
        LINES.append(f"- [{REQ}](../../../{REQUIREMENTS[REQ].removeprefix('docs/')})")
    LINES.extend(["", "FHA effects: " + (", ".join(f"[{H}](../../fha/cases/{H.lower()}.md)" for H in TREE["fha"])
                  or "Not an in-flight FHA function; this is the assurance acceptance boundary.") + "", "",
                  "FMEA reconciliation: each family can initiate the mapped effect only when its",
                  "predicate and enabling gates hold; the family alone is not a sufficient cut set.", "",
                  "| Family | Graph location / boundary disposition |", "|---|---|"])
    for ROW in TREE["fmea_reconciliation"]:
        WHERE = ", ".join(f"`{N}`" for N in ROW["nodes"])
        DETAIL = (WHERE + ". " + ROW["disposition"]).strip()
        LINES.append(f"| [{ROW['id']}](../../scenarios/fmea.md#{ROW['id'].lower()}) | {DETAIL} |")
    LINES.extend(["", "Open actions: " + ", ".join(f"[{A}](../actions.md#{A.lower()})" for A in TREE["actions"]) + ".", ""])
    return format_markdown(LINES)


def derived(MODEL, MODEL_PATH, REPO):
    validate(MODEL)
    REQUIREMENTS = check_references(MODEL, REPO)
    RESULTS = {T["id"]: evaluate(MODEL["events"], T["root"]) for T in MODEL["trees"]}
    OUTPUTS = {f"cases/{T['id'].lower()}.md": render_case(T, MODEL["events"], RESULTS[T["id"]], REQUIREMENTS)
               for T in MODEL["trees"]}
    REPORT = {"model_sha256": hashlib.sha256(MODEL_PATH.read_bytes()).hexdigest(),
              "evaluator_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              "scope": "Exact monotone Boolean evaluation with conditions and undeveloped leaves; not physical completeness or mitigation verification.",
              "truncated": False, "trees": RESULTS}
    OUTPUTS["evaluation.json"] = json.dumps(REPORT, indent=2) + "\n"
    LINES = ["# FTA follow-up", "", "<!-- Generated from model.json; edit the canonical model. -->", "",
             "All actions are **Open**. Owners are roles; no risk acceptance is assigned.",
             "Reuse linked FHA/FMEA work before creating new tests or requirements.", ""]
    for ACTION in MODEL["actions"]:
        LINES.extend([f"## {ACTION['id']}", "", f"**Owner:** {ACTION['owner']}", "",
                      ACTION["work"], "", "**Closure:** " + ACTION["closure"], "",
                      "**Existing work:** " + ACTION["related"], "",
                      "**Cases:** " + ", ".join(f"[{T['id']}](cases/{T['id'].lower()}.md)" for T in MODEL["trees"] if ACTION["id"] in T["actions"]) + ".", ""])
    OUTPUTS["actions.md"] = format_markdown(LINES)
    INDEX = ["<!-- BEGIN TREE INDEX -->", "",
             "| Tree | Top event | Minimal sets |", "|---|---|---:|"]
    for TREE in MODEL["trees"]:
        ID = TREE["id"]
        INDEX.append(f"| [{ID}](cases/{ID.lower()}.md) | {TREE['title']} | "
                     f"{len(RESULTS[ID]['minimal_sets'])} |")
    INDEX.extend(["", "<!-- END TREE INDEX -->"])
    README = (REPO / "docs/analysis/fta/README.md").read_text()
    PATTERN = r"<!-- BEGIN TREE INDEX -->.*?<!-- END TREE INDEX -->"
    if len(re.findall(PATTERN, README, re.S)) != 1:
        raise ValueError("expected one tree index in README")
    OUTPUTS["README.md"] = re.sub(PATTERN, lambda _: "\n".join(INDEX), README, flags=re.S)
    return OUTPUTS, RESULTS


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("--repo", type=Path, default=Path(__file__).resolve().parents[4])
    PARSER.add_argument("--write", action="store_true", help="regenerate derived cases, actions, index and evaluation")
    ARGS = PARSER.parse_args()
    ROOT = ARGS.repo / "docs/analysis/fta"
    try:
        MODEL = load_model(ROOT / "model.json")
        OUTPUTS, RESULTS = derived(MODEL, ROOT / "model.json", ARGS.repo)
        EXPECTED = {NAME for NAME in OUTPUTS if NAME.startswith("cases/")}
        ACTUAL = {P.relative_to(ROOT).as_posix() for P in (ROOT / "cases").glob("*.md")}
        if ACTUAL - EXPECTED:
            raise ValueError(f"unexpected case files: {sorted(ACTUAL - EXPECTED)}")
        for NAME, CONTENT in OUTPUTS.items():
            PATH = ROOT / NAME
            if ARGS.write:
                PATH.parent.mkdir(parents=True, exist_ok=True)
                PATH.write_text(CONTENT)
            elif not PATH.is_file() or PATH.read_text() != CONTENT:
                raise ValueError(f"stale/missing derived record: {NAME}; review model then use --write")
        print(f"FTA Boolean evaluation: pass ({len(RESULTS)} trees; "
              f"{sum(len(R['minimal_sets']) for R in RESULTS.values())} per-tree minimal sets; "
              f"{sum(R['assignments_checked'] for R in RESULTS.values())} assignments)")
        print("No physical causal-completeness, independence, probability or risk-closure claim.")
        return 0
    except (ValueError, KeyError, TypeError, OSError) as ERROR:
        print(f"error: {ERROR}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
