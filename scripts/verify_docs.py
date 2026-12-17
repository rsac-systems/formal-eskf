#!/usr/bin/env python3
"""Check tracked document links, requirement relationships and spec bindings."""

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path
from urllib.parse import unquote

REPO_DIR = Path(__file__).resolve().parents[1]
REQUIREMENTS_DIR = "docs/spec/requirements/"
MAP_FILE = "formal/agent-review/traceability-map.json"


def git(REPO, *ARGS):
    return subprocess.check_output(["git", "-C", str(REPO), *ARGS], text=True)


def unfenced(TEXT):
    LINES = []
    FENCE = None
    for LINE in TEXT.splitlines():
        MATCH = re.match(r"^\s*(`{3,}|~{3,})", LINE)
        if FENCE:
            if MATCH and MATCH[1][0] == FENCE[0] and len(MATCH[1]) >= len(FENCE):
                FENCE = None
            LINES.append("")
        elif MATCH:
            FENCE = MATCH[1]
            LINES.append("")
        else:
            LINES.append(LINE)
    return "\n".join(LINES)


def links(TEXT):
    # The repository uses inline Markdown links. Code examples are not links.
    TEXT = re.sub(r"(`+).*?\1", "", unfenced(TEXT))
    return re.findall(r"\]\((<[^>]+>|[^\s)]+)(?:\s+\"[^\"]*\")?\)", TEXT)


def anchors(TEXT):
    TEXT = unfenced(TEXT)
    RESULT = set(re.findall(r"<a\s+(?:name|id)=[\"']([^\"']+)", TEXT))
    COUNTS = {}
    for LINE in TEXT.splitlines():
        MATCH = re.match(r"^#{1,6}\s+(.+?)(?:\s+#+)?$", LINE)
        if not MATCH:
            continue
        TITLE = re.sub(r"<[^>]*>", "", MATCH[1])
        TITLE = re.sub(r"\[([^]]+)\]\([^)]*\)", r"\1", TITLE)
        SLUG = re.sub(r"[^\w\- ]", "", TITLE.lower()).replace(" ", "-")
        COUNT = COUNTS.get(SLUG, 0)
        COUNTS[SLUG] = COUNT + 1
        RESULT.add(SLUG + (f"-{COUNT}" if COUNT else ""))
    return RESULT


def destination(FILE, LINK):
    TARGET, _, ANCHOR = LINK.strip("<>").partition("#")
    TARGET, ANCHOR = unquote(TARGET), unquote(ANCHOR)
    # Resolve lexically: staged checks must not depend on working-tree symlinks.
    PARTS = list(Path(FILE).parent.parts) if TARGET else list(Path(FILE).parts)
    if TARGET.startswith("/"):
        raise ValueError(f"{FILE}: absolute document link: {LINK}")
    for PART in Path(TARGET).parts if TARGET else ():
        if PART == "..":
            if not PARTS:
                raise ValueError(f"{FILE}: link leaves repository: {LINK}")
            PARTS.pop()
        elif PART != ".":
            PARTS.append(PART)
    return "/".join(PARTS), ANCHOR


def check_links(DOCUMENTS, FILES, ERRORS):
    ANCHORS = {FILE: anchors(TEXT) for FILE, TEXT in DOCUMENTS.items()}
    for FILE, TEXT in DOCUMENTS.items():
        for LINK in links(TEXT):
            if re.match(r"[a-zA-Z][a-zA-Z0-9+.-]*:", LINK):
                continue
            TARGET, ANCHOR = destination(FILE, LINK)
            if TARGET not in FILES and not any(P.startswith(TARGET + "/") for P in FILES):
                ERRORS.append(f"{FILE}: absent tracked target {LINK}")
            elif ANCHOR and TARGET in DOCUMENTS and ANCHOR not in ANCHORS[TARGET]:
                ERRORS.append(f"{FILE}: missing anchor {LINK}")


def field(TEXT, NAME):
    MATCH = re.search(r"^\*\*" + NAME + r":\*\*[ \t]*(.*?)(?:\n\s*\n|\Z)", TEXT, re.M | re.S)
    return MATCH[1] if MATCH else ""


def check_test_families(DOCUMENTS, ERRORS):
    DIRECTORY = "docs/spec/verification/tests/"
    INDEX = DIRECTORY + "README.md"
    FAMILIES = {FILE for FILE, TEXT in DOCUMENTS.items()
                if FILE.startswith(DIRECTORY) and re.search(r"^\|\s*TC-[\w.-]+\s*\|", unfenced(TEXT), re.M)}
    # A mention elsewhere in the guide is not a family allocation.
    TABLE = unfenced(DOCUMENTS.get(INDEX, "")).partition("## Requirement and case allocation")[2]
    FIRST_CELLS = re.findall(r"^\|([^|\n]+)\|", TABLE.partition("\n## ")[0], re.M)
    ALLOCATED = [destination(INDEX, LINK)[0] for CELL in FIRST_CELLS for LINK in links(CELL)]
    for FILE in sorted(FAMILIES):
        if ALLOCATED.count(FILE) != 1:
            ERRORS.append(f"{INDEX}: expected one allocation for test family {FILE}")


def check_tool_cases(DOCUMENTS, ERRORS):
    OWNERS = {}
    for FILE, TEXT in DOCUMENTS.items():
        if not FILE.startswith("docs/spec/verification/"):
            continue
        for ID in re.findall(r"^\s*\|\s*`?(TC-TOOL-[\w.-]+)`?\s*\|", unfenced(TEXT), re.M):
            if ID in OWNERS:
                ERRORS.append(f"{FILE}: duplicate tool case {ID} (first in {OWNERS[ID]})")
            OWNERS.setdefault(ID, FILE)


def check_requirements(DOCUMENTS, ERRORS):
    IDS = {}
    PARENTS = {}
    CHILDREN = {}
    BACKLINKS = {}
    REQUIREMENTS = {P: T for P, T in DOCUMENTS.items() if P.startswith(REQUIREMENTS_DIR)}
    if not REQUIREMENTS:
        ERRORS.append("no canonical requirements found")
    for FILE, TEXT in REQUIREMENTS.items():
        FOUND = re.findall(r"^\*\*ID:\*\*\s*`([^`]+)`", TEXT, re.M)
        if len(FOUND) != 1:
            ERRORS.append(f"{FILE}: expected one canonical ID")
            continue
        ID = FOUND[0]
        if ID in IDS:
            ERRORS.append(f"{FILE}: duplicate requirement ID {ID}")
        IDS[ID] = FILE
        if field(TEXT, "Status") not in ("Draft", "Approved"):
            ERRORS.append(f"{FILE}: missing or invalid approval status")
        PARENT = [destination(FILE, L)[0] for L in links(field(TEXT, "Parent"))]
        if field(TEXT, "Parent") and len(PARENT) != 1:
            ERRORS.append(f"{FILE}: Parent must link one canonical requirement")
        PARENTS[FILE] = PARENT[0] if len(PARENT) == 1 else None
        for TARGET in PARENT + [destination(FILE, L)[0] for L in links(field(TEXT, "Uses"))]:
            if TARGET not in REQUIREMENTS:
                ERRORS.append(f"{FILE}: noncanonical Parent/Uses target {TARGET}")
        MATCH = re.search(r"^## Decomposition\n(.*?)(?=^## |\Z)", TEXT, re.M | re.S)
        BACKLINKS[FILE] = {destination(FILE, L)[0] for L in links(TEXT)
                           if not re.match(r"[a-zA-Z][a-zA-Z0-9+.-]*:", L)}
        CHILDREN[FILE] = [] if MATCH else None
        if MATCH:
            for LINE in MATCH[1].splitlines():
                CELLS = LINE.split("|")
                if len(CELLS) > 2:
                    CHILDREN[FILE].extend(destination(FILE, L)[0] for L in links(CELLS[1]))

    for FILE, PARENT in PARENTS.items():
        # Older core owners allocate named children in their behavior sections.
        # Explicit Decomposition tables, when present, remain authoritative.
        ALLOCATION = CHILDREN.get(PARENT)
        if ALLOCATION is None:
            ALLOCATION = BACKLINKS.get(PARENT, set())
        if PARENT and FILE not in ALLOCATION:
            ERRORS.append(f"{FILE}: missing reciprocal Decomposition")
        for CHILD in CHILDREN.get(FILE) or []:
            if PARENTS.get(CHILD) != FILE:
                ERRORS.append(f"{FILE}: nonreciprocal child {CHILD}")
        VISITED = {FILE}
        while PARENT:
            if PARENT in VISITED:
                ERRORS.append(f"{FILE}: cyclic Parent relationship")
                break
            VISITED.add(PARENT)
            PARENT = PARENTS.get(PARENT)

    CATALOG = set()
    for FILE, TEXT in DOCUMENTS.items():
        if FILE == "docs/spec/README.md" or FILE.startswith("docs/spec/index/"):
            CATALOG.update(destination(FILE, L)[0] for L in links(TEXT)
                           if not re.match(r"[a-zA-Z][a-zA-Z0-9+.-]*:", L))
    for FILE in REQUIREMENTS.keys() - CATALOG:
        ERRORS.append(f"{FILE}: missing from requirement catalogs")
    return IDS


def check_bindings(MAPPING, DOCUMENTS, IDS, ERRORS):
    SEEN = set()
    if not MAPPING["requirements"]:
        ERRORS.append(f"{MAP_FILE}: empty mapped scope")
    for ROW in MAPPING["requirements"]:
        ID = ROW["id"]
        if ID in SEEN or ID not in IDS:
            ERRORS.append(f"{MAP_FILE}: duplicate or unknown requirement {ID}")
        SEEN.add(ID)
        if not ROW["references"]["spec"]:
            ERRORS.append(f"{ID}: empty specification bindings")
        for REF in ROW["references"]["spec"]:
            FILE = REF["file"]
            if FILE not in DOCUMENTS or REF["symbol"] not in DOCUMENTS[FILE]:
                ERRORS.append(f"{ID}: missing specification binding {FILE}: {REF['symbol']}")
    OUTSIDE = set()
    for GROUP, MEMBERS in MAPPING.get("outside_review", {}).items():
        LAYER = {"allocated_parents": "software", "cross_cutting": "common",
                 "missing_core_bindings": "core", "missing_runtime_bindings": "runtime",
                 "separate_px4": "integration/px4", "separate_replay": "integration/replay"}.get(GROUP)
        if not LAYER or not MEMBERS:
            ERRORS.append(f"{MAP_FILE}: unknown or empty disposition {GROUP}")
        for ID in MEMBERS:
            if ID in SEEN or ID in OUTSIDE or ID not in IDS:
                ERRORS.append(f"{MAP_FILE}: duplicate or unknown disposition for {ID}")
            elif not IDS[ID].startswith(f"docs/spec/requirements/{LAYER}/"):
                ERRORS.append(f"{MAP_FILE}: wrong disposition for {ID}")
            OUTSIDE.add(ID)
    for ID in sorted(IDS.keys() - SEEN - OUTSIDE):
        ERRORS.append(f"{MAP_FILE}: missing disposition for {ID}")
    return len(SEEN)


def review(REPO, STAGED=False):
    FILES = set(git(REPO, "ls-files", "-z").split("\0")) - {""}

    def read(FILE):
        return git(REPO, "show", ":" + FILE) if STAGED else (REPO / FILE).read_text()

    DOCUMENTS = {FILE: read(FILE) for FILE in sorted(FILES) if FILE.endswith(".md")}
    ERRORS = []
    AVAILABLE = FILES if STAGED else {FILE for FILE in FILES if (REPO / FILE).exists()}
    check_links(DOCUMENTS, AVAILABLE, ERRORS)
    check_test_families(DOCUMENTS, ERRORS)
    check_tool_cases(DOCUMENTS, ERRORS)
    IDS = check_requirements(DOCUMENTS, ERRORS)
    COUNT = check_bindings(json.loads(read(MAP_FILE)), DOCUMENTS, IDS, ERRORS)
    return ERRORS, len(DOCUMENTS), len(IDS), COUNT


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("--repo", type=Path, default=REPO_DIR)
    PARSER.add_argument("--staged", action="store_true", help="check Git index contents instead of working files")
    ARGS = PARSER.parse_args()
    try:
        ERRORS, DOCS, IDS, ROWS = review(ARGS.repo.resolve(), ARGS.staged)
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as ERROR:
        print(f"error: {ERROR}", file=sys.stderr)
        return 1
    for ERROR in ERRORS:
        print(f"error: {ERROR}", file=sys.stderr)
    if ERRORS:
        return 1
    print(f"Documentation references: pass ({DOCS} documents, {IDS} requirements, {ROWS} mapped scopes)")
    print("Structure only; does not establish semantic consistency, execution success or safety applicability.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
