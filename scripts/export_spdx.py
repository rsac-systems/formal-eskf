#!/usr/bin/env python3
"""Export the retained E-PRED time-domain pilot as sorted SPDX 3.1-RC1 N-Triples."""

import argparse
from datetime import datetime
import json
from pathlib import Path
import sys

from pyshacl import validate
from rdflib import Graph, Literal, Namespace, RDF, RDFS, URIRef, XSD

import run_evidence as evidence
import verify_docs
import verify_tests

ROOT = evidence.ROOT
MODEL_SHA256 = "711b44efb7bcefc05ec752cd096b8fbd3d2d487e5143aaed12025615ee840949"
CORE = Namespace("https://spdx.org/rdf/3.1/terms/Core/")
SAFETY = Namespace("https://spdx.org/rdf/3.1/terms/FunctionalSafety/")
FILE = URIRef("https://spdx.org/rdf/3.1/terms/Software/File")
CASE = "TC-E-PRED-time-domain"
DEFAULT_PROFILE = "INS.binary64"
PROFILES = ("INS.binary32", "INS.binary64", "AHRS.binary32", "AHRS.binary64")
TARGET = "formal_eskf.prediction.eigen"
OPTIONS = {"ESKF_CODEGEN": True, "ESKF_QUAT_APPROX": False, "ESKF_RESET_APPROX": False, "ESKF_MAG_TILT": True}
HEADER = "include/formal_eskf/eskf/prediction.hpp"
TEST = "tests/unit/core/test_prediction.cpp"


def read_json(PATH):
    return json.loads(PATH.read_text(encoding="utf-8"))


class Document:
    """Shared SPDX vocabulary and identity rules for both exchange scopes."""

    def __init__(SELF, NODE, CREATED, EXPORTER, TITLE):
        if datetime.strptime(CREATED, "%Y-%m-%dT%H:%M:%SZ").isoformat() + "Z" != CREATED:
            raise ValueError("expected UTC creation time to the second")
        SELF.node = NODE
        SELF.graph = Graph()
        SELF.doc = NODE["document"]
        SELF.info = NODE["creation"]
        SELF.element("document", CORE.SpdxDocument, TITLE)
        AUTHOR = SELF.element("exporter", CORE.SoftwareAgent, "formal-eskf SPDX exporter " + EXPORTER)
        SELF.graph.add((SELF.info, RDF.type, CORE.CreationInfo))
        SELF.graph.add((SELF.info, CORE.created, Literal(CREATED, datatype=XSD.dateTimeStamp)))
        SELF.graph.add((SELF.info, CORE.createdBy, AUTHOR))
        SELF.graph.add((SELF.info, CORE.specVersion, Literal("3.1.0-RC1")))

    def element(SELF, KEY, KIND, NAME):
        ID = SELF.node[KEY]
        SELF.graph.add((ID, RDF.type, KIND))
        SELF.graph.add((ID, CORE.name, Literal(NAME)))
        SELF.graph.add((ID, CORE.creationInfo, SELF.info))
        if ID != SELF.doc:
            SELF.graph.add((SELF.doc, CORE.element, ID))
        return ID

    def artifact(SELF, KEY, HASH):
        ID = SELF.element(KEY, FILE, KEY)
        CHECK = SELF.node["sha256/" + HASH]
        SELF.graph.add((ID, CORE.verifiedUsing, CHECK))
        SELF.graph.add((CHECK, RDF.type, CORE.Hash))
        SELF.graph.add((CHECK, CORE.algorithm, CORE["HashAlgorithm/sha256"]))
        SELF.graph.add((CHECK, CORE.hashValue, Literal(HASH)))
        return ID

    def link(SELF, FROM, REL, *TO):
        if not TO:
            raise ValueError(f"empty relationship: {REL}")
        KIND = {"hasEvidence": SAFETY.EvidenceRelationship,
                "dependsOn": CORE.LifecycleScopedRelationship}.get(REL, CORE.Relationship)
        KEY = str(FROM).removeprefix(str(SELF.node))
        EDGE = SELF.element("edge/" + REL + "/" + KEY, KIND, REL)
        if REL == "dependsOn":
            SELF.graph.add((EDGE, CORE.scope, CORE["LifecycleScopeType/design"]))
        SELF.graph.add((EDGE, CORE["from"], FROM))
        SELF.graph.add((EDGE, CORE.relationshipType, CORE["RelationshipType/" + REL]))
        for END in TO:
            SELF.graph.add((EDGE, CORE.to, END))


def specification(PATHS):
    DOCS = {P: (ROOT / P).read_text(encoding="utf-8") for P in PATHS if P.endswith(".md")}
    ERRORS = []
    IDS = verify_docs.check_requirements(DOCS, ERRORS)
    MAP = read_json(ROOT / verify_docs.MAP_FILE)
    verify_docs.check_bindings(MAP, DOCS, IDS, ERRORS)
    if ERRORS:
        raise ValueError(ERRORS[0])
    CHILD = DOCS[IDS["E-PRED"]]
    PARENT, = verify_docs.links(verify_docs.field(CHILD, "Parent"))
    if verify_docs.destination(IDS["E-PRED"], PARENT)[0] != IDS["SW-CORE"] or "### E-PRED-TIME:" not in CHILD:
        raise ValueError("review the parent or clause mapping")
    REFS = next(R["references"] for R in MAP["requirements"] if R["id"] == "E-PRED")
    SYMBOLS = {R["symbol"] for R in REFS["cpp"] if R["file"] == HEADER}
    REQUIRED = {"predict_nominal", "validate_prediction_parameters"}
    IMPLEMENTATION = (ROOT / HEADER).read_text()
    if not REQUIRED <= SYMBOLS or not all(S in IMPLEMENTATION for S in REQUIRED):
        raise ValueError("missing prediction implementation binding")
    return {ID: (IDS[ID], DOCS[IDS[ID]]) for ID in ("SW-CORE", "E-PRED")}


def select_case(REPORT, SETTINGS, REQUIREMENT, PROFILE=DEFAULT_PROFILE):
    if PROFILE not in PROFILES:
        raise ValueError("unsupported prediction profile")
    if any(SETTINGS.get(K) is not V for K, V in OPTIONS.items()):
        raise ValueError("wrong prediction configuration")
    MATCHES = [R for R in REPORT["results"] if (R["id"], R["profile"], R["target"]) == (CASE, PROFILE, TARGET)]
    if len(MATCHES) != 1 or MATCHES[0]["passed"] is not True or MATCHES[0]["exit_code"] != 0:
        raise ValueError(f"expected one successful {PROFILE} Eigen result")
    PLAN = REPORT["plan"][CASE]
    if PLAN["kind"] != "Native" or PLAN["sources"] != [TEST]:
        raise ValueError("review the executable binding")
    ROW, = (L for L in (ROOT / PLAN["design"]).read_text().splitlines() if L.startswith(f"| {CASE} |"))
    SCOPE, INPUTS, EXPECTED = [S.strip() for S in ROW.split("|")[3:6]]
    LINK, = verify_docs.links(SCOPE)
    if ("[E-PRED-TIME]" not in SCOPE or not INPUTS or not EXPECTED
            or verify_docs.destination(PLAN["design"], LINK)[0] != REQUIREMENT):
        raise ValueError("missing time-domain design")
    return MATCHES[0], PLAN["design"], INPUTS, EXPECTED


def exchange(RUN, DIGEST, CREATED, PROFILE=DEFAULT_PROFILE):
    """Check the same inputs as the native runner before selecting a single result."""
    evidence.check(RUN, DIGEST)
    SOURCE = read_json(RUN / "source.json")
    if SOURCE["kind"] != "native":
        raise ValueError("expected native evidence")
    FILES = {Path(P).relative_to(ROOT).as_posix(): H for P, H in SOURCE["files"].items()}
    SPECS = specification(FILES)
    REPORT = read_json(RUN / "report.json")
    if SOURCE["head"] != REPORT["head"]:
        raise ValueError("inconsistent revision")
    CACHE = "configuration/CMakeCache.txt"
    SETTINGS = verify_tests.build_options((RUN / CACHE).read_text())
    RESULT, DESIGN, INPUTS, EXPECTED = select_case(REPORT, SETTINGS, SPECS["E-PRED"][0], PROFILE)
    LOG = Path(RESULT["log"]).name
    EXPORTER = evidence.digest(Path(__file__))
    NODE = Namespace(f"https://github.com/rsac-systems/formal-eskf#spdx/{DIGEST}/{EXPORTER}/{PROFILE}/{CREATED}/")
    DOCUMENT = Document(NODE, CREATED, EXPORTER, "formal-eskf E-PRED time-domain pilot")
    GRAPH, DOC = DOCUMENT.graph, DOCUMENT.doc
    element, artifact, link = DOCUMENT.element, DOCUMENT.artifact, DOCUMENT.link
    GRAPH.add((DOC, CORE.rootElement, NODE["E-PRED"]))
    GRAPH.add((DOC, CORE.comment, Literal("Recorded HEAD " + SOURCE["head"] + ". Source inventory in source.json.")))
    for ID, (PATH, TEXT) in SPECS.items():
        REQ = element(ID, CORE.Requirement, ID)
        GRAPH.add((REQ, CORE.requirementStatement, Literal(TEXT)))
        GRAPH.add((REQ, CORE.comment, Literal(PATH + " SHA-256 " + FILES[PATH])))
    link(NODE["SW-CORE"], "tracedToDetail", NODE["E-PRED"])
    link(NODE["E-PRED"], "implementedBy", artifact("source/" + HEADER, FILES[HEADER]))
    DEFINITION = element(CASE, SAFETY.RequirementVerification, CASE)
    GRAPH.add((DEFINITION, SAFETY.verificationMethod, SAFETY["VerificationType/test"]))
    GRAPH.add((DEFINITION, SAFETY.verificationPrecondition, Literal(INPUTS)))
    GRAPH.add((DEFINITION, SAFETY.verificationPostcondition, Literal(EXPECTED)))
    GRAPH.add((DEFINITION, SAFETY.verificationRationale, Literal("E-PRED-TIME only. " + REPORT["plan"][CASE]["name"])))
    link(NODE["E-PRED"], "verifiedBy", DEFINITION)
    link(DEFINITION, "hasDocumentation", artifact("source/" + DESIGN, FILES[DESIGN]),
         artifact("source/" + verify_docs.MAP_FILE, FILES[verify_docs.MAP_FILE]))
    link(DEFINITION, "hasTestCase", artifact("source/" + TEST, FILES[TEST]))
    OUTCOME = element("result", SAFETY.EvaluationResult, f"{CASE} {TARGET} {PROFILE}")
    GRAPH.add((OUTCOME, SAFETY.evaluationBasedOn, DEFINITION))
    GRAPH.add((OUTCOME, SAFETY.evaluation, SAFETY["EvaluationResultType/pass"]))
    GRAPH.add((OUTCOME, SAFETY.evaluationRationale, Literal(
        "Selected native case passed with matching registry, command, build markers and log. "
        + ", ".join(f"{K}={int(V)}" for K, V in OPTIONS.items()))))
    RECORDS = ["source.json", "tools.json", "native.json", "build.json", "selection.json",
               "ctest.json", "report.json", CACHE, LOG]
    SEALED = read_json(RUN / "manifest.json")["artifacts"]
    link(OUTCOME, "hasEvidence", artifact("run/manifest.json", DIGEST),
         *(artifact("run/" + NAME, SEALED[NAME]) for NAME in RECORDS))
    return GRAPH


def serialize(GRAPH, MODEL):
    if evidence.digest(MODEL) != MODEL_SHA256:
        raise ValueError("expected the pinned SPDX 3.1-RC1 model")
    SHAPES = Graph().parse(MODEL, format="turtle")
    # Supply subclass and vocabulary facts, without importing unrelated example individuals.
    DATA = GRAPH + Graph()
    for TRIPLE in SHAPES.triples((None, RDFS.subClassOf, None)):
        DATA.add(TRIPLE)
    for VALUE in set(GRAPH.objects()):
        for TRIPLE in SHAPES.triples((VALUE, RDF.type, None)):
            DATA.add(TRIPLE)
    OK, _, DETAILS = validate(DATA, shacl_graph=SHAPES)
    if not OK:
        raise ValueError(DETAILS)
    return "".join(sorted(GRAPH.serialize(format="nt").splitlines(keepends=True))).encode("utf-8")


if __name__ == "__main__":
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("run")
    PARSER.add_argument("digest", help="independently retained manifest SHA-256")
    PARSER.add_argument("model", type=Path)
    PARSER.add_argument("--profile", choices=PROFILES, default=DEFAULT_PROFILE,
                        help="one retained prediction result (default: %(default)s)")
    PARSER.add_argument("--check", type=Path, help="compare a previous export byte for byte")
    PARSER.add_argument("created", help="document creation UTC, YYYY-MM-DDTHH:MM:SSZ")
    ARGS = PARSER.parse_args()
    try:
        GRAPH = exchange(evidence.directory(ARGS.run), ARGS.digest, ARGS.created, ARGS.profile)
        DATA = serialize(GRAPH, ARGS.model)
        if ARGS.check:
            if DATA != ARGS.check.read_bytes():
                raise ValueError("exchange differs from verified inputs")
            print("E-PRED exchange matches the selected evidence and model.")
        else:
            sys.stdout.buffer.write(DATA)
    except (OSError, ValueError, KeyError, TypeError, StopIteration) as ERROR:
        sys.exit(f"error: {ERROR}")
