# C++ Function Inventory and Review Boundary

This specification defines a source-derived inventory of project C++ functions and its intended connection to requirements, evidence and agent-assisted review. Newly added or unmapped code must remain visible even when every currently registered requirement passes. The claim boundary follows [Formal Verification Strategy](assurance.md).

## Implementation boundary

[inventory_cpp.py](../../../scripts/inventory_cpp.py) already extracts declarations using Clang AST, the configured source roots and supplied compilation databases. It records input hashes and supports snapshot freshness checks. Its output is an inventory of declarations within that scope, not a proof of functions or all template executions.

[call_graph.py](../../../scripts/call_graph.py) reuses that extraction for a
[manual call-chain review queue](../../guides/call-graph.md). Direct edges,
dependent candidates and unresolved calls remain distinguishable; snapshot
comparison marks affected functions and known callers for recheck. This does not
establish semantic redundancy, reviewed requirement mappings or proof coverage.

The [function map](../../../formal/agent-review/function-map.tsv) binds portable
header declarations to their implementation responsibilities. The key is the
first 20 hexadecimal digits of the call graph review ID (SHA-256 of the Clang
function identity). The join rejects collisions. Header stems are relative to
`include/formal_eskf`. The short name aids inspection. Overloads have distinct
identities, including when they implement the same requirement. A definition
takes precedence over an out-of-line declaration for the displayed location.

Direct bindings implement an obligation. Supporting bindings contribute a step.
Infrastructure bindings supply shared operations. For excluded or unclassified
entries the last column must explain the reason instead of supplying IDs.
Review the declaration and its callers before editing a row. A file match or call
edge does not transfer responsibility. Never automatically assign new overloads.

Run [review_functions.py](../../../scripts/review_functions.py) with
`--inventory output/ast/inventory.json --output output/ast/queue.json` after
combining the required compilation databases with the inventory tool. Use the
pinned Clang major for comparisons. Include all headers, including the optional
backend headers, in the input translation units. The local queue preserves
the full IDs, observed compile profiles and both directions of the mapping.
An empty reverse list can represent a platform contract, a shared rule or a
missing binding. Inspect it before drawing a coverage conclusion. This baseline
does not extend the separate agent audit to adapter or replay sources.

## Methodology

Use Clang's source AST as the primary inventory, then connect discovered functions to verification requirements and existing Lean/ESBMC evidence. Extend the existing traceability and agent-review workflow rather than creating a separate proof registry. [Clang AST](https://clang.llvm.org/docs/IntroductionToTheClangAST.html).

## Inventory boundary and identity

Cover project-authored functions, including internal helpers, within the declared source and configuration scope. External libraries remain explicit dependencies, not implicitly verified project code.

Distinguish function identity, configuration and required property. One function may need several proofs, and one proof may cover several functions; matching function, Lean theorem and ESBMC harness counts is not required.

## Configuration completeness

Track evidence against the supported estimator configurations, backends and numerical profiles. Missing configurations must remain visible; evidence for one profile must not silently cover another.

## Review pipeline

Review stages and data flow

```text
┌────────────────────────────────────────────────────────────┐
│          Source/Header Manifest · Build Profiles           │
└─────────────────────────────┬──────────────────────────────┘
                              │
                              ▼
┌────────────────────────────────────────────────────────────┐
│                Deterministic AST Inventory                 │
└─────────────────────────────┬──────────────────────────────┘
                              │
          ┌───────────────────┴───────────────────┐
          │ Requirements · Lean/ESBMC Evidence    │
          └───────────────────┬───────────────────┘
                              │
                              ▼
┌────────────────────────────────────────────────────────────┐
│                   Mechanical Gap Checks                    │
└─────────────────────────────┬──────────────────────────────┘
                              │
                              ▼
┌────────────────────────────────────────────────────────────┐
│                       AI Review Queue                      │
└─────────────────────────────┬──────────────────────────────┘
                              │
                              ▼
┌────────────────────────────────────────────────────────────┐
│              Reviewed Mapping · Open Findings              │
└────────────────────────────────────────────────────────────┘
```

Missing mappings, incomplete evidence and unresolved inconsistencies enter the review queue. Changes to code, dependencies, configurations or proofs return affected items for review.

## Agent-assisted consistency audit

The agent compares implementation behavior, specifications and proof assumptions, including conventions, input domains, equations and failure handling. Record findings using the `PASS`/`GAP`/`NUMERICAL`/`MISMATCH` classifications.

The review must not weaken requirements, exclude missing evidence or modify production behavior merely to obtain a passing result.
