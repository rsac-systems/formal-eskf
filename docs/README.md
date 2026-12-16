# Documentation

Choose the task below, then follow the linked contracts and dependencies.
Read only the relevant branches; a complete safety or coverage inventory instead
reads its declared scope in bounded groups.

| Task | Start here |
|---|---|
| Build or run a replay | [Quick Start](../README.md#quick-start) and [replay guide](guides/validation-data.md) |
| Use the portable INS runtime | [Runtime guide](guides/navigation-runtime.md) |
| Configure the library or module | [Configuration guide](guides/configuration.md) |
| Deploy on PX4 | [PX4 application](../apps/px4/README.md) |
| Understand ownership and data flow | [Architecture overview](spec/architecture/overview.md) |
| Find required behavior and its design | [Specification index](spec/README.md) |
| Design or run verification | [Verification index](spec/verification/README.md) |
| Review hazards and failure scenarios | [Safety inventory](analysis/scenarios/README.md), [shared controls](analysis/mitigations.md), [detailed-analysis templates](analysis/safety-templates.md) |
| Find remaining work | [Roadmap](roadmap.md) |

## Contributing

- [AGENTS.md](../AGENTS.md) routes agent work; [coding style](guides/coding-style.md)
  defines readability conventions and links the language subset.
- [Specification template](spec/TEMPLATE.md) defines requirement and design writing.
- [Call-graph review](guides/call-graph.md) supports source impact analysis.
- [SPDX adoption plan](analysis/spdx-adoption.md) covers the E-PRED exchange pilot and remaining migration work.
- [TLA+ evaluation](analysis/tla-evaluation.md) defines the proposed lifecycle pilot and its acceptance boundaries.

## Supporting explanations

- [Magnetic tilt projection](guides/magnetic-tilt-protection.md): geometry and derivation.
- [Origin rebasing](analysis/origin-rebasing.md): coordinate choices and rationale.

## Document authority

[Record ownership](spec/verification/assurance.md#record-ownership) distinguishes
contracts, design, profiles, analysis, mappings and execution evidence. Indexes
locate these records; they do not maintain a second approval or progress report.
Unreviewed notes remain local inputs. Required behavior and acceptance assumptions
must remain in their canonical owners, not only in a research note or chat.

Retain requirement IDs and meaningful anchors when reorganizing documents.
Check links, tooling paths and traceability; a move does not establish fresh
verification. Development logs stay in local output. Release evidence needs an
identified source/configuration/tool baseline and a retrievable artifact.
