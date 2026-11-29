# FMEA: Outputs, deployment and assurance

This is an index. Each linked child ID owns one detailed failure analysis; the
original family ID and requirement/FHA/FTA lineage remain unchanged. Read the
[shared scope](README.md) before assigning evidence or mitigation credit.

| Family / intended item | Detailed cases |
|---|---|
| [FMEA-C060](../scenarios/fmea.md#fmea-c060) — Raw diagnostic snapshots and sensor outcomes | [FMEA-C060-01](cases/fmea-c060-01.md): Diagnostic success hides skipped, rejected or failed work |
| [FMEA-C061](../scenarios/fmea.md#fmea-c061) — Output uncertainty and capability serialization | [FMEA-C061-01](cases/fmea-c061-01.md): Wire uncertainty implies a current body covariance that was never computed |
| [FMEA-C062](../scenarios/fmea.md#fmea-c062) — Reset counters/deltas and multi-topic publication | [FMEA-C062-01](cases/fmea-c062-01.md): Reset deltas or separate publications describe incompatible epochs |
| [FMEA-C063](../scenarios/fmea.md#fmea-c063) — No-IMU expiry and output delivery | [FMEA-C063-01](cases/fmea-c063-01.md): Missing IMU leaves a stale output valid to an external consumer<br>[FMEA-C063-02](cases/fmea-c063-02.md): Publication failure leaves only some consumers updated |
| [FMEA-C064](../scenarios/fmea.md#fmea-c064) — Single writer, snapshots and resource lifetime | [FMEA-C064-01](cases/fmea-c064-01.md): Concurrent access or callback teardown violates single-writer ownership |
| [FMEA-C065](../scenarios/fmea.md#fmea-c065) — Deadline, storage and stack under simultaneous work | [FMEA-C065-01](cases/fmea-c065-01.md): Combined bounded operations exceed the deployment deadline or memory |
| [FMEA-C066](../scenarios/fmea.md#fmea-c066) — Configuration validation and activation | [FMEA-C066-01](cases/fmea-c066-01.md): Invalid or ineffective configuration survives activation<br>[FMEA-C066-02](cases/fmea-c066-02.md): Translation units compile incompatible estimator definitions |
| [FMEA-C067](../scenarios/fmea.md#fmea-c067) — Rate change and physical-time/noise meaning | [FMEA-C067-01](cases/fmea-c067-01.md): Frequency changes preserve numbers but change physical behavior |
| [FMEA-C068](../scenarios/fmea.md#fmea-c068) — PX4 replay session, event order and absent metadata | [FMEA-C068-01](cases/fmea-c068-01.md): PX4 replay preprocessing invents timing or health information |
| [FMEA-C069](../scenarios/fmea.md#fmea-c069) — Replay GNSS quality, gates and lifecycle wiring | [FMEA-C069-01](cases/fmea-c069-01.md): Replay GNSS preprocessing bypasses live quality or success semantics |
| [FMEA-C070](../scenarios/fmea.md#fmea-c070) — Replay gravity and magnetic observations/reference | [FMEA-C070-01](cases/fmea-c070-01.md): Replay gravity or magnetic preparation changes the observation being evaluated |
| [FMEA-C071](../scenarios/fmea.md#fmea-c071) — KITTI initialization, gaps and geographic preparation | [FMEA-C071-01](cases/fmea-c071-01.md): KITTI demo priors or fused OXTS data become independent benchmark truth |
| [FMEA-C072](../scenarios/fmea.md#fmea-c072) — Release/profile acceptance and evidence reuse | [FMEA-C072-01](cases/fmea-c072-01.md): Evidence is reused beyond its source, profile or property<br>[FMEA-C072-02](cases/fmea-c072-02.md): Shared specification or oracle error makes all checks agree |

[Cross-case actions](actions.md) own follow-up decisions. Case analysis completion
does not close the actions, qualify a deployment or accept risk.
