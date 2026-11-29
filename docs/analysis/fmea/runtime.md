# FMEA: Runtime

This is an index. Each linked child ID owns one detailed failure analysis; the
original family ID and requirement/FHA/FTA lineage remain unchanged. Read the
[shared scope](README.md) before assigning evidence or mitigation credit.

| Family / intended item | Detailed cases |
|---|---|
| [FMEA-C023](../scenarios/fmea.md#fmea-c023) — Producer clocks and observation selection | [FMEA-C023-01](cases/fmea-c023-01.md): Plausible timestamps select the wrong physical observation |
| [FMEA-C024](../scenarios/fmea.md#fmea-c024) — Fixed ring storage and borrowed views | [FMEA-C024-01](cases/fmea-c024-01.md): Ring overwrite loses an interval still required by its owner<br>[FMEA-C024-02](cases/fmea-c024-02.md): A borrowed ring view is used after mutation |
| [FMEA-C025](../scenarios/fmea.md#fmea-c025) — IMU seed, admission and completion cursor | [FMEA-C025-01](cases/fmea-c025-01.md): IMU completion skips or duplicates a required interval<br>[FMEA-C025-02](cases/fmea-c025-02.md): An allowed IMU hold is treated as measured motion |
| [FMEA-C026](../scenarios/fmea.md#fmea-c026) — Observation and context queues | [FMEA-C026-01](cases/fmea-c026-01.md): Observation queue mixes old and new source generations<br>[FMEA-C026-02](cases/fmea-c026-02.md): Future-known context is applied retrospectively |
| [FMEA-C027](../scenarios/fmea.md#fmea-c027) — Two-rate aggregate session history | [FMEA-C027-01](cases/fmea-c027-01.md): Aggregate and fast-output endpoints diverge |
| [FMEA-C028](../scenarios/fmea.md#fmea-c028) — Session phase orchestration and external model reply | [FMEA-C028-01](cases/fmea-c028-01.md): Valid phase carries a stale external model reply<br>[FMEA-C028-02](cases/fmea-c028-02.md): Later session failure follows earlier committed corrections |
| [FMEA-C029](../scenarios/fmea.md#fmea-c029) — Current output prediction and delayed feedback | [FMEA-C029-01](cases/fmea-c029-01.md): Delayed feedback uses the wrong output endpoint<br>[FMEA-C029-02](cases/fmea-c029-02.md): Finite feedback gains yield inadequate tracking dynamics |
| [FMEA-C030](../scenarios/fmea.md#fmea-c030) — Output reset/rebase history transaction | [FMEA-C030-01](cases/fmea-c030-01.md): Reset or rebase transforms only part of output history |
| [FMEA-C031](../scenarios/fmea.md#fmea-c031) — Strict standalone startup versus staged session | [FMEA-C031-01](cases/fmea-c031-01.md): Startup policy or failure classification removes partial service |
| [FMEA-C032](../scenarios/fmea.md#fmea-c032) — IMU seed and covariance-based tilt milestone | [FMEA-C032-01](cases/fmea-c032-01.md): Apparent gravity yields a confident wrong tilt |
| [FMEA-C033](../scenarios/fmea.md#fmea-c033) — One-time external attitude prior | [FMEA-C033-01](cases/fmea-c033-01.md): External initial attitude supplies false lasting confidence |
| [FMEA-C034](../scenarios/fmea.md#fmea-c034) — Independent output capabilities and consumers | [FMEA-C034-01](cases/fmea-c034-01.md): Finite state is exported as unsupported navigation |
| [FMEA-C035](../scenarios/fmea.md#fmea-c035) — Unaided numerical regularization and recovery | [FMEA-C035-01](cases/fmea-c035-01.md): Numerical regularization is mistaken for information recovery |
| [FMEA-C036](../scenarios/fmea.md#fmea-c036) — Velocity limit, terminal fault and session restart | [FMEA-C036-01](cases/fmea-c036-01.md): Velocity limiting conceals a physical state discontinuity<br>[FMEA-C036-02](cases/fmea-c036-02.md): Terminal fault or restart removes required service |
| [FMEA-C037](../scenarios/fmea.md#fmea-c037) — Source/calibration event with old data queued | [FMEA-C037-01](cases/fmea-c037-01.md): An IMU identity change resets the wrong state or repeats at the delayed horizon |
| [FMEA-C038](../scenarios/fmea.md#fmea-c038) — Main versus current-output bias handoff | [FMEA-C038-01](cases/fmea-c038-01.md): Current output uses a new bias before delayed feedback commits |
| [FMEA-C039](../scenarios/fmea.md#fmea-c039) — Prediction health, motion and learning controls | [FMEA-C039-01](cases/fmea-c039-01.md): Health-derived inhibition or noise is applied to the wrong axis |
| [FMEA-C040](../scenarios/fmea.md#fmea-c040) — Bias limiting and calibration stability monitor | [FMEA-C040-01](cases/fmea-c040-01.md): Stable or clamped bias is reported as accurate calibration |
| [FMEA-C041](../scenarios/fmea.md#fmea-c041) — Vertical acceleration health | [FMEA-C041-01](cases/fmea-c041-01.md): Correlated innovations or absent clipping misclassify vertical acceleration |
| [FMEA-C042](../scenarios/fmea.md#fmea-c042) — Gravity observation and full-P correction | [FMEA-C042-01](cases/fmea-c042-01.md): Gravity correction treats sustained specific force as attitude information |
| [FMEA-C043](../scenarios/fmea.md#fmea-c043) — Gravity sampling, diagnostic LPF and eligibility | [FMEA-C043-01](cases/fmea-c043-01.md): Gravity sample eligibility contradicts clipping requirements or crosses invalid intervals |
| [FMEA-C044](../scenarios/fmea.md#fmea-c044) — ZUPT eligibility, cadence and physical rest | [FMEA-C044-01](cases/fmea-c044-01.md): False physical rest triggers a precise zero-velocity update |
| [FMEA-C045](../scenarios/fmea.md#fmea-c045) — Receiver qualification and selected logical stream | [FMEA-C045-01](cases/fmea-c045-01.md): Coherent false GNSS passes receiver quality |
| [FMEA-C046](../scenarios/fmea.md#fmea-c046) — Qualification, operation permission and recovery feedback | [FMEA-C046-01](cases/fmea-c046-01.md): Permission or rejected fusion falsely advances GNSS progress |
| [FMEA-C047](../scenarios/fmea.md#fmea-c047) — Independent GNSS groups and live mask changes | [FMEA-C047-01](cases/fmea-c047-01.md): Live GNSS masks conflate disabled observations with disabled state updates |
| [FMEA-C048](../scenarios/fmea.md#fmea-c048) — Position/velocity reset and selected covariance blocks | [FMEA-C048-01](cases/fmea-c048-01.md): GNSS reset updates the wrong physical span or leaves stale output history |
| [FMEA-C049](../scenarios/fmea.md#fmea-c049) — Bounded vertical innovation exception | [FMEA-C049-01](cases/fmea-c049-01.md): Vertical recovery exception bypasses the wrong rejection |
| [FMEA-C050](../scenarios/fmea.md#fmea-c050) — Pressure to barometric altitude and Down observation | [FMEA-C050-01](cases/fmea-c050-01.md): Pressure/altitude conversion uses the wrong units or Down sign<br>[FMEA-C050-02](cases/fmea-c050-02.md): Valid atmospheric conversion gives a physically biased altitude |
| [FMEA-C051](../scenarios/fmea.md#fmea-c051) — Paired GNSS ellipsoid/MSL datum | [FMEA-C051-01](cases/fmea-c051-01.md): Unpaired or stale GNSS heights corrupt the altitude datum |
| [FMEA-C052](../scenarios/fmea.md#fmea-c052) — Two-source offset learning and reference selection | [FMEA-C052-01](cases/fmea-c052-01.md): A height sample learns its own offset before being fused |
| [FMEA-C053](../scenarios/fmea.md#fmea-c053) — Height lifecycle, warmup and whole update | [FMEA-C053-01](cases/fmea-c053-01.md): Height receipt/warmup or late failure falsely commits usable height |
| [FMEA-C054](../scenarios/fmea.md#fmea-c054) — Optional ground-effect context and barometer residual | [FMEA-C054-01](cases/fmea-c054-01.md): Stale ground context sustains a height residual deadzone |
| [FMEA-C055](../scenarios/fmea.md#fmea-c055) — Fixed-field observation and optional tilt protection | [FMEA-C055-01](cases/fmea-c055-01.md): Magnetic tilt protection projects the wrong direction or covariance gain |
| [FMEA-C056](../scenarios/fmea.md#fmea-c056) — Field plausibility and heading consistency | [FMEA-C056-01](cases/fmea-c056-01.md): A self-consistent magnetic disturbance passes plausibility |
| [FMEA-C057](../scenarios/fmea.md#fmea-c057) — Geographic model lookup, frame and adoption | [FMEA-C057-01](cases/fmea-c057-01.md): Magnetic model lookup/adoption has the wrong frame or provenance |
| [FMEA-C058](../scenarios/fmea.md#fmea-c058) — Magnetic source lifecycle and reset filter | [FMEA-C058-01](cases/fmea-c058-01.md): Magnetic source qualification or feedback carries stale state |
| [FMEA-C059](../scenarios/fmea.md#fmea-c059) — Authorized heading/covariance reset | [FMEA-C059-01](cases/fmea-c059-01.md): Heading reset changes the wrong rotation or covariance span |

[Cross-case actions](actions.md) own follow-up decisions. Case analysis completion
does not close the actions, qualify a deployment or accept risk.
