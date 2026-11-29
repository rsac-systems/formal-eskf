# FMEA: Math, core and frames

This is an index. Each linked child ID owns one detailed failure analysis; the
original family ID and requirement/FHA/FTA lineage remain unchanged. Read the
[shared scope](README.md) before assigning evidence or mitigation credit.

| Family / intended item | Detailed cases |
|---|---|
| [FMEA-C001](../scenarios/fmea.md#fmea-c001) — Core callers; INS/AHRS and all supported backends | [FMEA-C001-01](cases/fmea-c001-01.md): Finite input uses the wrong physical frame<br>[FMEA-C001-02](cases/fmea-c001-02.md): Nominal and error coordinates are confused |
| [FMEA-C002](../scenarios/fmea.md#fmea-c002) — Linear algebra backend and borrowed storage | [FMEA-C002-01](cases/fmea-c002-01.md): Unchecked coefficient index corrupts a matrix<br>[FMEA-C002-02](cases/fmea-c002-02.md): Allowed alias is overwritten before the operation succeeds |
| [FMEA-C003](../scenarios/fmea.md#fmea-c003) — Scalar math and target execution profile | [FMEA-C003-01](cases/fmea-c003-01.md): Finite scalar result violates the consuming accuracy budget<br>[FMEA-C003-02](cases/fmea-c003-02.md): Caller consumes unchanged output after a scalar failure |
| [FMEA-C004](../scenarios/fmea.md#fmea-c004) — Quaternion composition, inverse and vector action | [FMEA-C004-01](cases/fmea-c004-01.md): Composition order reverses the physical rotation<br>[FMEA-C004-02](cases/fmea-c004-02.md): Quaternion sign change is reported as physical motion |
| [FMEA-C005](../scenarios/fmea.md#fmea-c005) — Quaternion normalization and SO(3) branches | [FMEA-C005-01](cases/fmea-c005-01.md): Successful normalization does not establish a universal unit residual<br>[FMEA-C005-02](cases/fmea-c005-02.md): Small-angle branch has unqualified numerical error<br>[FMEA-C005-03](cases/fmea-c005-03.md): Principal Log discontinuity is treated as a continuous error |
| [FMEA-C006](../scenarios/fmea.md#fmea-c006) — Innovation Cholesky solve | [FMEA-C006-01](cases/fmea-c006-01.md): Ill-conditioned solve returns a finite inaccurate gain<br>[FMEA-C006-02](cases/fmea-c006-02.md): Rounded factorization failure withdraws required service |
| [FMEA-C007](../scenarios/fmea.md#fmea-c007) — Checked public operation and caller | [FMEA-C007-01](cases/fmea-c007-01.md): Checked failure is consumed as a successful transition<br>[FMEA-C007-02](cases/fmea-c007-02.md): An application assumes atomicity across separate core calls |
| [FMEA-C008](../scenarios/fmea.md#fmea-c008) — Direct nominal prediction during variable motion | [FMEA-C008-01](cases/fmea-c008-01.md): A plausible but wrong interval is integrated<br>[FMEA-C008-02](cases/fmea-c008-02.md): Within-step motion exceeds the direct nominal model |
| [FMEA-C009](../scenarios/fmea.md#fmea-c009) — Process noise and covariance prediction | [FMEA-C009-01](cases/fmea-c009-01.md): Noise density is supplied as sampled variance<br>[FMEA-C009-02](cases/fmea-c009-02.md): Finite symmetric covariance is no longer credible uncertainty |
| [FMEA-C010](../scenarios/fmea.md#fmea-c010) — Optional aggregate IMU propagation | [FMEA-C010-01](cases/fmea-c010-01.md): Integrated IMU meaning is misdeclared<br>[FMEA-C010-02](cases/fmea-c010-02.md): Aggregate envelope rejection removes a required interval |
| [FMEA-C011](../scenarios/fmea.md#fmea-c011) — Correction with effective gain | [FMEA-C011-01](cases/fmea-c011-01.md): State and Joseph covariance use different effective gains<br>[FMEA-C011-02](cases/fmea-c011-02.md): Necessary covariance checks admit an invalid statistical prior |
| [FMEA-C012](../scenarios/fmea.md#fmea-c012) — Injection and covariance reset | [FMEA-C012-01](cases/fmea-c012-01.md): Reset transports only the attitude block or wrong tangent basis<br>[FMEA-C012-02](cases/fmea-c012-02.md): Large injection exceeds the local covariance approximation |
| [FMEA-C013](../scenarios/fmea.md#fmea-c013) — Observation wrappers and sequential groups | [FMEA-C013-01](cases/fmea-c013-01.md): The same measurement information is fused twice<br>[FMEA-C013-02](cases/fmea-c013-02.md): A later observation uses linearization from an earlier prior |
| [FMEA-C014](../scenarios/fmea.md#fmea-c014) — Componentwise gate and runtime correction | [FMEA-C014-01](cases/fmea-c014-01.md): Successful innovation calculation is mistaken for fused data<br>[FMEA-C014-02](cases/fmea-c014-02.md): Wrong uncertainty makes the gate accept bad data or reject recovery |
| [FMEA-C015](../scenarios/fmea.md#fmea-c015) — Generated/dense arithmetic, precision and numerical acceptance | [FMEA-C015-01](cases/fmea-c015-01.md): Generated kernel no longer matches its selected layout or source<br>[FMEA-C015-02](cases/fmea-c015-02.md): Dense and generated implementations share the same equation error |
| [FMEA-C016](../scenarios/fmea.md#fmea-c016) — Geodetic/ECEF conversion, including poles and antimeridian | [FMEA-C016-01](cases/fmea-c016-01.md): A plausible height datum or angular unit is wrong<br>[FMEA-C016-02](cases/fmea-c016-02.md): Fixed-iteration inverse exceeds the required accuracy |
| [FMEA-C017](../scenarios/fmea.md#fmea-c017) — NED origins, vector bases and mixed-precision boundary | [FMEA-C017-01](cases/fmea-c017-01.md): Earth-scale narrowing destroys local resolution<br>[FMEA-C017-02](cases/fmea-c017-02.md): A proper rotation uses the wrong physical basis |
| [FMEA-C018](../scenarios/fmea.md#fmea-c018) — Origin rebase and all session owners | [FMEA-C018-01](cases/fmea-c018-01.md): Origin change commits only some state owners |
| [FMEA-C019](../scenarios/fmea.md#fmea-c019) — Long-distance operation and gravity refresh | [FMEA-C019-01](cases/fmea-c019-01.md): Coordinate correctness is mistaken for Earth-dynamics accuracy |
| [FMEA-C020](../scenarios/fmea.md#fmea-c020) — Geographic attachment after local-only operation | [FMEA-C020-01](cases/fmea-c020-01.md): First geographic attachment invents an absolute reference |
| [FMEA-C021](../scenarios/fmea.md#fmea-c021) — IMU/GNSS/body mounting offsets and publication point | [FMEA-C021-01](cases/fmea-c021-01.md): Sensor-point transport uses the wrong rate or epoch |
| [FMEA-C022](../scenarios/fmea.md#fmea-c022) — Consumer local/global frame binding | [FMEA-C022-01](cases/fmea-c022-01.md): Working-frame coordinates leak into the fixed consumer map |

[Cross-case actions](actions.md) own follow-up decisions. Case analysis completion
does not close the actions, qualify a deployment or accept risk.
