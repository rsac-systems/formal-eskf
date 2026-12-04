# Generated Kernel Proof Boundaries

[Proof index](README.md). These are scoped claims and dependencies, not a live pass report.

## Generated covariance prediction

`./scripts/verify_esbmc.sh pcov-generated` selects `ESKF_CODEGEN=1`. Its INS
caller profiles cover both scalar formats, attitude modes and whole-P aliases.
They execute the production caller with unconstrained pure producer returns,
checking complete F/P/R/Q forwarding, validation order, status propagation and
publication/rollback. Separate actual-kernel profiles check input frames and
mirroring on the same backend. Actual `publish_covariance` profiles check the
finite scan, exact copying without averaging and failure preservation; they
include all IEEE candidates and both aliases.

Acceptance also requires the matching `pcov` transition, quaternion-validation,
rotation and INS noise/storage producers, their Exp/normalization dependencies,
and the reused same-type matrix/finite/storage producers. INS caller summaries
also bind each 3x3 scale operand and the original dt. The variable force/bias
blocks return arbitrary IEEE matrices; actual same-type F-LINALG elementwise
profiles prove every multiplication coefficient and input preservation. The
fixed identity/dt block retains actual scaling. The dense reference caller also
binds all four 3x3 noise-block addition operands and complete result placement;
the same-type elementwise producer proves the actual additions. This separates
arithmetic from caller wiring without assuming a finite or successful result.
Successful noise construction supplies diagonal Q_i; the caller checks every F
entry. Symmetric PSD P remains a caller premise. Neither kernel nor publisher
summaries assume success, finiteness or symmetry. Exact kernel equations are
covered by separate codegen algebra evidence, not by these unconstrained-return
summaries.

## Generated reset, correction and transactions

`reset-generated` covers the actual INS reset caller in both reset modes and
both whole-P alias arrangements, with the same right-Jacobian/finite producers
as `reset`. Its kernel profiles check complete input frames and mirrored output;
it reuses the actual publisher from `pcov-generated`. The same-type INS storage
producer separates copy/zero construction from coordinate access. Acceptance
requires all 15 row partitions in each scalar format: each quantifies every
valid column and arbitrary IEEE cell/replacement values, checks both accessors,
and preserves every non-target cell and the independent copy. No row is sampled
and no numerical operating range is assumed. The dense finalizer oracle also
visits all named physical cells at compile time, independently of the production
coordinate accessor; its coefficient, publication and symmetry obligations share
one query without dropping a cell or predicate outcome.

The right-Jacobian coefficient oracle uses representation equality with signed
zero and NaN-class semantics. Its scalar predicate matches the independently
proved `verify_correction_equality` expression; both scalar profiles are required.

`correction-generated` separates three obligations for each explicit observation
layout: actual cross/innovation/Joseph kernel frames, actual dispatch forwarding,
and checked preparation/gain/Joseph callers. Body-vector dispatch must extract
the three correct skew-Jacobian entries. Joseph receives the full effective gain
and full correlated V; it does not assume an unconstrained optimal gain. Known
layouts require their exact H, supplied by the observation model/wrapper proofs.
Symmetric P/V and the structured A = I - KH are premises of the exact kernel
identities, not assumptions used to hide caller failures.

The caller summaries return arbitrary IEEE matrices and statuses. Operand and
frame comparisons visit every physical matrix cell. They are paired with the
existing exact-type validation, solve, matrix-product, subtraction,
finite and innovation-finalizer producers, plus an actual same-backend generated
publisher. Generated Joseph publication copies the mirrored result without a
second average. Logical stage counters in the common caller oracle describe
algebraic stages; they are not counts of executed dense operations.

`step-generated` checks production INS prediction, injection/reset and full
correction transactions, including state/P/error aliases and symbolic bias
permissions. Same-backend reset kernel and actual reset-frame profiles discharge
the terminal component's input/rollback contract in both reset modes. The exact
reset frame composes an actual same-backend Jacobian input-frame producer with
an unconstrained status/matrix summary. That producer also establishes zero or
one scalar-root call; the summary permits either count and arbitrary scratch
writes even on failure. Reset validation, the kernel frame and publication remain
separate obligations. Approximate reset keeps its actual short construction.
Injection, observation model/wrapper, bias-mask and solver dependencies remain
mandatory; a component summary alone is not a closed composition proof. AHRS and
arbitrary-H products retain their dense producer obligations.

These source behavior claims use fixed-array proof backends, binary32/binary64
and a 64-bit word model. Exact-real equivalence comes from the independent
codegen algebra/Lean certificates; finite-record IEEE error certificates do not
establish a uniform deployment error budget, repeated-step PSD or identical
dense/generated failure boundaries.
Target numerical budgets and deployed backend/library internals remain separate.
