# ESBMC Model Qualification

[Proof index](README.md). These are scoped claims and dependencies, not a live pass report.

## Reference-address tool qualification

[reference-address.patch](../../../../configs/esbmc/reference-address.patch) applies to
ESBMC commit `61172c6f9afe6faee097b117edd0347cfbb6f28d` (v8.4). It preserves the
pointer representing a reference when translating `&reference_returning_call()`;
the unpatched frontend takes the address of the temporary pointer instead.
It changes the verifier, not the estimator or a proof summary.

Build this optional tool separately, using Clang/LLVM 18 development files and
C++23 standard-library headers. The following enables the pinned Z3 and CVC5
dependencies; suites requiring Bitwuzla need that backend built separately.

```bash
git clone https://github.com/esbmc/esbmc.git tools/bootstrap/esbmc-reference
git -C tools/bootstrap/esbmc-reference checkout 61172c6f9afe6faee097b117edd0347cfbb6f28d
git -C tools/bootstrap/esbmc-reference apply "$PWD/configs/esbmc/reference-address.patch"
git -C tools/bootstrap/esbmc-reference apply "$PWD/configs/esbmc/ieee-frame.patch"
git -C tools/bootstrap/esbmc-reference apply "$PWD/configs/esbmc/array-filler.patch"
git -C tools/bootstrap/esbmc-reference apply "$PWD/configs/esbmc/direct-construction.patch"
git -C tools/bootstrap/esbmc-reference apply "$PWD/configs/esbmc/conditional-reference.patch"
git -C tools/bootstrap/esbmc-reference apply "$PWD/configs/esbmc/conditional-pointer-choice.patch"
git -C tools/bootstrap/esbmc-reference apply "$PWD/configs/esbmc/conditional-member-object.patch"
git -C tools/bootstrap/esbmc-reference apply "$PWD/configs/esbmc/lambda-identity.patch"
git -C tools/bootstrap/esbmc-reference apply "$PWD/configs/esbmc/defaulted-equality.patch"
git -C tools/bootstrap/esbmc-reference apply "$PWD/configs/esbmc/temporary-decay.patch"
git -C tools/bootstrap/esbmc-reference apply "$PWD/configs/esbmc/constexpr-initialization.patch"
git -C tools/bootstrap/esbmc-reference apply "$PWD/configs/esbmc/trivial-array-copy.patch"
git -C tools/bootstrap/esbmc-reference apply "$PWD/configs/esbmc/complete-subobject-copy.patch"
cmake -S tools/bootstrap/esbmc-reference -B tools/bootstrap/esbmc-reference/build -G Ninja \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang-18 -DCMAKE_CXX_COMPILER=clang++-18 \
    -DLLVM_DIR=/usr/lib/llvm-18/lib/cmake/llvm -DClang_DIR=/usr/lib/llvm-18/lib/cmake/clang \
    -DDOWNLOAD_DEPENDENCIES=ON -DENABLE_Z3=ON -DENABLE_CVC5=ON -DBUILD_TESTING=OFF \
    -DENABLE_BUNDLE_LIBC_32BIT=OFF
cmake --build tools/bootstrap/esbmc-reference/build --target esbmc --parallel 2
FORMAL_ESKF_ESBMC="$PWD/tools/bootstrap/esbmc-reference/build/src/esbmc/esbmc" \
    ./tests/tools/test_esbmc.sh --references
FORMAL_ESKF_ESBMC="$PWD/tools/bootstrap/esbmc-reference/build/src/esbmc/esbmc" \
    ./tests/tools/test_esbmc.sh --frames
FORMAL_ESKF_ESBMC="$PWD/tools/bootstrap/esbmc-reference/build/src/esbmc/esbmc" \
    ./tests/tools/test_esbmc.sh --initialization
FORMAL_ESKF_ESBMC="$PWD/tools/bootstrap/esbmc-reference/build/src/esbmc/esbmc" \
    ./tests/tools/test_esbmc.sh --lambdas
FORMAL_ESKF_ESBMC="$PWD/tools/bootstrap/esbmc-reference/build/src/esbmc/esbmc" \
    ./tests/tools/test_esbmc.sh --comparisons
FORMAL_ESKF_ESBMC="$PWD/tools/bootstrap/esbmc-reference/build/src/esbmc/esbmc" \
    ./tests/tools/test_esbmc.sh --temporaries
FORMAL_ESKF_ESBMC="$PWD/tools/bootstrap/esbmc-reference/build/src/esbmc/esbmc" \
    ./tests/tools/test_esbmc.sh --array-copies
FORMAL_ESKF_ESBMC="$PWD/tools/bootstrap/esbmc-reference/build/src/esbmc/esbmc" \
    ./scripts/verify_esbmc.sh delayed-views
```

This build provides 64-bit target models. Apply the [execution limits](../../../guides/verification.md#proof-execution-resources) to
builds and solver runs. Record the upstream commit, patch and binary hashes,
compiler/LLVM/solver versions and test logs.
The reference checks require twenty-six positive entry points, fourteen intentional
failures at named assertions, one expected array-bounds violation and GCC/Clang native witnesses at unoptimized
and optimized settings with warnings treated as errors. They cover live-object
alias identity,
write-through behavior, single evaluation, and pointer/array/function references;
they do not qualify all C++ lifetime rules or the entire modified verifier.
The additional [conditional-reference.patch](../../../../configs/esbmc/conditional-reference.patch)
distributes the address of a conditional lvalue over its selected branch. This
includes scalar fields: leaving a scalar selector inside an address expression can introduce an unversioned
condition and a spurious write to the other field.
Implicit call-argument conversion happens after expression adjustment and must
also preserve that selection. Qualification covers symbolic mutable/const
references, repeated loop binding, constructor arguments (including constant
conditions), nested selections, returned references, selected-branch evaluation
counts and wrong-object rejection. Scalar controls cover bool/integer/double
identity, adjacent-field preservation, argument/return binding and mixed-type
conditional temporaries; NaN classification and signed zero are retained. The
reference preflight checks ordinary address identity, constructor binding and
scalar conditional writes before affected source suites.
The `bias-reset`
selector and `all` check the loop case before execution. This is a verifier fix;
production reference binding remains unchanged. General aggregate copying and
C++ lifetime rules still require their own qualification.

[conditional-pointer-choice.patch](../../../../configs/esbmc/conditional-pointer-choice.patch)
keeps a conditional choice of stable addresses as guarded accesses instead of
merging its offsets into one dynamic access across the enclosing aggregate.
The selector retains its value at reference binding time, even after the source
variable changes. Each arm still uses the ordinary bounds, lifetime and alignment
checks; the transformation neither narrows inputs nor disables safety properties.
Qualification adds selector changes, pointer reassignment, nested choices,
unchosen one-past pointers and a required out-of-bounds failure. The reference
preflight includes the binding-epoch case. These are scoped tool checks, not a
proof of the optimizer or all C++ pointer behavior.

Rerun affected source proofs with this exact tool identity. Existing results
from another binary are not automatically transferred.
The full runner includes `delayed-views`, `delayed-seed`, `delayed-storage` and
`delayed-history`;
these selections run a reference-identity preflight before starting any
profiles, so an unpatched binary fails immediately.
The preflight does not replace the positive/negative qualification above. Keep
tool failures visible rather than omitting profiles from the inventory or
transferring a different binary's result.

## Template-local lambda qualification

[lambda-identity.patch](../../../../configs/esbmc/lambda-identity.patch) applies
with the preceding patches to the same pinned source. Clang USRs can coincide
for distinct template-local lambda call operators. The patch distinguishes
operators and their parameters by closure identity, and closure types by their
source location and enclosing instantiated declaration. Otherwise the verifier
can replace a call to one closure with another, including false recursion in
output-parameter validation. Production lambdas and their behavior are unchanged.

`./tests/tools/test_esbmc.sh --lambdas` checks distinct operators, reference/value
captures and multiple template instances. Three positive cases and three named
negative assertions are required. The fixture also supports native compilation
with `FORMAL_ESKF_NATIVE`. The output selectors check the identity preflight;
full qualification and affected producer reruns remain mandatory. These cases
do not qualify arbitrary nested/generic closures, lifetime rules or all C++.

## Defaulted member equality

[defaulted-equality.patch](../../../../configs/esbmc/defaulted-equality.patch)
names the single unnamed parameter of a defaulted member `operator==`, using
the enclosing method identity. The pinned frontend otherwise leaves the RHS
reference unbound in the synthesized comparison body. Named parameters and
production comparison declarations remain unchanged.

`./tests/tools/test_esbmc.sh --comparisons` checks simple/nested objects,
rewritten inequality, temporary operands with one evaluation, signed/unsigned
template instances and named parameters. Require all positive properties,
intentional failures at their named assertions and GCC/Clang native witnesses.
This qualification is not a proof of arbitrary comparison operators, free/friend
comparisons, C++23 explicit object parameters or the entire verifier. Retain the
prior tool binary and rerun affected source proofs with the qualified identity;
missing or failed comparisons must not become a fieldwise estimator rewrite.

## IEEE frame tool qualification

[ieee-frame.patch](../../../../configs/esbmc/ieee-frame.patch) applies after the
reference-address patch to the same pinned ESBMC source. It corrects two verifier
operations: a bit-cast must load a materialized temporary or reference operand
before its reference annotation is erased; internal floating-point expression
identity must compare representations, consistent with the existing expression
hash. Numeric IEEE equality remains distinct from expression identity: positive
and negative zero compare numerically equal, and NaN compares unequal to itself.

`./tests/tools/test_esbmc.sh --frames` checks both scalar formats, with fourteen positive
properties and six intentional failures at named assertions. The properties cover
arbitrary IEEE field equality, signed-zero literals, non-NaN representation round
trips, reference/value operands with single evaluation, non-NaN sign inversion
and NaN classification. They do not promise NaN-payload preservation or qualify
all bit-cast types and the entire verifier. Keep these tool cases separate from
estimator requirement coverage.

The delayed-owner selections and `all` also run the signed-zero/temporary preflight
in both formats. A failed preflight stops execution; it is not a substitute for
the full positive/negative qualification. A tool change requires new binary and
patch identities and reruns of affected source evidence, including IEEE storage
frames. Earlier evidence is not transferred to the patched binary. Reviewed
source, qualification and affected reruns are required together; passing this
small qualification alone does not establish that all prior proofs remain valid.

## Aggregate initialization tool qualification

[array-filler.patch](../../../../configs/esbmc/array-filler.patch) applies to the same
pinned frontend. It materializes Clang's omitted array-element initializers
separately and completes each C++ element's initialization before the next.
Zero-filling alone loses nonzero default member values, including the identity
quaternion in an output history record; sharing or delaying evaluation can also
change constructor and initializer side effects. Production initialization must
not be rewritten to accommodate that verifier defect.

`./tests/tools/test_esbmc.sh --initialization` compares the cases with a native C/C++
compiler and checks both scalar formats. It covers default and partial record
arrays, nested and empty arrays, constructor/default-member evaluation order,
explicit scalar initializers and C zero-fill/designated initialization. Named
negative controls must fail their intended assertions. This qualification
concerns those initialization semantics, not the complete frontend or compiler.
Retain its tool/source identities and native/solver results with the accepted
output-owner evidence; a preflight alone does not replace these checks.

Symbolic conditional copies of nested aggregate values remain an isolated tool
limitation in this build. Output reset source-step profiles bind each Boolean
seed/history case separately; both cases and all physical slots are mandatory.
The production conditional is unchanged. Proof oracles avoid that unsupported
aggregate-copy construct. This does not establish general conditional-copy or
constant-evaluation support for unrelated source.

### Conditional member-object pointers

[conditional-member-object.patch](../../../../configs/esbmc/conditional-member-object.patch)
preserves the selected subobject when a conditional class glvalue is used directly
as a member-call object or overloaded-assignment target. Its implicit `this`
parameter is an ordinary pointer, so reference-parameter qualification alone does
not cover this conversion. The earlier tool could direct a write to the other
subobject. Const member calls use the same conversion and need qualification
as well. The patch distributes this pointer conversion into the selected branch
without evaluating the other branch.

Reference controls cover mutable and const calls, assignment and its returned
reference, constant and nested conditions, selector side effects, and a returned
reference retained after the selector changes. Three named false claims must
still fail; native GCC/Clang controls compare the same cases. The runner's
reference preflight includes a direct conditional member call and rejects tools
without this behavior. Rerun affected source profiles with the qualified tool;
these checks do not establish arbitrary C++ object-model support.

### Direct local construction

[direct-construction.patch](../../../../configs/esbmc/direct-construction.patch)
constructs a local class directly in its declared storage. The frontend's
constructor initializer previously created an extra temporary and copied its
fields, invalidating retained `this` or member addresses. This patch applies to
constructor initializers with the same object type; reference-bound temporaries
retain their separate storage path. It does not rewrite ESKF source.

The initialization qualification and its preflight include direct mutable/const
construction, member-call effects, explicit copy construction and one local
lifetime. GCC/Clang witnesses at `-O0`/`-O2` with `-Werror` and named negative
controls distinguish intended effects from a copied temporary.

The diagnostic `verify_bound_temporary` in the same fixture passes natively but
fails with both the preceding and patched verifier: a reference-bound temporary
that retains its own address is not qualified. It is intentionally separate from
the positive initialization suite. Do not accept a source claim that depends on
that identity until the limitation is resolved. This qualification does not
establish all C++ lifetime, exception or copy-elision semantics. Changed tool
identity requires affected proof reruns under the evidence policy.

## Materialized pointer qualification

[temporary-decay.patch](../../../../configs/esbmc/temporary-decay.patch) applies
with the preceding patches to the same pinned frontend. It converts a
materialized temporary to the type assigned by Clang before creating its storage.
Array/function decay is otherwise deferred; a pointer temporary could incorrectly
copy a string literal into a local array, producing an invalid returned diagnostic
pointer. This is a verifier correction; production parameter validation is unchanged.

`./tests/tools/test_esbmc.sh --temporaries` requires five positive properties,
two failures at their named assertions and four GCC/Clang Debug/optimized native
runs. Cases cover returned string literals, mutable/const array identity and
writes, single evaluation, function-pointer calls, scalar conversions and all
21 entries of a temporary pair-list selection. `session-construction` and `all`
run the pair-list preflight; a failed or incomplete result stops execution.
These checks do not qualify every C++ temporary, destructor or lifetime rule.
Retain the prior tool binary, qualify the new identity and rerun affected proofs;
earlier evidence is not transferred automatically.

## Integral constant initialization

[constexpr-initialization.patch](../../../../configs/esbmc/constexpr-initialization.patch)
materializes Clang's evaluated value for static-storage C++ `constexpr` integral
and enumeration objects up to 64 bits. Early template conversion can otherwise
insert a layout member before the namespace constant used by its initializer;
the modeled runtime reads zero instead of the language-defined constant. This
can select a disabled feature path even when `static_assert` accepts the enabled
profile. Production configuration and runtime code are unchanged.

The existing initialization qualification and preflight include a template
defined before its layout, true/false flags, chained arithmetic, signed values,
a full-width unsigned mask, an enum and addressed constants. Native GCC/Clang
debug/optimized witnesses and named negative controls accompany the symbolic
checks. A nonconstant initializer case checks that ordered side effects remain
unchanged. This scope excludes wider integers, constexpr floating-point values,
pointers and class objects; their conversion is unchanged by this patch.

A successful old query is not evidence that its runtime feature flags matched
the intended profile. Recheck affected template/profile bindings and rerun
dependent claims with the qualified binary; preserve failed attempts and the
source, patch and tool identities. This is scoped model qualification, not
certification of the verifier.

## Trivial record-array copying

[trivial-array-copy.patch](../../../../configs/esbmc/trivial-array-copy.patch)
handles Clang's implicit array-element copy/move construction before converting
it to an indexed load. The unpatched frontend treats that constructor as an index
expression and can crash. Only a trivial copy/move constructor with one indexed
source argument is unwrapped. Nontrivial construction and side-effecting common
sources are rejected explicitly; unsupported initializer forms fail closed.
The existing array index/element assembly remains unchanged.

`tests/tools/test_esbmc.sh --array-copies` checks complete scalar/record array
copying, moves, nested aggregate return and drain/default clear, with binary32
and binary64 payloads, with native-array and flattened-array encodings. Named
negative controls distinguish first/last elements,
independent copies and default zero. Nontrivial construction must be rejected
with the expected conversion diagnostic. GCC/Clang `-O0`/`-O2` witnesses check the
same defined cases. The reporting selector requires a member-copy preflight using
the same tuple and floating-point encoding as qualification.

This qualifies the named subset, not arbitrary constructors, array-source side
effects, padding, lifetime tricks or all C++ object representations. Rerun prior
reference, IEEE-frame, initialization, lambda, comparison and temporary controls
when accepting the new binary. Preserve the old binary and failed evidence;
source acceptance must identify the binary actually used.

### Complete-subobject memory copies

[complete-subobject-copy.patch](../../../../configs/esbmc/complete-subobject-copy.patch)
extends the verifier's existing whole-object `memcpy`/`memmove` optimization to
complete, same-type subobjects at known byte-aligned offsets. It uses the
verifier's type layout to locate matching members or array elements, retains
the surrounding object and keeps the original pointer/range checks. Partial,
cross-member, differently typed and unsupported ranges retain the existing
byte-copy path. This changes encoding cost, not production source or permitted
inputs. No solver failure is converted to success.

The `--array-copies` qualification includes mixed record/scalar members, nested
arrays, symbolic-index reads, constant-index same-owner copies, neighboring storage, zero
replacement, overlapping byte ranges and representation copies between different
scalar types. Indexed-read oracles inspect source fields directly, avoiding a
second indexed record copy that could repeat the same modeling error. The indexed
record queries require the array flattener used by `session-selection`; no
qualification of that additional case in the non-flattened encoding or symbolic-index
whole-record writes is claimed. Selection reads records and clears scalar timestamps;
it does not copy whole records between symbolic array positions. Qualification
requires named negative controls, invalid source/destination range rejection and native
GCC/Clang controls in both scalar formats. The reporting preflight selects the
member-copy case. Full qualification and all affected source queries must use
the same tool identity; these controls do not qualify the entire memory model
or arbitrary target layouts.

## Direct prediction storage projection

The [prediction boundary](ins-prediction.md) owns the reviewed ring no-access
model and covariance-row projection. Its runner preflight checks arbitrary typed
witness identity and named rejection of mutable indexing, const indexing and fill
under the selected array/tuple encoding. Native controls use the real storage
and complete-matrix summaries. Complete phase/row results and producer contracts
remain necessary; these controls alone do not prove storage refinement or
permit byte/layout-dependent caller behavior. Source bindings and feature-profile
guards fail closed when the reviewed caller shape changes.

## Bias qualification library boundary

The [bias boundary](bias-stability.md#monitor-transitions) allocates finite-domain
initializer-list extrema and pure permission traversal. Actual monitor queries
assert the extrema premise for arbitrary inputs; only standalone library queries
assume their declared finite operand domain. Native standard-library agreement,
first-tie/signed-zero and traversal controls accompany those models. They do not
qualify arbitrary library implementations or callback order. The session handoff
also retains the reference-loop preflight for its actual numerical bias reset.
