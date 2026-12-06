/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.Initialization
import FormalESKF.CovarianceGuard
import FormalESKF.BiasReset
import FormalESKF.OriginRebase
import FormalESKF.MagneticReset
import FormalESKF.AggregatePrediction

/-! Successful INS operation composition for the distinct direct and aggregate models. These transitions describe
committed mathematical state/P changes, not callbacks or exception handling.
Eligibility, histories, field frames, source binding and rounded execution need
separate evidence. A failed callback may already contain a committed prefix. -/
namespace FormalESKF.ESKF
noncomputable section
open Matrix SO3 Quaternion

/-- Both correction and Joseph consume the same effective gain. It may already
include disabled bias rows and the magnetic Down projection. -/
def correctInsEffective {m : ℕ} (mode : ResetMode) (x : InsEstimate)
    (r : Fin m → ℝ) (H : Matrix (Fin m) (Fin 15) ℝ) (V : Covariance m)
    (K : Matrix (Fin 15) (Fin m) ℝ) : InsEstimate :=
  let result := injectAndResetIns mode x.1 (josephCovariance x.2 H V K)
    (unpackInsError (K *ᵥ r))
  (result.1, result.2.1)

theorem correctInsEffective_valid {m : ℕ} (mode : ResetMode) {x : InsEstimate}
    (hx : ValidInsEstimate x) (r : Fin m → ℝ) (H : Matrix (Fin m) (Fin 15) ℝ)
    {V : Covariance m} (hV : V.PosSemidef) (K : Matrix (Fin 15) (Fin m) ℝ) :
    ValidInsEstimate (correctInsEffective mode x r H V K) := by
  have h := injectAndResetIns_invariants mode hx.1 (josephCovariance_posSemidef H K hx.2 hV)
    (unpackInsError (K *ᵥ r))
  exact ⟨h.1, h.2.1⟩

/-- INS specialization of heading covariance reset, at attitude offset six.
The block construction includes all cross-covariances. -/
def insHeadingResetCovariance (before after : Matrix3 ℝ) (variance : ℝ) (P : Covariance 15) :=
  let A := blockDiagonal ![1, 1, magneticResetTransform before after, 1, 1]
  let u := blockVector ![0, 0, magneticResetAxis after, 0, 0]
  sandwich A P + navigationVariance variance • vecMulVec u u

/-- The complete 5-by-5 block equation, including transformed attitude cross
blocks and untouched non-attitude blocks. This fixes the INS offset explicitly. -/
theorem insHeadingResetCovariance_blocks (before after : Matrix3 ℝ) (variance : ℝ)
    (P : Covariance 15) (b c : Fin 5) :
    matrixBlocks (n := 5) (m := 5) (insHeadingResetCovariance before after variance P) b c =
      (![1, 1, magneticResetTransform before after, 1, 1] b) * matrixBlocks P b c *
        (![1, 1, magneticResetTransform before after, 1, 1] c)ᵀ +
      navigationVariance variance • vecMulVec
        (![0, 0, magneticResetAxis after, 0, 0] b) (![0, 0, magneticResetAxis after, 0, 0] c) := by
  dsimp only [insHeadingResetCovariance]
  rw [blockDiagonal_sandwich]
  ext i j
  simp [matrixBlocks, Matrix.vecMulVec, mul_assoc]

theorem insHeadingResetCovariance_posSemidef (before after : Matrix3 ℝ) (variance : ℝ)
    {P : Covariance 15} (hP : P.PosSemidef) :
    (insHeadingResetCovariance before after variance P).PosSemidef := by
  apply (sandwich_posSemidef _ hP).add
  have h : (vecMulVec (blockVector ![0, 0, magneticResetAxis after, 0, 0])
    (blockVector ![0, 0, magneticResetAxis after, 0, 0])).PosSemidef := by
    simpa using posSemidef_vecMulVec_self_star (blockVector ![0, 0, magneticResetAxis after, 0, 0])
  exact h.smul (navigationVariance_positive variance).le

def resetInsHeading (x : InsEstimate) (angle variance : ℝ) : InsEstimate :=
  let q := magneticResetAttitude x.1.q_nb angle
  ({ x.1 with q_nb := q }, insHeadingResetCovariance (rotationMatrix x.1.q_nb) (rotationMatrix q) variance x.2)

theorem resetInsHeading_valid {x : InsEstimate} (hx : ValidInsEstimate x) (angle variance : ℝ) :
    ValidInsEstimate (resetInsHeading x angle variance) :=
  ⟨magneticResetAttitude_unit hx.1 angle, insHeadingResetCovariance_posSemidef _ _ variance hx.2⟩

/-- Actual kinds of committed operations; the two prediction models remain distinct. Local algebraic
premises replace a circular assumption that the whole session preserves PSD.
Successful source admission does not, by itself, discharge these premises. -/
inductive InsTransition : InsEstimate → InsEstimate → Prop where
  | predict (x : InsEstimate) (mode : AttitudeMode) (f w g : Vector3 ℝ)
      (noise : InsNoise) (dt : ℝ) (hn : ValidInsNoise noise) (ht : 0 ≤ dt) :
      InsTransition x (predictInsStep mode x f w g noise dt)
  | aggregate (x : InsEstimate) (u : IntegratedIncrement) (g : Vector3 ℝ)
      (noise : InsNoise) (hn : ValidInsNoise noise) (he : 0 ≤ u.elapsedTime) :
      InsTransition x (predictAggregateNominal x.1 u g, predictAggregateCovariance x.1 u noise x.2)
  | correct (x : InsEstimate) (m : ℕ) (mode : ResetMode) (r : Fin m → ℝ)
      (H : Matrix (Fin m) (Fin 15) ℝ) (V : Covariance m) (K : Matrix (Fin 15) (Fin m) ℝ)
      (hV : V.PosSemidef) : InsTransition x (correctInsEffective mode x r H V K)
  | guard (x : InsEstimate) (m : ℕ) (H : Matrix (Fin m) (Fin 15) ℝ)
      (V : Covariance m) (K : Matrix (Fin 15) (Fin m) ℝ) (hV : V.PosSemidef) :
      InsTransition x (x.1, josephCovariance x.2 H V K)
  | biasReset (x : InsEstimate) (reset : BiasReset) (hr : ValidBiasReset reset) :
      InsTransition x (resetBiases reset x.1 x.2)
  | rebase (x : InsEstimate) (Q : Quaternion ℝ) (t : Vector3 ℝ) (hQ : HasUnitNorm Q) :
      InsTransition x (rebaseInsState Q t x.1, rebaseInsCovariance Q x.2)
  | headingReset (x : InsEstimate) (angle variance : ℝ) :
      InsTransition x (resetInsHeading x angle variance)
  | horizontalPosition (x : InsEstimate) (p variance : Fin 2 → ℝ) :
      InsTransition x (resetHorizontalPositionState x.1 p, resetHorizontalPositionCovariance x.2 variance)
  | verticalPosition (x : InsEstimate) (p variance : ℝ) :
      InsTransition x (resetVerticalPositionState x.1 p, resetVerticalPositionCovariance x.2 variance)
  | velocity (x : InsEstimate) (v variance : Vector3 ℝ) :
      InsTransition x (resetVelocityState x.1 v, resetVelocityCovariance x.2 variance)
  | verticalVelocity (x : InsEstimate) (v variance : ℝ) :
      InsTransition x (resetVerticalVelocityState x.1 v, resetVerticalVelocityCovariance x.2 variance)
  | velocityLimit (x : InsEstimate) (v : Vector3 ℝ) :
      InsTransition x ({ x.1 with v_n := v }, x.2)
  | unchanged (x : InsEstimate) : InsTransition x x

theorem InsTransition.preserves {x y : InsEstimate} (h : InsTransition x y)
    (hx : ValidInsEstimate x) : ValidInsEstimate y := by
  cases h with
  | predict mode f w g noise dt hn ht => exact predictInsStep_valid mode hx f w g hn ht
  | aggregate u g noise hn he => exact predictAggregate_valid hx u g hn he
  | correct m mode r H V K hV => exact correctInsEffective_valid mode hx r H hV K
  | guard m H V K hV => exact ⟨hx.1, josephCovariance_posSemidef H K hx.2 hV⟩
  | biasReset reset hr => exact resetBiases_invariants hr hx.1 hx.2
  | rebase Q t hQ => exact ⟨rebaseInsState_hasUnitNorm hQ t hx.1, rebaseInsCovariance_posSemidef Q hx.2⟩
  | headingReset angle variance => exact resetInsHeading_valid hx angle variance
  | horizontalPosition p variance => exact ⟨hx.1, resetHorizontalPositionCovariance_posSemidef hx.2 variance⟩
  | verticalPosition p variance => exact ⟨hx.1, resetVerticalPositionCovariance_posSemidef hx.2 variance⟩
  | velocity v variance => exact ⟨hx.1, resetVelocityCovariance_posSemidef hx.2 variance⟩
  | verticalVelocity v variance => exact ⟨hx.1, resetVerticalVelocityCovariance_posSemidef hx.2 variance⟩
  | velocityLimit => exact hx
  | unchanged => exact hx

/-- A sequence records each committed operation, including those before a later
failure. It does not erase a prefix by pretending a callback is atomic. -/
inductive InsExecution : InsEstimate → InsEstimate → Prop where
  | done (x : InsEstimate) : InsExecution x x
  | step {x y z : InsEstimate} : InsTransition x y → InsExecution y z → InsExecution x z

theorem InsExecution.preserves {x y : InsEstimate} (h : InsExecution x y)
    (hx : ValidInsEstimate x) : ValidInsEstimate y := by
  induction h with
  | done => exact hx
  | step first rest ih => exact ih (first.preserves hx)

/-- A real seed supplies the base invariant. Each subsequent committed prefix
retains it under its own premises; this theorem does not assert reachability of
those premises in the rounded C++ session. -/
theorem seeded_execution_valid {q : Quaternion ℝ} (hq : HasUnitNorm q)
    {position velocity attitude accelBias gyroBias : Vector3 ℝ}
    (hp : ∀ i, 0 ≤ position i) (hv : ∀ i, 0 ≤ velocity i)
    (ha : ∀ i, 0 ≤ attitude i) (hba : ∀ i, 0 ≤ accelBias i) (hbg : ∀ i, 0 ≤ gyroBias i)
    {result : InsEstimate}
    (run : InsExecution (startupEstimate q position velocity attitude accelBias gyroBias) result) :
    ValidInsEstimate result :=
  run.preserves (startupEstimate_valid hq hp hv ha hba hbg)

/-- ZUPT uses the existing velocity model with zero measurement. Its physical
rest assumption is not implied by a successful algebraic correction. -/
theorem zeroVelocity_transition (x : InsEstimate) (mode : ResetMode) (V : Covariance 3)
    (hV : V.PosSemidef) (K : Matrix (Fin 15) (Fin 3) ℝ) :
    InsTransition x (correctInsEffective mode x (-navigationVelocity x.1) navigationVelocityJacobian V K) :=
  .correct x 3 mode _ _ V K hV

end
end FormalESKF.ESKF
