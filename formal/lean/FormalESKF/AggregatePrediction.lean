/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.CovariancePrediction
import FormalESKF.Step

/-! Optional integrated prediction: endpoint attitude for delta velocity,
trapezoidal position, and a separate truncated covariance transition. Angular,
acceleration and elapsed intervals have distinct roles. This is not the exact
Jacobian of the nominal integrator and does not extend direct-profile C++ proof
acceptance to the optional aggregate configuration. -/
namespace FormalESKF.ESKF
noncomputable section
open Matrix SO3 Quaternion

structure IntegratedIncrement where
  angle : Vector3 ℝ
  velocity : Vector3 ℝ
  angularTime : ℝ
  accelerationTime : ℝ
  elapsedTime : ℝ

def aggregateIncrement (s : InsState) (u : IntegratedIncrement) : Quaternion ℝ :=
  quaternionExp (u.angle - u.angularTime • s.b_g)

def aggregateAttitude (s : InsState) (u : IntegratedIncrement) : Quaternion ℝ :=
  hamiltonMul s.q_nb (aggregateIncrement s u)

def aggregateVelocityIncrement (s : InsState) (u : IntegratedIncrement) (g : Vector3 ℝ) : Vector3 ℝ :=
  rotationMatrix (aggregateAttitude s u) *ᵥ (u.velocity - u.accelerationTime • s.b_a) +
    u.accelerationTime • g

def predictAggregateNominal (s : InsState) (u : IntegratedIncrement) (g : Vector3 ℝ) : InsState :=
  let velocity := s.v_n + aggregateVelocityIncrement s u g
  ⟨s.p_n + (u.accelerationTime/2) • (s.v_n + velocity), velocity,
    aggregateAttitude s u, s.b_a, s.b_g⟩

theorem predictAggregateNominal_unit {s : InsState} (hs : HasUnitNorm s.q_nb)
    (u : IntegratedIncrement) (g : Vector3 ℝ) :
    HasUnitNorm (predictAggregateNominal s u g).q_nb :=
  hs.hamiltonMul (quaternionExp_hasUnitNorm _)

theorem predictAggregateNominal_biases (s : InsState) (u : IntegratedIncrement) (g : Vector3 ℝ) :
    (predictAggregateNominal s u g).b_a = s.b_a ∧
    (predictAggregateNominal s u g).b_g = s.b_g := ⟨rfl,rfl⟩

theorem aggregateAttitude_normalized {s : InsState} (hs : HasUnitNorm s.q_nb)
    (u : IntegratedIncrement) : normalize (aggregateAttitude s u) = aggregateAttitude s u :=
  normalize_of_unit (hs.hamiltonMul (quaternionExp_hasUnitNorm _))

/-- Equivalent constant-acceleration position formula for the same delta v;
it does not replace the endpoint-attitude force by the old-attitude force. -/
theorem aggregate_position_increment (s : InsState) (u : IntegratedIncrement) (g : Vector3 ℝ) :
    (predictAggregateNominal s u g).p_n =
      s.p_n + u.accelerationTime • s.v_n +
        (u.accelerationTime/2) • aggregateVelocityIncrement s u g := by
  ext i
  simp [predictAggregateNominal]
  ring

def aggregateTau (u : IntegratedIncrement) : ℝ := (u.angularTime + u.accelerationTime)/2

def aggregateGamma (s : InsState) (u : IntegratedIncrement) : Matrix3 ℝ :=
  (rotationMatrix (aggregateIncrement s u))ᵀ

def aggregateTransitionBlocks (s : InsState) (u : IntegratedIncrement) : Fin 5 → Fin 5 → Matrix3 ℝ :=
  let R := rotationMatrix s.q_nb
  let force := u.accelerationTime⁻¹ • u.velocity - s.b_a
  let tau := aggregateTau u
  let Gamma := aggregateGamma s u
  ![![1, tau • 1, 0, 0, 0],
    ![0, 1, tau • (-R * hat force), tau • -R, 0],
    ![0, 0, Gamma, 0, -(tau • Gamma)],
    ![0, 0, 0, 1, 0], ![0, 0, 0, 0, 1]]

def aggregateTransition (s : InsState) (u : IntegratedIncrement) : Covariance 15 :=
  blocks (aggregateTransitionBlocks s u)

def aggregateError (s : InsState) (u : IntegratedIncrement) (e : InsError) : InsError :=
  let R := rotationMatrix s.q_nb
  let force := u.accelerationTime⁻¹ • u.velocity - s.b_a
  let tau := aggregateTau u
  ⟨e.delta_p_n + tau • e.delta_v_n,
    e.delta_v_n - tau • ((R * hat force) *ᵥ e.delta_theta_b) - tau • (R *ᵥ e.delta_b_a),
    aggregateGamma s u *ᵥ (e.delta_theta_b - tau • e.delta_b_g), e.delta_b_a, e.delta_b_g⟩

/-- In particular, the gyro-bias term is transported by Gamma, unlike the
separate direct model's minus-tau identity block. -/
theorem aggregateTransition_action (s : InsState) (u : IntegratedIncrement) (e : InsError) :
    aggregateTransition s u *ᵥ packInsError e = packInsError (aggregateError s u e) := by
  rw [aggregateTransition, packInsError_eq_blockVector, blocks_mulVec, packInsError_eq_blockVector]
  apply congrArg blockVector
  funext b
  fin_cases b <;> simp [aggregateTransitionBlocks, aggregateError, Fin.sum_univ_succ,
    Matrix.smul_mulVec, Matrix.neg_mulVec, Matrix.mulVec_sub, Matrix.mulVec_smul]
  all_goals abel

/-- Independent effective rate variances and bias densities. The runtime
producer must qualify their physical interpretation; PSD requires their signs. -/
def aggregateNoiseVariance (noise : InsNoise) (tau elapsed : ℝ) : Fin 15 → ℝ :=
  blockVector ![0, tau^2 • noise.specific_force_variance,
    tau^2 • noise.angular_rate_variance,
    elapsed • noise.accelerometer_bias_random_walk_variance_density,
    elapsed • noise.gyroscope_bias_random_walk_variance_density]

def aggregateNoiseBasis (s : InsState) (u : IntegratedIncrement) : Covariance 15 :=
  blockDiagonal ![1, rotationMatrix s.q_nb, aggregateGamma s u, 1, 1]

def aggregateDrivenNoise (s : InsState) (u : IntegratedIncrement) (noise : InsNoise) : Covariance 15 :=
  sandwich (aggregateNoiseBasis s u) (diagonal (aggregateNoiseVariance noise (aggregateTau u) u.elapsedTime))

theorem aggregateDrivenNoise_posSemidef (s : InsState) (u : IntegratedIncrement)
    {noise : InsNoise} (hn : ValidInsNoise noise) (he : 0 ≤ u.elapsedTime) :
    (aggregateDrivenNoise s u noise).PosSemidef := by
  apply sandwich_posSemidef
  apply Matrix.PosSemidef.diagonal
  intro i
  obtain ⟨⟨b,a⟩,rfl⟩ := (finProdFinEquiv (m := 5) (n := 3)).surjective i
  change 0 ≤ blockVector _ (blockIndex b a)
  rw [blockVector_apply]
  have h0 := hn 0 a
  have h1 := hn 1 a
  have h2 := hn 2 a
  have h3 := hn 3 a
  simp only [noiseGroups, Matrix.cons_val_zero, Matrix.cons_val_one,
    Matrix.cons_val_two, Matrix.cons_val_three] at h0 h1 h2 h3
  fin_cases b
  · exact le_refl 0
  · exact mul_nonneg (sq_nonneg _) h0
  · exact mul_nonneg (sq_nonneg _) h1
  · exact mul_nonneg he h2
  · exact mul_nonneg he h3

@[simp] private theorem matrixBlocks_blocks {n m : ℕ} (A : Fin n → Fin m → Matrix3 ℝ) :
    matrixBlocks (blocks A) = A := by
  funext b c i j
  exact blocks_apply A b c i j

private theorem aggregate_diagonal_blocks (noise : InsNoise) (tau elapsed : ℝ) :
    diagonal (aggregateNoiseVariance noise tau elapsed) =
      blockDiagonal ![0, measurementImpulse noise.specific_force_variance tau,
        measurementImpulse noise.angular_rate_variance tau,
        biasImpulse noise.accelerometer_bias_random_walk_variance_density elapsed,
        biasImpulse noise.gyroscope_bias_random_walk_variance_density elapsed] := by
  apply blocks_ext (n := 5) (m := 5)
  intro b c i j
  simp only [diagonal_apply, aggregateNoiseVariance, blockVector_apply, blockDiagonal, blocks_apply]
  simp only [blockIndex, Equiv.apply_eq_iff_eq, Prod.mk.injEq]
  by_cases hb : b = c
  · subst c
    fin_cases b <;> simp [measurementImpulse, biasImpulse, diagonal_apply]
    all_goals (split_ifs <;> simp_all); ring
  · simp [hb]

theorem aggregateDrivenNoise_blocks (s : InsState) (u : IntegratedIncrement) (noise : InsNoise) :
    aggregateDrivenNoise s u noise =
      blockDiagonal ![0,
        sandwich (rotationMatrix s.q_nb) (measurementImpulse noise.specific_force_variance (aggregateTau u)),
        sandwich (aggregateGamma s u) (measurementImpulse noise.angular_rate_variance (aggregateTau u)),
        biasImpulse noise.accelerometer_bias_random_walk_variance_density u.elapsedTime,
        biasImpulse noise.gyroscope_bias_random_walk_variance_density u.elapsedTime] := by
  unfold aggregateDrivenNoise aggregateNoiseBasis
  rw [aggregate_diagonal_blocks, blockDiagonal_sandwich]
  simp only [blockDiagonal, matrixBlocks_blocks]
  apply congrArg blocks
  funext b c
  fin_cases b <;> fin_cases c <;> dsimp <;>
    simp only [sandwich, Matrix.one_mul, Matrix.mul_one, Matrix.mul_zero,
      Matrix.zero_mul, Matrix.transpose_one]

def predictAggregateCovariance (s : InsState) (u : IntegratedIncrement) (noise : InsNoise)
    (P : Covariance 15) : Covariance 15 :=
  sandwich (aggregateTransition s u) P + aggregateDrivenNoise s u noise

theorem predictAggregateCovariance_posSemidef (s : InsState) (u : IntegratedIncrement)
    {noise : InsNoise} (hn : ValidInsNoise noise) (he : 0 ≤ u.elapsedTime)
    {P : Covariance 15} (hP : P.PosSemidef) :
    (predictAggregateCovariance s u noise P).PosSemidef :=
  (sandwich_posSemidef _ hP).add (aggregateDrivenNoise_posSemidef s u hn he)

theorem predictAggregate_valid {x : InsEstimate} (hx : ValidInsEstimate x)
    (u : IntegratedIncrement) (g : Vector3 ℝ) {noise : InsNoise}
    (hn : ValidInsNoise noise) (he : 0 ≤ u.elapsedTime) :
    ValidInsEstimate (predictAggregateNominal x.1 u g, predictAggregateCovariance x.1 u noise x.2) :=
  ⟨predictAggregateNominal_unit hx.1 u g, predictAggregateCovariance_posSemidef x.1 u hn he hx.2⟩

end
end FormalESKF.ESKF
