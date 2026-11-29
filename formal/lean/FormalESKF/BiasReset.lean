/- SPDX-License-Identifier: BSD-3-Clause -/

import FormalESKF.NavigationReset

/-! E-BIAS-RESET: exact selected bias/covariance reset in INS error coordinates.
Reuse the generic principal-submatrix restriction, without navigation variance
floors. IEEE validation, bit preservation and runtime source selection are
separate obligations; unselected reset variances have no mathematical premise. -/
namespace FormalESKF.ESKF
noncomputable section
open Matrix SO3

structure BiasReset where
  accelerometer : Bool
  gyroscope : Bool
  accelerometer_variance : Vector3 ℝ
  gyroscope_variance : Vector3 ℝ

/-- Matches C++ indices 9 + 3 * group + axis, after p/v/theta. -/
def biasResetSelected (reset : BiasReset) (i : Fin 15) : Bool :=
  if i.val < 9 then false else if i.val < 12 then reset.accelerometer else reset.gyroscope

def biasResetVariance (reset : BiasReset) : Fin 15 → ℝ :=
  ![0, 0, 0, 0, 0, 0, 0, 0, 0,
    reset.accelerometer_variance 0, reset.accelerometer_variance 1, reset.accelerometer_variance 2,
    reset.gyroscope_variance 0, reset.gyroscope_variance 1, reset.gyroscope_variance 2]

def ValidBiasReset (reset : BiasReset) : Prop :=
  (reset.accelerometer = true → ∀ i, 0 ≤ reset.accelerometer_variance i) ∧
  (reset.gyroscope = true → ∀ i, 0 ≤ reset.gyroscope_variance i)

def resetBiasState (reset : BiasReset) (s : InsState) : InsState :=
  { s with b_a := if reset.accelerometer then 0 else s.b_a,
           b_g := if reset.gyroscope then 0 else s.b_g }

def resetBiasCovariance (reset : BiasReset) (P : Covariance 15) : Covariance 15 :=
  navigationCovariance (biasResetSelected reset) (biasResetVariance reset) P

def resetBiases (reset : BiasReset) (s : InsState) (P : Covariance 15) :=
  (resetBiasState reset s, resetBiasCovariance reset P)

theorem resetBiasState_fields (reset : BiasReset) (s : InsState) :
    (resetBiasState reset s).p_n = s.p_n ∧
    (resetBiasState reset s).v_n = s.v_n ∧
    (resetBiasState reset s).q_nb = s.q_nb ∧
    (resetBiasState reset s).b_a = (if reset.accelerometer then 0 else s.b_a) ∧
    (resetBiasState reset s).b_g = (if reset.gyroscope then 0 else s.b_g) := by
  exact ⟨rfl, rfl, rfl, rfl, rfl⟩

theorem resetBiasCovariance_decomposition (reset : BiasReset) (P : Covariance 15) :
    resetBiasCovariance reset P =
      sandwich (navigationRetain (biasResetSelected reset)) P +
        diagonal (fun i => if biasResetSelected reset i then biasResetVariance reset i else 0) :=
  navigationCovariance_decomposition _ _ _

theorem biasResetVariance_nonnegative {reset : BiasReset} (hr : ValidBiasReset reset)
    (i : Fin 15) (hi : biasResetSelected reset i = true) : 0 ≤ biasResetVariance reset i := by
  rcases hr with ⟨ha, hg⟩
  fin_cases i <;> simp_all [biasResetSelected, biasResetVariance]

/-- Semidefinite and singular priors and zero selected variances are allowed. -/
theorem resetBiasCovariance_posSemidef {reset : BiasReset} (hr : ValidBiasReset reset)
    {P : Covariance 15} (hP : P.PosSemidef) : (resetBiasCovariance reset P).PosSemidef :=
  navigationCovariance_posSemidef _ _ hP (biasResetVariance_nonnegative hr)

theorem resetBiasCovariance_symmetric (reset : BiasReset) {P : Covariance 15} (hP : Pᵀ = P) :
    (resetBiasCovariance reset P)ᵀ = resetBiasCovariance reset P := by
  simp only [resetBiasCovariance_decomposition, transpose_add,
    sandwich_symmetric _ hP, diagonal_transpose]

theorem resetBiasCovariance_untouched (reset : BiasReset) (P : Covariance 15) (i j : Fin 15)
    (hi : biasResetSelected reset i = false) (hj : biasResetSelected reset j = false) :
    resetBiasCovariance reset P i j = P i j :=
  navigationCovariance_untouched _ _ _ _ _ hi hj

theorem resetBiasCovariance_navigation (reset : BiasReset) (P : Covariance 15) (i j : Fin 9) :
    resetBiasCovariance reset P (Fin.castAdd 6 i) (Fin.castAdd 6 j) =
      P (Fin.castAdd 6 i) (Fin.castAdd 6 j) := by
  apply resetBiasCovariance_untouched <;> simp [biasResetSelected]

theorem resetBiasCovariance_decoupled (reset : BiasReset) (P : Covariance 15) (i j : Fin 15)
    (hij : i ≠ j) (hs : biasResetSelected reset i = true ∨ biasResetSelected reset j = true) :
    resetBiasCovariance reset P i j = 0 :=
  navigationCovariance_decoupled _ _ _ _ _ hij hs

theorem resetBiasCovariance_accelerometer (reset : BiasReset) (P : Covariance 15) (axis : Fin 3) :
    let i : Fin 15 := ⟨9 + axis.val, by omega⟩
    resetBiasCovariance reset P i i =
      if reset.accelerometer then reset.accelerometer_variance axis else P i i := by
  fin_cases axis <;> simp [resetBiasCovariance, navigationCovariance, biasResetSelected, biasResetVariance]

theorem resetBiasCovariance_gyroscope (reset : BiasReset) (P : Covariance 15) (axis : Fin 3) :
    let i : Fin 15 := ⟨12 + axis.val, by omega⟩
    resetBiasCovariance reset P i i =
      if reset.gyroscope then reset.gyroscope_variance axis else P i i := by
  fin_cases axis <;> simp [resetBiasCovariance, navigationCovariance, biasResetSelected, biasResetVariance]

/-- No assumptions on unused variances, including their sign. -/
theorem resetBiases_none (reset : BiasReset) (s : InsState) (P : Covariance 15)
    (ha : reset.accelerometer = false) (hg : reset.gyroscope = false) :
    resetBiases reset s P = (s, P) := by
  have hp : resetBiasCovariance reset P = P := by
    ext i j
    by_cases hij : i = j
    · subst j
      simp [resetBiasCovariance, navigationCovariance, biasResetSelected, ha, hg]
    · simp [resetBiasCovariance, navigationCovariance, biasResetSelected, ha, hg, hij]
  simp [resetBiases, resetBiasState, ha, hg, hp]

theorem resetBiases_idempotent (reset : BiasReset) (s : InsState) (P : Covariance 15) :
    resetBiases reset (resetBiases reset s P).1 (resetBiases reset s P).2 = resetBiases reset s P := by
  have hp : resetBiasCovariance reset (resetBiasCovariance reset P) = resetBiasCovariance reset P := by
    ext i j
    by_cases hij : i = j
    · subst j
      cases hi : biasResetSelected reset i <;> simp [resetBiasCovariance, navigationCovariance, hi]
    · cases hi : biasResetSelected reset i <;> cases hj : biasResetSelected reset j <;>
        simp [resetBiasCovariance, navigationCovariance, hij, hi, hj]
  cases ha : reset.accelerometer <;> cases hg : reset.gyroscope <;>
    simp [resetBiases, resetBiasState, hp, ha, hg]

/-- Changing data outside the selected coordinates cannot change the result. -/
theorem resetBiases_unused_variance (reset other : BiasReset) (s : InsState) (P : Covariance 15)
    (ha : reset.accelerometer = other.accelerometer) (hg : reset.gyroscope = other.gyroscope)
    (hv : ∀ i, biasResetSelected reset i = true → biasResetVariance reset i = biasResetVariance other i) :
    resetBiases reset s P = resetBiases other s P := by
  have hs : biasResetSelected reset = biasResetSelected other := by
    funext i
    simp [biasResetSelected, ha, hg]
  have hp : resetBiasCovariance reset P = resetBiasCovariance other P := by
    ext i j
    by_cases hij : i = j
    · subst j
      cases hi : biasResetSelected reset i with
      | false => simp [resetBiasCovariance, navigationCovariance, ← hs, hi]
      | true => simp [resetBiasCovariance, navigationCovariance, ← hs, hi, hv i hi]
    · simp [resetBiasCovariance, navigationCovariance, hij, hs]
  simp [resetBiases, resetBiasState, ha, hg, hp]

theorem resetBiases_invariants {reset : BiasReset} (hr : ValidBiasReset reset)
    {s : InsState} (hq : Quaternion.HasUnitNorm s.q_nb)
    {P : Covariance 15} (hP : P.PosSemidef) :
    Quaternion.HasUnitNorm (resetBiases reset s P).1.q_nb ∧ (resetBiases reset s P).2.PosSemidef :=
  ⟨hq, resetBiasCovariance_posSemidef hr hP⟩

end
end FormalESKF.ESKF
