/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.Covariance
import Mathlib.Tactic.FieldSimp
import Mathlib.Tactic.Ring

/-! Exact numerical intervention. The zero residual is a covariance guard,
not physical aiding. Full cross-covariances are retained; no nominal injection
or aiding-clock update is modeled. Caller PSD/basis premises remain explicit. -/
namespace FormalESKF.ESKF
noncomputable section
open Matrix

private theorem guard_sandwich_add {m n : ℕ} (A : Matrix (Fin m) (Fin n) ℝ) (P Q : Covariance n) :
    sandwich A (P + Q) = sandwich A P + sandwich A Q := by
  simp [sandwich, Matrix.mul_add, Matrix.add_mul]

private theorem guard_sandwich_compose {m n k : ℕ} (A : Matrix (Fin m) (Fin n) ℝ)
    (B : Matrix (Fin n) (Fin k) ℝ) (P : Covariance k) :
    sandwich A (sandwich B P) = sandwich (A * B) P := by
  simp [sandwich, Matrix.transpose_mul, Matrix.mul_assoc]

/-- Direct working-frame gain before division by the scalar innovation variance. -/
def guardCross {n : ℕ} (T D P : Covariance n) (H : Matrix (Fin 1) (Fin n) ℝ) :=
  Tᵀ * D * T * (P * Hᵀ)

/-- T maps working translation into local-level coordinates. Constraining the
local-level gain and transforming back equals the direct production formula. -/
theorem guardCross_basis {n : ℕ} (T D P : Covariance n)
    (H : Matrix (Fin 1) (Fin n) ℝ) (hT : Tᵀ * T = 1) :
    Tᵀ * D * ((T * P * Tᵀ) * (H * Tᵀ)ᵀ) = guardCross T D P H := by
  rw [Matrix.transpose_mul, Matrix.transpose_transpose]
  have hc : (T * P * Tᵀ) * (T * Hᵀ) = T * P * (Tᵀ * T) * Hᵀ := by
    simp [Matrix.mul_assoc]
  rw [hc, hT, Matrix.mul_one]
  simp [guardCross, Matrix.mul_assoc]

/-- The caller's H_active D = 0 premise is expressed in the local-level basis;
its working-frame projection is A*T. -/
theorem guardCross_protected {n k : ℕ} (T D P : Covariance n)
    (H : Matrix (Fin 1) (Fin n) ℝ) (A : Matrix (Fin k) (Fin n) ℝ)
    (hT : T * Tᵀ = 1) (hA : A * D = 0) : (A * T) * guardCross T D P H = 0 := by
  calc
    _ = A * (T * Tᵀ) * D * T * (P * Hᵀ) := by simp [guardCross, Matrix.mul_assoc]
    _ = 0 := by rw [hT, Matrix.mul_one, hA]; simp

/-- A selected local row is retained by the mask. This derives the gain's
observed marginal from the mask and orthogonal basis, without an optimal-gain
assumption about the other state rows. -/
theorem guardCross_selected {n : ℕ} (T D P : Covariance n)
    (row : Matrix (Fin 1) (Fin n) ℝ) (hT : T * Tᵀ = 1) (hD : row * D = row) :
    (row * T) * guardCross T D P (row * T) = sandwich (row * T) P := by
  calc
    _ = row * (T * Tᵀ) * D * T * (P * (row * T)ᵀ) := by
      simp [guardCross, Matrix.mul_assoc]
    _ = sandwich (row * T) P := by
      rw [hT, Matrix.mul_one, hD]
      simp [sandwich, Matrix.mul_assoc]

/-- A diagonal mask retains the selected coordinate precisely when its entry
is one; all other entries remain unrestricted. -/
theorem guard_mask_selected {n : ℕ} (mask : Fin n → ℝ) (axis : Fin n)
    (h : mask axis = 1) :
    (Matrix.of fun (_ : Fin 1) j => if axis = j then (1 : ℝ) else 0) * diagonal mask =
      (Matrix.of fun (_ : Fin 1) j => if axis = j then (1 : ℝ) else 0) := by
  ext i j
  simp only [Matrix.mul_diagonal, Matrix.of_apply]
  split_ifs with heq
  · subst j
    simp [h]
  · simp

/-- Any protected projection C with zero effective gain retains its entire
principal covariance, not merely the diagonal. This covers active observation
rows, excluded biases and the tilt plane of a Down-only heading guard. -/
theorem guard_protected_covariance {n m k : ℕ} (P : Covariance n)
    (H : Matrix (Fin m) (Fin n) ℝ) (V : Covariance m)
    (K : Matrix (Fin n) (Fin m) ℝ) (C : Matrix (Fin k) (Fin n) ℝ)
    (hC : C * K = 0) :
    sandwich C (josephCovariance P H V K) = sandwich C P := by
  have hA : C * (1 - K * H) = C := by
    simp [Matrix.mul_sub, ← Matrix.mul_assoc, hC]
  rw [josephCovariance, guard_sandwich_add, guard_sandwich_compose, guard_sandwich_compose, hA, hC]
  simp [sandwich]

/-- The actual zero innovation produces zero correction for every effective
finite-dimensional gain; no state normalization follows from this equation. -/
theorem guard_zero_correction {n m : ℕ} (K : Matrix (Fin n) (Fin m) ℝ) :
    K *ᵥ (0 : Fin m → ℝ) = 0 := by simp

/-- A Down-only gain has no component in a row perpendicular to body Down. -/
def headingGuardGain {n : ℕ} (down : Fin n → ℝ) (scale : ℝ) : Matrix (Fin n) (Fin 1) ℝ :=
  fun i _ => down i * scale

theorem headingGuardGain_protected {n k : ℕ} (down : Fin n → ℝ) (scale : ℝ)
    (C : Matrix (Fin k) (Fin n) ℝ) (h : C *ᵥ down = 0) : C * headingGuardGain down scale = 0 := by
  ext i j
  have hi := congrFun h i
  simp only [Matrix.mulVec, dotProduct, Pi.zero_apply] at hi
  simp only [Matrix.mul_apply, headingGuardGain, Matrix.zero_apply, ← mul_assoc, ← Finset.sum_mul, hi, zero_mul]

/-- Marginal along the observation row, retaining every cross term in P. -/
theorem guard_scalar_marginal {n : ℕ} (P : Covariance n)
    (H : Matrix (Fin 1) (Fin n) ℝ) (V : Covariance 1) (K : Matrix (Fin n) (Fin 1) ℝ) :
    sandwich H (josephCovariance P H V K) 0 0 =
      (1 - (H * K) 0 0)^2 * (sandwich H P) 0 0 + (H * K) 0 0 ^ 2 * V 0 0 := by
  have hA : H * (1 - K * H) = (1 - H * K) * H := by
    simp [Matrix.mul_sub, Matrix.sub_mul, Matrix.mul_assoc]
  rw [josephCovariance, guard_sandwich_add, guard_sandwich_compose, guard_sandwich_compose, hA,
    ← guard_sandwich_compose]
  simp only [sandwich, Matrix.add_apply, Matrix.mul_apply, Fintype.sum_unique,
    Matrix.sub_apply, Matrix.one_apply, Matrix.transpose_apply, Fin.default_eq_zero, ite_true]
  ring

/-- Selected-axis scalar marginal when R = 10s; it is not a posterior based on
an independent physical measurement. The projected gain must retain that axis. -/
theorem translation_guard_variance {variance : ℝ} (h : 0 < variance) :
    (1 - variance / (variance + 10 * variance)) ^ 2 * variance +
      (variance / (variance + 10 * variance)) ^ 2 * (10 * variance) =
        (10 / 11 : ℝ) * variance := by
  have hs : variance + 10 * variance ≠ 0 := by positivity
  field_simp
  ring

/-- The selected effective-gain condition, rather than an optimal-gain premise,
is exactly what the translation mask must preserve. -/
theorem translation_guard_marginal {n : ℕ} (P : Covariance n)
    (H : Matrix (Fin 1) (Fin n) ℝ) (K : Matrix (Fin n) (Fin 1) ℝ)
    {variance : ℝ} (hs : (sandwich H P) 0 0 = variance) (hv : 0 < variance)
    (hK : (H * K) 0 0 = variance / (variance + 10 * variance)) :
    sandwich H (josephCovariance P H (Matrix.of fun _ _ => 10 * variance) K) 0 0 =
      (10 / 11 : ℝ) * variance := by
  rw [guard_scalar_marginal, hs, hK]
  exact translation_guard_variance hv

/-- Actual projected gain, including the scalar innovation division. -/
def translationGuardGain {n : ℕ} (T D P : Covariance n)
    (H : Matrix (Fin 1) (Fin n) ℝ) (variance : ℝ) :=
  (variance + 10 * variance)⁻¹ • guardCross T D P H

theorem translation_guard_selected_marginal {n : ℕ} (T D P : Covariance n)
    (row : Matrix (Fin 1) (Fin n) ℝ) (hT : T * Tᵀ = 1) (hD : row * D = row)
    {variance : ℝ} (hs : (sandwich (row * T) P) 0 0 = variance) (hv : 0 < variance) :
    sandwich (row * T)
      (josephCovariance P (row * T) (Matrix.of fun _ _ => 10 * variance)
        (translationGuardGain T D P (row * T) variance)) 0 0 =
      (10 / 11 : ℝ) * variance := by
  apply translation_guard_marginal P (row * T) _ hs hv
  rw [translationGuardGain, Matrix.mul_smul, guardCross_selected T D P row hT hD]
  simp only [Matrix.smul_apply, smul_eq_mul, hs]
  ring

/-- Down-only heading gain retains exactly its scalar gain when Down is unit.
Combined with guard_protected_covariance this preserves every orthogonal tilt
row and every zero-supported translation/bias row. -/
theorem heading_guard_selected {n : ℕ} (down : Fin n → ℝ) (scale : ℝ)
    (h : dotProduct down down = 1) :
    ((Matrix.of fun (_ : Fin 1) i => down i) * headingGuardGain down scale) 0 0 = scale := by
  simp only [Matrix.mul_apply, Matrix.of_apply, headingGuardGain, ← mul_assoc, ← Finset.sum_mul]
  change dotProduct down down * scale = scale
  rw [h, one_mul]

end
end FormalESKF.ESKF
