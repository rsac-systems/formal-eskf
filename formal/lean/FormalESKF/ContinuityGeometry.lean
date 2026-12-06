/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.CovarianceGuard
import FormalESKF.Blocks

/-! Exact geometry of recorded intervention directions and recovery. Columns
represent the stored span before rank-threshold decisions. Orthogonal rebase
preserves it; recovery projects out only observed directions. Finite-resolution
Gram-Schmidt may discard a small nonzero residual, so these identities do not
claim exact span preservation for that floating-point branch. -/
namespace FormalESKF.ESKF
noncomputable section
open Matrix SO3

/-- Stored provenance columns, not a covariance or a physical observation. -/
def provenanceCoordinates {n k : ℕ} (U : Matrix (Fin n) (Fin k) ℝ) (d : Fin n → ℝ) := Uᵀ *ᵥ d

theorem provenance_coordinates_rebase {n k : ℕ} (A : Covariance n)
    (U : Matrix (Fin n) (Fin k) ℝ) (d : Fin n → ℝ) (hA : Aᵀ*A = 1) :
    provenanceCoordinates (A*U) (A *ᵥ d) = provenanceCoordinates U d := by
  simp only [provenanceCoordinates, transpose_mul, mulVec_mulVec, Matrix.mul_assoc, hA, Matrix.mul_one]

/-- An exact orthogonal frame change cannot erase any recorded direction. -/
theorem provenance_rebase_zero_iff {n k : ℕ} (A : Covariance n)
    (U : Matrix (Fin n) (Fin k) ℝ) (hA : Aᵀ*A = 1) : A*U = 0 ↔ U = 0 := by
  constructor
  · intro hz
    have h := congrArg (fun M => Aᵀ*M) hz
    simpa [← Matrix.mul_assoc, hA] using h
  · intro hz
    simp [hz]

theorem provenance_rebase_orthonormal {n k : ℕ} (A : Covariance n)
    (U : Matrix (Fin n) (Fin k) ℝ) (hA : Aᵀ*A = 1) (hU : Uᵀ*U = 1) :
    (A*U)ᵀ*(A*U) = 1 := by
  simp only [transpose_mul, Matrix.mul_assoc]
  rw [← Matrix.mul_assoc Aᵀ A, hA, Matrix.one_mul, hU]

/-- H contains the actually observed orthonormal rows in working coordinates. -/
def unobservedProjection {n m : ℕ} (H : Matrix (Fin m) (Fin n) ℝ) : Covariance n := 1-Hᵀ*H

def recoverProvenance {n m k : ℕ} (H : Matrix (Fin m) (Fin n) ℝ)
    (U : Matrix (Fin n) (Fin k) ℝ) := unobservedProjection H * U

theorem recovery_removes_observed {n m k : ℕ} (H : Matrix (Fin m) (Fin n) ℝ)
    (U : Matrix (Fin n) (Fin k) ℝ) (hH : H*Hᵀ = 1) : H*recoverProvenance H U = 0 := by
  simp only [recoverProvenance, unobservedProjection, Matrix.mul_sub, Matrix.sub_mul,
    ← Matrix.mul_assoc, hH, Matrix.one_mul, sub_self]

theorem recovery_preserves_unobserved {n m k : ℕ} (H : Matrix (Fin m) (Fin n) ℝ)
    (U : Matrix (Fin n) (Fin k) ℝ) (hu : H*U = 0) : recoverProvenance H U = U := by
  simp [recoverProvenance, unobservedProjection, Matrix.sub_mul, Matrix.mul_assoc, hu]

/-- Complete clearance means every recorded column lay in the observed span;
small covariance alone is not a recovery premise. -/
theorem recovery_zero_iff {n m k : ℕ} (H : Matrix (Fin m) (Fin n) ℝ)
    (U : Matrix (Fin n) (Fin k) ℝ) : recoverProvenance H U = 0 ↔ U = Hᵀ*(H*U) := by
  simp [recoverProvenance, unobservedProjection, Matrix.sub_mul, Matrix.mul_assoc, sub_eq_zero]

theorem recovery_idempotent {n m k : ℕ} (H : Matrix (Fin m) (Fin n) ℝ)
    (U : Matrix (Fin n) (Fin k) ℝ) (hH : H*Hᵀ = 1) :
    recoverProvenance H (recoverProvenance H U) = recoverProvenance H U :=
  recovery_preserves_unobserved H _ (recovery_removes_observed H U hH)

theorem recovery_rebase {n m k : ℕ} (A : Covariance n) (H : Matrix (Fin m) (Fin n) ℝ)
    (U : Matrix (Fin n) (Fin k) ℝ) (hA : Aᵀ*A = 1) :
    recoverProvenance (H*Aᵀ) (A*U) = A*recoverProvenance H U := by
  simp only [recoverProvenance, unobservedProjection, transpose_mul, transpose_transpose,
    Matrix.sub_mul, Matrix.mul_sub, Matrix.one_mul, Matrix.mul_assoc]
  rw [← Matrix.mul_assoc Aᵀ A, hA, Matrix.one_mul]

/-- The selected-axis loop computes the same sum of row outer products.
Unselected rows are zero; no covariance-based recovery criterion is introduced. -/
theorem unobservedProjection_entries (basis : Matrix (Fin 3) (Fin 3) ℝ) (observed : Fin 3 → Bool)
    (i j : Fin 3) :
    unobservedProjection (Matrix.of fun axis col => if observed axis then basis axis col else 0) i j =
      (1 : Matrix (Fin 3) (Fin 3) ℝ) i j - ∑ axis, if observed axis then basis axis i * basis axis j else 0 := by
  simp only [unobservedProjection, Matrix.sub_apply, Matrix.mul_apply, Matrix.transpose_apply, Matrix.of_apply]
  congr 1
  apply Finset.sum_congr rfl
  intro axis _
  cases observed axis <;> simp

/-- Each successful scalar guard uses its actual effective gain. -/
structure ScalarGuard (n : ℕ) where
  H : Matrix (Fin 1) (Fin n) ℝ
  V : Covariance 1
  K : Matrix (Fin n) (Fin 1) ℝ

def applyGuards {n : ℕ} (P : Covariance n) : List (ScalarGuard n) → Covariance n
  | [] => P
  | g :: rest => applyGuards (josephCovariance P g.H g.V g.K) rest

theorem guard_sweep_psd {n : ℕ} (P : Covariance n) (gs : List (ScalarGuard n))
    (hP : P.PosSemidef) (hV : ∀ g ∈ gs, g.V.PosSemidef) : (applyGuards P gs).PosSemidef := by
  induction gs generalizing P with
  | nil => exact hP
  | cons g rest ih =>
    exact ih _ (josephCovariance_posSemidef g.H g.K hP (hV g (by simp)))
      (fun v hv => hV v (by simp [hv]))

/-- Every committed prefix of the bounded sweep preserves protected covariance.
A later failure does not erase earlier valid guard updates. -/
theorem guard_sweep_protected {n k : ℕ} (P : Covariance n) (gs : List (ScalarGuard n))
    (C : Matrix (Fin k) (Fin n) ℝ) (hK : ∀ g ∈ gs, C*g.K = 0) :
    sandwich C (applyGuards P gs) = sandwich C P := by
  induction gs generalizing P with
  | nil => rfl
  | cons g rest ih =>
    rw [applyGuards, ih _ (fun v hv => hK v (by simp [hv]))]
    exact guard_protected_covariance P g.H g.V g.K C (hK g (by simp))

end
end FormalESKF.ESKF
