/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.OutputPredictor
import FormalESKF.OriginRebase

/-! Output tracking under a working-frame change. Positions carry the affine
translation; errors, velocities and PI sums carry only the rotation. A common
navigation reset is different: it adds the same deltas without changing axes.
These identities concern exact arithmetic, not closed-loop stability or a
current-time covariance estimate. -/
namespace FormalESKF.Runtime.Output
noncomputable section
open Matrix SO3 Quaternion ESKF Geodesy

/-- Translation cancels between the delayed estimator and matching output. -/
theorem affine_tracking_error (A : Matrix3 ℝ) (t actual tracked : Vector3 ℝ) :
    (A *ᵥ actual + t) - (A *ᵥ tracked + t) = A *ᵥ (actual - tracked) := by
  rw [Matrix.mulVec_sub]
  abel

theorem common_reset_error (actual tracked delta : Vector3 ℝ) :
    (actual + delta) - (tracked + delta) = actual - tracked := by abel

/-- The source uses conjugate(main) * delayed output. Both attitudes receive
left multiplication by the same frame quaternion; the body error is unchanged. -/
theorem relative_attitude_rebase {Q : Quaternion ℝ} (hQ : HasUnitNorm Q)
    (actual tracked : Quaternion ℝ) :
    hamiltonMul (conjugate (hamiltonMul Q actual)) (hamiltonMul Q tracked) =
      hamiltonMul (conjugate actual) tracked := by
  rw [conjugate_hamiltonMul, hamiltonMul_assoc,
    ← hamiltonMul_assoc (conjugate Q), conjugate_hamiltonMul_of_unit hQ,
    identity_hamiltonMul]

/-- Normalization and the shortest-sign selection therefore see the same
quaternion, including the half-turn tie. -/
theorem normalized_relative_attitude_rebase {Q : Quaternion ℝ} (hQ : HasUnitNorm Q)
    (actual tracked : Quaternion ℝ) :
    normalize (hamiltonMul (conjugate (hamiltonMul Q actual)) (hamiltonMul Q tracked)) =
      normalize (hamiltonMul (conjugate actual) tracked) := by
  rw [relative_attitude_rebase hQ]

def piVector (error previousSum : Vector3 ℝ) (interval tau integralGain : ℝ) : Vector3 ℝ :=
  fun i => piTranslation (error i) (previousSum i) interval tau integralGain

/-- Rotating only the instantaneous error would be insufficient: the accumulated
PI sum must be transported by the same matrix. -/
theorem pi_vector_rebase (A : Matrix3 ℝ) (error previousSum : Vector3 ℝ)
    (interval tau integralGain : ℝ) :
    piVector (A *ᵥ error) (A *ᵥ previousSum) interval tau integralGain =
      A *ᵥ piVector error previousSum interval tau integralGain := by
  ext i
  simp [piVector, piTranslation, Matrix.mulVec, dotProduct, Fin.sum_univ_succ]
  ring

theorem pi_sum_rebase (A : Matrix3 ℝ) (error previousSum : Vector3 ℝ) :
    A *ᵥ (previousSum + error) = A *ᵥ previousSum + A *ᵥ error := Matrix.mulVec_add _ _ _

/-- Applying a correction after rotating it agrees with rotating the corrected
snapshot. The position offset remains a coordinate translation. -/
theorem translation_rebase (A : Matrix3 ℝ) (t value delta : Vector3 ℝ) :
    A *ᵥ (value + delta) + t = (A *ᵥ value + t) + A *ᵥ delta := by
  rw [Matrix.mulVec_add]
  abel

/-- This covers every retained slot as well as inactive storage. The commit
itself changes only selected slots, independent of the payload transform. -/
theorem commit_map {α β : Type} (f : α → β) (work history : ℕ → α)
    (indices : List ℕ) :
    (fun i => f (commit work history indices i)) =
      commit (fun i => f (work i)) (fun i => f (history i)) indices := by
  funext i
  simp only [commit_at]
  split_ifs <;> rfl

/-- Any fixed consumer map of physical ECEF position sees the same point after
an internal rebase. The consumer map need not be the internal rigid NED map. -/
theorem fixed_consumer_position {α : Type} (consumer : Vector3 ℝ → α)
    (Q : Quaternion ℝ) (s : InsState) (lat₁ lon₁ lat₂ lon₂ : ℝ) (o₁ o₂ : Vector3 ℝ)
    (hA : rotationMatrix Q = geographicNedBasis lat₂ lon₂ * (geographicNedBasis lat₁ lon₁)ᵀ) :
    consumer (fromNed lat₂ lon₂ o₂
      (rebaseInsState Q (geographicNedBasis lat₂ lon₂ *ᵥ (o₁ - o₂)) s).p_n) =
      consumer (fromNed lat₁ lon₁ o₁ s.p_n) := by
  rw [rebaseInsState_ecef_position Q s lat₁ lon₁ lat₂ lon₂ o₁ o₂ hA]

end
end FormalESKF.Runtime.Output
