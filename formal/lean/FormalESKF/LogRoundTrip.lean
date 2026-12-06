/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.RotationVector

/-! The exact principal Log used when emitting an accumulated rotation.
Exp(Log(q)) recovers the selected quaternion representative for every unit q,
including zero rotation and the pi boundary. This does not identify the C++
Taylor branch with the exact Log or establish a floating-point bound. -/
namespace FormalESKF.SO3
noncomputable section
open Quaternion

private theorem quadrant_unit_trig {x y : ℝ} (hx : 0 ≤ x) (hy : 0 < y)
    (hu : x^2 + y^2 = 1) :
    0 < firstQuadrantAtan2 y x ∧
    Real.sin (firstQuadrantAtan2 y x) = y ∧
    Real.cos (firstQuadrantAtan2 y x) = x := by
  by_cases hz : x = 0
  · have hy1 : y = 1 := by nlinarith
    subst x
    subst y
    exact ⟨by rw [firstQuadrantAtan2, if_pos rfl]; exact div_pos Real.pi_pos (by norm_num), by simp [firstQuadrantAtan2],
      by simp [firstQuadrantAtan2]⟩
  · have hxp : 0 < x := lt_of_le_of_ne hx (Ne.symm hz)
    have hs : Real.sqrt (1 + (y/x)^2) = 1/x := by
      have he : 1 + (y/x)^2 = (1/x)^2 := by field_simp; nlinarith
      rw [he, Real.sqrt_sq (by positivity)]
    simp only [firstQuadrantAtan2, if_neg hz]
    refine ⟨Real.arctan_pos.mpr (div_pos hy hxp), ?_, ?_⟩
    · rw [Real.sin_arctan, hs]
      field_simp
    · rw [Real.cos_arctan, hs]
      simp

private theorem unit_vector_norm {q : Quaternion ℝ} (hq : HasUnitNorm q) :
    q.q0^2 + vectorNorm (vectorPart q)^2 = 1 := by
  rw [vectorNorm_squared]
  change normSquared q = 1 at hq
  simpa [normSquared, vectorPart, vectorNormSquared, dotProduct, Fin.sum_univ_succ, pow_two,
    add_assoc] using hq

private theorem exp_log_nonnegative {q : Quaternion ℝ} (hq : HasUnitNorm q) (h0 : 0 ≤ q.q0) :
    quaternionExp (quaternionLog q) = q := by
  have hr := vectorNorm_nonnegative (vectorPart q)
  have hu := unit_vector_norm hq
  have hp : principalRepresentative q = q := principalRepresentative_of_q0_nonnegative h0
  by_cases hz : vectorNorm (vectorPart q) = 0
  · have hv := (vectorNorm_eq_zero_iff _).mp hz
    have hq0 : q.q0 = 1 := by rw [hz] at hu; nlinarith
    have hq1 := congrFun hv 0
    have hq2 := congrFun hv 1
    have hq3 := congrFun hv 2
    have hqi : q = identity := by ext <;> simp_all [vectorPart, identity]
    subst q
    simp [quaternionLog_identity]
  · have hrp : 0 < vectorNorm (vectorPart q) := lt_of_le_of_ne hr (Ne.symm hz)
    obtain ⟨ht, hs, hc⟩ := quadrant_unit_trig h0 hrp hu
    let angle := firstQuadrantAtan2 (vectorNorm (vectorPart q)) q.q0
    have hlog : quaternionLog q = vectorScale (2*angle / vectorNorm (vectorPart q)) (vectorPart q) := by
      simp [quaternionLog, hp, hz, angle]
    have hnorm : vectorNorm (quaternionLog q) = 2*angle := by
      rw [hlog, vectorNorm_vectorScale_of_nonnegative (by positivity)]
      field_simp
    rw [quaternionExp, hnorm, if_neg (by positivity : 2*angle ≠ 0)]
    have half : 2*angle/2 = angle := by ring
    rw [half, hlog]
    change Real.sin angle = _ at hs
    change Real.cos angle = _ at hc
    rw [hc, hs, vectorScale_vectorScale]
    have hcanc : vectorNorm (vectorPart q) / (2*angle) *
        (2*angle / vectorNorm (vectorPart q)) = 1 := by
      field_simp [hz]
      exact div_self (ne_of_gt ht)
    rw [hcanc, vectorScale_one]
    ext <;> rfl

/-- A sign change is a representation choice, not a different physical rotation. -/
theorem quaternionExp_quaternionLog {q : Quaternion ℝ} (hq : HasUnitNorm q) :
    quaternionExp (quaternionLog q) = principalRepresentative q := by
  have hp : HasUnitNorm (principalRepresentative q) := by
    unfold principalRepresentative
    split_ifs
    · simpa only [HasUnitNorm, normSquared_neg] using hq
    · exact hq
  have hn := principalRepresentative_q0_nonnegative q
  have hid : principalRepresentative (principalRepresentative q) = principalRepresentative q :=
    principalRepresentative_of_q0_nonnegative hn
  have hl : quaternionLog (principalRepresentative q) = quaternionLog q := by
    simp only [quaternionLog, hid]
  rw [← hl]
  exact exp_log_nonnegative hp hn

theorem rotationMatrix_exp_log {q : Quaternion ℝ} (hq : HasUnitNorm q) :
    rotationMatrix (quaternionExp (quaternionLog q)) = rotationMatrix q := by
  rw [quaternionExp_quaternionLog hq]
  unfold principalRepresentative
  split_ifs
  · exact rotationMatrix_neg q
  · rfl

end
end FormalESKF.SO3
