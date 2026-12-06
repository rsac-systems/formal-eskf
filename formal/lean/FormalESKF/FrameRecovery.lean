/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.Initialization
import FormalESKF.MagneticReset
import FormalESKF.MagneticFrame
import Mathlib.Tactic.Linarith

/-! Exact branches of runtime frame_rotation. The input is the rotation of a
unit quaternion; this proves recovery for represented proper rotations,
including half turns. Rounded matrix admission is a separate source contract. -/
namespace FormalESKF.SO3
noncomputable section
open Matrix Quaternion

def coefficient (q : Quaternion ℝ) : Fin 4 → ℝ := ![q.q0,q.q1,q.q2,q.q3]

def recoveryRadicand (A : Matrix3 ℝ) : Fin 4 → ℝ :=
  ![1+A 0 0+A 1 1+A 2 2, 1+A 0 0-A 1 1-A 2 2,
    1+A 1 1-A 2 2-A 0 0, 1+A 2 2-A 0 0-A 1 1]

def recoveryNumerator (A : Matrix3 ℝ) (i : Fin 4) : Quaternion ℝ :=
  match i with
  | 0 => ⟨recoveryRadicand A 0, A 2 1-A 1 2, A 0 2-A 2 0, A 1 0-A 0 1⟩
  | 1 => ⟨A 2 1-A 1 2, recoveryRadicand A 1, A 1 0+A 0 1, A 2 0+A 0 2⟩
  | 2 => ⟨A 0 2-A 2 0, A 0 1+A 1 0, recoveryRadicand A 2, A 2 1+A 1 2⟩
  | 3 => ⟨A 1 0-A 0 1, A 0 2+A 2 0, A 1 2+A 2 1, recoveryRadicand A 3⟩

def recoveryIndex (A : Matrix3 ℝ) : Fin 4 :=
  if 0 < A 0 0+A 1 1+A 2 2 then 0
  else if A 0 0 < A 1 1 then
    if A 1 1 < A 2 2 then 3 else 2
  else if A 0 0 < A 2 2 then 3 else 1

/-- The selected component is half the positive root. Other components use
half divided by the same root, exactly as the production branches. -/
def recoverBranch (A : Matrix3 ℝ) (i : Fin 4) : Quaternion ℝ :=
  let q := scale (1/(2*Real.sqrt (recoveryRadicand A i))) (recoveryNumerator A i)
  match i with
  | 0 => {q with q0 := Real.sqrt (recoveryRadicand A i)/2}
  | 1 => {q with q1 := Real.sqrt (recoveryRadicand A i)/2}
  | 2 => {q with q2 := Real.sqrt (recoveryRadicand A i)/2}
  | 3 => {q with q3 := Real.sqrt (recoveryRadicand A i)/2}

theorem recovery_radicand {q : Quaternion ℝ} (hq : HasUnitNorm q) (i : Fin 4) :
    recoveryRadicand (rotationMatrix q) i = 4*(coefficient q i)^2 := by
  dsimp [HasUnitNorm, normSquared] at hq
  fin_cases i <;> simp [recoveryRadicand, rotationMatrix, coefficient] <;> nlinarith

theorem recovery_numerator {q : Quaternion ℝ} (hq : HasUnitNorm q) (i : Fin 4) :
    recoveryNumerator (rotationMatrix q) i = scale (4*coefficient q i) q := by
  dsimp [HasUnitNorm, normSquared] at hq
  fin_cases i <;> ext <;> simp [recoveryNumerator, recoveryRadicand, rotationMatrix, coefficient, scale] <;> nlinarith

theorem recovery_index_positive (A : Matrix3 ℝ) :
    1 ≤ recoveryRadicand A (recoveryIndex A) := by
  dsimp [recoveryIndex]
  split_ifs <;> simp [recoveryRadicand] at * <;> linarith

theorem recoverBranch_positive {q : Quaternion ℝ} (hq : HasUnitNorm q) (i : Fin 4)
    (hi : 0 < coefficient q i) : recoverBranch (rotationMatrix q) i = q := by
  have hr : Real.sqrt (recoveryRadicand (rotationMatrix q) i) = 2*coefficient q i := by
    rw [recovery_radicand hq]
    convert Real.sqrt_sq (show 0 ≤ 2*coefficient q i by positivity) using 1
    congr 1
    ring
  have hn := recovery_numerator hq i
  have hne := ne_of_gt hi
  unfold recoverBranch
  rw [hn, hr]
  fin_cases i <;> ext <;> simp [coefficient, scale] at * <;> field_simp <;> ring

theorem recoverBranch_negative {q : Quaternion ℝ} (hq : HasUnitNorm q) (i : Fin 4)
    (hi : coefficient q i < 0) : recoverBranch (rotationMatrix q) i = Quaternion.neg q := by
  have hn : HasUnitNorm (Quaternion.neg q) := by simpa [HasUnitNorm, normSquared, Quaternion.neg] using hq
  have hp : 0 < coefficient (Quaternion.neg q) i := by
    fin_cases i <;> simp [coefficient, Quaternion.neg] at * <;> linarith
  simpa only [rotationMatrix_neg] using recoverBranch_positive hn i hp

/-- No branch divides by zero, and the selected component is at least 1/2. -/
theorem selected_recovery {q : Quaternion ℝ} (hq : HasUnitNorm q) :
    let i := recoveryIndex (rotationMatrix q)
    (1/2 : ℝ) ≤ |coefficient q i| ∧
    (recoverBranch (rotationMatrix q) i = q ∨ recoverBranch (rotationMatrix q) i = Quaternion.neg q) := by
  dsimp only
  have hb := recovery_index_positive (rotationMatrix q)
  rw [recovery_radicand hq] at hb
  have ha := abs_nonneg (coefficient q (recoveryIndex (rotationMatrix q)))
  have hs := sq_abs (coefficient q (recoveryIndex (rotationMatrix q)))
  have hne : coefficient q (recoveryIndex (rotationMatrix q)) ≠ 0 := by intro hz; rw [hz] at hb; norm_num at hb
  constructor
  · nlinarith
  · rcases lt_or_gt_of_ne hne with hl | hu
    · exact Or.inr (recoverBranch_negative hq _ hl)
    · exact Or.inl (recoverBranch_positive hq _ hu)

theorem selected_recovery_rotation {q : Quaternion ℝ} (hq : HasUnitNorm q) :
    rotationMatrix (recoverBranch (rotationMatrix q) (recoveryIndex (rotationMatrix q))) = rotationMatrix q := by
  rcases (selected_recovery hq).2 with h | h <;> rw [h]
  exact rotationMatrix_neg q

theorem selected_recovery_unit {q : Quaternion ℝ} (hq : HasUnitNorm q) :
    HasUnitNorm (recoverBranch (rotationMatrix q) (recoveryIndex (rotationMatrix q))) := by
  rcases (selected_recovery hq).2 with h | h <;> rw [h]
  · exact hq
  · simpa [HasUnitNorm, normSquared, Quaternion.neg] using hq

theorem selected_recovery_normalize {q : Quaternion ℝ} (hq : HasUnitNorm q) :
    normalize (recoverBranch (rotationMatrix q) (recoveryIndex (rotationMatrix q))) =
      recoverBranch (rotationMatrix q) (recoveryIndex (rotationMatrix q)) :=
  ESKF.normalize_of_unit (selected_recovery_unit hq)

/-- Construct a witness for the actual ECEF-to-NED basis. Its unit quaternion
premise therefore needs no general SO(3) surjectivity axiom. -/
def geographicQuaternion (latitude longitude : ℝ) : Quaternion ℝ :=
  hamiltonMul (ESKF.pitchQuaternion (Real.pi/2+latitude))
    (quaternionExp (vectorScale (-longitude) ESKF.navigationDown))

theorem geographicQuaternion_unit (latitude longitude : ℝ) :
    HasUnitNorm (geographicQuaternion latitude longitude) :=
  (ESKF.pitchQuaternion_unit _).hamiltonMul (quaternionExp_hasUnitNorm _)

theorem geographicQuaternion_matrix (latitude longitude : ℝ) :
    rotationMatrix (geographicQuaternion latitude longitude) = ESKF.geographicNedBasis latitude longitude := by
  rw [geographicQuaternion, rotationMatrix_hamiltonMul,
    ESKF.pitchQuaternion_matrix, ESKF.rotationMatrix_exp_down]
  ext i j
  fin_cases i <;> fin_cases j <;>
    simp [ESKF.navigationYawMatrix, ESKF.geographicNedBasis, Matrix.mul_apply,
      Fin.sum_univ_succ, Real.sin_add, Real.cos_add]

/-- A change between any two geographic frames, including polar longitude
conventions, has a unit witness that the actual branch algorithm recovers. -/
theorem geographic_frame_recovery (a b c d : ℝ) :
    let A := ESKF.geographicNedBasis a b * (ESKF.geographicNedBasis c d)ᵀ
    HasUnitNorm (recoverBranch A (recoveryIndex A)) ∧
      rotationMatrix (recoverBranch A (recoveryIndex A)) = A := by
  let q := hamiltonMul (geographicQuaternion a b) (conjugate (geographicQuaternion c d))
  have hq : HasUnitNorm q :=
    (geographicQuaternion_unit a b).hamiltonMul (by
      simpa [HasUnitNorm, normSquared, conjugate] using geographicQuaternion_unit c d)
  have hm : rotationMatrix q = ESKF.geographicNedBasis a b * (ESKF.geographicNedBasis c d)ᵀ := by
    simp [q, rotationMatrix_hamiltonMul, rotationMatrix_conjugate, geographicQuaternion_matrix]
  simpa only [hm] using And.intro (selected_recovery_unit hq) (selected_recovery_rotation hq)

end
end FormalESKF.SO3
