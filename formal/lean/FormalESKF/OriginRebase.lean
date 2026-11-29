/-
formal-eskf is freely redistributable under the BSD 3-Clause License.
See the file "LICENSE" for information on usage and redistribution of this
file.

SPDX-License-Identifier: BSD-3-Clause
-/

import FormalESKF.Injection
import FormalESKF.Prediction
import FormalESKF.Geodesy

/-!
# Cartesian origin rebasing

Exact-real semantics of R-ORIGIN-REBASE. `Q` represents the source-to-destination
frame rotation, with A = rotationMatrix Q, and `t` is expressed in the destination
frame. Unit Q is explicit wherever rigid-motion properties are needed. This
representation covers half turns without choosing a quaternion reconstruction
branch. It does not verify C++ matrix admission or matrix-to-quaternion recovery.

Attitude is left-composed; right/body-local attitude errors and body biases are
unchanged. The full covariance is transported, including all cross blocks.
These are deterministic coordinate changes, not measurement updates. The gravity
lemmas describe the separate constant-gravity model refresh; trajectory equality
is not asserted for that refresh. Floating-point bounds, bit preservation, failure
atomicity, geographic policy and coordinated runtime publication are out of scope.
-/

namespace FormalESKF.ESKF

noncomputable section

open SO3 Quaternion Matrix

def rebaseInsState (Q : Quaternion ℝ) (t : Vector3 ℝ) (s : InsState) : InsState :=
  ⟨rotationMatrix Q *ᵥ s.p_n + t, rotationMatrix Q *ᵥ s.v_n,
    hamiltonMul Q s.q_nb, s.b_a, s.b_g⟩

def rebaseInsError (Q : Quaternion ℝ) (e : InsError) : InsError :=
  ⟨rotationMatrix Q *ᵥ e.delta_p_n, rotationMatrix Q *ᵥ e.delta_v_n,
    e.delta_theta_b, e.delta_b_a, e.delta_b_g⟩

def rebaseInsBlocks (Q : Quaternion ℝ) (b : Fin 5) : Matrix3 ℝ :=
  if b.val < 2 then rotationMatrix Q else 1

def rebaseInsJacobian (Q : Quaternion ℝ) : Covariance 15 :=
  blockDiagonal (rebaseInsBlocks Q)

def rebaseInsCovariance (Q : Quaternion ℝ) (P : Covariance 15) : Covariance 15 :=
  sandwich (rebaseInsJacobian Q) P

theorem rebaseInsState_biases (Q : Quaternion ℝ) (t : Vector3 ℝ) (s : InsState) :
    (rebaseInsState Q t s).b_a = s.b_a ∧ (rebaseInsState Q t s).b_g = s.b_g :=
  ⟨rfl, rfl⟩

theorem rebaseInsState_attitude (Q : Quaternion ℝ) (t : Vector3 ℝ) (s : InsState) :
    rotationMatrix (rebaseInsState Q t s).q_nb = rotationMatrix Q * rotationMatrix s.q_nb :=
  rotationMatrix_hamiltonMul Q s.q_nb

theorem rebaseInsState_hasUnitNorm {Q : Quaternion ℝ} (hQ : HasUnitNorm Q)
    (t : Vector3 ℝ) {s : InsState} (hs : HasUnitNorm s.q_nb) :
    HasUnitNorm (rebaseInsState Q t s).q_nb := hQ.hamiltonMul hs

/-- The normalized exact expression agrees with the model on unit inputs. -/
theorem rebaseInsState_normalized_attitude {Q : Quaternion ℝ} (hQ : HasUnitNorm Q)
    (t : Vector3 ℝ) {s : InsState} (hs : HasUnitNorm s.q_nb) :
    normalize (hamiltonMul Q s.q_nb) = (rebaseInsState Q t s).q_nb :=
  normalize_of_unit (hQ.hamiltonMul hs)

/-- A vector's body coordinates are independent of the navigation frame. -/
theorem rebaseInsState_body_vector {Q : Quaternion ℝ} (hQ : HasUnitNorm Q)
    (t v : Vector3 ℝ) (s : InsState) :
    inverseRotate (rebaseInsState Q t s).q_nb (rotationMatrix Q *ᵥ v) =
      inverseRotate s.q_nb v := by
  simp only [inverseRotate, rebaseInsState_attitude, transpose_mul, mulVec_mulVec]
  rw [Matrix.mul_assoc, rotationMatrix_transpose_mul_of_unit hQ, Matrix.mul_one]

/-- Finite error injection commutes, so the body-local theta error is unchanged.
This is stronger than checking the five diagonal blocks by inspection. -/
theorem rebaseInsState_inject (Q : Quaternion ℝ) (t : Vector3 ℝ)
    (s : InsState) (e : InsError) :
    rebaseInsState Q t (injectIns s e) =
      injectIns (rebaseInsState Q t s) (rebaseInsError Q e) := by
  ext <;> simp [rebaseInsState, injectIns, rebaseInsError, localAttitude,
    mulVec_add, hamiltonMul_assoc, add_comm, add_left_comm]

/-- The 15-coordinate Jacobian matches error packing, including the unrotated
body-local attitude and bias coordinates. -/
theorem rebaseInsError_packed (Q : Quaternion ℝ) (e : InsError) :
    packInsError (rebaseInsError Q e) = rebaseInsJacobian Q *ᵥ packInsError e := by
  rw [packInsError_eq_blockVector, packInsError_eq_blockVector]
  unfold rebaseInsJacobian blockDiagonal
  rw [blocks_mulVec]
  apply congrArg blockVector
  funext b
  fin_cases b <;> simp [rebaseInsBlocks, rebaseInsError, Fin.sum_univ_succ]

theorem rebaseInsState_identity (s : InsState) : rebaseInsState identity 0 s = s := by
  cases s
  simp [rebaseInsState, rotationMatrix_identity, identity_hamiltonMul]

theorem rebaseInsState_compose (Q₂ Q₁ : Quaternion ℝ) (t₂ t₁ : Vector3 ℝ) (s : InsState) :
    rebaseInsState Q₂ t₂ (rebaseInsState Q₁ t₁ s) =
      rebaseInsState (hamiltonMul Q₂ Q₁) (rotationMatrix Q₂ *ᵥ t₁ + t₂) s := by
  ext <;> simp [rebaseInsState, rotationMatrix_hamiltonMul, mulVec_add,
    mulVec_mulVec, hamiltonMul_assoc, add_assoc]

theorem rebaseInsState_inverse {Q : Quaternion ℝ} (hQ : HasUnitNorm Q)
    (t : Vector3 ℝ) (s : InsState) :
    rebaseInsState (conjugate Q) (-((rotationMatrix Q)ᵀ *ᵥ t)) (rebaseInsState Q t s) = s := by
  rw [rebaseInsState_compose, conjugate_hamiltonMul_of_unit hQ, rotationMatrix_conjugate]
  simp [rebaseInsState_identity]

/-- Placing the origin at the estimate zeroes its nominal position only. -/
theorem rebaseInsState_at_estimate (Q : Quaternion ℝ) (s : InsState) :
    (rebaseInsState Q (-(rotationMatrix Q *ᵥ s.p_n)) s).p_n = 0 := by
  simp [rebaseInsState]

theorem rebaseInsJacobian_identity : rebaseInsJacobian identity = 1 := by
  simp only [rebaseInsJacobian, blockDiagonal, rebaseInsBlocks, rotationMatrix_identity,
    ite_self, blocks_one]

theorem rebaseInsJacobian_compose (Q₂ Q₁ : Quaternion ℝ) :
    rebaseInsJacobian (hamiltonMul Q₂ Q₁) = rebaseInsJacobian Q₂ * rebaseInsJacobian Q₁ := by
  unfold rebaseInsJacobian blockDiagonal
  rw [blocks_mul]
  apply congrArg blocks
  funext b c
  simp only [ite_mul, mul_ite, zero_mul, mul_zero, Finset.sum_ite_eq', Finset.mem_univ,
    if_true]
  by_cases h : b = c
  · subst c
    by_cases hb : b.val < 2 <;> simp [rebaseInsBlocks, hb, rotationMatrix_hamiltonMul]
  · simp [h]

theorem rebaseInsCovariance_blocks (Q : Quaternion ℝ) (P : Covariance 15) (b c : Fin 5) :
    matrixBlocks (n := 5) (m := 5) (rebaseInsCovariance Q P) b c =
      rebaseInsBlocks Q b * matrixBlocks P b c * (rebaseInsBlocks Q c)ᵀ := by
  unfold rebaseInsCovariance rebaseInsJacobian
  rw [blockDiagonal_sandwich]
  ext i j
  exact blocks_apply _ b c i j

theorem rebaseInsCovariance_body_blocks (Q : Quaternion ℝ) (P : Covariance 15)
    (b c : Fin 5) (hb : 2 ≤ b.val) (hc : 2 ≤ c.val) :
    matrixBlocks (n := 5) (m := 5) (rebaseInsCovariance Q P) b c = matrixBlocks P b c := by
  rw [rebaseInsCovariance_blocks]
  simp [rebaseInsBlocks, not_lt.mpr hb, not_lt.mpr hc]

/-- Cross-covariance with an unrotated body block still rotates on one side. -/
theorem rebaseInsCovariance_navigation_body (Q : Quaternion ℝ) (P : Covariance 15)
    (b c : Fin 5) (hb : b.val < 2) (hc : 2 ≤ c.val) :
    matrixBlocks (n := 5) (m := 5) (rebaseInsCovariance Q P) b c =
      rotationMatrix Q * matrixBlocks P b c := by
  rw [rebaseInsCovariance_blocks]
  simp [rebaseInsBlocks, hb, not_lt.mpr hc]

theorem rebaseInsCovariance_symmetric (Q : Quaternion ℝ) {P : Covariance 15} (hP : Pᵀ = P) :
    (rebaseInsCovariance Q P)ᵀ = rebaseInsCovariance Q P := sandwich_symmetric _ hP

/-- Averaging an affected pair is redundant in exact arithmetic on symmetric P.
This does not make floating-point symmetry cleanup redundant. -/
theorem rebaseInsCovariance_pair_mean (Q : Quaternion ℝ) {P : Covariance 15}
    (hP : Pᵀ = P) (i j : Fin 15) :
    (1 / 2) * rebaseInsCovariance Q P i j + (1 / 2) * rebaseInsCovariance Q P j i =
      rebaseInsCovariance Q P i j := by
  have h := congrArg (fun M => M i j) (rebaseInsCovariance_symmetric Q hP)
  change rebaseInsCovariance Q P j i = rebaseInsCovariance Q P i j at h
  rw [h]
  ring

theorem rebaseInsCovariance_posSemidef (Q : Quaternion ℝ) {P : Covariance 15} (hP : P.PosSemidef) :
    (rebaseInsCovariance Q P).PosSemidef := sandwich_posSemidef _ hP

theorem rebaseInsCovariance_identity (P : Covariance 15) : rebaseInsCovariance identity P = P := by
  simp [rebaseInsCovariance, rebaseInsJacobian_identity, sandwich]

theorem rebaseInsCovariance_compose (Q₂ Q₁ : Quaternion ℝ) (P : Covariance 15) :
    rebaseInsCovariance Q₂ (rebaseInsCovariance Q₁ P) =
      rebaseInsCovariance (hamiltonMul Q₂ Q₁) P := by
  simp [rebaseInsCovariance, sandwich, rebaseInsJacobian_compose, transpose_mul, Matrix.mul_assoc]

theorem rebaseInsCovariance_inverse {Q : Quaternion ℝ} (hQ : HasUnitNorm Q) (P : Covariance 15) :
    rebaseInsCovariance (conjugate Q) (rebaseInsCovariance Q P) = P := by
  rw [rebaseInsCovariance_compose, conjugate_hamiltonMul_of_unit hQ, rebaseInsCovariance_identity]

/-- Reversible transport preserves, rather than repairs, exact PSD. -/
theorem rebaseInsCovariance_posSemidef_iff {Q : Quaternion ℝ} (hQ : HasUnitNorm Q)
    (P : Covariance 15) : (rebaseInsCovariance Q P).PosSemidef ↔ P.PosSemidef := by
  constructor
  · intro h
    simpa only [rebaseInsCovariance_inverse hQ] using rebaseInsCovariance_posSemidef (conjugate Q) h
  · exact rebaseInsCovariance_posSemidef Q

/-- Transport introduces no variance floor, including for singular zero P. -/
theorem rebaseInsCovariance_zero (Q : Quaternion ℝ) : rebaseInsCovariance Q 0 = 0 := by
  simp [rebaseInsCovariance, sandwich]

/-- The affine transform used by geodesy re-expresses the same ECEF point. -/
theorem rebaseNed_position (lat₁ lon₁ lat₂ lon₂ : ℝ) (o₁ o₂ p : Vector3 ℝ) :
    Geodesy.toNed lat₂ lon₂ o₂ (Geodesy.fromNed lat₁ lon₁ o₁ p) =
      (geographicNedBasis lat₂ lon₂ * (geographicNedBasis lat₁ lon₁)ᵀ) *ᵥ p +
        geographicNedBasis lat₂ lon₂ *ᵥ (o₁ - o₂) := by
  simp only [Geodesy.toNed, Geodesy.fromNed, add_sub_right_comm, mulVec_add, mulVec_mulVec]
  exact add_comm _ _

/-- Connect nominal rebasing to physical position, conditional on the quaternion
representing the geographic frame rotation. Recovery of that quaternion from
the executable approximate matrix is a separate obligation. -/
theorem rebaseInsState_ecef_position (Q : Quaternion ℝ) (s : InsState)
    (lat₁ lon₁ lat₂ lon₂ : ℝ) (o₁ o₂ : Vector3 ℝ)
    (hA : rotationMatrix Q = geographicNedBasis lat₂ lon₂ * (geographicNedBasis lat₁ lon₁)ᵀ) :
    Geodesy.fromNed lat₂ lon₂ o₂
      (rebaseInsState Q (geographicNedBasis lat₂ lon₂ *ᵥ (o₁ - o₂)) s).p_n =
      Geodesy.fromNed lat₁ lon₁ o₁ s.p_n := by
  change Geodesy.fromNed lat₂ lon₂ o₂ (rotationMatrix Q *ᵥ s.p_n + _) = _
  rw [hA, ← rebaseNed_position, Geodesy.from_to_ned]

theorem rebase_navigationAcceleration (Q : Quaternion ℝ) (t : Vector3 ℝ) (s : InsState)
    (f g_old g_new : Vector3 ℝ) :
    navigationAcceleration (rebaseInsState Q t s) f g_new =
      rotationMatrix Q *ᵥ navigationAcceleration s f g_old + (g_new - rotationMatrix Q *ᵥ g_old) := by
  simp only [navigationAcceleration, rebaseInsState, rotate, rotationMatrix_hamiltonMul, ← mulVec_mulVec, mulVec_add]
  abel

private theorem velocityStep_frame (A : Matrix3 ℝ) (v a d : Vector3 ℝ) (dt : ℝ) :
    velocityStep (A *ᵥ v) (A *ᵥ a + d) dt =
      A *ᵥ velocityStep v a dt + vectorScale dt d := by
  ext i
  simp [velocityStep, mulVec, dotProduct, Fin.sum_univ_succ, vectorScale]
  ring

private theorem positionStep_frame (A : Matrix3 ℝ) (t p v a d : Vector3 ℝ) (dt : ℝ) :
    positionStep (A *ᵥ p + t) (A *ᵥ v) (A *ᵥ a + d) dt =
      A *ᵥ positionStep p v a dt + t + vectorScale (dt ^ 2 / 2) d := by
  ext i
  simp [positionStep, mulVec, dotProduct, Fin.sum_univ_succ, vectorScale]
  ring

/-- Both attitude prediction modes use the old attitude for this velocity step. -/
theorem rebase_predictIns_velocity (mode : AttitudeMode) (Q : Quaternion ℝ) (t : Vector3 ℝ)
    (s : InsState) (f w g_old g_new : Vector3 ℝ) (dt : ℝ) :
    (predictIns mode (rebaseInsState Q t s) f w g_new dt).v_n -
      rotationMatrix Q *ᵥ (predictIns mode s f w g_old dt).v_n =
      vectorScale dt (g_new - rotationMatrix Q *ᵥ g_old) := by
  simp only [predictIns]
  rw [rebase_navigationAcceleration Q t s f g_old g_new]
  change velocityStep (rotationMatrix Q *ᵥ s.v_n) _ dt - _ = _
  rw [velocityStep_frame]
  abel

theorem rebase_predictIns_position (mode : AttitudeMode) (Q : Quaternion ℝ) (t : Vector3 ℝ)
    (s : InsState) (f w g_old g_new : Vector3 ℝ) (dt : ℝ) :
    (predictIns mode (rebaseInsState Q t s) f w g_new dt).p_n -
      (rotationMatrix Q *ᵥ (predictIns mode s f w g_old dt).p_n + t) =
      vectorScale (dt ^ 2 / 2) (g_new - rotationMatrix Q *ᵥ g_old) := by
  simp only [predictIns]
  rw [rebase_navigationAcceleration Q t s f g_old g_new]
  change positionStep (rotationMatrix Q *ᵥ s.p_n + t) (rotationMatrix Q *ᵥ s.v_n) _ dt - _ = _
  rw [positionStep_frame]
  abel

end

end FormalESKF.ESKF
