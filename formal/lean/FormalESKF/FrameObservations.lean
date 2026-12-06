/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.Observations
import FormalESKF.OriginRebase

/-! Observation equations in arbitrary measured axes. Translation belongs only
to position, and observation noise stays in the measured axes. Exact geometric
premises do not establish datum, timing or floating-point accuracy. -/
namespace FormalESKF.ESKF
noncomputable section
open Matrix SO3 Quaternion

def framePosition {m : ℕ} (A : Matrix (Fin m) (Fin 3) ℝ) (offset : Fin m → ℝ)
    (s : InsState) : Fin m → ℝ := A *ᵥ s.p_n + offset

def frameVelocity {m : ℕ} (A : Matrix (Fin m) (Fin 3) ℝ) (s : InsState) : Fin m → ℝ :=
  A *ᵥ s.v_n

def framePositionJacobian {m : ℕ} (A : Matrix (Fin m) (Fin 3) ℝ) :=
  A * selectCoordinates (n := 15) ![0,1,2]

def frameVelocityJacobian {m : ℕ} (A : Matrix (Fin m) (Fin 3) ℝ) :=
  A * navigationVelocityJacobian

theorem framePosition_injection {m : ℕ} (A : Matrix (Fin m) (Fin 3) ℝ)
    (offset : Fin m → ℝ) (s : InsState) (e : InsError) :
    framePosition A offset (injectIns s e) - framePosition A offset s =
      framePositionJacobian A *ᵥ packInsError e := by
  have hp : selectCoordinates (n := 15) ![0,1,2] *ᵥ packInsError e = e.delta_p_n := by
    rw [selectCoordinates_mulVec]
    funext i
    fin_cases i <;> simp [packInsError]
  rw [framePositionJacobian, ← mulVec_mulVec, hp]
  simp [framePosition, injectIns, Matrix.mulVec_add]

theorem frameVelocity_injection {m : ℕ} (A : Matrix (Fin m) (Fin 3) ℝ)
    (s : InsState) (e : InsError) :
    frameVelocity A (injectIns s e) - frameVelocity A s =
      frameVelocityJacobian A *ᵥ packInsError e := by
  rw [frameVelocityJacobian, ← mulVec_mulVec, ← navigationVelocity_injection s e]
  simp [frameVelocity, navigationVelocity, injectIns, Matrix.mulVec_add]

/-- Re-expressing working coordinates does not rotate measured residuals. -/
theorem framePosition_rebase {m : ℕ} {Q : Quaternion ℝ} (hq : HasUnitNorm Q)
    (A : Matrix (Fin m) (Fin 3) ℝ) (offset : Fin m → ℝ) (t : Vector3 ℝ) (s : InsState) :
    framePosition (A * (rotationMatrix Q)ᵀ)
      (offset - (A * (rotationMatrix Q)ᵀ) *ᵥ t) (rebaseInsState Q t s) =
      framePosition A offset s := by
  simp only [framePosition, rebaseInsState, Matrix.mulVec_add, mulVec_mulVec]
  rw [Matrix.mul_assoc A, rotationMatrix_transpose_mul_of_unit hq, Matrix.mul_one]
  abel

theorem frameVelocity_rebase {m : ℕ} {Q : Quaternion ℝ} (hq : HasUnitNorm Q)
    (A : Matrix (Fin m) (Fin 3) ℝ) (t : Vector3 ℝ) (s : InsState) :
    frameVelocity (A * (rotationMatrix Q)ᵀ) (rebaseInsState Q t s) = frameVelocity A s := by
  simp [frameVelocity, rebaseInsState, mulVec_mulVec, Matrix.mul_assoc,
    rotationMatrix_transpose_mul_of_unit hq]

/-- This identity applies to the full covariance, including cross terms. -/
theorem frame_innovation_covariance {n m : ℕ}
    (J : Covariance n) (H : Matrix (Fin m) (Fin n) ℝ) (P : Covariance n)
    (hJ : Jᵀ*J = 1) :
    (H*Jᵀ)*(J*P*Jᵀ)*(H*Jᵀ)ᵀ = H*P*Hᵀ := by
  simp only [transpose_mul, transpose_transpose]
  simp only [Matrix.mul_assoc]
  rw [← Matrix.mul_assoc Jᵀ J, hJ, Matrix.one_mul]
  rw [← Matrix.mul_assoc Jᵀ J, hJ, Matrix.one_mul]

theorem frame_gain {n m : ℕ} (J : Covariance n)
    (H : Matrix (Fin m) (Fin n) ℝ) (P : Covariance n) (SInverse : Covariance m)
    (hJ : Jᵀ*J = 1) :
    (J*P*Jᵀ)*(H*Jᵀ)ᵀ*SInverse = J*(P*Hᵀ*SInverse) := by
  simp only [transpose_mul, transpose_transpose, Matrix.mul_assoc]
  rw [← Matrix.mul_assoc Jᵀ J, hJ, Matrix.one_mul]

/-- The innovation is unchanged, so the correction transports by J. -/
theorem frame_correction {n m : ℕ} (J : Covariance n) (K : Matrix (Fin n) (Fin m) ℝ)
    (innovation : Fin m → ℝ) :
    (J*K)*ᵥ innovation = J *ᵥ (K *ᵥ innovation) := by rw [mulVec_mulVec]

/-- Joseph correction commutes with an orthogonal error-coordinate change;
all prior cross terms and the same measurement covariance are retained. -/
theorem frame_joseph {n m : ℕ} (J : Covariance n)
    (H : Matrix (Fin m) (Fin n) ℝ) (P : Covariance n) (V : Covariance m)
    (K : Matrix (Fin n) (Fin m) ℝ) (hJ : Jᵀ*J = 1) :
    josephCovariance (J*P*Jᵀ) (H*Jᵀ) V (J*K) = J*josephCovariance P H V K*Jᵀ := by
  rw [josephCovariance_expansion, josephCovariance_expansion]
  simp only [innovationCovariance]
  simp only [Matrix.mul_sub, Matrix.sub_mul, Matrix.mul_add, Matrix.add_mul,
    transpose_mul, transpose_transpose, Matrix.mul_assoc]
  simp only [← Matrix.mul_assoc Jᵀ J, hJ, Matrix.one_mul]

end
end FormalESKF.ESKF
