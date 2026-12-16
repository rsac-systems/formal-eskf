/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.Initialization
import FormalESKF.Observations
import FormalESKF.OriginRebase

/-! Exact successful initial navigation and first attachment. The supplied
position defines the origin. Its variance is independent of the velocity,
local attitude and bias blocks. Sensor qualification, arithmetic precision
and publication order are separate obligations. -/
namespace FormalESKF.ESKF
noncomputable section
open SO3 Quaternion Matrix

def navigationPrior (q : Quaternion ℝ) (v position velocity attitude accelBias gyroBias : Vector3 ℝ) :
    InsEstimate :=
  (⟨0, v, q, 0, 0⟩, startupCovariance (rotationMatrix q) position velocity attitude accelBias gyroBias)

theorem navigationPrior_blocks (q : Quaternion ℝ) (v p w a ba bg : Vector3 ℝ) :
    navigationPrior q v p w a ba bg =
      (⟨0, v, q, 0, 0⟩, blockDiagonal ![diagonal p, diagonal w,
        (rotationMatrix q)ᵀ * diagonal a * rotationMatrix q, diagonal ba, diagonal bg]) := by
  rw [navigationPrior, startupCovariance_blocks]

theorem navigationPrior_valid {q : Quaternion ℝ} (hq : HasUnitNorm q) (v : Vector3 ℝ)
    {p w a ba bg : Vector3 ℝ} (hp : ∀ i, 0 < p i) (hw : ∀ i, 0 < w i)
    (ha : ∀ i, 0 ≤ a i) (hba : ∀ i, 0 ≤ ba i) (hbg : ∀ i, 0 ≤ bg i) :
    ValidInsEstimate (navigationPrior q v p w a ba bg) :=
  ⟨hq, startupCovariance_posSemidef _ (fun i => (hp i).le) (fun i => (hw i).le) ha hba hbg⟩

/-- First attachment subtracts the selected local anchor in destination axes.
This is a change of representation, with no independent covariance reset. -/
def attachNavigation (Q : Quaternion ℝ) (anchor : Vector3 ℝ) (x : InsEstimate) : InsEstimate :=
  (rebaseInsState Q (-(rotationMatrix Q *ᵥ anchor)) x.1, rebaseInsCovariance Q x.2)

theorem attachNavigation_valid {Q : Quaternion ℝ} (hQ : HasUnitNorm Q)
    (anchor : Vector3 ℝ) {x : InsEstimate} (hx : ValidInsEstimate x) :
    ValidInsEstimate (attachNavigation Q anchor x) :=
  ⟨hQ.hamiltonMul hx.1, rebaseInsCovariance_posSemidef Q hx.2⟩

theorem attachNavigation_at_state (Q : Quaternion ℝ) (x : InsEstimate) :
    (attachNavigation Q x.1.p_n x).1.p_n = 0 := by
  simp [attachNavigation, rebaseInsState]

/-- With a known height use the pulled-back Down displacement. The same
transform applies to any retained position, including the delayed anchor. -/
theorem attachNavigation_displacement {Q : Quaternion ℝ} (hQ : HasUnitNorm Q)
    (old delta : Vector3 ℝ) (x : InsEstimate) :
    (attachNavigation Q (old - (rotationMatrix Q)ᵀ *ᵥ delta) x).1.p_n =
      rotationMatrix Q *ᵥ (x.1.p_n - old) + delta := by
  simp only [attachNavigation, rebaseInsState, mulVec_sub, mulVec_mulVec,
    rotationMatrix_mul_transpose_of_unit hQ, one_mulVec]
  abel

theorem attachNavigation_height {Q : Quaternion ℝ} (hQ : HasUnitNorm Q)
    (originMSL previousMSL : ℝ) (x : InsEstimate) :
    let anchor := x.1.p_n - (rotationMatrix Q)ᵀ *ᵥ ![0, 0, originMSL - previousMSL]
    originMSL - (attachNavigation Q anchor x).1.p_n 2 = previousMSL := by
  dsimp only
  rw [attachNavigation_displacement hQ]
  simp

/-- The field vector must be moved to the same axes as the state. The body
measurement, residual and local-error Jacobian then need no rotation. -/
theorem magnetic_observation_rebase {Q : Quaternion ℝ} (hQ : HasUnitNorm Q)
    (t field measured : Vector3 ℝ) (s : InsState) :
    let moved := rebaseInsState Q t s
    let reference := rotationMatrix Q *ᵥ field
    measured - magnetometerModel moved.q_nb reference = measured - magnetometerModel s.q_nb field ∧
      insMagnetometerJacobian moved reference = insMagnetometerJacobian s field := by
  simp only [insMagnetometerJacobian, magnetometerModel, rebaseInsState_body_vector hQ,
    and_self]

end
end FormalESKF.ESKF
