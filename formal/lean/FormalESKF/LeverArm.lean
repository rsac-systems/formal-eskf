/-
formal-eskf is freely redistributable under the BSD 3-Clause License.
See the file "LICENSE" for information on usage and redistribution of this
file.

SPDX-License-Identifier: BSD-3-Clause
-/

import FormalESKF.OriginRebase
import FormalESKF.HeightReference

/-!
# Fixed sensor and output reference points

Exact nominal geometry of R-PX4-SENSOR-POSITIONS and R-NAV-OUTPUT. `q` rotates
body FRD into working navigation axes. `r` is the fixed reference-to-point
displacement in body metres; `omega` is body angular velocity in radians/second.
IMU and GNSS mounting positions share the same body origin, hence the
IMU-to-antenna arm is `gnss_b - imu_b`.

The velocity term is derived from a rotating point, using the existing exact
quaternion Exp differential. Local time zero denotes the epoch of the supplied
attitude/rate; it is not a constant-rate assumption across measurement delays.
Physical rotation requires unit q. No proof here establishes which delayed or
current sample a caller uses, or the accuracy of its bias/tracking-corrected rate.

Frame results concern rigid Cartesian representation and vector-axis conversion
before spherical projection. The altitude result is the declared local-level
Down/Up preprocessing, not an exact finite geodetic height difference. Installation
uncertainty, full body/current covariance, acceleration transport, IEEE bounds,
reset counters and runtime/publication transactions remain separate obligations.
-/

namespace FormalESKF.LeverArm

noncomputable section

open SO3 Quaternion Matrix ESKF

def positionOffset (q : Quaternion ℝ) (r : Vector3 ℝ) : Vector3 ℝ := rotate q r

def velocityOffset (q : Quaternion ℝ) (omega r : Vector3 ℝ) : Vector3 ℝ :=
  rotate q (cross omega r)

def pointPosition (q : Quaternion ℝ) (r reference : Vector3 ℝ) : Vector3 ℝ :=
  reference + positionOffset q r

def pointVelocity (q : Quaternion ℝ) (omega r reference : Vector3 ℝ) : Vector3 ℝ :=
  reference + velocityOffset q omega r

def referencePosition (q : Quaternion ℝ) (r point : Vector3 ℝ) : Vector3 ℝ :=
  point - positionOffset q r

def referenceVelocity (q : Quaternion ℝ) (omega r point : Vector3 ℝ) : Vector3 ℝ :=
  point - velocityOffset q omega r

private theorem cross_sub_right (omega r s : Vector3 ℝ) :
    cross omega (r - s) = cross omega r - cross omega s := by
  ext i
  fin_cases i <;> simp [cross] <;> ring

private theorem cross_add_right (omega r s : Vector3 ℝ) :
    cross omega (r + s) = cross omega r + cross omega s := by
  ext i
  fin_cases i <;> simp [cross] <;> ring

theorem zero_arm (q : Quaternion ℝ) (omega : Vector3 ℝ) :
    positionOffset q 0 = 0 ∧ velocityOffset q omega 0 = 0 := by
  have h : cross omega (0 : Vector3 ℝ) = 0 := by
    ext i
    fin_cases i <;> simp [cross]
  simp only [positionOffset, velocityOffset, h, rotate, mulVec_zero, and_self]

theorem zero_rate (q : Quaternion ℝ) (r : Vector3 ℝ) : velocityOffset q 0 r = 0 := by
  have h : cross (0 : Vector3 ℝ) r = 0 := by
    ext i
    fin_cases i <;> simp [cross]
  simp only [velocityOffset, h, rotate, mulVec_zero]

theorem positionOffset_length {q : Quaternion ℝ} (hq : HasUnitNorm q) (r : Vector3 ℝ) :
    vectorNormSquared (positionOffset q r) = vectorNormSquared r :=
  vectorNormSquared_rotate_of_unit hq r

theorem velocityOffset_bias (q : Quaternion ℝ) (measured bias r : Vector3 ℝ) :
    velocityOffset q (measured - bias) r =
      velocityOffset q measured r - velocityOffset q bias r := by
  have h : cross (measured - bias) r = cross measured r - cross bias r := by
    ext i
    fin_cases i <;> simp [cross] <;> ring
  simp only [velocityOffset, h, rotate, mulVec_sub]

/-- The same physical angular rate may be expressed in navigation axes.
This also connects the body-rate formula to a navigation-rate rotation oracle. -/
theorem velocityOffset_navigation {q : Quaternion ℝ} (hq : HasUnitNorm q) (omega r : Vector3 ℝ) :
    velocityOffset q omega r = cross (rotate q omega) (positionOffset q r) := by
  have h : cross (rotate q omega) (rotate q r) =
      vectorScale (normSquared q) (rotate q (cross omega r)) := by
    ext i
    fin_cases i <;>
      simp [cross, rotate, rotationMatrix, mulVec, dotProduct, Fin.sum_univ_succ,
        vectorScale, normSquared] <;> ring
  change normSquared q = 1 at hq
  simpa only [hq, vectorScale_one, velocityOffset, positionOffset] using h.symm

/-- Differentiate the exact rotating-point position. The cross-product order
is derived from right/body angular increments, not assumed as a velocity oracle. -/
theorem positionOffset_hasDerivAt (q : Quaternion ℝ) (omega r : Vector3 ℝ) :
    HasVectorDerivAt (fun t => positionOffset (localAttitude q (vectorScale t omega)) r)
      (velocityOffset q omega r) 0 := by
  have hz : quaternionExp (vectorScale 0 omega) = identity := by
    rw [← constantRateIncrement_eq_exp_signed, constantRateIncrement_zero]
  have hR := rotationMatrix_hasDerivAt_identity omega hz (quaternionExp_ray_hasDerivAt_zero omega)
  have hv : HasVectorDerivAt (fun _ : ℝ => r) 0 0 := fun i => hasDerivAt_const 0 (r i)
  have h := (matrixVector_hasDerivAt hR hv).const_matrix (rotationMatrix q)
  simpa only [positionOffset, velocityOffset, localAttitude, rotate, rotationMatrix_hamiltonMul,
    ← mulVec_mulVec, hz, mulVec_zero, add_zero, hat_mulVec] using h

theorem pointPosition_hasDerivAt {p : ℝ → Vector3 ℝ} {v : Vector3 ℝ}
    (hp : HasVectorDerivAt p v 0) (q : Quaternion ℝ) (omega r : Vector3 ℝ) :
    HasVectorDerivAt (fun t => pointPosition (localAttitude q (vectorScale t omega)) r (p t))
      (pointVelocity q omega r v) 0 := hp.add (positionOffset_hasDerivAt q omega r)

theorem referencePosition_hasDerivAt {p : ℝ → Vector3 ℝ} {v : Vector3 ℝ}
    (hp : HasVectorDerivAt p v 0) (q : Quaternion ℝ) (omega r : Vector3 ℝ) :
    HasVectorDerivAt (fun t => referencePosition (localAttitude q (vectorScale t omega)) r (p t))
      (referenceVelocity q omega r v) 0 := hp.sub (positionOffset_hasDerivAt q omega r)

theorem referencePosition_point (q : Quaternion ℝ) (r p : Vector3 ℝ) :
    referencePosition q r (pointPosition q r p) = p := by
  simp [referencePosition, pointPosition]

theorem referenceVelocity_point (q : Quaternion ℝ) (omega r v : Vector3 ℝ) :
    referenceVelocity q omega r (pointVelocity q omega r v) = v := by
  simp [referenceVelocity, pointVelocity]

theorem reference_zero_arm (q : Quaternion ℝ) (omega p v : Vector3 ℝ) :
    referencePosition q 0 p = p ∧ referenceVelocity q omega 0 v = v := by
  simp only [referencePosition, referenceVelocity, (zero_arm q omega).1,
    (zero_arm q omega).2, sub_zero, and_self]

/-- Antenna and IMU positions are derived from one common body origin. -/
theorem gnss_position_to_imu (q : Quaternion ℝ) (imu_b gnss_b body : Vector3 ℝ) :
    referencePosition q (gnss_b - imu_b) (pointPosition q gnss_b body) =
      pointPosition q imu_b body := by
  simp only [referencePosition, pointPosition, positionOffset, rotate, mulVec_sub]
  abel

theorem gnss_velocity_to_imu (q : Quaternion ℝ) (omega imu_b gnss_b body : Vector3 ℝ) :
    referenceVelocity q omega (gnss_b - imu_b) (pointVelocity q omega gnss_b body) =
      pointVelocity q omega imu_b body := by
  simp only [referenceVelocity, pointVelocity, velocityOffset, cross_sub_right, rotate, mulVec_sub]
  abel

/-- Coordinates with the antenna at zero place the IMU at the negative arm.
This is a coordinate identity, not proof of startup-reference selection. -/
theorem antenna_origin (q : Quaternion ℝ) (imu_b gnss_b : Vector3 ℝ) :
    referencePosition q (gnss_b - imu_b) 0 = -positionOffset q (gnss_b - imu_b) := by
  simp [referencePosition]

/-- Axes conversion applies to the complete working-frame correction vector. -/
theorem referencePosition_axes (A : Matrix3 ℝ) (q : Quaternion ℝ) (r p : Vector3 ℝ) :
    A *ᵥ referencePosition q r p = A *ᵥ p - A *ᵥ positionOffset q r :=
  mulVec_sub _ _ _

theorem referenceVelocity_axes (A : Matrix3 ℝ) (q : Quaternion ℝ) (omega r v : Vector3 ℝ) :
    A *ᵥ referenceVelocity q omega r v = A *ᵥ v - A *ᵥ velocityOffset q omega r :=
  mulVec_sub _ _ _

/-- Under the declared receiver local-level altitude convention, subtracting
the Down arm from position adds that arm's Down component to Up altitude. -/
theorem altitude_compensation (A : Matrix3 ℝ) (q : Quaternion ℝ)
    (r receiverPosition : Vector3 ℝ) (originHeight : ℝ) :
    localHeight originHeight ((receiverPosition - A *ᵥ positionOffset q r) 2) =
      localHeight originHeight (receiverPosition 2) + (A *ᵥ positionOffset q r) 2 := by
  simp only [localHeight, Pi.sub_apply]
  ring

/-- All fields share one attitude/rate epoch. Composition cannot justify
combining a delayed attitude with a current rate or vice versa. -/
theorem referencePosition_compose (q : Quaternion ℝ) (r₁ r₂ p : Vector3 ℝ) :
    referencePosition q r₁ (referencePosition q r₂ p) = referencePosition q (r₂ + r₁) p := by
  simp only [referencePosition, positionOffset, rotate, mulVec_add]
  abel

theorem referenceVelocity_compose (q : Quaternion ℝ) (omega r₁ r₂ v : Vector3 ℝ) :
    referenceVelocity q omega r₁ (referenceVelocity q omega r₂ v) =
      referenceVelocity q omega (r₂ + r₁) v := by
  simp only [referenceVelocity, velocityOffset, cross_add_right, rotate, mulVec_add]
  abel

/-- Reuse the exact INS rebase model. Body rates/mounting offsets remain in
body axes; the resulting body point undergoes the same affine frame change. -/
theorem body_reference_rebase (Q : Quaternion ℝ) (t : Vector3 ℝ) (s : InsState)
    (omega imu_b : Vector3 ℝ) :
    referencePosition (rebaseInsState Q t s).q_nb imu_b (rebaseInsState Q t s).p_n =
      rotationMatrix Q *ᵥ referencePosition s.q_nb imu_b s.p_n + t ∧
    referenceVelocity (rebaseInsState Q t s).q_nb omega imu_b (rebaseInsState Q t s).v_n =
      rotationMatrix Q *ᵥ referenceVelocity s.q_nb omega imu_b s.v_n := by
  constructor <;>
    simp only [rebaseInsState, referencePosition, referenceVelocity, positionOffset,
      velocityOffset, rotate, rotationMatrix_hamiltonMul, ← mulVec_mulVec, mulVec_sub]
  · abel

/-- The body output point remains the same ECEF point after changing the working
NED origin. The supplied quaternion must represent the geographic axes change;
quaternion recovery and subsequent geographic projection are not proved here. -/
theorem body_reference_ecef (Q : Quaternion ℝ) (s : InsState) (imu_b : Vector3 ℝ)
    (lat₁ lon₁ lat₂ lon₂ : ℝ) (o₁ o₂ : Vector3 ℝ)
    (hA : rotationMatrix Q = geographicNedBasis lat₂ lon₂ * (geographicNedBasis lat₁ lon₁)ᵀ) :
    let s' := rebaseInsState Q (geographicNedBasis lat₂ lon₂ *ᵥ (o₁ - o₂)) s
    Geodesy.fromNed lat₂ lon₂ o₂ (referencePosition s'.q_nb imu_b s'.p_n) =
      Geodesy.fromNed lat₁ lon₁ o₁ (referencePosition s.q_nb imu_b s.p_n) := by
  dsimp only
  rw [(body_reference_rebase Q _ s 0 imu_b).1, hA,
    ← rebaseNed_position, Geodesy.from_to_ned]

/-- Physical-point reset deltas include the orientation-induced offset change.
No reset-event classification or counter behavior is inferred. -/
theorem referencePosition_delta (q₁ q₂ : Quaternion ℝ) (r p₁ p₂ : Vector3 ℝ) :
    referencePosition q₂ r p₂ - referencePosition q₁ r p₁ =
      (p₂ - p₁) - (positionOffset q₂ r - positionOffset q₁ r) := by
  unfold referencePosition
  abel

theorem referenceVelocity_delta (q₁ q₂ : Quaternion ℝ) (omega₁ omega₂ r v₁ v₂ : Vector3 ℝ) :
    referenceVelocity q₂ omega₂ r v₂ - referenceVelocity q₁ omega₁ r v₁ =
      (v₂ - v₁) - (velocityOffset q₂ omega₂ r - velocityOffset q₁ omega₁ r) := by
  unfold referenceVelocity
  abel

end

end FormalESKF.LeverArm
