/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.LogRoundTrip
import FormalESKF.Prediction
import FormalESKF.OutputPredictor

/-! Exact ordered IMU accumulation. A velocity increment is transported to
the new endpoint body frame at every step. This establishes the discrete model,
not continuous-motion integration accuracy, independent noise, coning-producer
truth or floating-point execution. Source/arrival/clipping metadata and admission
remain source contracts; the chronological chain is an explicit premise. -/
namespace FormalESKF.Runtime.Imu
noncomputable section
open Matrix SO3 Quaternion ESKF

structure Increment where
  angle : Vector3 ℝ
  velocity : Vector3 ℝ
  angularTicks : ℕ
  accelerationTicks : ℕ

structure Accumulation where
  rotation : Quaternion ℝ
  velocity : Vector3 ℝ
  angularTicks : ℕ
  accelerationTicks : ℕ
  angleTravel : ℝ

def accumulate (a : Accumulation) (u : Increment) : Accumulation :=
  let q := quaternionExp u.angle
  ⟨hamiltonMul a.rotation q,
    inverseRotate q a.velocity + (1/2 : ℝ) • (u.velocity + inverseRotate q u.velocity),
    a.angularTicks + u.angularTicks, a.accelerationTicks + u.accelerationTicks,
    a.angleTravel + vectorNorm u.angle⟩

def accumulateMany (a : Accumulation) : List Increment → Accumulation
  | [] => a
  | u :: rest => accumulateMany (accumulate a u) rest

theorem accumulate_unit (a : Accumulation) (ha : HasUnitNorm a.rotation) (u : Increment) :
    HasUnitNorm (accumulate a u).rotation := ha.hamiltonMul (quaternionExp_hasUnitNorm _)

theorem accumulate_normalized (a : Accumulation) (ha : HasUnitNorm a.rotation) (u : Increment) :
    normalize (accumulate a u).rotation = (accumulate a u).rotation := by
  rw [normalize_of_unit (accumulate_unit a ha u)]

theorem accumulateMany_unit (a : Accumulation) (ha : HasUnitNorm a.rotation) (xs : List Increment) :
    HasUnitNorm (accumulateMany a xs).rotation := by
  induction xs generalizing a with
  | nil => exact ha
  | cons u rest ih => exact ih _ (accumulate_unit a ha u)

/-- The order is q_start * dq_first * dq_second, without commutation. -/
theorem accumulate_two_order (a : Accumulation) (u v : Increment) :
    (accumulate (accumulate a u) v).rotation =
      hamiltonMul a.rotation (hamiltonMul (quaternionExp u.angle) (quaternionExp v.angle)) :=
  hamiltonMul_assoc _ _ _

/-- Expressing the transported body sum in the original navigation frame
adds the average of the two endpoint rotations of this new delta velocity. -/
theorem accumulate_global_velocity (a : Accumulation) (u : Increment) :
    rotate (accumulate a u).rotation (accumulate a u).velocity =
      rotate a.rotation a.velocity + (1/2 : ℝ) •
        (rotate a.rotation u.velocity + rotate (accumulate a u).rotation u.velocity) := by
  let R := rotationMatrix a.rotation
  let D := rotationMatrix (quaternionExp u.angle)
  have hD : D*Dᵀ = 1 := rotationMatrix_mul_transpose_of_unit (quaternionExp_hasUnitNorm _)
  simp only [accumulate, rotate, inverseRotate, rotationMatrix_hamiltonMul]
  change (R*D) *ᵥ (Dᵀ *ᵥ a.velocity + (1/2 : ℝ) • (u.velocity + Dᵀ *ᵥ u.velocity)) =
    R *ᵥ a.velocity + (1/2 : ℝ) • (R *ᵥ u.velocity + (R*D) *ᵥ u.velocity)
  simp only [Matrix.mulVec_add, Matrix.mulVec_smul, Matrix.mulVec_mulVec, Matrix.mul_assoc, hD, Matrix.mul_one]
  congr 1
  rw [add_comm]

/-- Independent endpoint-sum expression of the list fold. -/
def globalVelocitySum (q : Quaternion ℝ) : List Increment → Vector3 ℝ
  | [] => 0
  | u :: rest =>
    let next := hamiltonMul q (quaternionExp u.angle)
    (1/2 : ℝ) • (rotate q u.velocity + rotate next u.velocity) + globalVelocitySum next rest

theorem accumulateMany_global_velocity (a : Accumulation) (xs : List Increment) :
    rotate (accumulateMany a xs).rotation (accumulateMany a xs).velocity =
      rotate a.rotation a.velocity + globalVelocitySum a.rotation xs := by
  induction xs generalizing a with
  | nil => simp [accumulateMany, globalVelocitySum]
  | cons u rest ih =>
    rw [accumulateMany, ih, accumulate_global_velocity]
    simp [globalVelocitySum, accumulate, add_assoc]

theorem accumulateMany_periods (a : Accumulation) (xs : List Increment) :
    (accumulateMany a xs).angularTicks = a.angularTicks + (xs.map Increment.angularTicks).sum ∧
    (accumulateMany a xs).accelerationTicks = a.accelerationTicks + (xs.map Increment.accelerationTicks).sum := by
  induction xs generalizing a with
  | nil => simp [accumulateMany]
  | cons u rest ih =>
    simpa [accumulateMany, accumulate, Nat.add_assoc] using ih (accumulate a u)

theorem accumulateMany_travel (a : Accumulation) (xs : List Increment) :
    (accumulateMany a xs).angleTravel = a.angleTravel + (xs.map fun u => vectorNorm u.angle).sum := by
  induction xs generalizing a with
  | nil => simp [accumulateMany]
  | cons u rest ih => simpa [accumulateMany, accumulate, add_assoc] using ih (accumulate a u)

/-- Emission replaces the accumulated quaternion by its principal Log.
The consumer's exact Exp represents precisely the accumulated rotation. -/
theorem emitted_rotation (a : Accumulation) (ha : HasUnitNorm a.rotation) (xs : List Increment) :
    rotationMatrix (quaternionExp (quaternionLog (accumulateMany a xs).rotation)) =
      rotationMatrix (accumulateMany a xs).rotation :=
  rotationMatrix_exp_log (accumulateMany_unit a ha xs)

theorem emitted_angle_range (a : Accumulation) (xs : List Increment) :
    vectorNorm (quaternionLog (accumulateMany a xs).rotation) ≤ Real.pi := quaternionLog_norm_le_pi _

private theorem chain_end_le {α : Type} (start : ℕ) (xs : List (Output.Record α))
    (hc : Output.chainFrom start xs) : start ≤ Output.endTime start xs := by
  induction xs generalizing start with
  | nil => exact le_refl _
  | cons r rest ih => exact (Nat.le_of_lt hc.2.1).trans (ih r.time hc.2.2)

/-- Wall elapsed time telescopes only for a contiguous chain. It is distinct
from the independently accumulated gyro and accelerometer integration periods. -/
theorem chain_elapsed {α : Type} (start : ℕ) (xs : List (Output.Record α))
    (hc : Output.chainFrom start xs) :
    (xs.map fun r => r.time - r.start).sum = Output.endTime start xs - start := by
  induction xs generalizing start with
  | nil => simp [Output.endTime]
  | cons r rest ih =>
    obtain ⟨hs, ht, hr⟩ := hc
    have he := chain_end_le r.time rest hr
    simp only [List.map_cons, List.sum_cons, Output.endTime]
    rw [ih r.time hr, hs]
    omega

end
end FormalESKF.Runtime.Imu
