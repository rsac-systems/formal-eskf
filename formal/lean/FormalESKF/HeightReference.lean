/-
formal-eskf is freely redistributable under the BSD 3-Clause License.
See the file "LICENSE" for information on usage and redistribution of this
file.

SPDX-License-Identifier: BSD-3-Clause
-/

import FormalESKF.AccelerometerFilter
import FormalESKF.Observations

/-!
# Height datum, local observation and reference transport

Exact scalar equations of HeightDatum and height_observation.hpp. All heights
and offsets are in metres; dt is in seconds. Separation N = h_ellipsoid - H_MSL
is held during conversion. First-sample initialization uses that difference
directly; the recurrence below concerns subsequent increasing admitted epochs.
The existing affine-filter algebra is reused without treating aircraft altitude
as geoid separation or modeling a moving average.

Local-level height uses origin - p_D. Its exact error row is the existing Down
position selector. Geographic inverse/height derivatives, source/time admission,
IEEE results, offset-learning/clamping and owner transactions are separate.
Reference transport relabels the SAME physical point and supplies no measurement.
-/

namespace FormalESKF.ESKF

noncomputable section

open Matrix

def heightSeparation (ellipsoid msl : ℝ) : ℝ := ellipsoid - msl

def heightToMsl (separation ellipsoid : ℝ) : ℝ := ellipsoid - separation

def heightToEllipsoid (separation msl : ℝ) : ℝ := msl + separation

theorem heightToMsl_toEllipsoid (separation msl : ℝ) :
    heightToMsl separation (heightToEllipsoid separation msl) = msl := by
  simp [heightToMsl, heightToEllipsoid]

theorem heightToEllipsoid_toMsl (separation ellipsoid : ℝ) :
    heightToEllipsoid separation (heightToMsl separation ellipsoid) = ellipsoid := by
  simp [heightToMsl, heightToEllipsoid]

theorem heightSeparation_common_shift (ellipsoid msl shift : ℝ) :
    heightSeparation (ellipsoid + shift) (msl + shift) = heightSeparation ellipsoid msl := by
  simp [heightSeparation]

/-- Seeding from one paired fix reproduces both of its height labels. -/
theorem heightSeparation_conversions (ellipsoid msl : ℝ) :
    heightToMsl (heightSeparation ellipsoid msl) ellipsoid = msl ∧
      heightToEllipsoid (heightSeparation ellipsoid msl) msl = ellipsoid := by
  constructor <;> simp [heightToMsl, heightToEllipsoid, heightSeparation]

def heightDatumWeight (dt : ℝ) : ℝ := dt / (10 + dt)

def filterHeightDatum (prior ellipsoid msl dt : ℝ) : ℝ :=
  forceLowPass (heightDatumWeight dt) prior (heightSeparation ellipsoid msl)

theorem heightDatumWeight_bounds {dt : ℝ} (ht : 0 < dt) :
    0 < heightDatumWeight dt ∧ heightDatumWeight dt < 1 := by
  have hd : 0 < 10 + dt := by linarith
  exact ⟨div_pos ht hd, (div_lt_one hd).mpr (by linarith)⟩

theorem filterHeightDatum_convex (prior ellipsoid msl dt : ℝ) :
    filterHeightDatum prior ellipsoid msl dt =
      (1 - heightDatumWeight dt) * prior + heightDatumWeight dt * heightSeparation ellipsoid msl :=
  forceLowPass_affine _ _ _

theorem filterHeightDatum_bounds (prior ellipsoid msl : ℝ) {dt : ℝ} (ht : 0 < dt) :
    min prior (heightSeparation ellipsoid msl) ≤ filterHeightDatum prior ellipsoid msl dt ∧
      filterHeightDatum prior ellipsoid msl dt ≤ max prior (heightSeparation ellipsoid msl) := by
  obtain ⟨hl, hu⟩ := heightDatumWeight_bounds ht
  exact forceLowPass_bounds hl.le hu.le (min_le_left _ _) (le_max_left _ _)
    (min_le_right _ _) (le_max_right _ _)

theorem filterHeightDatum_constant (ellipsoid msl dt : ℝ) :
    filterHeightDatum (heightSeparation ellipsoid msl) ellipsoid msl dt =
      heightSeparation ellipsoid msl := forceLowPass_constant _ _

theorem filterHeightDatum_error (prior ellipsoid msl : ℝ) {dt : ℝ} (ht : 0 < dt) :
    filterHeightDatum prior ellipsoid msl dt - heightSeparation ellipsoid msl =
      (10 / (10 + dt)) * (prior - heightSeparation ellipsoid msl) := by
  rw [filterHeightDatum, forceLowPass_error]
  congr 1
  unfold heightDatumWeight
  have hd : 10 + dt ≠ 0 := ne_of_gt (by linarith)
  field_simp
  ring

theorem filterHeightDatum_reduces_error (prior ellipsoid msl : ℝ) {dt : ℝ} (ht : 0 < dt) :
    |filterHeightDatum prior ellipsoid msl dt - heightSeparation ellipsoid msl| ≤
      |prior - heightSeparation ellipsoid msl| := by
  obtain ⟨hl, hu⟩ := heightDatumWeight_bounds ht
  exact forceLowPass_residual _ _ hl.le hu.le

theorem filterHeightDatum_common_shift (prior ellipsoid msl dt shift : ℝ) :
    filterHeightDatum prior (ellipsoid + shift) (msl + shift) dt =
      filterHeightDatum prior ellipsoid msl dt := by
  simp only [filterHeightDatum, heightSeparation_common_shift]

def localHeight (origin down : ℝ) : ℝ := origin - down

def heightResidual (predicted measured offset : ℝ) : ℝ := predicted - (measured - offset)

def transportHeightOffset (heightOld heightNew offset : ℝ) : ℝ := offset - (heightNew - heightOld)

/-- The local residual is measurement-minus-prediction for Down position. -/
theorem heightResidual_local (origin down measured offset : ℝ) :
    heightResidual (localHeight origin down) measured offset =
      (origin - (measured - offset)) - down := by
  unfold heightResidual localHeight
  ring

theorem heightResidual_aligned (predicted measured : ℝ) :
    heightResidual predicted measured (measured - predicted) = 0 := by
  simp [heightResidual]

/-- A measured Up increment produces a negative Down innovation increment. -/
theorem heightResidual_measurement_shift (predicted measured offset up : ℝ) :
    heightResidual predicted (measured + up) offset = heightResidual predicted measured offset - up := by
  unfold heightResidual
  ring

theorem heightResidual_offset_shift (predicted measured offset shift : ℝ) :
    heightResidual predicted measured (offset + shift) = heightResidual predicted measured offset + shift := by
  unfold heightResidual
  ring

/-- Exact finite-injection identity binds the sign to the full 1x15 row.
Other state components have no direct effect in the local-level model. -/
theorem heightResidual_local_injection (origin measured offset : ℝ) (s : InsState) (e : InsError) :
    heightResidual (localHeight origin ((injectIns s e).p_n 2)) measured offset -
      heightResidual (localHeight origin (s.p_n 2)) measured offset =
      -(verticalPositionJacobian *ᵥ packInsError e) 0 := by
  have h := congrArg (fun v => v 0) (verticalPosition_injection s e)
  simp only [verticalPosition, Pi.sub_apply, Matrix.cons_val_zero] at h
  rw [← h]
  unfold heightResidual localHeight
  ring

theorem transportHeightOffset_identity (height offset : ℝ) :
    transportHeightOffset height height offset = offset := by simp [transportHeightOffset]

theorem transportHeightOffset_compose (heightA heightB heightC offset : ℝ) :
    transportHeightOffset heightB heightC (transportHeightOffset heightA heightB offset) =
      transportHeightOffset heightA heightC offset := by
  unfold transportHeightOffset
  ring

theorem transportHeightOffset_inverse (heightA heightB offset : ℝ) :
    transportHeightOffset heightB heightA (transportHeightOffset heightA heightB offset) = offset := by
  rw [transportHeightOffset_compose, transportHeightOffset_identity]

theorem transportHeightOffset_preserves_residual (heightOld heightNew measured offset : ℝ) :
    heightResidual heightNew measured (transportHeightOffset heightOld heightNew offset) =
      heightResidual heightOld measured offset := by
  unfold heightResidual transportHeightOffset
  ring

/-- A changed held separation has the opposite sign in MSL height and offset. -/
theorem transportHeightOffset_datum (oldSeparation newSeparation ellipsoid offset : ℝ) :
    transportHeightOffset (heightToMsl oldSeparation ellipsoid)
      (heightToMsl newSeparation ellipsoid) offset = offset + (newSeparation - oldSeparation) := by
  unfold transportHeightOffset heightToMsl
  ring

end

end FormalESKF.ESKF
