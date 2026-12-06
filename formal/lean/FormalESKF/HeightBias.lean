/-
formal-eskf is freely redistributable under the BSD 3-Clause License.
See the file "LICENSE" for information on usage and redistribution of this
file.

SPDX-License-Identifier: BSD-3-Clause
-/
import Mathlib.Data.Real.Basic
import Mathlib.Tactic.FieldSimp
import Mathlib.Tactic.Linarith
import Mathlib.Tactic.Ring

/-! Real scalar offset equations in HeightAiding. These are conditional model
properties, not floating-point error bounds or independent sensor truth. -/
namespace FormalESKF.ESKF
noncomputable section

def heightBiasGain (p r : ℝ) : ℝ := p / (p + r)
def heightBiasVariance (p r : ℝ) : ℝ := (1 - heightBiasGain p r) * p

theorem heightBiasGain_bounds {p r : ℝ} (hp : 0 ≤ p) (hr : 0 < r) :
    0 ≤ heightBiasGain p r ∧ heightBiasGain p r ≤ 1 := by
  have hd : 0 < p + r := by linarith
  exact ⟨div_nonneg hp hd.le, (div_le_one hd).mpr (by linarith)⟩

theorem heightBiasVariance_formula {p r : ℝ} (h : p + r ≠ 0) :
    heightBiasVariance p r = p * r / (p + r) := by
  unfold heightBiasVariance heightBiasGain
  field_simp
  ring

theorem heightBiasVariance_bounds {p r : ℝ} (hp : 0 ≤ p) (hr : 0 < r) :
    0 ≤ heightBiasVariance p r ∧ heightBiasVariance p r ≤ p := by
  obtain ⟨hl,hu⟩ := heightBiasGain_bounds hp hr
  unfold heightBiasVariance
  constructor
  · exact mul_nonneg (by linarith) hp
  · nlinarith

theorem heightBiasVariance_joseph {p r : ℝ} (h : p + r ≠ 0) :
    (1 - heightBiasGain p r)^2 * p + (heightBiasGain p r)^2 * r = heightBiasVariance p r := by
  unfold heightBiasGain heightBiasVariance
  unfold heightBiasGain
  field_simp
  ring

def heightBiasUpdate (b measurement p r : ℝ) : ℝ := b + heightBiasGain p r * (measurement - b)

theorem heightBiasUpdate_convex (b measurement p r : ℝ) :
    heightBiasUpdate b measurement p r =
      (1 - heightBiasGain p r) * b + heightBiasGain p r * measurement := by
  unfold heightBiasUpdate
  ring

theorem heightBiasUpdate_reduces_residual (b measurement : ℝ) {p r : ℝ}
    (hp : 0 ≤ p) (hr : 0 < r) :
    |measurement - heightBiasUpdate b measurement p r| ≤ |measurement - b| := by
  obtain ⟨hl,hu⟩ := heightBiasGain_bounds hp hr
  have h : measurement - heightBiasUpdate b measurement p r =
      (1 - heightBiasGain p r) * (measurement - b) := by unfold heightBiasUpdate; ring
  rw [h, abs_mul, abs_of_nonneg (by linarith : 0 ≤ 1 - heightBiasGain p r)]
  nlinarith [abs_nonneg (measurement - b)]

theorem heightOffset_reset_innovation (origin measurement bias position delta : ℝ) :
    (origin - (measurement - (bias + delta))) - (position + delta) =
      (origin - (measurement - bias)) - position := by ring

/-- Ordered finite clamp used by prediction and admitted offset updates. -/
def heightVarianceClamp (lower upper value : ℝ) : ℝ := min (max value lower) upper

theorem heightVarianceClamp_bounds {lower upper : ℝ} (h : lower ≤ upper) (value : ℝ) :
    lower ≤ heightVarianceClamp lower upper value ∧ heightVarianceClamp lower upper value ≤ upper := by
  exact ⟨le_min (le_max_right _ _) h, min_le_right _ _⟩

theorem heightVarianceClamp_fixed {lower upper value : ℝ}
    (hl : lower ≤ value) (hu : value ≤ upper) : heightVarianceClamp lower upper value = value := by
  simp [heightVarianceClamp, max_eq_left hl, min_eq_left hu]

def heightBiasPrediction (p density dt multiplier lower upper : ℝ) : ℝ :=
  heightVarianceClamp lower upper (p + density * dt * multiplier)

theorem heightBiasPrediction_growth {p density dt multiplier lower upper : ℝ}
    (hp : lower ≤ p ∧ p ≤ upper) (hq : 0 ≤ density) (ht : 0 ≤ dt) (hm : 0 ≤ multiplier) :
    p ≤ heightBiasPrediction p density dt multiplier lower upper ∧
      heightBiasPrediction p density dt multiplier lower upper ≤ upper := by
  have hqdt := mul_nonneg (mul_nonneg hq ht) hm
  refine ⟨le_min ?_ hp.2, min_le_right _ _⟩
  exact le_trans (by linarith : p ≤ p + density * dt * multiplier) (le_max_left _ _)

def boundedHeightBiasVariance (p measurementVariance sensorVariance floor lower : ℝ) : ℝ :=
  heightVarianceClamp lower (max sensorVariance floor)
    (heightBiasVariance p (max measurementVariance floor))

theorem boundedHeightBiasVariance_bounds {p measurementVariance sensorVariance floor lower : ℝ}
    (hf : lower ≤ floor) :
    lower ≤ boundedHeightBiasVariance p measurementVariance sensorVariance floor lower ∧
      boundedHeightBiasVariance p measurementVariance sensorVariance floor lower ≤ max sensorVariance floor :=
  heightVarianceClamp_bounds (hf.trans (le_max_right _ _)) _

/-- A lower floor can increase a covariance below that floor. For a prior
already above it, an admitted update cannot increase prior variance, even when
its new sensor-dependent upper cap differs from the previous cap. -/
theorem boundedHeightBiasVariance_le_prior {p measurementVariance sensorVariance floor lower : ℝ}
    (hp : 0 ≤ p) (hl : lower ≤ p) (hf : 0 < floor) :
    boundedHeightBiasVariance p measurementVariance sensorVariance floor lower ≤ p := by
  have hr : 0 < max measurementVariance floor := hf.trans_le (le_max_right _ _)
  exact le_trans (min_le_left _ _) (max_le (heightBiasVariance_bounds hp hr).2 hl)

/-- Applied to the innovation AFTER acceleration-fault limiting. The gate,
eligibility and its pre-deadzone diagnostics are separate source obligations. -/
def heightDeadzone (innovation width : ℝ) : ℝ :=
  if 0 < innovation then max (innovation - width) 0 else innovation

theorem heightDeadzone_nonpositive {innovation width : ℝ} (h : innovation ≤ 0) :
    heightDeadzone innovation width = innovation := by
  simp [heightDeadzone, not_lt.mpr h]

theorem heightDeadzone_positive {innovation width : ℝ} (hi : 0 < innovation) (hw : 0 ≤ width) :
    0 ≤ heightDeadzone innovation width ∧ heightDeadzone innovation width ≤ innovation := by
  rw [heightDeadzone, if_pos hi]
  exact ⟨le_max_right _ _, max_le (by linarith) hi.le⟩

theorem heightDeadzone_identity (innovation : ℝ) : heightDeadzone innovation 0 = innovation := by
  unfold heightDeadzone
  split_ifs with h
  · simp [max_eq_left h.le]
  · rfl

theorem heightDeadzone_within {innovation width : ℝ} (hi : 0 ≤ innovation) (hw : innovation ≤ width) :
    heightDeadzone innovation width = 0 := by
  unfold heightDeadzone
  split_ifs with h
  · exact max_eq_right (sub_nonpos.mpr hw)
  · exact le_antisymm (le_of_not_gt h) hi

theorem heightDeadzone_remainder {innovation width : ℝ} (hi : 0 < innovation) (hw : width < innovation) :
    heightDeadzone innovation width = innovation - width := by
  simp [heightDeadzone, hi, max_eq_left (sub_nonneg.mpr hw.le)]

end
end FormalESKF.ESKF
