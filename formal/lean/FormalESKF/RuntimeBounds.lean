/- SPDX-License-Identifier: BSD-3-Clause -/
import Mathlib.Data.Real.Basic
import Mathlib.Tactic.Linarith
import Mathlib.Tactic.NormNum

/-! Exact bounds for accepted runtime inputs. Error bounds on scalars are
premises here. Floating-point conversion and sensor calibration are separate. -/
namespace FormalESKF.Runtime
noncomputable section

def clipDrift (limit value : ℝ) := min (10 * limit) (max (- (10 * limit)) value)

theorem clipDrift_bounds (value : ℝ) {limit : ℝ} (h : 0 ≤ limit) :
    |clipDrift limit value| ≤ 10 * limit := by
  have h' : 0 ≤ 10 * limit := by linarith
  exact abs_le.mpr ⟨le_min (neg_le_self h') (le_max_left _ _), min_le_left _ _⟩

/-- Stationary velocity clips the input, position drift clips the result.
Both have the same bound from an admitted initial velocity. -/
theorem stationary_filters_bounds (delta velocity previousRate : ℝ)
    {dt limit previousVelocity : ℝ} (hdt : 0 < dt) (hmax : dt ≤ 10)
    (hl : 0 ≤ limit) (hv : |previousVelocity| ≤ 10 * limit) :
    let α := dt / 10
    |clipDrift limit (delta / dt * α + previousRate * (1 - α))| ≤ 10 * limit ∧
      |clipDrift limit velocity * α + previousVelocity * (1 - α)| ≤ 10 * limit := by
  refine ⟨clipDrift_bounds _ hl, ?_⟩
  have ha : 0 ≤ dt / 10 := by linarith
  have hb : 0 ≤ 1 - dt / 10 := by linarith
  have hc := abs_le.mp (clipDrift_bounds velocity hl)
  have hp := abs_le.mp hv
  apply abs_le.mpr
  constructor
  · linarith [mul_le_mul_of_nonneg_right hc.1 ha, mul_le_mul_of_nonneg_right hp.1 hb]
  · linarith [mul_le_mul_of_nonneg_right hc.2 ha, mul_le_mul_of_nonneg_right hp.2 hb]

/-- Two accepted local conversions perturb a difference by at most the sum
of their budgets. Cancellation of nearly equal inputs does not justify a
relative-error criterion. -/
theorem converted_difference_bound {x y x' y' ex ey : ℝ}
    (hx : |x' - x| ≤ ex) (hy : |y' - y| ≤ ey) :
    |(x' - y') - (x - y)| ≤ ex + ey := by
  rcases abs_le.mp hx with ⟨hx₁, hx₂⟩
  rcases abs_le.mp hy with ⟨hy₁, hy₂⟩
  exact abs_le.mpr ⟨by linarith, by linarith⟩

end
end FormalESKF.Runtime
