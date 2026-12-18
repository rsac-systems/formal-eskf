/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.Geodesy
import Mathlib.Analysis.Real.Pi.Bounds
import Mathlib.Analysis.SpecialFunctions.Trigonometric.Bounds

/-! Exact errors of the recorded binary64 geographic constants. The values are
dyadic embeddings, not rounded decimal approximations. Native source/compiler
evidence must bind the deployed constants to these values. No compiler,
transcendental-function or runtime arithmetic correctness is axiomatized. -/
namespace FormalESKF.Geodesy.Binary64
noncomputable section

def encodedFlattening : ℝ := 966381879065637 / 288230376151711744
def encodedEccentricitySquared : ℝ := 482380915665231 / 72057594037927936
def encodedOneMinusE2 : ℝ := 4473450820141419 / 4503599627370496
def encodedSemiMinor : ℝ := 426594426538365 / 67108864
def encodedPi : ℝ := 884279719003555 / 281474976710656
def encodedDegreesToRadians : ℝ := 5030569068109113 / 288230376151711744
def encodedRadiansToDegrees : ℝ := 1007958012753983 / 17592186044416

theorem flattening_error : |encodedFlattening - flattening| ≤ (1 / 10^18 : ℝ) := by
  norm_num [encodedFlattening, flattening]

theorem eccentricity_error :
    |encodedEccentricitySquared - eccentricitySquared| ≤ (1 / 10^18 : ℝ) := by
  norm_num [encodedEccentricitySquared, eccentricitySquared, flattening]

theorem one_minus_eccentricity_error :
    |encodedOneMinusE2 - (1 - eccentricitySquared)| ≤ (1 / 10^16 : ℝ) := by
  norm_num [encodedOneMinusE2, eccentricitySquared, flattening]

theorem semi_minor_error : |encodedSemiMinor - semiMinor| ≤ (3 / 10^9 : ℝ) := by
  norm_num [encodedSemiMinor, semiMinor, semiMajor, flattening]

theorem pi_error : |encodedPi - Real.pi| ≤ (2 / 10^16 : ℝ) := by
  have hl := Real.pi_gt_d20
  have hu := Real.pi_lt_d20
  rw [abs_le]
  norm_num [encodedPi] at *
  constructor <;> linarith

theorem degrees_to_radians_error :
    |encodedDegreesToRadians - Real.pi / 180| ≤ (1 / 10^18 : ℝ) := by
  have hl := Real.pi_gt_d20
  have hu := Real.pi_lt_d20
  rw [abs_le]
  norm_num [encodedDegreesToRadians] at *
  constructor <;> linarith

theorem radians_to_degrees_error :
    |encodedRadiansToDegrees - 180 / Real.pi| ≤ (3 / 10^15 : ℝ) := by
  have hl := Real.pi_gt_d20
  have hu := Real.pi_lt_d20
  have hp := Real.pi_pos
  rw [abs_le]
  constructor
  · have h : 180 ≤ (encodedRadiansToDegrees + 3 / 10^15) * Real.pi := by
      norm_num [encodedRadiansToDegrees] at *
      linarith
    have := (div_le_iff₀ hp).mpr h
    linarith
  · have h : (encodedRadiansToDegrees - 3 / 10^15) * Real.pi ≤ 180 := by
      norm_num [encodedRadiansToDegrees] at *
      linarith
    have := (le_div_iff₀ hp).mpr h
    linarith

/-- The input angle is the exact embedding of the supplied degree value.
This bounds the conversion coefficient only; multiplication rounding and
the sin/cos implementation remain independent producer obligations. -/
theorem degree_conversion_coefficient_error {degrees : ℝ} (h : |degrees| ≤ 180) :
    |degrees * encodedDegreesToRadians - degrees * (Real.pi / 180)| ≤
      (18 / 10^17 : ℝ) := by
  rw [← mul_sub, abs_mul]
  have he := degrees_to_radians_error
  have hb := mul_le_mul h he (abs_nonneg _) (by norm_num : (0 : ℝ) ≤ 180)
  norm_num at hb ⊢
  exact hb

/-- Non-cardinal degree path. Include the rounded product and errors of
both library results at the computed angle, rather than treating the argument
as an exact radian conversion. -/
theorem degree_sin_cos_budget {degrees arg sine cosine : ℝ} (h : |degrees| ≤ 180)
    (hmul : |arg - degrees * encodedDegreesToRadians| ≤ 3 / 10^16)
    (hsin : |sine - Real.sin arg| ≤ 5 / 10^16)
    (hcos : |cosine - Real.cos arg| ≤ 5 / 10^16) :
    |sine - Real.sin (degrees * (Real.pi / 180))| ≤ 1 / 10^15 ∧
    |cosine - Real.cos (degrees * (Real.pi / 180))| ≤ 1 / 10^15 := by
  have hangle := (abs_sub_le arg (degrees * encodedDegreesToRadians)
    (degrees * (Real.pi / 180))).trans
    (add_le_add hmul (degree_conversion_coefficient_error h))
  constructor
  · exact (abs_sub_le _ (Real.sin arg) _).trans
      ((add_le_add hsin ((Real.abs_sin_sub_sin_le _ _).trans hangle)).trans (by norm_num))
  · exact (abs_sub_le _ (Real.cos arg) _).trans
      ((add_le_add hcos ((Real.abs_cos_sub_cos_le _ _).trans hangle)).trans (by norm_num))

#print axioms degree_sin_cos_budget
#print axioms flattening_error
#print axioms eccentricity_error
#print axioms one_minus_eccentricity_error
#print axioms semi_minor_error
#print axioms pi_error
#print axioms degrees_to_radians_error
#print axioms radians_to_degrees_error
#print axioms degree_conversion_coefficient_error
end
end FormalESKF.Geodesy.Binary64
