/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.Geodesy
import Mathlib.Analysis.SpecialFunctions.Trigonometric.ArctanDeriv
import Mathlib.Analysis.SpecialFunctions.Sqrt
import Mathlib.Analysis.Calculus.MeanValue
import Mathlib.Analysis.Real.Pi.Bounds
import Mathlib.Topology.MetricSpace.Contracting

/-! Uniform exact-real contraction of the production nonpolar ECEF inverse.
The shell bounds are deliberately outward-rounded integers. Floating-point
steps need a separately qualified perturbation bound; no libm accuracy is assumed. -/
namespace FormalESKF.Geodesy
noncomputable section

/-- Vertical normal correction in the actual iteration. -/
def inverseCorrection (latitude : ℝ) : ℝ :=
  eccentricitySquared * primeVertical latitude * Real.sin latitude

def inverseCorrectionDerivative (latitude : ℝ) : ℝ :=
  eccentricitySquared * semiMajor * Real.cos latitude /
    (Real.sqrt (normalDenominator latitude)) ^ 3

theorem normalDenominator_lower (latitude : ℝ) :
    (9933 / 10000 : ℝ) ≤ normalDenominator latitude := by
  have he : eccentricitySquared ≤ (67 / 10000 : ℝ) := by
    norm_num [eccentricitySquared, flattening]
  have hs : Real.sin latitude ^ 2 ≤ 1 := by
    nlinarith [Real.sin_sq_add_cos_sq latitude, sq_nonneg (Real.cos latitude)]
  have := mul_le_mul_of_nonneg_left hs ellipsoid_constants.2.2.2.1.le
  unfold normalDenominator
  linarith

theorem normal_sqrt_lower (latitude : ℝ) :
    (996 / 1000 : ℝ) ≤ Real.sqrt (normalDenominator latitude) := by
  have hp := Real.sqrt_nonneg (normalDenominator latitude)
  have hsq := Real.sq_sqrt (normalDenominator_pos latitude).le
  nlinarith [normalDenominator_lower latitude]

theorem inverseCorrection_hasDerivAt (latitude : ℝ) :
    HasDerivAt inverseCorrection (inverseCorrectionDerivative latitude) latitude := by
  have hd := ((hasDerivAt_const latitude (1 : ℝ)).sub
    (((Real.hasDerivAt_sin latitude).pow 2).const_mul eccentricitySquared))
  have hs := hd.sqrt (ne_of_gt (normalDenominator_pos latitude))
  have hn : Real.sqrt (normalDenominator latitude) ≠ 0 :=
    ne_of_gt (Real.sqrt_pos.mpr (normalDenominator_pos latitude))
  have h := (((hasDerivAt_const latitude semiMajor).div hs hn).const_mul
    eccentricitySquared).mul (Real.hasDerivAt_sin latitude)
  refine h.congr_deriv ?_
  dsimp [inverseCorrectionDerivative]
  simp only [pow_one]
  change eccentricitySquared *
      ((0 * Real.sqrt (normalDenominator latitude) - semiMajor *
          ((0 - eccentricitySquared * (2 * Real.sin latitude * Real.cos latitude)) /
            (2 * Real.sqrt (normalDenominator latitude)))) /
        Real.sqrt (normalDenominator latitude) ^ 2) * Real.sin latitude +
      eccentricitySquared * (semiMajor / Real.sqrt (normalDenominator latitude)) *
        Real.cos latitude = _
  field_simp [hn]
  have hsq := Real.sq_sqrt (normalDenominator_pos latitude).le
  dsimp [normalDenominator] at hsq ⊢
  linear_combination (2 * eccentricitySquared * semiMajor * Real.cos latitude) * hsq

theorem inverseCorrection_bounds (latitude : ℝ) :
    |inverseCorrection latitude| ≤ 44000 ∧ |inverseCorrectionDerivative latitude| ≤ 44000 := by
  have hs := normal_sqrt_lower latitude
  have hr := Real.sqrt_pos.mpr (normalDenominator_pos latitude)
  have he : 0 ≤ eccentricitySquared * semiMajor ∧
      eccentricitySquared * semiMajor ≤ 43000 := by
    norm_num [eccentricitySquared, flattening, semiMajor]
  have hroot3 : (98 / 100 : ℝ) ≤ (Real.sqrt (normalDenominator latitude)) ^ 3 := by
    nlinarith [mul_nonneg (sub_nonneg.mpr hs)
      (show 0 ≤ (Real.sqrt (normalDenominator latitude)) ^ 2 +
        (996 / 1000 : ℝ) * Real.sqrt (normalDenominator latitude) + (996 / 1000 : ℝ)^2 by positivity)]
  constructor
  · have hform : inverseCorrection latitude = eccentricitySquared * semiMajor *
        Real.sin latitude / Real.sqrt (normalDenominator latitude) := by
      unfold inverseCorrection primeVertical
      ring
    rw [hform, abs_div, abs_of_pos hr, abs_mul, abs_of_nonneg he.1]
    apply (div_le_iff₀ hr).mpr
    nlinarith [mul_le_mul_of_nonneg_left (Real.abs_sin_le_one latitude) he.1]
  · rw [inverseCorrectionDerivative, abs_div, abs_of_pos (pow_pos hr 3)]
    apply (div_le_iff₀ (pow_pos hr 3)).mpr
    rw [abs_mul, abs_of_nonneg he.1]
    nlinarith [mul_le_mul_of_nonneg_left (Real.abs_cos_le_one latitude) he.1]

/-- The radial shell excludes the geocentre; horizontal > 0 selects atan2's
nonpolar branch. It includes every admitted near-surface WGS84 input. -/
def InInverseShell (horizontal vertical : ℝ) : Prop :=
  0 < horizontal ∧ horizontal ≤ 6500000 ∧ |vertical| ≤ 6500000 ∧
    (6300000 : ℝ)^2 ≤ horizontal^2 + vertical^2

def inverseStepDerivative (horizontal vertical latitude : ℝ) : ℝ :=
  horizontal * inverseCorrectionDerivative latitude /
    (horizontal^2 + (vertical + inverseCorrection latitude)^2)

theorem inverseLatitudeStep_hasDerivAt (horizontal vertical latitude : ℝ)
    (hp : 0 < horizontal) :
    HasDerivAt (inverseLatitudeStep horizontal vertical)
      (inverseStepDerivative horizontal vertical latitude) latitude := by
  have h := (((inverseCorrection_hasDerivAt latitude).const_add vertical).div_const horizontal).arctan
  refine h.congr_deriv ?_
  have hd : horizontal^2 + (vertical + inverseCorrection latitude)^2 ≠ 0 := by positivity
  have ha : 1 + ((vertical + inverseCorrection latitude) / horizontal)^2 ≠ 0 := by positivity
  dsimp [inverseStepDerivative]
  field_simp

theorem inverseStepDerivative_bound {horizontal vertical : ℝ}
    (h : InInverseShell horizontal vertical) (latitude : ℝ) :
    |inverseStepDerivative horizontal vertical latitude| ≤ (1 / 125 : ℝ) := by
  obtain ⟨hp, hpmax, hz, hr⟩ := h
  obtain ⟨hc, hd⟩ := inverseCorrection_bounds latitude
  have hzc : |vertical * inverseCorrection latitude| ≤ 6500000 * 44000 := by
    rw [abs_mul]
    exact mul_le_mul hz hc (abs_nonneg _) (by norm_num)
  have hden : (39118000000000 : ℝ) ≤
      horizontal^2 + (vertical + inverseCorrection latitude)^2 := by
    nlinarith [(abs_le.mp hzc).1, sq_nonneg (inverseCorrection latitude)]
  have hpos : 0 < horizontal^2 + (vertical + inverseCorrection latitude)^2 := by linarith
  have hnum : horizontal * |inverseCorrectionDerivative latitude| ≤ 6500000 * 44000 :=
    mul_le_mul hpmax hd (abs_nonneg _) (by norm_num)
  rw [inverseStepDerivative, abs_div, abs_of_pos hpos, abs_mul, abs_of_pos hp]
  apply (div_le_iff₀ hpos).mpr
  linarith

theorem inverseLatitudeStep_contraction {horizontal vertical : ℝ}
    (h : InInverseShell horizontal vertical) (x y : ℝ) :
    |inverseLatitudeStep horizontal vertical x - inverseLatitudeStep horizontal vertical y| ≤
      (1 / 125 : ℝ) * |x - y| := by
  have hd := fun a => inverseLatitudeStep_hasDerivAt horizontal vertical a h.1
  have bound : ∀ a ∈ (Set.univ : Set ℝ),
      ‖deriv (inverseLatitudeStep horizontal vertical) a‖ ≤ (1 / 125 : ℝ) := by
    intro a _
    rw [(hd a).deriv, Real.norm_eq_abs]
    exact inverseStepDerivative_bound h a
  simpa only [Real.norm_eq_abs] using Convex.norm_image_sub_le_of_norm_deriv_le
    (fun a (_ : a ∈ (Set.univ : Set ℝ)) => (hd a).differentiableAt)
    bound convex_univ (Set.mem_univ y) (Set.mem_univ x)

/-- Exactly the production initial latitude and fixed-count iteration. -/
def inverseLatitude (horizontal vertical : ℝ) : ℕ → ℝ
  | 0 => Real.arctan (vertical / horizontal)
  | n + 1 => inverseLatitudeStep horizontal vertical (inverseLatitude horizontal vertical n)

theorem inverseLatitude_error {horizontal vertical target : ℝ}
    (h : InInverseShell horizontal vertical)
    (hf : inverseLatitudeStep horizontal vertical target = target) (n : ℕ) :
    |inverseLatitude horizontal vertical n - target| ≤
      (1 / 125 : ℝ)^n * |inverseLatitude horizontal vertical 0 - target| := by
  induction n with
  | zero => simp
  | succ n ih =>
    change |inverseLatitudeStep horizontal vertical (inverseLatitude horizontal vertical n) - target| ≤ _
    have hb := inverseLatitudeStep_contraction h (inverseLatitude horizontal vertical n) target
    rw [hf] at hb
    calc
      _ ≤ (1 / 125 : ℝ) * |inverseLatitude horizontal vertical n - target| := hb
      _ ≤ (1 / 125 : ℝ) * ((1 / 125 : ℝ)^n *
          |inverseLatitude horizontal vertical 0 - target|) := mul_le_mul_of_nonneg_left ih (by norm_num)
      _ = _ := by rw [pow_succ]; ring

/-- The exact eight-step angular truncation error is below 7e-17 radians.
This is not the error of an IEEE implementation. -/
theorem inverseLatitude_eight {horizontal vertical target : ℝ}
    (h : InInverseShell horizontal vertical)
    (hf : inverseLatitudeStep horizontal vertical target = target)
    (hl : -(Real.pi / 2) < target) (hu : target < Real.pi / 2) :
    |inverseLatitude horizontal vertical 8 - target| ≤ (7 / 100000000000000000 : ℝ) := by
  have h0 : |inverseLatitude horizontal vertical 0 - target| ≤ 4 := by
    rw [abs_le]
    dsimp [inverseLatitude]
    constructor <;> linarith [Real.arctan_lt_pi_div_two (vertical / horizontal),
      Real.neg_pi_div_two_lt_arctan (vertical / horizontal), Real.pi_lt_four]
  have hn := inverseLatitude_error h hf 8
  norm_num at hn
  linarith

/-- Uniform per-step numerical error does not grow with the number of inverse
iterations. The bound is conditional on the complete rounded step, including
primitive functions, input coordinates and denominator evaluation. -/
theorem inverseLatitude_perturbed {horizontal vertical target eta : ℝ}
    (h : InInverseShell horizontal vertical)
    (hf : inverseLatitudeStep horizontal vertical target = target)
    (he : 0 ≤ eta) (actual : ℕ → ℝ) (n : ℕ)
    (hstep : ∀ i, i < n → |actual (i + 1) - inverseLatitudeStep horizontal vertical (actual i)| ≤ eta) :
    |actual n - target| ≤
      (1 / 125 : ℝ)^n * |actual 0 - target| + (125 / 124 : ℝ) * eta := by
  induction n with
  | zero => simpa using (show |actual 0 - target| ≤
      |actual 0 - target| + (125 / 124 : ℝ) * eta by linarith)
  | succ n ih =>
    have hi := ih (fun i hi => hstep i (Nat.lt_succ_of_lt hi))
    have hc := inverseLatitudeStep_contraction h (actual n) target
    rw [hf] at hc
    have ht := abs_sub_le (actual (n + 1))
      (inverseLatitudeStep horizontal vertical (actual n)) target
    have hm := mul_le_mul_of_nonneg_left hi (show (0 : ℝ) ≤ 1 / 125 by norm_num)
    rw [pow_succ]
    nlinarith [hstep n (Nat.lt_succ_self n)]

/-- Outward radial constants cover the production shell, including its bounds. -/
theorem production_shell_subset {horizontal vertical : ℝ} (hp : 0 < horizontal)
    (hl : semiMinor - 12000 ≤ Real.sqrt (horizontal^2 + vertical^2))
    (hu : Real.sqrt (horizontal^2 + vertical^2) ≤ semiMajor + 100000) :
    InInverseShell horizontal vertical := by
  have hr0 := Real.sqrt_nonneg (horizontal^2 + vertical^2)
  have hs := Real.sq_sqrt (show 0 ≤ horizontal^2 + vertical^2 by positivity)
  have hb : (6300000 : ℝ) ≤ semiMinor - 12000 := by
    norm_num [semiMinor, semiMajor, flattening]
  have ha : semiMajor + 100000 ≤ (6500000 : ℝ) := by norm_num [semiMajor]
  refine ⟨hp, ?_, ?_, ?_⟩
  · nlinarith [sq_nonneg vertical]
  · rw [abs_le]
    constructor <;> nlinarith [sq_nonneg horizontal]
  · nlinarith

/-- Every point in the nonpolar shell has one fixed latitude, not merely an
assumed solution. The atan2 range supplies its principal branch. -/
theorem inverseLatitude_unique_fixedPoint {horizontal vertical : ℝ}
    (h : InInverseShell horizontal vertical) :
    ∃! latitude, inverseLatitudeStep horizontal vertical latitude = latitude := by
  have hc : ContractingWith (1 / 125 : NNReal) (inverseLatitudeStep horizontal vertical) := by
    refine ⟨by norm_num, LipschitzWith.of_dist_le_mul ?_⟩
    intro x y
    simpa only [Real.dist_eq, NNReal.coe_div, NNReal.coe_one, NNReal.coe_ofNat]
      using inverseLatitudeStep_contraction h x y
  exact ⟨hc.fixedPoint _, hc.fixedPoint_isFixedPt, fun _ hx => hc.fixedPoint_unique hx⟩

theorem inverseLatitude_fixedPoint_range {horizontal vertical latitude : ℝ}
    (h : inverseLatitudeStep horizontal vertical latitude = latitude) :
    -(Real.pi / 2) < latitude ∧ latitude < Real.pi / 2 := by
  rw [← h]
  exact ⟨Real.neg_pi_div_two_lt_arctan _, Real.arctan_lt_pi_div_two _⟩

/-- Whole-shell conclusion: eight exact updates are within the stated angular
budget of the unique solution, without an externally supplied fixed-point premise. -/
theorem inverseLatitude_shell_eight {horizontal vertical : ℝ}
    (h : InInverseShell horizontal vertical) :
    ∃ latitude, inverseLatitudeStep horizontal vertical latitude = latitude ∧
      |inverseLatitude horizontal vertical 8 - latitude| ≤ (7 / 100000000000000000 : ℝ) := by
  obtain ⟨latitude, hf, _⟩ := inverseLatitude_unique_fixedPoint h
  obtain ⟨hl, hu⟩ := inverseLatitude_fixedPoint_range hf
  exact ⟨latitude, hf, inverseLatitude_eight h hf hl hu⟩

/-- Normal-projection height used by the production inverse. -/
def inverseHeight (horizontal vertical latitude : ℝ) : ℝ :=
  horizontal * Real.cos latitude + vertical * Real.sin latitude -
    semiMajor * Real.sqrt (normalDenominator latitude)

def inverseHeightDerivative (horizontal vertical latitude : ℝ) : ℝ :=
  -horizontal * Real.sin latitude + vertical * Real.cos latitude +
    inverseCorrection latitude * Real.cos latitude

theorem inverseHeight_hasDerivAt (horizontal vertical latitude : ℝ) :
    HasDerivAt (inverseHeight horizontal vertical)
      (inverseHeightDerivative horizontal vertical latitude) latitude := by
  have hd := ((hasDerivAt_const latitude (1 : ℝ)).sub
    (((Real.hasDerivAt_sin latitude).pow 2).const_mul eccentricitySquared))
  have hs := hd.sqrt (ne_of_gt (normalDenominator_pos latitude))
  have h := (((Real.hasDerivAt_cos latitude).const_mul horizontal).add
    ((Real.hasDerivAt_sin latitude).const_mul vertical)).sub (hs.const_mul semiMajor)
  refine h.congr_deriv ?_
  dsimp [inverseHeightDerivative, inverseCorrection, primeVertical, normalDenominator]
  simp only [pow_one]
  ring

theorem inverseHeight_error {horizontal vertical : ℝ} (h : InInverseShell horizontal vertical)
    (x y : ℝ) : |inverseHeight horizontal vertical x - inverseHeight horizontal vertical y| ≤
      13044000 * |x - y| := by
  have hd := fun a => inverseHeight_hasDerivAt horizontal vertical a
  have bound : ∀ a ∈ (Set.univ : Set ℝ), ‖deriv (inverseHeight horizontal vertical) a‖ ≤ 13044000 := by
    intro a _
    rw [(hd a).deriv, Real.norm_eq_abs, inverseHeightDerivative]
    have h1 : |-horizontal * Real.sin a| ≤ 6500000 := by
      rw [abs_mul, abs_neg, abs_of_pos h.1]
      nlinarith [mul_le_mul_of_nonneg_left (Real.abs_sin_le_one a) h.1.le, h.2.1]
    have h2 : |vertical * Real.cos a| ≤ 6500000 := by
      rw [abs_mul]
      nlinarith [mul_le_mul_of_nonneg_left (Real.abs_cos_le_one a) (abs_nonneg vertical), h.2.2.1]
    have h3 : |inverseCorrection a * Real.cos a| ≤ 44000 := by
      rw [abs_mul]
      nlinarith [mul_le_mul_of_nonneg_left (Real.abs_cos_le_one a) (abs_nonneg (inverseCorrection a)),
        (inverseCorrection_bounds a).1]
    exact (abs_add_le _ _).trans (by
      have ht := abs_add_le (-horizontal * Real.sin a) (vertical * Real.cos a)
      linarith)
  simpa only [Real.norm_eq_abs] using Convex.norm_image_sub_le_of_norm_deriv_le
    (fun a (_ : a ∈ (Set.univ : Set ℝ)) => (hd a).differentiableAt)
    bound convex_univ (Set.mem_univ y) (Set.mem_univ x)

/-- A fixed latitude reconstructs both cylindrical coordinates with the actual
normal-projection height. Thus Banach's fixed point is a geodetic inverse, not
an unrelated convergent angle. Longitude/quadrant and polar branches are separate. -/
theorem inverseHeight_fixedPoint_coordinates {horizontal vertical latitude : ℝ}
    (hp : 0 < horizontal)
    (hf : inverseLatitudeStep horizontal vertical latitude = latitude) :
    (primeVertical latitude + inverseHeight horizontal vertical latitude) * Real.cos latitude = horizontal ∧
    (primeVertical latitude * (1 - eccentricitySquared) +
      inverseHeight horizontal vertical latitude) * Real.sin latitude = vertical := by
  obtain ⟨hl, hu⟩ := inverseLatitude_fixedPoint_range hf
  have hc := Real.cos_pos_of_mem_Ioo ⟨hl, hu⟩
  have ht := congrArg Real.tan hf
  rw [inverseLatitudeStep, Real.tan_arctan, Real.tan_eq_sin_div_cos] at ht
  have hangle : (vertical + eccentricitySquared * primeVertical latitude * Real.sin latitude) *
      Real.cos latitude = horizontal * Real.sin latitude := by
    simpa [mul_comm] using (div_eq_div_iff (ne_of_gt hp) (ne_of_gt hc)).mp ht
  have hs := Real.sin_sq_add_cos_sq latitude
  unfold inverseHeight
  rw [← primeVertical_normal]
  unfold normalDenominator
  constructor
  · linear_combination Real.sin latitude * hangle + horizontal * hs
  · linear_combination -Real.cos latitude * hangle +
      (vertical + eccentricitySquared * primeVertical latitude * Real.sin latitude) * hs

/-- Exact truncation alone contributes less than one nanometre of height
error over the whole nonpolar radial shell. Floating-point errors are separate. -/
theorem inverseHeight_eight {horizontal vertical latitude : ℝ}
    (h : InInverseShell horizontal vertical)
    (hf : inverseLatitudeStep horizontal vertical latitude = latitude) :
    |inverseHeight horizontal vertical (inverseLatitude horizontal vertical 8) -
      inverseHeight horizontal vertical latitude| ≤ (1 / 1000000000 : ℝ) := by
  obtain ⟨hl, hu⟩ := inverseLatitude_fixedPoint_range hf
  have ha := inverseLatitude_eight h hf hl hu
  have hb := inverseHeight_error h (inverseLatitude horizontal vertical 8) latitude
  linarith

/-- With the longitude factors supplied by atan2, the fixed point and normal
height reconstruct all three ECEF coordinates. The polar branch is specified by
north_pole/south_pole and does not require recovering a longitude. -/
theorem inverse_fixedPoint_ecef {x y z horizontal latitude longitude : ℝ}
    (hp : 0 < horizontal) (hf : inverseLatitudeStep horizontal z latitude = latitude)
    (hx : horizontal * Real.cos longitude = x) (hy : horizontal * Real.sin longitude = y) :
    geodeticToEcef latitude longitude (inverseHeight horizontal z latitude) = ![x, y, z] := by
  obtain ⟨hr, hz⟩ := inverseHeight_fixedPoint_coordinates hp hf
  ext i
  fin_cases i
  · change (primeVertical latitude + inverseHeight horizontal z latitude) *
      Real.cos latitude * Real.cos longitude = x
    rw [hr, hx]
  · change (primeVertical latitude + inverseHeight horizontal z latitude) *
      Real.cos latitude * Real.sin longitude = y
    rw [hr, hy]
  · exact hz

/-- A concrete conditional height budget. Each full rounded iteration must be
within 5e-15 rad of the exact map at its actual input, and the final projection
within 5e-8 m. These are obligations for the selected implementation/library,
not properties inferred from isfinite or sample-based comparisons. -/
theorem inverseHeight_numerical_budget {horizontal vertical target reported : ℝ}
    (h : InInverseShell horizontal vertical)
    (hf : inverseLatitudeStep horizontal vertical target = target)
    (actual : ℕ → ℝ) (h0 : |actual 0 - target| ≤ 4)
    (hstep : ∀ n, n < 8 → |actual (n + 1) - inverseLatitudeStep horizontal vertical (actual n)| ≤
      (5 / 1000000000000000 : ℝ))
    (hheight : |reported - inverseHeight horizontal vertical (actual 8)| ≤
      (5 / 100000000 : ℝ)) :
    |reported - inverseHeight horizontal vertical target| ≤ (1 / 1000000 : ℝ) := by
  have ha := inverseLatitude_perturbed h hf (show (0 : ℝ) ≤ 5 / 1000000000000000 by norm_num)
    actual 8 hstep
  have hb := inverseHeight_error h (actual 8) target
  have ht := abs_sub_le reported (inverseHeight horizontal vertical (actual 8))
    (inverseHeight horizontal vertical target)
  norm_num at ha
  nlinarith

/-- Normal-radius sensitivity; it includes the latitude dependence that must
not be discarded when reconstructing an approximate inverse result. -/
theorem primeVertical_hasDerivAt (latitude : ℝ) :
    HasDerivAt primeVertical (inverseCorrectionDerivative latitude * Real.sin latitude) latitude := by
  have hd := ((hasDerivAt_const latitude (1 : ℝ)).sub
    (((Real.hasDerivAt_sin latitude).pow 2).const_mul eccentricitySquared))
  have hs := hd.sqrt (ne_of_gt (normalDenominator_pos latitude))
  have hn : Real.sqrt (normalDenominator latitude) ≠ 0 :=
    ne_of_gt (Real.sqrt_pos.mpr (normalDenominator_pos latitude))
  have h := (hasDerivAt_const latitude semiMajor).div hs hn
  refine h.congr_deriv ?_
  dsimp [inverseCorrectionDerivative]
  simp only [pow_one]
  change (0 * Real.sqrt (normalDenominator latitude) - semiMajor *
    ((0-eccentricitySquared*(2*Real.sin latitude*Real.cos latitude))/(2*Real.sqrt (normalDenominator latitude)))) /
    Real.sqrt (normalDenominator latitude)^2 = _
  field_simp
  ring

theorem primeVertical_error (x y : ℝ) : |primeVertical x-primeVertical y| ≤ 44000*|x-y| := by
  have hd := fun a => primeVertical_hasDerivAt a
  have bound : ∀ a ∈ (Set.univ : Set ℝ), ‖deriv primeVertical a‖ ≤ 44000 := by
    intro a _
    rw [(hd a).deriv, Real.norm_eq_abs, abs_mul]
    have hb := (inverseCorrection_bounds a).2
    have hs := mul_le_mul_of_nonneg_left (Real.abs_sin_le_one a) (abs_nonneg (inverseCorrectionDerivative a))
    linarith
  simpa only [Real.norm_eq_abs] using Convex.norm_image_sub_le_of_norm_deriv_le
    (fun a (_ : a ∈ (Set.univ : Set ℝ)) => (hd a).differentiableAt)
    bound convex_univ (Set.mem_univ y) (Set.mem_univ x)


end
end FormalESKF.Geodesy
