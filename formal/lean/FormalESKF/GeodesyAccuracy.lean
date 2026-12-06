/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.GeodesyInverse
import FormalESKF.RotationVector
import FormalESKF.codegen.ErrorBounds
import Mathlib.Analysis.SpecialFunctions.Trigonometric.Bounds
import Mathlib.Analysis.SpecialFunctions.Complex.Arg

/-! Conditional binary64 allocations for the geodesy pipeline. All actual values
are real embeddings of finite results. Premises explicitly allocate backend,
constant/angle representation and arithmetic error; none is an accuracy axiom.
T-48 must qualify those premises for a deployed toolchain. -/
namespace FormalESKF.Geodesy
noncomputable section
open Matrix SO3

/-- Euclidean distance, not the default sup norm on a finite function type. -/
def cartesianError (actual exact : Vector3 ℝ) : ℝ := vectorNorm (actual - exact)

theorem cartesianError_of_components {actual exact : Vector3 ℝ} {d : ℝ}
    (hd : 0 ≤ d) (h : ∀ i, |actual i - exact i| ≤ d) : cartesianError actual exact ≤ 2 * d := by
  have hs : ∀ i, (actual i - exact i)^2 ≤ d^2 := by
    intro i
    simpa only [sq_abs] using (sq_le_sq₀ (abs_nonneg (actual i - exact i)) hd).mpr (h i)
  have hn : 0 ≤ vectorNormSquared (actual - exact) := by
    dsimp [vectorNormSquared, dotProduct]
    exact Finset.sum_nonneg (fun i _ => mul_self_nonneg _)
  have hr := Real.sq_sqrt hn
  have hp := Real.sqrt_nonneg (vectorNormSquared (actual - exact))
  have hsum : vectorNormSquared (actual-exact) ≤ 3*d^2 := by
    calc
      _ = (actual 0-exact 0)^2 + ((actual 1-exact 1)^2 + (actual 2-exact 2)^2) := by
        simp [vectorNormSquared, dotProduct, Fin.sum_univ_succ, pow_two]
      _ ≤ d^2+(d^2+d^2) := add_le_add (hs 0) (add_le_add (hs 1) (hs 2))
      _ = _ := by ring
  dsimp only [cartesianError, vectorNorm]
  nlinarith

/-- Product perturbation using the actual second factor's bound. -/
private theorem product_error {a b x y ea eb boundA boundY : ℝ}
    (ha : |x-a| ≤ ea) (hb : |y-b| ≤ eb) (hA : |a| ≤ boundA) (hY : |y| ≤ boundY) :
    |x*y-a*b| ≤ ea * boundY + boundA * eb := by
  have hea := (abs_nonneg _).trans ha
  have hboundA := (abs_nonneg _).trans hA
  calc
    _ = |(x-a)*y+a*(y-b)| := by congr 1; ring
    _ ≤ |x-a| * |y|+|a| * |y-b| := by simpa only [abs_mul] using abs_add_le ((x-a)*y) (a*(y-b))
    _ ≤ ea * boundY + boundA * eb := add_le_add
      (mul_le_mul ha hY (abs_nonneg _) hea) (mul_le_mul hA hb (abs_nonneg _) hboundA)

theorem primeVertical_upper (latitude : ℝ) : primeVertical latitude ≤ 6404000 := by
  have hs := normal_sqrt_lower latitude
  rw [primeVertical, div_le_iff₀ (Real.sqrt_pos.mpr (normalDenominator_pos latitude))]
  norm_num [semiMajor] at *
  linarith

theorem forward_factors_bound (latitude : ℝ) {height : ℝ} (hh : |height| ≤ 100001) :
    |primeVertical latitude + height| ≤ 6600000 ∧
    |primeVertical latitude * (1 - eccentricitySquared) + height| ≤ 6600000 := by
  have hn := primeVertical_upper latitude
  have hn0 := primeVertical_pos latitude
  obtain ⟨he0, he1⟩ := ellipsoid_constants.2.2.2
  have hn1 : 0 ≤ primeVertical latitude * (1 - eccentricitySquared) := by positivity
  have hn2 : primeVertical latitude * (1 - eccentricitySquared) ≤ primeVertical latitude := by nlinarith
  constructor <;> rw [abs_le] <;> obtain ⟨hl, hu⟩ := abs_le.mp hh <;> constructor <;> linarith

/-- The implemented radicand uses two products and a subtraction. Their
rounding is allocated independently of the encoded eccentricity and sine. -/
theorem normal_radicand_budget (latitude encodedE2 sine radicand : ℝ)
    (he : |encodedE2-eccentricitySquared| ≤ (1 / 1000000000000000000 : ℝ))
    (hs : |sine-Real.sin latitude| ≤ (1 / 1000000000000000 : ℝ))
    (hr : |radicand-(1-encodedE2*sine*sine)| ≤ (2 / 10000000000000000 : ℝ)) :
    |radicand-normalDenominator latitude| ≤ (3 / 10000000000000000 : ℝ) := by
  have hsin := Real.abs_sin_le_one latitude
  have hsquare := Codegen.multiplication_input_error hs hs
  have hsq : |sine*sine-Real.sin latitude*Real.sin latitude| ≤
      (2001 / 1000000000000000000 : ℝ) := by nlinarith
  have he2 : |eccentricitySquared| ≤ (67 / 10000 : ℝ) := by
    norm_num [eccentricitySquared, flattening]
  have hss : |Real.sin latitude*Real.sin latitude| ≤ 1 := by
    rw [abs_mul]
    nlinarith [abs_nonneg (Real.sin latitude)]
  have hp := Codegen.multiplication_input_error he hsq
  have ht := abs_sub_le radicand (1-encodedE2*sine*sine) (normalDenominator latitude)
  have hdiff : |1-encodedE2*sine*sine-normalDenominator latitude| =
      |encodedE2*(sine*sine)-eccentricitySquared*(Real.sin latitude*Real.sin latitude)| := by
    unfold normalDenominator
    rw [← abs_neg]
    congr 1
    ring
  rw [hdiff] at ht
  nlinarith

/-- Propagate a bounded radicand error and the backend sqrt error separately.
The lower radicand bound is derived, not assumed from a finite return. -/
theorem normal_root_budget (latitude radicand root : ℝ)
    (hd : |radicand-normalDenominator latitude| ≤ (3 / 10000000000000000 : ℝ))
    (hr : |root-Real.sqrt radicand| ≤ (2 / 10000000000000000 : ℝ)) :
    |root-Real.sqrt (normalDenominator latitude)| ≤ (4 / 10000000000000000 : ℝ) := by
  have hl := normalDenominator_lower latitude
  obtain ⟨hdl, hdu⟩ := abs_le.mp hd
  have hp : 0 ≤ radicand := by linarith
  have ha : (995 / 1000 : ℝ) ≤ Real.sqrt radicand := by
    have hsq := Real.sq_sqrt hp
    have hn := Real.sqrt_nonneg radicand
    nlinarith
  have hb := normal_sqrt_lower latitude
  have hsum : 0 < Real.sqrt radicand+Real.sqrt (normalDenominator latitude) := by linarith
  have heq : |Real.sqrt radicand-Real.sqrt (normalDenominator latitude)| *
      (Real.sqrt radicand+Real.sqrt (normalDenominator latitude)) =
      |radicand-normalDenominator latitude| := by
    rw [← abs_of_pos hsum, ← abs_mul]
    congr 1
    nlinarith [Real.sq_sqrt hp, Real.sq_sqrt (normalDenominator_pos latitude).le]
  have hdiff : |Real.sqrt radicand-Real.sqrt (normalDenominator latitude)| ≤
      (2 / 10000000000000000 : ℝ) := by nlinarith [abs_nonneg (Real.sqrt radicand-Real.sqrt (normalDenominator latitude))]
  have ht := abs_sub_le root (Real.sqrt radicand) (Real.sqrt (normalDenominator latitude))
  linarith

/-- The division allocation and the proved root domain imply the normal-radius
allocation. The exact integer semi-major axis has no representation error. -/
theorem normal_radius_budget (latitude root normal : ℝ)
    (hr : |root-Real.sqrt (normalDenominator latitude)| ≤ (4 / 10000000000000000 : ℝ))
    (hn : |normal-semiMajor/root| ≤ (1 / 1000000000 : ℝ)) :
    |normal-primeVertical latitude| ≤ (4 / 1000000000 : ℝ) := by
  have hs := normal_sqrt_lower latitude
  have hp : (995 / 1000 : ℝ) ≤ root := by obtain ⟨hl, hu⟩ := abs_le.mp hr; linarith
  have hroot : 0 < root := by linarith
  have hden : 0 < Real.sqrt (normalDenominator latitude) := Real.sqrt_pos.mpr (normalDenominator_pos latitude)
  have heq : |semiMajor/root-primeVertical latitude| *
      (root*Real.sqrt (normalDenominator latitude)) =
      semiMajor * |root-Real.sqrt (normalDenominator latitude)| := by
    rw [← abs_of_pos (mul_pos hroot hden), ← abs_mul]
    have hv : (semiMajor/root-primeVertical latitude)*(root*Real.sqrt (normalDenominator latitude)) =
        -semiMajor*(root-Real.sqrt (normalDenominator latitude)) := by
      unfold primeVertical
      field_simp
      ring
    rw [hv, abs_mul, abs_neg, abs_of_pos ellipsoid_constants.1]
  have hmin : (99 / 100 : ℝ) ≤ root*Real.sqrt (normalDenominator latitude) := by nlinarith
  have hb : |semiMajor/root-primeVertical latitude| ≤ (3 / 1000000000 : ℝ) := by
    norm_num [semiMajor] at *
    nlinarith [abs_nonneg (6378137/root-primeVertical latitude)]
  have ht := abs_sub_le normal (semiMajor/root) (primeVertical latitude)
  linarith

/-- Addition and multiplication rounding remain separate from normal-radius
and encoded (1-e2) errors. These are the two actual forward factors. -/
theorem forward_factor_budgets (latitude height normal oneMinusE2 radial meridional : ℝ)
    (hn : |normal-primeVertical latitude| ≤ (4 / 1000000000 : ℝ))
    (he : |oneMinusE2-(1-eccentricitySquared)| ≤ (1 / 10000000000000000 : ℝ))
    (hr : |radial-(normal+height)| ≤ (1 / 1000000000 : ℝ))
    (hm : |meridional-(normal*oneMinusE2+height)| ≤ (2 / 1000000000 : ℝ)) :
    |radial-(primeVertical latitude+height)| ≤ (2 / 100000000 : ℝ) ∧
    |meridional-(primeVertical latitude*(1-eccentricitySquared)+height)| ≤ (2 / 100000000 : ℝ) := by
  have hp := primeVertical_upper latitude
  have hp0 := primeVertical_pos latitude
  obtain ⟨he0, he1⟩ := ellipsoid_constants.2.2.2
  have heabs : |1-eccentricitySquared| ≤ 1 := by rw [abs_of_nonneg (by linarith)]; linarith
  have hb := Codegen.multiplication_input_error hn he
  rw [abs_of_pos hp0] at hb
  constructor
  · have ht := abs_sub_le radial (normal+height) (primeVertical latitude+height)
    have hd : |normal+height-(primeVertical latitude+height)| = |normal-primeVertical latitude| := by congr 1; ring
    rw [hd] at ht
    linarith
  · have ht := abs_sub_le meridional (normal*oneMinusE2+height)
      (primeVertical latitude*(1-eccentricitySquared)+height)
    have hd : |normal*oneMinusE2+height-(primeVertical latitude*(1-eccentricitySquared)+height)| =
        |normal*oneMinusE2-primeVertical latitude*(1-eccentricitySquared)| := by congr 1; ring
    rw [hd] at ht
    nlinarith

/-- Final inverse-height evaluation from radius, sine/cosine, square-root and
arithmetic allocations. The iteration angle need not already be accurate. -/
theorem inverse_height_evaluation_budget {horizontal vertical : ℝ}
    (h : InInverseShell horizontal vertical) (latitude actualHorizontal sl cl root reported : ℝ)
    (hp : |actualHorizontal-horizontal| ≤ (2 / 1000000000 : ℝ))
    (hs : |sl-Real.sin latitude| ≤ (1 / 1000000000000000 : ℝ))
    (hc : |cl-Real.cos latitude| ≤ (1 / 1000000000000000 : ℝ))
    (hr : |root-Real.sqrt (normalDenominator latitude)| ≤ (4 / 10000000000000000 : ℝ))
    (hround : |reported-(actualHorizontal*cl+vertical*sl-semiMajor*root)| ≤ (4 / 1000000000 : ℝ)) :
    |reported-inverseHeight horizontal vertical latitude| ≤ (5 / 100000000 : ℝ) := by
  have hx := Codegen.multiplication_input_error hp hc
  have hy := Codegen.multiplication_input_error (show |vertical-vertical| ≤ (0 : ℝ) by simp) hs
  have hz : |semiMajor*root-semiMajor*Real.sqrt (normalDenominator latitude)| ≤
      semiMajor*(4 / 10000000000000000 : ℝ) := by
    rw [← mul_sub, abs_mul, abs_of_pos ellipsoid_constants.1]
    exact mul_le_mul_of_nonneg_left hr ellipsoid_constants.1.le
  have hab := Codegen.addition_input_error hx hy
  have he := Codegen.subtraction_input_error hab hz
  have ht := abs_sub_le reported (actualHorizontal*cl+vertical*sl-semiMajor*root)
    (inverseHeight horizontal vertical latitude)
  rw [abs_of_pos h.1] at he
  have hb1 := h.2.1
  have hb2 := h.2.2.1
  have hc1 := Real.abs_cos_le_one latitude
  have hs1 := Real.abs_sin_le_one latitude
  unfold inverseHeight at ht ⊢
  norm_num [semiMajor] at *
  nlinarith

/-- The exact kernel consumed by forward conversion after normal-radius and
trigonometric evaluation. Arithmetic rounding is supplied separately below. -/
def forwardKernel (radial meridional sinLat cosLat sinLon cosLon : ℝ) : Vector3 ℝ :=
  ![radial * cosLat * cosLon, radial * cosLat * sinLon, meridional * sinLat]

private theorem forward_pair_bound {radial trig actualRadial actualTrig reported : ℝ}
    (hr : |radial| ≤ 6600000) (ht : |trig| ≤ 1)
    (hR : |actualRadial-radial| ≤ (2 / 100000000 : ℝ))
    (hT : |actualTrig-trig| ≤ (1 / 1000000000000000 : ℝ))
    (hround : |reported-actualRadial*actualTrig| ≤ (1 / 100000000 : ℝ)) :
    |reported-radial*trig| ≤ (5 / 100000000 : ℝ) := by
  have hb := Codegen.multiplication_input_error hR hT
  have he := abs_sub_le reported (actualRadial*actualTrig) (radial*trig)
  nlinarith

private theorem forward_triple_bound {radial t u actualRadial actualT actualU reported : ℝ}
    (hr : |radial| ≤ 6600000) (ht : |t| ≤ 1) (hu : |u| ≤ 1)
    (hR : |actualRadial-radial| ≤ (2 / 100000000 : ℝ))
    (hT : |actualT-t| ≤ (1 / 1000000000000000 : ℝ))
    (hU : |actualU-u| ≤ (1 / 1000000000000000 : ℝ))
    (hround : |reported-actualRadial*actualT*actualU| ≤ (1 / 100000000 : ℝ)) :
    |reported-radial*t*u| ≤ (5 / 100000000 : ℝ) := by
  have hp := Codegen.multiplication_input_error hT hU
  have htu : |t*u| ≤ 1 := by rw [abs_mul]; exact (mul_le_mul ht hu (abs_nonneg _) (by norm_num)).trans (by norm_num)
  have hprod : |actualT*actualU-t*u| ≤ (2001 / 1000000000000000000 : ℝ) := by nlinarith
  have hb := Codegen.multiplication_input_error hR hprod
  have he := abs_sub_le reported (actualRadial*(actualT*actualU)) (radial*(t*u))
  rw [← mul_assoc, ← mul_assoc] at he hb
  nlinarith

/-- Each factor contract includes evaluation at the represented input degrees,
constant encoding, normal-radius computation and angle conversion. hround
bounds the final product evaluations, not the full output error. -/
theorem forward_component_budget (latitude longitude height radial meridional sl cl so co : ℝ)
    (reported : Vector3 ℝ) (hh : |height| ≤ 100001)
    (hr : |radial-(primeVertical latitude+height)| ≤ (2 / 100000000 : ℝ))
    (hm : |meridional-(primeVertical latitude*(1-eccentricitySquared)+height)| ≤ (2 / 100000000 : ℝ))
    (hs : |sl-Real.sin latitude| ≤ (1 / 1000000000000000 : ℝ))
    (hc : |cl-Real.cos latitude| ≤ (1 / 1000000000000000 : ℝ))
    (hso : |so-Real.sin longitude| ≤ (1 / 1000000000000000 : ℝ))
    (hco : |co-Real.cos longitude| ≤ (1 / 1000000000000000 : ℝ))
    (hround : ∀ i, |reported i-forwardKernel radial meridional sl cl so co i| ≤ (1 / 100000000 : ℝ)) :
    ∀ i, |reported i-geodeticToEcef latitude longitude height i| ≤ (5 / 100000000 : ℝ) := by
  obtain ⟨hrmax, hmmax⟩ := forward_factors_bound latitude hh
  intro i
  fin_cases i
  · exact forward_triple_bound hrmax (Real.abs_cos_le_one _) (Real.abs_cos_le_one _) hr hc hco (hround 0)
  · exact forward_triple_bound hrmax (Real.abs_cos_le_one _) (Real.abs_sin_le_one _) hr hc hso (hround 1)
  · exact forward_pair_bound hmmax (Real.abs_sin_le_one _) hm hs (hround 2)

/-- The component allocation above provides a stronger internal origin budget
than the public 1 micrometre forward allocation, so later NED work has margin. -/
theorem forward_cartesian_budget {actual exact : Vector3 ℝ}
    (h : ∀ i, |actual i-exact i| ≤ (5 / 100000000 : ℝ)) :
    cartesianError actual exact ≤ (1 / 10000000 : ℝ) := by
  have hb := cartesianError_of_components (by norm_num : (0 : ℝ) ≤ 5 / 100000000) h
  linarith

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

/-- Sensitivity of either cylindrical coordinate to latitude and height.
scale is one for the horizontal radius and 1-e2 for the vertical factor. -/
private theorem cylindrical_component_error {latitude actualLatitude height actualHeight scale trig actualTrig dlat dh : ℝ}
    (hs : 0 ≤ scale) (hs1 : scale ≤ 1)
    (hl : |actualLatitude-latitude| ≤ dlat) (hh : |actualHeight-height| ≤ dh)
    (ht : |actualTrig-trig| ≤ dlat) (ha : |actualTrig| ≤ 1)
    (hf : |scale*primeVertical latitude+height| ≤ 6600000) :
    |(scale*primeVertical actualLatitude+actualHeight)*actualTrig -
      (scale*primeVertical latitude+height)*trig| ≤ 6644000*dlat+dh := by
  have hn : |scale*primeVertical actualLatitude-scale*primeVertical latitude| ≤ 44000*dlat := by
    rw [← mul_sub, abs_mul, abs_of_nonneg hs]
    have hb := primeVertical_error actualLatitude latitude
    have h1 := mul_le_mul_of_nonneg_right hs1 (abs_nonneg (primeVertical actualLatitude-primeVertical latitude))
    nlinarith
  have hr := Codegen.addition_input_error hn hh
  have hp := product_error hr ht hf ha
  linarith

/-- Propagation through an independent exact forward reconstruction. Longitude
is constrained through sine/cosine, allowing canonical wrapping. No polar
longitude equality or fixed angular tolerance near a pole is required. -/
theorem reconstruction_component_budget (latitude longitude height actualLatitude actualLongitude actualHeight : ℝ)
    (hh : |height| ≤ 100001)
    (hl : |actualLatitude-latitude| ≤ (7 / 1000000000000000 : ℝ))
    (hd : |actualHeight-height| ≤ (2 / 10000000 : ℝ))
    (hso : |Real.sin actualLongitude-Real.sin longitude| ≤ (1 / 1000000000000000 : ℝ))
    (hco : |Real.cos actualLongitude-Real.cos longitude| ≤ (1 / 1000000000000000 : ℝ)) :
    ∀ i, |geodeticToEcef actualLatitude actualLongitude actualHeight i -
      geodeticToEcef latitude longitude height i| ≤ (3 / 10000000 : ℝ) := by
  obtain ⟨hrmax, hmmax⟩ := forward_factors_bound latitude hh
  have hcos := (Real.abs_cos_sub_cos_le actualLatitude latitude).trans hl
  have hsin := (Real.abs_sin_sub_sin_le actualLatitude latitude).trans hl
  have hr := cylindrical_component_error (by norm_num : (0 : ℝ) ≤ 1) (by norm_num : (1 : ℝ) ≤ 1)
    hl hd hcos (Real.abs_cos_le_one actualLatitude) (by simpa using hrmax)
  simp only [one_mul] at hr
  have hmul : |(primeVertical latitude+height)*Real.cos latitude| ≤ 6600000 := by
    rw [abs_mul]
    exact (mul_le_mul hrmax (Real.abs_cos_le_one _) (abs_nonneg _) (by norm_num)).trans (by norm_num)
  obtain ⟨he0, he1⟩ := ellipsoid_constants.2.2.2
  have hz := cylindrical_component_error (sub_nonneg.mpr he1.le) (by linarith : 1-eccentricitySquared ≤ 1)
    hl hd hsin (Real.abs_sin_le_one actualLatitude) (by simpa [mul_comm] using hmmax)
  intro i
  fin_cases i
  · have hx := product_error hr hco hmul (Real.abs_cos_le_one actualLongitude)
    change |(primeVertical actualLatitude+actualHeight)*Real.cos actualLatitude*Real.cos actualLongitude -
      (primeVertical latitude+height)*Real.cos latitude*Real.cos longitude| ≤ _
    linarith
  · have hy := product_error hr hso hmul (Real.abs_sin_le_one actualLongitude)
    change |(primeVertical actualLatitude+actualHeight)*Real.cos actualLatitude*Real.sin actualLongitude -
      (primeVertical latitude+height)*Real.cos latitude*Real.sin longitude| ≤ _
    linarith
  · simp only [mul_comm (1-eccentricitySquared)] at hz
    exact hz.trans (by norm_num)

/-- Eight rounded steps plus exported-angle representation. Each premise is
local to a numerical producer; neither the true solution nor reported height
is assumed accurate to the public budget. -/
theorem inverse_result_budgets {horizontal vertical target reportedHeight reportedLatitude : ℝ}
    (h : InInverseShell horizontal vertical) (hf : inverseLatitudeStep horizontal vertical target = target)
    (actual : ℕ → ℝ) (h0 : |actual 0-target| ≤ 4)
    (hstep : ∀ n, n < 8 → |actual (n+1)-inverseLatitudeStep horizontal vertical (actual n)| ≤
      (5 / 1000000000000000 : ℝ))
    (hheight : |reportedHeight-inverseHeight horizontal vertical (actual 8)| ≤ (5 / 100000000 : ℝ))
    (hexport : |reportedLatitude-actual 8| ≤ (1 / 1000000000000000 : ℝ)) :
    |reportedLatitude-target| ≤ (7 / 1000000000000000 : ℝ) ∧
      |reportedHeight-inverseHeight horizontal vertical target| ≤ (2 / 10000000 : ℝ) := by
  have ha := inverseLatitude_perturbed h hf (show (0 : ℝ) ≤ 5 / 1000000000000000 by norm_num)
    actual 8 hstep
  have hb := inverseHeight_error h (actual 8) target
  have ht := abs_sub_le reportedHeight (inverseHeight horizontal vertical (actual 8))
    (inverseHeight horizontal vertical target)
  have hl := abs_sub_le reportedLatitude (actual 8) target
  norm_num at ha
  constructor <;> nlinarith

/-- Complete nonpolar inverse-to-independent-ECEF budget. At fixed-point
latitude the independent exact forward map is the supplied ECEF point by
inverse_fixedPoint_ecef; the error bound includes every coordinate. -/
theorem inverse_reconstruction_budget {horizontal vertical target longitude reportedHeight reportedLatitude reportedLongitude : ℝ}
    (h : InInverseShell horizontal vertical) (hf : inverseLatitudeStep horizontal vertical target = target)
    (hh : |inverseHeight horizontal vertical target| ≤ 100001)
    (actual : ℕ → ℝ) (h0 : |actual 0-target| ≤ 4)
    (hstep : ∀ n, n < 8 → |actual (n+1)-inverseLatitudeStep horizontal vertical (actual n)| ≤
      (5 / 1000000000000000 : ℝ))
    (hheight : |reportedHeight-inverseHeight horizontal vertical (actual 8)| ≤ (5 / 100000000 : ℝ))
    (hexport : |reportedLatitude-actual 8| ≤ (1 / 1000000000000000 : ℝ))
    (hso : |Real.sin reportedLongitude-Real.sin longitude| ≤ (1 / 1000000000000000 : ℝ))
    (hco : |Real.cos reportedLongitude-Real.cos longitude| ≤ (1 / 1000000000000000 : ℝ)) :
    cartesianError (geodeticToEcef reportedLatitude reportedLongitude reportedHeight)
      (geodeticToEcef target longitude (inverseHeight horizontal vertical target)) ≤ (1 / 1000000 : ℝ) := by
  obtain ⟨hl, hd⟩ := inverse_result_budgets h hf actual h0 hstep hheight hexport
  have hc := reconstruction_component_budget target longitude _ reportedLatitude reportedLongitude reportedHeight hh hl hd hso hco
  have hb := cartesianError_of_components (by norm_num : (0 : ℝ) ≤ 3 / 10000000) hc
  linarith

/-- The exact atan2 longitude supplies the reconstruction factors in every
quadrant. Wrapping by a full turn leaves these factors unchanged. -/
theorem longitude_factors (x y : ℝ) :
    Real.sqrt (x^2+y^2) * Real.cos (Complex.arg (⟨x,y⟩ : ℂ)) = x ∧
    Real.sqrt (x^2+y^2) * Real.sin (Complex.arg (⟨x,y⟩ : ℂ)) = y := by
  have hc := Complex.norm_mul_cos_arg (⟨x,y⟩ : ℂ)
  have hs := Complex.norm_mul_sin_arg (⟨x,y⟩ : ℂ)
  simpa [Complex.norm_def, Complex.normSq_apply, pow_two] using And.intro hc hs

/-- The actual initial atan2 is near the exact initial estimate; the unique
principal solution is then within the coarse initial-error allocation. -/
theorem inverse_initial_budget {horizontal vertical target initial : ℝ}
    (hf : inverseLatitudeStep horizontal vertical target = target)
    (hi : |initial-Real.arctan (vertical/horizontal)| ≤ (1 / 1000000000000000 : ℝ)) :
    |initial-target| ≤ 4 := by
  obtain ⟨hl, hu⟩ := inverseLatitude_fixedPoint_range hf
  obtain ⟨hil, hiu⟩ := abs_le.mp hi
  rw [abs_le]
  constructor <;> linarith [Real.arctan_lt_pi_div_two (vertical/horizontal),
    Real.neg_pi_div_two_lt_arctan (vertical/horizontal), Real.pi_lt_four, Real.pi_lt_d2]

/-- Complete nonpolar shell result without assuming an already-known true
latitude or height. A successfully admitted reported height bounds the true
height using the separately derived numerical error. -/
theorem inverse_shell_accuracy (x y z reportedLatitude reportedLongitude reportedHeight : ℝ)
    (h : InInverseShell (Real.sqrt (x^2+y^2)) z)
    (actual : ℕ → ℝ)
    (hinit : |actual 0-Real.arctan (z/Real.sqrt (x^2+y^2))| ≤ (1 / 1000000000000000 : ℝ))
    (hstep : ∀ n, n < 8 → |actual (n+1)-inverseLatitudeStep (Real.sqrt (x^2+y^2)) z (actual n)| ≤
      (5 / 1000000000000000 : ℝ))
    (hheight : |reportedHeight-inverseHeight (Real.sqrt (x^2+y^2)) z (actual 8)| ≤ (5 / 100000000 : ℝ))
    (hexport : |reportedLatitude-actual 8| ≤ (1 / 1000000000000000 : ℝ))
    (hadmit : |reportedHeight| ≤ 100000)
    (hso : |Real.sin reportedLongitude-Real.sin (Complex.arg (⟨x,y⟩ : ℂ))| ≤ (1 / 1000000000000000 : ℝ))
    (hco : |Real.cos reportedLongitude-Real.cos (Complex.arg (⟨x,y⟩ : ℂ))| ≤ (1 / 1000000000000000 : ℝ)) :
    ∃ latitude, inverseLatitudeStep (Real.sqrt (x^2+y^2)) z latitude = latitude ∧
      |reportedHeight-inverseHeight (Real.sqrt (x^2+y^2)) z latitude| ≤ (1 / 1000000 : ℝ) ∧
      cartesianError (geodeticToEcef reportedLatitude reportedLongitude reportedHeight) ![x,y,z] ≤ (1 / 1000000 : ℝ) := by
  obtain ⟨latitude, hf, _⟩ := inverseLatitude_unique_fixedPoint h
  have h0 := inverse_initial_budget hf hinit
  obtain ⟨_, he⟩ := inverse_result_budgets h hf actual h0 hstep hheight hexport
  have hh : |inverseHeight (Real.sqrt (x^2+y^2)) z latitude| ≤ 100001 := by
    have ht := abs_sub_le (inverseHeight (Real.sqrt (x^2+y^2)) z latitude) reportedHeight 0
    rw [sub_zero, sub_zero, abs_sub_comm (inverseHeight _ _ _) reportedHeight] at ht
    linarith
  have hc := inverse_reconstruction_budget h hf hh actual h0 hstep hheight hexport hso hco
  obtain ⟨hx, hy⟩ := longitude_factors x y
  rw [inverse_fixedPoint_ecef h.1 hf hx hy] at hc
  exact ⟨latitude, hf, he.trans (by norm_num), hc⟩

/-- At either pole, height error is exactly Cartesian error. Longitude remains
free and is not assigned a numerical accuracy requirement. -/
theorem polar_cartesian_error (north : Bool) (longitude height actualHeight : ℝ) :
    cartesianError
      (geodeticToEcef (if north then Real.pi/2 else -(Real.pi/2)) longitude actualHeight)
      (geodeticToEcef (if north then Real.pi/2 else -(Real.pi/2)) longitude height) =
      |actualHeight-height| := by
  cases north <;> simp only [Bool.false_eq_true, ↓reduceIte, north_pole, south_pole]
  all_goals
    dsimp [cartesianError, vectorNorm, vectorNormSquared, dotProduct]
    simp only [Fin.sum_univ_succ, Fin.isValue, Matrix.cons_val_zero,
      Matrix.cons_val_succ, sub_self, zero_mul, Fin.sum_univ_zero, add_zero, zero_add]
    convert Real.sqrt_sq_eq_abs (actualHeight-height) using 1
    congr 1
    ring

/-- Source pole branches use the encoded semi-minor axis directly. This
bound covers both addition in forward conversion and subtraction in inverse. -/
theorem polar_height_budget (height encodedMinor reported : ℝ) (sign : ℝ)
    (hs : |sign| = 1)
    (hb : |encodedMinor-semiMinor| ≤ (3 / 1000000000 : ℝ))
    (hr : |reported-(sign*encodedMinor+height)| ≤ (1 / 1000000000 : ℝ)) :
    |reported-(sign*semiMinor+height)| ≤ (4 / 1000000000 : ℝ) := by
  have ht := abs_sub_le reported (sign*encodedMinor+height) (sign*semiMinor+height)
  have hd : |sign*encodedMinor+height-(sign*semiMinor+height)| = |encodedMinor-semiMinor| := by
    have he : sign*encodedMinor+height-(sign*semiMinor+height) = sign*(encodedMinor-semiMinor) := by ring
    rw [he, abs_mul, hs, one_mul]
  rw [hd] at ht
  linarith

def nedBasisKernel (sl cl so co : ℝ) : Matrix3 ℝ :=
  !![-sl*co, -sl*so, cl; -so, co, 0; -cl*co, -cl*so, -sl]

/-- Bind the scalar product allocation to every entry of the production basis. -/
theorem ned_basis_budget (latitude longitude sl cl so co : ℝ) (reported : Matrix3 ℝ)
    (hs : |sl-Real.sin latitude| ≤ (1 / 1000000000000000 : ℝ))
    (hc : |cl-Real.cos latitude| ≤ (1 / 1000000000000000 : ℝ))
    (hso : |so-Real.sin longitude| ≤ (1 / 1000000000000000 : ℝ))
    (hco : |co-Real.cos longitude| ≤ (1 / 1000000000000000 : ℝ))
    (hr : ∀ i j, |reported i j-nedBasisKernel sl cl so co i j| ≤ (5 / 10000000000000000 : ℝ)) :
    ∀ i j, |reported i j-ESKF.geographicNedBasis latitude longitude i j| ≤ (3 / 1000000000000000 : ℝ) := by
  have hprod {a b x y : ℝ} (ha : |a| ≤ 1) (hb : |b| ≤ 1)
      (hx : |x-a| ≤ (1 / 1000000000000000 : ℝ))
      (hy : |y-b| ≤ (1 / 1000000000000000 : ℝ)) :
      |x*y-a*b| ≤ (2001 / 1000000000000000000 : ℝ) := by
    have h := Codegen.multiplication_input_error hx hy
    nlinarith
  have hneg (x y : ℝ) : |-x+y| = |x-y| := by
    calc
      _ = |y-x| := by congr 1; ring
      _ = _ := abs_sub_comm y x
  have hsc := hprod (Real.abs_sin_le_one latitude) (Real.abs_cos_le_one longitude) hs hco
  have hss := hprod (Real.abs_sin_le_one latitude) (Real.abs_sin_le_one longitude) hs hso
  have hcc := hprod (Real.abs_cos_le_one latitude) (Real.abs_cos_le_one longitude) hc hco
  have hcs := hprod (Real.abs_cos_le_one latitude) (Real.abs_sin_le_one longitude) hc hso
  intro i j
  have ht := abs_sub_le (reported i j) (nedBasisKernel sl cl so co i j)
    (ESKF.geographicNedBasis latitude longitude i j)
  have he := hr i j
  fin_cases i <;> fin_cases j <;>
    simp [nedBasisKernel, ESKF.geographicNedBasis, neg_mul, hneg] at ht he ⊢ <;>
    linarith

/-- Exact orthogonality bounds every geographic basis coefficient by one. -/
theorem ned_basis_entries (latitude longitude : ℝ) (i j : Fin 3) :
    |ESKF.geographicNedBasis latitude longitude i j| ≤ 1 := by
  have hp {a b : ℝ} (ha : |a| ≤ 1) (hb : |b| ≤ 1) : |a*b| ≤ 1 := by
    rw [abs_mul]
    exact (mul_le_mul ha hb (abs_nonneg _) (by norm_num)).trans (by norm_num)
  fin_cases i <;> fin_cases j <;> simp [ESKF.geographicNedBasis, abs_mul]
  all_goals first
    | exact Real.abs_cos_le_one latitude
    | exact Real.abs_sin_le_one latitude
    | exact Real.abs_cos_le_one longitude
    | exact Real.abs_sin_le_one longitude
    | simpa only [abs_mul] using hp (Real.abs_sin_le_one latitude) (Real.abs_cos_le_one longitude)
    | simpa only [abs_mul] using hp (Real.abs_sin_le_one latitude) (Real.abs_sin_le_one longitude)
    | simpa only [abs_mul] using hp (Real.abs_cos_le_one latitude) (Real.abs_cos_le_one longitude)
    | simpa only [abs_mul] using hp (Real.abs_cos_le_one latitude) (Real.abs_sin_le_one longitude)

/-- Rounded orthogonality check, from basis coefficient errors and independent
3-term dot-product error. Exact matrix orthogonality is a geometry premise. -/
theorem basis_orthogonality_budget (A actualA reported : Matrix3 ℝ)
    (horth : A*Aᵀ = 1) (ha : ∀ i j, |A i j| ≤ 1)
    (hd : ∀ i j, |actualA i j-A i j| ≤ (3 / 1000000000000000 : ℝ))
    (hr : ∀ i j, |reported i j-(actualA*actualAᵀ) i j| ≤ (2 / 1000000000000000 : ℝ)) :
    ∀ i j, |reported i j-(1 : Matrix3 ℝ) i j| ≤ (3 / 100000000000000 : ℝ) := by
  intro i j
  have hp : ∀ k, |actualA i k*actualA j k-A i k*A j k| ≤ (6001 / 1000000000000000000 : ℝ) := by
    intro k
    have hb := Codegen.multiplication_input_error (hd i k) (hd j k)
    have hi := ha i k
    have hj := ha j k
    nlinarith
  have hs : |(actualA*actualAᵀ) i j-(A*Aᵀ) i j| ≤ 3*(6001 / 1000000000000000000 : ℝ) := by
    simp only [Matrix.mul_apply, Matrix.transpose_apply, ← Finset.sum_sub_distrib]
    calc
      _ ≤ ∑ k : Fin 3, |actualA i k*actualA j k-A i k*A j k| := Finset.abs_sum_le_sum_abs _ _
      _ ≤ ∑ _ : Fin 3, (6001 / 1000000000000000000 : ℝ) := Finset.sum_le_sum (fun k _ => hp k)
      _ = _ := by simp
  rw [horth] at hs
  have ht := abs_sub_le (reported i j) ((actualA*actualAᵀ) i j) ((1 : Matrix3 ℝ) i j)
  have he := hr i j
  linarith

/-- Generic 3D affine propagation. The error of an upstream point conversion is
an input term; it cannot disappear inside a same-implementation round trip. -/
theorem affine_component_error (A actualA : Matrix3 ℝ) (v actualV offset actualOffset reported : Vector3 ℝ)
    {basisError inputError offsetError arithmeticError inputBound : ℝ}
    (hA : ∀ i j, |A i j| ≤ 1) (hv : ∀ i, |v i| ≤ inputBound)
    (hDA : ∀ i j, |actualA i j-A i j| ≤ basisError)
    (hDV : ∀ i, |actualV i-v i| ≤ inputError)
    (hDO : ∀ i, |actualOffset i-offset i| ≤ offsetError)
    (hcalc : ∀ i, |reported i-(actualOffset + actualA *ᵥ actualV) i| ≤ arithmeticError) :
    ∀ i, |reported i-(offset+A *ᵥ v) i| ≤
      arithmeticError+offsetError+3*(inputError+inputBound*basisError+basisError*inputError) := by
  have hbe := (abs_nonneg _).trans (hDA 0 0)
  have hie := (abs_nonneg _).trans (hDV 0)
  intro i
  have hp : ∀ j, |actualA i j*actualV j-A i j*v j| ≤
      inputError+inputBound*basisError+basisError*inputError := by
    intro j
    have hb := Codegen.multiplication_input_error (hDA i j) (hDV j)
    have ha := mul_le_mul_of_nonneg_right (hA i j) hie
    have hx := mul_le_mul_of_nonneg_right (hv j) hbe
    nlinarith
  have hdot : |(actualA *ᵥ actualV) i-(A *ᵥ v) i| ≤
      3*(inputError+inputBound*basisError+basisError*inputError) := by
    change |∑ j, actualA i j*actualV j - ∑ j, A i j*v j| ≤ _
    rw [← Finset.sum_sub_distrib]
    calc
      _ ≤ ∑ j : Fin 3, |actualA i j*actualV j-A i j*v j| := Finset.abs_sum_le_sum_abs _ _
      _ ≤ ∑ _ : Fin 3, (inputError+inputBound*basisError+basisError*inputError) :=
        Finset.sum_le_sum (fun j _ => hp j)
      _ = _ := by simp; ring
  have hoff := Codegen.addition_input_error (hDO i) hdot
  have ht := abs_sub_le (reported i) ((actualOffset+actualA *ᵥ actualV) i) ((offset+A *ᵥ v) i)
  simpa only [Pi.add_apply, add_assoc] using le_trans ht (add_le_add (hcalc i) hoff)

/-- Subtracting separately converted point/origin positions includes both
forward errors and the rounding of their difference. -/
theorem position_difference_budget (point origin actualPoint actualOrigin difference : ℝ)
    (hp : |actualPoint-point| ≤ (5 / 100000000 : ℝ))
    (ho : |actualOrigin-origin| ≤ (5 / 100000000 : ℝ))
    (hr : |difference-(actualPoint-actualOrigin)| ≤ (1 / 1000000000 : ℝ)) :
    |difference-(point-origin)| ≤ (101 / 1000000000 : ℝ) := by
  have hd := Codegen.subtraction_input_error hp ho
  have ht := abs_sub_le difference (actualPoint-actualOrigin) (point-origin)
  linarith

/-- A concrete NED allocation valid in both directions. 13,000 km encloses
component magnitudes of near-surface point/origin differences and their rigid
rotation. The input allocation includes two forward conversions and a
subtraction; the output offset allocation covers the reverse direction's origin.
It is a numerical enclosure, not a navigation operating radius. -/
theorem ned_cartesian_budget (A actualA : Matrix3 ℝ) (v actualV offset actualOffset reported : Vector3 ℝ)
    (hA : ∀ i j, |A i j| ≤ 1) (hv : ∀ i, |v i| ≤ 13000000)
    (hDA : ∀ i j, |actualA i j-A i j| ≤ (3 / 1000000000000000 : ℝ))
    (hDV : ∀ i, |actualV i-v i| ≤ (101 / 1000000000 : ℝ))
    (hDO : ∀ i, |actualOffset i-offset i| ≤ (5 / 100000000 : ℝ))
    (hcalc : ∀ i, |reported i-(actualOffset+actualA *ᵥ actualV) i| ≤ (2 / 100000000 : ℝ)) :
    cartesianError reported (offset+A *ᵥ v) ≤ (1 / 1000000 : ℝ) := by
  have hb := affine_component_error A actualA v actualV offset actualOffset reported hA hv hDA hDV hDO hcalc
  have hc : ∀ i, |reported i-(offset+A *ᵥ v) i| ≤ (5 / 10000000 : ℝ) := by
    intro i
    have := hb i
    linarith
  have he := cartesianError_of_components (by norm_num : (0 : ℝ) ≤ 5 / 10000000) hc
  linarith

end
end FormalESKF.Geodesy
