/-
formal-eskf is freely redistributable under the BSD 3-Clause License.
See the file "LICENSE" for information on usage and redistribution of this
file.

SPDX-License-Identifier: BSD-3-Clause
-/

import FormalESKF.Scalar
import Mathlib.Analysis.SpecialFunctions.Pow.Deriv
import Mathlib.Tactic.FieldSimp
import Mathlib.Tactic.Linarith
import Mathlib.Tactic.Ring

/-!
# First-layer barometric model

Exact equations of R-BAROMETRIC-ALTITUDE. `p0` and `p` are pressures in Pa,
`scale = T0/L` is in metres, and `exponent = Rd*L/g` is dimensionless. As in
BarometricAltitude::configure, the derived scale/exponent are held throughout
conversion and endpoint construction. Positive settings and pressure are explicit
premises. The inverse requires altitude below the height scale.

The real model uses Scalar.positive_pow_spec. It says nothing about rounded
endpoints, libm error, configured-state/failure semantics or sensor qualification.
Model altitude is Up-positive, not independent MSL height or terrain clearance.
-/

namespace FormalESKF.BarometricAltitude

noncomputable section

def heightScale (temperature lapse : ℝ) : ℝ := temperature / lapse

def pressureExponent (gasConstant lapse gravity : ℝ) : ℝ := gasConstant * lapse / gravity

def altitude (p0 scale exponent pressure : ℝ) : ℝ :=
  scale * (1 - (pressure / p0) ^ exponent)

def pressure (p0 scale exponent height : ℝ) : ℝ :=
  p0 * (1 - height / scale) ^ (1 / exponent)

theorem parameters_positive {temperature lapse gasConstant gravity : ℝ}
    (hT : 0 < temperature) (hL : 0 < lapse) (hR : 0 < gasConstant) (hg : 0 < gravity) :
    0 < heightScale temperature lapse ∧ 0 < pressureExponent gasConstant lapse gravity :=
  ⟨div_pos hT hL, div_pos (mul_pos hR hL) hg⟩

/-- Relates the cached factors to the physical-parameter sensitivity. -/
theorem scale_mul_exponent (temperature gasConstant gravity : ℝ) {lapse : ℝ} (hL : lapse ≠ 0) :
    heightScale temperature lapse * pressureExponent gasConstant lapse gravity =
      temperature * gasConstant / gravity := by
  unfold heightScale pressureExponent
  field_simp

theorem altitude_at_reference {p0 : ℝ} (hp0 : 0 < p0) (scale exponent : ℝ) :
    altitude p0 scale exponent p0 = 0 := by
  simp [altitude, ne_of_gt hp0]

theorem pressure_at_zero (p0 scale exponent : ℝ) : pressure p0 scale exponent 0 = p0 := by
  simp [pressure]

theorem inverse_base_positive {scale height : ℝ} (hS : 0 < scale) (hh : height < scale) :
    0 < 1 - height / scale := sub_pos.mpr ((div_lt_one hS).mpr hh)

theorem pressure_positive {p0 scale height : ℝ} (hp0 : 0 < p0) (hS : 0 < scale)
    (hh : height < scale) (exponent : ℝ) : 0 < pressure p0 scale exponent height :=
  mul_pos hp0 (Scalar.positive_pow_spec (inverse_base_positive hS hh) _).2

theorem altitude_below_scale {p0 scale p : ℝ} (hp0 : 0 < p0) (hS : 0 < scale)
    (hp : 0 < p) (exponent : ℝ) : altitude p0 scale exponent p < scale := by
  have hpow := (Scalar.positive_pow_spec (div_pos hp hp0) exponent).2
  unfold altitude
  nlinarith [mul_pos hS hpow]

theorem altitude_strictAnti {p0 scale exponent p q : ℝ}
    (hp0 : 0 < p0) (hS : 0 < scale) (hk : 0 < exponent) (hp : 0 < p) (hpq : p < q) :
    altitude p0 scale exponent q < altitude p0 scale exponent p := by
  have h := Real.rpow_lt_rpow (div_pos hp hp0).le ((div_lt_div_iff_of_pos_right hp0).mpr hpq) hk
  unfold altitude
  nlinarith [mul_pos hS (sub_pos.mpr h)]

theorem altitude_antitone {p0 scale exponent p q : ℝ}
    (hp0 : 0 < p0) (hS : 0 < scale) (hk : 0 < exponent) (hp : 0 < p) (hpq : p ≤ q) :
    altitude p0 scale exponent q ≤ altitude p0 scale exponent p := by
  rcases hpq.eq_or_lt with h | h
  · subst q; rfl
  · exact (altitude_strictAnti hp0 hS hk hp h).le

/-- Pressure order reverses altitude order on the positive-pressure domain. -/
theorem altitude_le_iff {p0 scale exponent p q : ℝ}
    (hp0 : 0 < p0) (hS : 0 < scale) (hk : 0 < exponent) (hp : 0 < p) (hq : 0 < q) :
    altitude p0 scale exponent p ≤ altitude p0 scale exponent q ↔ q ≤ p := by
  constructor
  · intro h
    by_contra hqp
    exact (not_lt_of_ge h) (altitude_strictAnti hp0 hS hk hp (lt_of_not_ge hqp))
  · exact altitude_antitone hp0 hS hk hq

theorem altitude_positive_iff {p0 scale exponent p : ℝ}
    (hp0 : 0 < p0) (hS : 0 < scale) (hk : 0 < exponent) (hp : 0 < p) :
    0 < altitude p0 scale exponent p ↔ p < p0 := by
  have h := altitude_le_iff hp0 hS hk hp hp0
  rw [altitude_at_reference hp0] at h
  exact lt_iff_lt_of_le_iff_le h

theorem pressure_altitude {p0 scale exponent p : ℝ}
    (hp0 : 0 < p0) (hS : 0 < scale) (hk : exponent ≠ 0) (hp : 0 < p) :
    pressure p0 scale exponent (altitude p0 scale exponent p) = p := by
  have hb : 1 - altitude p0 scale exponent p / scale = (p / p0) ^ exponent := by
    unfold altitude
    field_simp
    ring
  rw [pressure, hb, one_div, Real.rpow_rpow_inv (div_pos hp hp0).le hk]
  field_simp

theorem altitude_pressure {p0 scale exponent height : ℝ}
    (hp0 : 0 < p0) (hS : 0 < scale) (hk : exponent ≠ 0) (hh : height < scale) :
    altitude p0 scale exponent (pressure p0 scale exponent height) = height := by
  have hp : pressure p0 scale exponent height / p0 = (1 - height / scale) ^ (1 / exponent) := by
    unfold pressure
    field_simp
  rw [altitude, hp, one_div, Real.rpow_inv_rpow (inverse_base_positive hS hh).le hk]
  field_simp
  ring

/-- The inclusive altitude envelope is exactly the reversed inverse-pressure
envelope in real arithmetic. No rounded endpoint claim is made. -/
theorem altitude_envelope_iff {p0 scale exponent p lower upper : ℝ}
    (hp0 : 0 < p0) (hS : 0 < scale) (hk : 0 < exponent) (hp : 0 < p)
    (horder : lower ≤ upper) (hupper : upper < scale) :
    (lower ≤ altitude p0 scale exponent p ∧ altitude p0 scale exponent p ≤ upper) ↔
      (pressure p0 scale exponent upper ≤ p ∧ p ≤ pressure p0 scale exponent lower) := by
  have hlower := lt_of_le_of_lt horder hupper
  have hlow := altitude_le_iff hp0 hS hk (pressure_positive hp0 hS hlower exponent) hp
  have hupp := altitude_le_iff hp0 hS hk hp (pressure_positive hp0 hS hupper exponent)
  rw [altitude_pressure hp0 hS (ne_of_gt hk) hlower] at hlow
  rw [altitude_pressure hp0 hS (ne_of_gt hk) hupper] at hupp
  exact ⟨fun h => ⟨hupp.mp h.2, hlow.mp h.1⟩, fun h => ⟨hlow.mpr h.2, hupp.mpr h.1⟩⟩

theorem pressure_endpoints_ordered {p0 scale exponent lower upper : ℝ}
    (hp0 : 0 < p0) (hS : 0 < scale) (hk : 0 < exponent)
    (horder : lower ≤ upper) (hupper : upper < scale) :
    pressure p0 scale exponent upper ≤ pressure p0 scale exponent lower := by
  have hlower := lt_of_le_of_lt horder hupper
  apply (altitude_le_iff hp0 hS hk (pressure_positive hp0 hS hlower exponent)
    (pressure_positive hp0 hS hupper exponent)).mp
  simpa only [altitude_pressure hp0 hS (ne_of_gt hk) hlower,
    altitude_pressure hp0 hS (ne_of_gt hk) hupper] using horder

theorem altitude_hasDerivAt {p0 p : ℝ} (hp0 : 0 < p0) (hp : 0 < p) (scale exponent : ℝ) :
    HasDerivAt (altitude p0 scale exponent)
      (-(scale * exponent / p0) * (p / p0) ^ (exponent - 1)) p := by
  have h := ((hasDerivAt_id p).div_const p0).rpow_const
    (p := exponent) (Or.inl (ne_of_gt (div_pos hp hp0)))
  exact (((hasDerivAt_const p (1 : ℝ)).sub h).const_mul scale).congr_deriv (by
    dsimp
    ring)

end

end FormalESKF.BarometricAltitude
