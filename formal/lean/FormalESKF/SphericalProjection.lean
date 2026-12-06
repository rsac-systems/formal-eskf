/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.Geodesy
import Mathlib.Analysis.SpecialFunctions.Trigonometric.Sinc
import Mathlib.Analysis.SpecialFunctions.Trigonometric.Inverse

/-! Exact fixed consumer azimuthal-equidistant projection. This is distinct
from rigid local NED; sphere-versus-ellipsoid distortion and float publication
remain numerical/model obligations. Angles below are radians. -/
namespace FormalESKF.Geodesy
noncomputable section
open Matrix SO3 ESKF

def sphericalNorth (originLatitude latitude longitudeDifference : ℝ) : ℝ :=
  Real.cos originLatitude*Real.sin latitude -
    Real.sin originLatitude*Real.cos latitude*Real.cos longitudeDifference

def sphericalEast (latitude longitudeDifference : ℝ) : ℝ :=
  Real.cos latitude*Real.sin longitudeDifference

def sphericalCosine (originLatitude latitude longitudeDifference : ℝ) : ℝ :=
  Real.sin originLatitude*Real.sin latitude +
    Real.cos originLatitude*Real.cos latitude*Real.cos longitudeDifference

def projectionScale (angle : ℝ) : ℝ := if angle = 0 then 1 else angle/Real.sin angle

def sphericalProjection (radius originLatitude latitude longitudeDifference : ℝ) : Fin 2 → ℝ :=
  let angle := Real.arccos (sphericalCosine originLatitude latitude longitudeDifference)
  ![projectionScale angle * sphericalNorth originLatitude latitude longitudeDifference * radius,
    projectionScale angle * sphericalEast latitude longitudeDifference * radius]

/-- The source's zero-angle branch is the removable value of angle/sin(angle). -/
theorem projectionScale_sinc (angle : ℝ) : projectionScale angle = (Real.sinc angle)⁻¹ := by
  by_cases h : angle = 0
  · simp [projectionScale, h]
  · simp [projectionScale, Real.sinc, h, div_eq_mul_inv, mul_comm]

theorem projectionScale_continuous_zero : ContinuousAt projectionScale 0 := by
  have h := Real.continuous_sinc.continuousAt.inv₀ (by simp : Real.sinc 0 ≠ 0)
  convert h using 1
  funext angle
  exact projectionScale_sinc angle

theorem spherical_components_unit (originLatitude latitude longitudeDifference : ℝ) :
    sphericalNorth originLatitude latitude longitudeDifference ^ 2 +
      sphericalEast latitude longitudeDifference ^ 2 +
      sphericalCosine originLatitude latitude longitudeDifference ^ 2 = 1 := by
  have h := basis_normSquared originLatitude 0 (ellipsoidNormal latitude longitudeDifference)
  rw [normal_unit] at h
  convert h using 1
  simp [sphericalNorth, sphericalEast, sphericalCosine, geographicNedBasis,
    ellipsoidNormal, Matrix.mulVec, dotProduct, Fin.sum_univ_succ]
  ring

theorem spherical_cosine_bounds (originLatitude latitude longitudeDifference : ℝ) :
    -1 ≤ sphericalCosine originLatitude latitude longitudeDifference ∧
      sphericalCosine originLatitude latitude longitudeDifference ≤ 1 := by
  have h := spherical_components_unit originLatitude latitude longitudeDifference
  constructor <;> nlinarith [sq_nonneg (sphericalNorth originLatitude latitude longitudeDifference),
    sq_nonneg (sphericalEast latitude longitudeDifference)]

theorem spherical_origin_zero (radius latitude : ℝ) :
    sphericalProjection radius latitude latitude 0 = 0 := by
  have h : sphericalCosine latitude latitude 0 = 1 := by
    simp [sphericalCosine]
    nlinarith [Real.sin_sq_add_cos_sq latitude]
  ext i
  fin_cases i <;> simp [sphericalProjection, h, projectionScale, sphericalNorth, sphericalEast]
  all_goals simp [mul_comm]

/-- On the admitted open antipodal domain, any nonzero central angle has a
strictly positive sine, so the actual division is well-defined. -/
theorem spherical_scale_domain (cosine : ℝ) (hl : -1 < cosine) :
    0 ≤ Real.arccos cosine ∧ Real.arccos cosine < Real.pi ∧
      (Real.arccos cosine ≠ 0 → 0 < Real.sin (Real.arccos cosine)) := by
  have h0 := Real.arccos_nonneg cosine
  have hp : Real.arccos cosine < Real.pi := (Real.arccos_lt_pi).mpr hl
  exact ⟨h0, hp, fun hn => Real.sin_pos_of_pos_of_lt_pi (lt_of_le_of_ne h0 (Ne.symm hn)) hp⟩

/-- Radial map distance is sphere radius times central angle. This does not
identify it with ellipsoidal arc distance or rigid NED distance. -/
theorem spherical_distance_squared (radius originLatitude latitude longitudeDifference : ℝ)
    (hanti : -1 < sphericalCosine originLatitude latitude longitudeDifference) :
    let p := sphericalProjection radius originLatitude latitude longitudeDifference
    p 0 ^ 2 + p 1 ^ 2 =
      (radius*Real.arccos (sphericalCosine originLatitude latitude longitudeDifference))^2 := by
  let c := sphericalCosine originLatitude latitude longitudeDifference
  let angle := Real.arccos c
  have hc := spherical_cosine_bounds originLatitude latitude longitudeDifference
  have htrig := Real.sin_sq_add_cos_sq angle
  have hcos : Real.cos angle = c := Real.cos_arccos hc.1 hc.2
  rw [hcos] at htrig
  have hparts := spherical_components_unit originLatitude latitude longitudeDifference
  have hs : sphericalNorth originLatitude latitude longitudeDifference^2 +
      sphericalEast latitude longitudeDifference^2 = Real.sin angle^2 := by
    change _ + _ + c^2 = 1 at hparts
    linarith
  change (projectionScale angle*sphericalNorth originLatitude latitude longitudeDifference*radius)^2 +
    (projectionScale angle*sphericalEast latitude longitudeDifference*radius)^2 = (radius*angle)^2
  calc
    _ = projectionScale angle^2 * radius^2 *
        (sphericalNorth originLatitude latitude longitudeDifference^2 +
         sphericalEast latitude longitudeDifference^2) := by ring
    _ = projectionScale angle^2 * radius^2 * Real.sin angle^2 := by rw [hs]
    _ = _ := by
      by_cases hzero : angle = 0
      · simp [hzero, projectionScale]
      · have hsin : Real.sin angle ≠ 0 := ne_of_gt ((spherical_scale_domain c hanti).2.2 hzero)
        rw [projectionScale, if_neg hzero]
        field_simp

end
end FormalESKF.Geodesy
