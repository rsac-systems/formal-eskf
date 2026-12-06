/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.GeodesyInverse
import FormalESKF.RotationDifferential

/-! Differential geometry for geographic height observations. The held geoid
separation contributes no derivative; no terrain or geoid model is assumed. -/
namespace FormalESKF.Geodesy
noncomputable section
open Matrix SO3 ESKF

def normalRadiusDerivative (latitude : ℝ) : ℝ :=
  inverseCorrectionDerivative latitude * Real.sin latitude

theorem normalRadiusDerivative_identity (latitude : ℝ) :
    normalRadiusDerivative latitude * normalDenominator latitude =
      eccentricitySquared * primeVertical latitude * Real.sin latitude * Real.cos latitude := by
  have hn := ne_of_gt (Real.sqrt_pos.mpr (normalDenominator_pos latitude))
  have hs := Real.sq_sqrt (normalDenominator_pos latitude).le
  unfold normalRadiusDerivative inverseCorrectionDerivative primeVertical
  field_simp
  rw [hs]
  ring

/-- Latitude, longitude and normal-height columns of the forward differential. -/
def latitudeTangent (latitude longitude height : ℝ) : Vector3 ℝ :=
  let radial := normalRadiusDerivative latitude * Real.cos latitude -
    (primeVertical latitude+height)*Real.sin latitude
  ![radial*Real.cos longitude, radial*Real.sin longitude,
    normalRadiusDerivative latitude*(1-eccentricitySquared)*Real.sin latitude +
      (primeVertical latitude*(1-eccentricitySquared)+height)*Real.cos latitude]

def longitudeTangent (latitude longitude height : ℝ) : Vector3 ℝ :=
  ![-(primeVertical latitude+height)*Real.cos latitude*Real.sin longitude,
    (primeVertical latitude+height)*Real.cos latitude*Real.cos longitude, 0]

theorem latitudeTangent_derivative (latitude longitude height : ℝ) :
    HasVectorDerivAt (fun phi => geodeticToEcef phi longitude height)
      (latitudeTangent latitude longitude height) latitude := by
  have hn := primeVertical_hasDerivAt latitude
  have hc := Real.hasDerivAt_cos latitude
  have hs := Real.hasDerivAt_sin latitude
  intro i
  fin_cases i
  · simpa [geodeticToEcef, latitudeTangent, normalRadiusDerivative, sub_eq_add_neg, mul_add] using!
      (((hn.add_const height).mul hc).mul_const (Real.cos longitude))
  · simpa [geodeticToEcef, latitudeTangent, normalRadiusDerivative, sub_eq_add_neg, mul_add] using!
      (((hn.add_const height).mul hc).mul_const (Real.sin longitude))
  · simpa [geodeticToEcef, latitudeTangent, normalRadiusDerivative] using!
      (((hn.mul_const (1-eccentricitySquared)).add_const height).mul hs)

theorem longitudeTangent_derivative (latitude longitude height : ℝ) :
    HasVectorDerivAt (fun lambda => geodeticToEcef latitude lambda height)
      (longitudeTangent latitude longitude height) longitude := by
  intro i
  fin_cases i
  · simpa [geodeticToEcef, longitudeTangent, neg_add, add_mul, mul_add, add_comm] using!
      ((Real.hasDerivAt_cos longitude).const_mul ((primeVertical latitude+height)*Real.cos latitude))
  · simpa [geodeticToEcef, longitudeTangent, neg_add, add_mul, mul_add, add_comm] using!
      ((Real.hasDerivAt_sin longitude).const_mul ((primeVertical latitude+height)*Real.cos latitude))
  · exact hasDerivAt_const _ _

theorem heightTangent_derivative (latitude longitude height : ℝ) :
    HasVectorDerivAt (fun h => geodeticToEcef latitude longitude h)
      (ellipsoidNormal latitude longitude) height := by
  intro i
  fin_cases i <;> dsimp [geodeticToEcef, ellipsoidNormal]
  · simpa using (((hasDerivAt_id height).const_add (primeVertical latitude)).mul_const
      (Real.cos latitude) |>.mul_const (Real.cos longitude))
  · simpa using (((hasDerivAt_id height).const_add (primeVertical latitude)).mul_const
      (Real.cos latitude) |>.mul_const (Real.sin longitude))
  · simpa using (((hasDerivAt_id height).const_add (primeVertical latitude*(1-eccentricitySquared))).mul_const
      (Real.sin latitude))

theorem normal_latitude_tangent (latitude longitude height : ℝ) :
    dotProduct (ellipsoidNormal latitude longitude) (latitudeTangent latitude longitude height) = 0 := by
  have hn := normalRadiusDerivative_identity latitude
  dsimp [normalDenominator] at hn
  have hl := Real.sin_sq_add_cos_sq longitude
  have hp := Real.sin_sq_add_cos_sq latitude
  simp only [dotProduct, ellipsoidNormal, latitudeTangent, Fin.sum_univ_succ]
  simp only [Matrix.cons_val_zero, Matrix.cons_val_succ, Fin.sum_univ_zero, add_zero]
  linear_combination
    hn +
    (normalRadiusDerivative latitude * Real.cos latitude^2 -
      (primeVertical latitude+height)*Real.sin latitude*Real.cos latitude) * hl +
    normalRadiusDerivative latitude * hp

theorem normal_longitude_tangent (latitude longitude height : ℝ) :
    dotProduct (ellipsoidNormal latitude longitude) (longitudeTangent latitude longitude height) = 0 := by
  simp [ellipsoidNormal, longitudeTangent, dotProduct, Fin.sum_univ_succ]
  ring

/-- Every parameterized displacement has normal component equal to its height
component. This supplies the local inverse height row on a regular chart. -/
theorem height_differential (latitude longitude height dLatitude dLongitude dHeight : ℝ) :
    dotProduct (ellipsoidNormal latitude longitude)
      (dLatitude • latitudeTangent latitude longitude height +
        dLongitude • longitudeTangent latitude longitude height +
        dHeight • ellipsoidNormal latitude longitude) = dHeight := by
  simp [dotProduct_add, dotProduct_smul, normal_latitude_tangent,
    normal_longitude_tangent, normal_unit]

/-- Negative MSL height uses geographic Down. This is independent of the held
geoid value and applies the working-to-ECEF rotation only to the displacement. -/
theorem negative_height_working_row (latitude longitude : ℝ) (working : Matrix3 ℝ)
    (displacement : Vector3 ℝ) :
    -dotProduct (ellipsoidNormal latitude longitude) (workingᵀ *ᵥ displacement) =
      ((geographicNedBasis latitude longitude * workingᵀ) *ᵥ displacement) 2 := by
  rw [← mulVec_mulVec]
  simp [geographicNedBasis, ellipsoidNormal, Matrix.mulVec, dotProduct, Fin.sum_univ_succ]
  ring

end
end FormalESKF.Geodesy
