/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.Step
import Mathlib.Analysis.SpecialFunctions.Complex.Arg

/-! Exact seed construction for InsStartup. Sensor truth, atan2/library accuracy,
startup eligibility and source transactions remain separate obligations. -/
namespace FormalESKF.ESKF
noncomputable section
open Matrix SO3 Quaternion

def rollQuaternion (roll : ℝ) : Quaternion ℝ :=
  ⟨Real.cos (roll / 2), Real.sin (roll / 2), 0, 0⟩

def pitchQuaternion (pitch : ℝ) : Quaternion ℝ :=
  ⟨Real.cos (pitch / 2), 0, Real.sin (pitch / 2), 0⟩

/-- The actual zero-heading startup coefficients; pitch acts after body roll. -/
def tiltQuaternion (roll pitch : ℝ) : Quaternion ℝ :=
  ⟨Real.cos (roll / 2) * Real.cos (pitch / 2),
    Real.sin (roll / 2) * Real.cos (pitch / 2),
    Real.cos (roll / 2) * Real.sin (pitch / 2),
    -Real.sin (roll / 2) * Real.sin (pitch / 2)⟩

theorem rollQuaternion_unit (roll : ℝ) : HasUnitNorm (rollQuaternion roll) := by
  simp only [HasUnitNorm, normSquared, rollQuaternion]
  nlinarith [Real.sin_sq_add_cos_sq (roll / 2)]

theorem pitchQuaternion_unit (pitch : ℝ) : HasUnitNorm (pitchQuaternion pitch) := by
  simp only [HasUnitNorm, normSquared, pitchQuaternion]
  nlinarith [Real.sin_sq_add_cos_sq (pitch / 2)]

theorem tiltQuaternion_composition (roll pitch : ℝ) :
    tiltQuaternion roll pitch = hamiltonMul (pitchQuaternion pitch) (rollQuaternion roll) := by
  ext <;> simp [tiltQuaternion, pitchQuaternion, rollQuaternion, hamiltonMul] <;> ring

theorem tiltQuaternion_unit (roll pitch : ℝ) : HasUnitNorm (tiltQuaternion roll pitch) := by
  rw [tiltQuaternion_composition]
  exact (pitchQuaternion_unit pitch).hamiltonMul (rollQuaternion_unit roll)

theorem tiltQuaternion_normalize (roll pitch : ℝ) :
    normalize (tiltQuaternion roll pitch) = tiltQuaternion roll pitch :=
  normalize_of_unit (tiltQuaternion_unit roll pitch)

private theorem rollQuaternion_matrix (roll : ℝ) :
    rotationMatrix (rollQuaternion roll) =
      !![1, 0, 0; 0, Real.cos roll, -Real.sin roll; 0, Real.sin roll, Real.cos roll] := by
  have hs := Real.sin_two_mul (roll / 2)
  have hc := Real.cos_two_mul (roll / 2)
  rw [show 2 * (roll / 2) = roll by ring] at hs hc
  ext i j
  fin_cases i <;> fin_cases j <;> simp [rotationMatrix, rollQuaternion] <;>
    nlinarith [Real.sin_sq_add_cos_sq (roll / 2)]

private theorem pitchQuaternion_matrix (pitch : ℝ) :
    rotationMatrix (pitchQuaternion pitch) =
      !![Real.cos pitch, 0, Real.sin pitch; 0, 1, 0; -Real.sin pitch, 0, Real.cos pitch] := by
  have hs := Real.sin_two_mul (pitch / 2)
  have hc := Real.cos_two_mul (pitch / 2)
  rw [show 2 * (pitch / 2) = pitch by ring] at hs hc
  ext i j
  fin_cases i <;> fin_cases j <;> simp [rotationMatrix, pitchQuaternion] <;>
    nlinarith [Real.sin_sq_add_cos_sq (pitch / 2)]

/-- Gravity force parameterized by the startup roll and pitch. The yaw gauge is
zero; no measurement of heading follows from aligning this vector. -/
theorem tiltQuaternion_gravity (roll pitch magnitude : ℝ) :
    rotate (tiltQuaternion roll pitch)
      ![magnitude * Real.sin pitch, -magnitude * Real.cos pitch * Real.sin roll,
        -magnitude * Real.cos pitch * Real.cos roll] = ![0, 0, -magnitude] := by
  rw [rotate, tiltQuaternion_composition, rotationMatrix_hamiltonMul,
    rollQuaternion_matrix, pitchQuaternion_matrix]
  ext i
  fin_cases i <;> simp [Matrix.mulVec, Matrix.mul_apply, dotProduct, Fin.sum_univ_succ]
  · linear_combination -magnitude * Real.sin pitch * Real.cos pitch *
      (Real.sin_sq_add_cos_sq roll)
  · ring
  · linear_combination -magnitude * Real.cos pitch ^ 2 * (Real.sin_sq_add_cos_sq roll) -
      magnitude * (Real.sin_sq_add_cos_sq pitch)

/-- Complex.arg is the exact atan2 convention. Its branch-cut choice changes
only quaternion sign. The production vertical-pitch gauge is modeled explicitly. -/
def startupRoll (force : Vector3 ℝ) : ℝ :=
  let horizontal : ℂ := ⟨-force 2, -force 1⟩
  if 0 < ‖horizontal‖ then Complex.arg horizontal else 0

def startupPitch (force : Vector3 ℝ) : ℝ :=
  Complex.arg (⟨‖(⟨-force 2, -force 1⟩ : ℂ)‖, force 0⟩ : ℂ)

def startupForceNorm (force : Vector3 ℝ) : ℝ :=
  ‖(⟨‖(⟨-force 2, -force 1⟩ : ℂ)‖, force 0⟩ : ℂ)‖

theorem startup_force_factorization (force : Vector3 ℝ) :
    force = ![startupForceNorm force * Real.sin (startupPitch force),
      -startupForceNorm force * Real.cos (startupPitch force) * Real.sin (startupRoll force),
      -startupForceNorm force * Real.cos (startupPitch force) * Real.cos (startupRoll force)] := by
  let horizontal : ℂ := ⟨-force 2, -force 1⟩
  let vertical : ℂ := ⟨‖horizontal‖, force 0⟩
  have hr : ‖horizontal‖ * Real.sin (startupRoll force) = -force 1 ∧
      ‖horizontal‖ * Real.cos (startupRoll force) = -force 2 := by
    by_cases hh : 0 < ‖horizontal‖
    · simp only [startupRoll, show (⟨-force 2, -force 1⟩ : ℂ) = horizontal by rfl, if_pos hh]
      exact ⟨Complex.norm_mul_sin_arg horizontal, Complex.norm_mul_cos_arg horizontal⟩
    · have hz : ‖horizontal‖ = 0 := le_antisymm (not_lt.mp hh) (norm_nonneg _)
      have hv : horizontal = 0 := norm_eq_zero.mp hz
      have h1 := congrArg Complex.im hv
      have h2 := congrArg Complex.re hv
      simp [horizontal] at h1 h2
      rw [hz, h1, h2]
      simp
  have hp := Complex.norm_mul_sin_arg vertical
  have hc := Complex.norm_mul_cos_arg vertical
  change startupForceNorm force * Real.sin (startupPitch force) = force 0 at hp
  change startupForceNorm force * Real.cos (startupPitch force) = ‖horizontal‖ at hc
  ext i
  fin_cases i
  · exact hp.symm
  · change force 1 = -startupForceNorm force * Real.cos (startupPitch force) *
      Real.sin (startupRoll force)
    rw [neg_mul, hc, neg_mul, hr.1, _root_.neg_neg]
  · change force 2 = -startupForceNorm force * Real.cos (startupPitch force) *
      Real.cos (startupRoll force)
    rw [neg_mul, hc, neg_mul, hr.2, _root_.neg_neg]

theorem startup_tilt_aligns_force (force : Vector3 ℝ) :
    rotate (tiltQuaternion (startupRoll force) (startupPitch force)) force =
      ![0, 0, -startupForceNorm force] := by
  conv_lhs => arg 2; rw [startup_force_factorization force]
  exact tiltQuaternion_gravity _ _ _

/-- The five error groups are p, v, body-angle, accelerometer bias, gyro bias. -/
def startupBasis (R : Matrix3 ℝ) : Covariance 15 :=
  blockDiagonal ![1, 1, Rᵀ, 1, 1]

def startupVariance (position velocity attitude accelBias gyroBias : Vector3 ℝ) : Fin 15 → ℝ :=
  blockVector ![position, velocity, attitude, accelBias, gyroBias]

def startupCovariance (R : Matrix3 ℝ)
    (position velocity attitude accelBias gyroBias : Vector3 ℝ) : Covariance 15 :=
  sandwich (startupBasis R) (diagonal (startupVariance position velocity attitude accelBias gyroBias))

@[simp] private theorem matrixBlocks_blocks {n m : ℕ} (A : Fin n → Fin m → Matrix3 ℝ) :
    matrixBlocks (blocks A) = A := by
  funext b c i j
  exact blocks_apply A b c i j

private theorem diagonal_blockVector {n : ℕ} (v : Fin n → Vector3 ℝ) :
    diagonal (blockVector v) = blockDiagonal (fun b => diagonal (v b)) := by
  apply blocks_ext
  intro b c i j
  simp [blockDiagonal, blocks, diagonal_apply, blockIndex, blockVector, Prod.ext_iff]
  split_ifs <;> simp_all

/-- Complete block equation, including zero cross-blocks, matches zero-filled P
followed by the five source writes. No pre-existing covariance is retained. -/
theorem startupCovariance_blocks (R : Matrix3 ℝ)
    (position velocity attitude accelBias gyroBias : Vector3 ℝ) :
    startupCovariance R position velocity attitude accelBias gyroBias =
      blockDiagonal ![diagonal position, diagonal velocity,
        Rᵀ * diagonal attitude * R, diagonal accelBias, diagonal gyroBias] := by
  unfold startupCovariance startupBasis startupVariance
  rw [diagonal_blockVector, blockDiagonal_sandwich]
  apply blocks_ext
  intro b c i j
  fin_cases b <;> fin_cases c <;>
    simp [blockDiagonal, Matrix.transpose_transpose]
  all_goals by_cases h : i = j <;> simp [Matrix.one_apply, h]

theorem startupCovariance_posSemidef (R : Matrix3 ℝ)
    {position velocity attitude accelBias gyroBias : Vector3 ℝ}
    (hp : ∀ i, 0 ≤ position i) (hv : ∀ i, 0 ≤ velocity i)
    (ha : ∀ i, 0 ≤ attitude i) (hba : ∀ i, 0 ≤ accelBias i) (hbg : ∀ i, 0 ≤ gyroBias i) :
    (startupCovariance R position velocity attitude accelBias gyroBias).PosSemidef := by
  apply sandwich_posSemidef
  apply Matrix.PosSemidef.diagonal
  intro i
  obtain ⟨⟨b, a⟩, rfl⟩ := (finProdFinEquiv (m := 5) (n := 3)).surjective i
  change 0 ≤ blockVector ![position, velocity, attitude, accelBias, gyroBias] (blockIndex b a)
  rw [blockVector_apply]
  fin_cases b <;> simp_all

/-- Tilt-only seed intentionally has zero Down/yaw variance before runtime
uncertainty handling. PSD, rather than positive definiteness, is the property. -/
theorem tilt_seed_covariance_psd (R : Matrix3 ℝ)
    {position velocity accelBias gyroBias : Vector3 ℝ} {tiltVariance : ℝ}
    (hp : ∀ i, 0 ≤ position i) (hv : ∀ i, 0 ≤ velocity i)
    (ht : 0 ≤ tiltVariance) (ha : ∀ i, 0 ≤ accelBias i) (hg : ∀ i, 0 ≤ gyroBias i) :
    (startupCovariance R position velocity ![tiltVariance, tiltVariance, 0]
      accelBias gyroBias).PosSemidef := by
  apply startupCovariance_posSemidef R hp hv _ ha hg
  intro i
  fin_cases i <;> simp_all

/-- Core invariant at a seeded estimate. Supplied attitude qualification and
nonnegative variances are premises; zero initialization is part of this model. -/
def startupEstimate (q : Quaternion ℝ) (position velocity attitude accelBias gyroBias : Vector3 ℝ) : InsEstimate :=
  (⟨0, 0, q, 0, 0⟩, startupCovariance (rotationMatrix q) position velocity attitude accelBias gyroBias)

theorem startupEstimate_valid {q : Quaternion ℝ} (hq : HasUnitNorm q)
    {position velocity attitude accelBias gyroBias : Vector3 ℝ}
    (hp : ∀ i, 0 ≤ position i) (hv : ∀ i, 0 ≤ velocity i)
    (ha : ∀ i, 0 ≤ attitude i) (hba : ∀ i, 0 ≤ accelBias i) (hbg : ∀ i, 0 ≤ gyroBias i) :
    ValidInsEstimate (startupEstimate q position velocity attitude accelBias gyroBias) :=
  ⟨hq, startupCovariance_posSemidef _ hp hv ha hba hbg⟩

end
end FormalESKF.ESKF
