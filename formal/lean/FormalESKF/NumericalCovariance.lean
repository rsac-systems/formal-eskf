/- SPDX-License-Identifier: BSD-3-Clause -/
import FormalESKF.Covariance
import Mathlib.Algebra.Order.Chebyshev

/-! Perturbation bounds for rounded covariances. The entrywise error is a
separate producer obligation, not inferred from finite or symmetric output.
The witness uses exact embeddings of binary64 values from a native prediction;
it does not formalize the C++ execution or the floating-point instruction set. -/
namespace FormalESKF.ESKF.Numerical
noncomputable section
open Matrix

def quadratic {n : ℕ} (P : Covariance n) (x : Fin n → ℝ) : ℝ :=
  ∑ i, ∑ j, x i * P i j * x j

theorem quadratic_eq_dot {n : ℕ} (P : Covariance n) (x : Fin n → ℝ) :
    quadratic P x = star x ⬝ᵥ (P *ᵥ x) := by
  simp [quadratic, dotProduct, mulVec, Finset.mul_sum, mul_assoc]

/-- An entrywise error bound implies an error bound in every direction. -/
theorem quadratic_error {n : ℕ} {P actual : Covariance n} {e : ℝ}
    (he : 0 ≤ e) (h : ∀ i j, |actual i j - P i j| ≤ e) (x : Fin n → ℝ) :
    |quadratic actual x - quadratic P x| ≤ e * n * ∑ i, (x i)^2 := by
  have hsum : (∑ i, |x i|)^2 ≤ (n : ℝ) * ∑ i, (x i)^2 := by
    simpa only [Finset.card_univ, Fintype.card_fin, sq_abs] using
      (sq_sum_le_card_mul_sum_sq (s := Finset.univ) (f := fun i => |x i|))
  calc
    _ = |∑ i, ∑ j, x i * (actual i j - P i j) * x j| := by
      congr 1
      simp [quadratic, Finset.sum_sub_distrib, mul_sub, sub_mul]
    _ ≤ ∑ i, ∑ j, |x i * (actual i j - P i j) * x j| :=
      (Finset.abs_sum_le_sum_abs _ _).trans (Finset.sum_le_sum fun i _ =>
        Finset.abs_sum_le_sum_abs _ _)
    _ ≤ ∑ i, ∑ j, |x i| * e * |x j| := by
      apply Finset.sum_le_sum
      intro i _
      apply Finset.sum_le_sum
      intro j _
      simp only [abs_mul]
      exact mul_le_mul_of_nonneg_right
        (mul_le_mul_of_nonneg_left (h i j) (abs_nonneg _)) (abs_nonneg _)
    _ = e * (∑ i, |x i|)^2 := by
      simp_rw [← Finset.mul_sum, ← Finset.sum_mul]
      ring
    _ ≤ e * ((n : ℝ) * ∑ i, (x i)^2) := mul_le_mul_of_nonneg_left hsum he
    _ = _ := by ring

/-- A positive margin large enough for all entry errors suffices for PSD.
This requires a margin; an arbitrary singular PSD input cannot supply it. -/
theorem posSemidef_of_margin {n : ℕ} {P actual : Covariance n} {e margin : ℝ}
    (he : 0 ≤ e) (h : ∀ i j, |actual i j - P i j| ≤ e)
    (hs : actual.IsHermitian)
    (hmargin : ∀ x : Fin n → ℝ, margin * ∑ i, (x i)^2 ≤ quadratic P x)
    (hbudget : e * n ≤ margin) : actual.PosSemidef := by
  apply Matrix.PosSemidef.of_dotProduct_mulVec_nonneg hs
  intro x
  have hx : 0 ≤ ∑ i, (x i)^2 := Finset.sum_nonneg (fun _ _ => sq_nonneg _)
  have hl := (abs_le.mp (quadratic_error he h x)).1
  have hm := hmargin x
  have hb := mul_le_mul_of_nonneg_right hbudget hx
  rw [← quadratic_eq_dot]
  linarith

/-- Strict surplus gives an SPD innovation matrix in exact interpretation.
This does not by itself prove positive pivots in a rounded factorization. -/
theorem posDef_of_margin {n : ℕ} {P actual : Covariance n} {e margin : ℝ}
    (he : 0 ≤ e) (h : ∀ i j, |actual i j - P i j| ≤ e)
    (hs : actual.IsHermitian)
    (hmargin : ∀ x : Fin n → ℝ, margin * ∑ i, (x i)^2 ≤ quadratic P x)
    (hbudget : e * n < margin) : actual.PosDef := by
  apply Matrix.PosDef.of_dotProduct_mulVec_pos hs
  intro x hx
  have hnonzero : ∃ i, x i ≠ 0 := by
    by_contra hzero
    apply hx
    funext i
    simpa using not_exists.mp hzero i
  obtain ⟨i, hi⟩ := hnonzero
  have hxsum : 0 < ∑ j, (x j)^2 := by
    exact (sq_pos_of_ne_zero hi).trans_le
      (Finset.single_le_sum (fun j _ => sq_nonneg (x j)) (Finset.mem_univ i))
  have hl := (abs_le.mp (quadratic_error he h x)).1
  have hm := hmargin x
  have hb := mul_lt_mul_of_pos_right hbudget hxsum
  rw [← quadratic_eq_dot]
  linarith

/-- Without a positive margin, PSD of the exact result gives only a bounded
negative quadratic form. This does not change any runtime admission policy. -/
theorem quadratic_lower_of_posSemidef {n : ℕ} {P actual : Covariance n} {e : ℝ}
    (he : 0 ≤ e) (h : ∀ i j, |actual i j - P i j| ≤ e) (hP : P.PosSemidef)
    (x : Fin n → ℝ) : -(e * n * ∑ i, (x i)^2) ≤ quadratic actual x := by
  have hp : 0 ≤ quadratic P x := by
    rw [quadratic_eq_dot]
    exact hP.dotProduct_mulVec_nonneg x
  have hl := (abs_le.mp (quadratic_error he h x)).1
  linarith

/-- A uniform floor on the quadratic form in these coordinates. -/
def lowerBound {n : ℕ} (P : Covariance n) (b : ℝ) : Prop :=
  ∀ x, b * ∑ i, (x i)^2 ≤ quadratic P x

theorem lowerBound_of_psd {n : ℕ} {P : Covariance n} (hp : P.PosSemidef) :
    lowerBound P 0 := by
  intro x
  rw [zero_mul, quadratic_eq_dot]
  exact hp.dotProduct_mulVec_nonneg x

/-- Pull a test direction back through the stored map before evaluating P. -/
theorem quadratic_transform {m n : ℕ} (A : Matrix (Fin m) (Fin n) ℝ)
    (P : Covariance n) (Q : Covariance m) (x : Fin m → ℝ) :
    quadratic (sandwich A P + Q) x =
      quadratic P (Aᵀ *ᵥ x) + quadratic Q x := by
  simp only [quadratic_eq_dot, sandwich, add_mulVec, dotProduct_add, star_trivial,
    ← mulVec_mulVec]
  rw [dotProduct_mulVec, mulVec_transpose]

/-- The squared amplification bound is on the transpose acting on directions.
For zero incoming defect only the noise floor and local errors contribute. -/
theorem transform_lowerBound {m n : ℕ} {A : Matrix (Fin m) (Fin n) ℝ}
    {P : Covariance n} {Q actual : Covariance m} {d g r e : ℝ}
    (hd : 0 ≤ d) (hp : lowerBound P (-d)) (hq : lowerBound Q r)
    (hg : ∀ x, ∑ i, ((Aᵀ *ᵥ x) i)^2 ≤ g * ∑ i, (x i)^2)
    (he : 0 ≤ e) (herr : ∀ i j, |actual i j - (sandwich A P + Q) i j| ≤ e) :
    lowerBound actual (r - g*d - e*m) := by
  intro x
  have h := (abs_le.mp (quadratic_error he herr x)).1
  rw [quadratic_transform] at h
  linarith only [h, hp (Aᵀ *ᵥ x), hq x, mul_le_mul_of_nonneg_left (hg x) hd]

/-- One entry-error budget per committed transition over a finite trace, including local
operator formation error relative to the chosen A and Q. Rejected transactions
can be represented by identity, zero noise and zero error. -/
theorem repeated_lowerBound {n : ℕ} (P A Q : ℕ → Covariance n)
    (d g e : ℕ → ℝ) (steps : ℕ) (initial : lowerBound (P 0) (-(d 0)))
    (hd : ∀ k < steps, 0 ≤ d k) (hq : ∀ k < steps, (Q k).PosSemidef)
    (hg : ∀ k < steps, ∀ x, ∑ i, (((A k)ᵀ *ᵥ x) i)^2 ≤ g k * ∑ i, (x i)^2)
    (he : ∀ k < steps, 0 ≤ e k)
    (herr : ∀ k < steps, ∀ i j, |P (k+1) i j - (sandwich (A k) (P k) + Q k) i j| ≤ e k)
    (budget : ∀ k < steps, g k * d k + e k * n ≤ d (k+1)) (k : ℕ) (hk : k ≤ steps) :
    lowerBound (P k) (-(d k)) := by
  induction k with
  | zero => exact initial
  | succ k ih =>
    have hs : k < steps := hk
    have h := transform_lowerBound (hd k hs) (ih hs.le)
      (lowerBound_of_psd (hq k hs)) (hg k hs) (he k hs) (herr k hs)
    intro x
    exact le_trans (mul_le_mul_of_nonneg_right (by linarith only [budget k hs])
      (Finset.sum_nonneg fun i _ => sq_nonneg (x i))) (h x)

/-- Keep the measurement noise margin separate from the covariance defect.
This is a bound on the innovation as stored, before factorization. -/
theorem innovation_margin {n m : ℕ} {P : Covariance n}
    {H : Matrix (Fin m) (Fin n) ℝ} {V S : Covariance m} {d g r e : ℝ}
    (hd : 0 ≤ d) (hp : lowerBound P (-d)) (hv : lowerBound V r)
    (hg : ∀ x, ∑ i, ((Hᵀ *ᵥ x) i)^2 ≤ g * ∑ i, (x i)^2)
    (he : 0 ≤ e) (herr : ∀ i j, |S i j - innovationCovariance P H V i j| ≤ e)
    (hs : S.IsHermitian) (hroom : g*d + e*m < r) :
    S.PosDef ∧ lowerBound S (r - g*d - e*m) := by
  have hh : ∀ i j, |S i j - (sandwich H P + V) i j| ≤ e := by
    simpa only [sandwich, Matrix.mul_assoc, innovationCovariance] using herr
  have h := transform_lowerBound hd hp hv hg he hh
  refine ⟨?_, h⟩
  apply posDef_of_margin (P := S) (e := 0) (by norm_num) _ hs h
  · linarith only [hroom, show (0:ℝ) * (m:ℝ) = 0 from zero_mul _]
  · simp

/-- For each returned column, the exact residual against the stored system
bounds the error relative to its exact solution. This includes both triangular
solves, independent of factorization order. -/
theorem solve_error {m : ℕ} {S : Covariance m} {margin : ℝ}
    (hs : lowerBound S margin) (hm : 0 < margin)
    (computed exact rhs : Fin m → ℝ) (hx : S *ᵥ exact = rhs) :
    margin^2 * ∑ i, (computed i - exact i)^2 ≤
      ∑ i, ((S *ᵥ computed) i - rhs i)^2 := by
  let v := computed - exact
  have h := hs v
  rw [quadratic_eq_dot, star_trivial] at h
  have hsq : 0 ≤ ∑ i, (margin * v i - (S *ᵥ v) i)^2 :=
    Finset.sum_nonneg fun _ _ => sq_nonneg _
  simp only [sub_sq, mul_pow, mul_assoc, Finset.sum_add_distrib, Finset.sum_sub_distrib,
    ← Finset.mul_sum] at hsq
  rw [← hx]
  change margin^2 * ∑ i, (v i)^2 ≤ ∑ i, ((S *ᵥ computed - S *ᵥ exact) i)^2
  rw [← mulVec_sub]
  unfold dotProduct at h
  change margin^2 * ∑ i, (v i)^2 ≤ ∑ i, ((S *ᵥ v) i)^2
  linarith only [hsq, mul_le_mul_of_nonneg_left h hm.le]

/-- Leading block before taking the square root of pivot i. L contains only
the preceding columns. The certificate checks their action and the actual
computed residual, without assuming the sign of the residual. -/
theorem pivot_positive {m k : ℕ} {S : Covariance m}
    {L : Matrix (Fin m) (Fin k) ℝ} {i : Fin m} {pivot e margin : ℝ}
    (hs : lowerBound S margin) (he : 0 ≤ e) (hroom : e*m < margin)
    (x : Fin m → ℝ) (hi : x i = 1) (hx : Lᵀ *ᵥ x = 0)
    (herr : ∀ a b, |(sandwich L 1 + diagonal (fun j => if j = i then pivot else 0)) a b
                        - S a b| ≤ e) : 0 < pivot := by
  have hb := (abs_le.mp (quadratic_error he herr x)).1
  rw [quadratic_transform, hx] at hb
  have hdiag : quadratic (diagonal (fun j => if j = i then pivot else 0)) x = pivot := by
    rw [quadratic_eq_dot]
    simp [mulVec_diagonal, dotProduct, hi]
  have hz : quadratic (1 : Covariance k) 0 = 0 := by simp [quadratic]
  rw [hdiag, hz] at hb
  have hpos : 0 < ∑ j, (x j)^2 := by
    have h := Finset.single_le_sum (fun j _ => sq_nonneg (x j)) (Finset.mem_univ i)
    rw [hi, one_pow] at h
    exact lt_of_lt_of_le zero_lt_one h
  linarith only [hb, hs x, mul_lt_mul_of_pos_right hroom hpos]

def rankOnePrior : Covariance 2 := !![1, 3; 3, 9]

theorem rankOnePrior_posSemidef : rankOnePrior.PosSemidef := by
  apply Matrix.PosSemidef.of_dotProduct_mulVec_nonneg
  · ext i j
    fin_cases i <;> fin_cases j <;> norm_num [rankOnePrior, Matrix.IsHermitian]
  · intro x
    rw [← quadratic_eq_dot]
    have hx := sq_nonneg (x 0 + 3 * x 1)
    simp [quadratic, rankOnePrior, Fin.sum_univ_succ]
    nlinarith

/-- Exact principal block of the constant-velocity prediction with zero noise. -/
def exactPredictedBlock (dt : ℝ) : Covariance 2 :=
  !![(1 + 3 * dt)^2, 3 * (1 + 3 * dt); 3 * (1 + 3 * dt), 9]

theorem exactPredictedBlock_posSemidef (dt : ℝ) : (exactPredictedBlock dt).PosSemidef := by
  apply Matrix.PosSemidef.of_dotProduct_mulVec_nonneg
  · ext i j
    fin_cases i <;> fin_cases j <;> simp [exactPredictedBlock]
  · intro x
    rw [← quadratic_eq_dot]
    have hx := sq_nonneg ((1 + 3 * dt) * x 0 + 3 * x 1)
    simp [quadratic, exactPredictedBlock, Fin.sum_univ_succ]
    nlinarith

/-- Native binary64 witness at dt = 0.004, expressed exactly as dyadic values. -/
def roundedPredictedBlock : Covariance 2 :=
  !![4612334536773729 / 4503599627370496, 6836464234348413 / 2251799813685248;
     6836464234348413 / 2251799813685248, 9]

theorem roundedPredictedBlock_not_posSemidef : ¬ roundedPredictedBlock.PosSemidef := by
  intro h
  have hw := h.dotProduct_mulVec_nonneg
    (![9, -(6836464234348413 / 2251799813685248)] : Fin 2 → ℝ)
  norm_num [roundedPredictedBlock, dotProduct, mulVec, Fin.sum_univ_succ] at hw

/-- At the actual dyadic encoding of 4 ms the negative direction is compatible
with a small, nonzero error. It is not evidence of a bad nominal model. -/
theorem roundedPredictedBlock_error (i j : Fin 2) :
    |roundedPredictedBlock i j -
      exactPredictedBlock (1152921504606847 / 288230376151711744) i j| ≤ 1 / 10^16 := by
  fin_cases i <;> fin_cases j <;> norm_num [roundedPredictedBlock, exactPredictedBlock]

theorem roundedPredictedBlock_lower (x : Fin 2 → ℝ) :
    -((1 / 10^16 : ℝ) * (2 : ℕ) * ∑ i, (x i)^2) ≤ quadratic roundedPredictedBlock x :=
  quadratic_lower_of_posSemidef (by norm_num) roundedPredictedBlock_error
    (exactPredictedBlock_posSemidef _) x

#print axioms pivot_positive
#print axioms repeated_lowerBound
#print axioms innovation_margin
#print axioms solve_error
#print axioms roundedPredictedBlock_lower
#print axioms quadratic_error
#print axioms posDef_of_margin
#print axioms posSemidef_of_margin
#print axioms quadratic_lower_of_posSemidef
#print axioms rankOnePrior_posSemidef
#print axioms exactPredictedBlock_posSemidef
#print axioms roundedPredictedBlock_not_posSemidef
end
end FormalESKF.ESKF.Numerical
