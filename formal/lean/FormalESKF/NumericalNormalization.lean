/- SPDX-License-Identifier: BSD-3-Clause -/
import Mathlib.Algebra.Order.BigOperators.Group.Finset
import Mathlib.Data.Real.Basic
import Mathlib.Data.Fintype.BigOperators
import Mathlib.Algebra.BigOperators.Ring.Finset
import Mathlib.Tactic.Linarith
import Mathlib.Tactic.Ring

/-! Sufficient binary64 residuals for the four-term PX4 Matrix dot products,
square root and coefficient-wise division. All variables embed finite results.
The per-operation hypotheses are independent backend obligations. -/
namespace FormalESKF.SO3.Numerical
noncomputable section

/-- A conservative error bound relative to the finite stored result. In
particular, 1e-30 covers half a binary64 subnormal spacing. The proof
below accounts for this absolute term even near a zero coefficient. -/
def rounded (stored ideal : ℝ) : Prop :=
  |stored - ideal| ≤ |stored| / 2^52 + 1 / 10^30

/-- In a sequential nonnegative sum, each stored product and prefix is
bounded by the final value. These order facts require monotone rounding. -/
def squaredDot (x product : Fin 4 → ℝ) (acc : ℕ → ℝ) : Prop :=
  acc 0 = 0 ∧ ∀ i : Fin 4,
    |product i| ≤ acc 4 ∧ |acc (i.val + 1)| ≤ acc 4 ∧
    rounded (product i) ((x i)^2) ∧
    rounded (acc (i.val + 1)) (acc i.val + product i)

theorem dot_residual {x product : Fin 4 → ℝ} {acc : ℕ → ℝ}
    (h : squaredDot x product acc) :
    |acc 4 - ∑ i, (x i)^2| ≤ 8 * (acc 4 / 2^52 + 1 / 10^30) := by
  let budget := acc 4 / 2^52 + 1 / 10^30
  have hstep (i : Fin 4) : |acc (i.val + 1) - acc i.val - (x i)^2| ≤ 2 * budget := by
    obtain ⟨hprod, hacc, hp, ha⟩ := h.2 i
    have a := abs_le.mp hp
    have b := abs_le.mp ha
    dsimp [budget]
    rw [abs_le]
    constructor <;> linarith
  have hs := Finset.abs_sum_le_sum_abs (s := Finset.univ)
    (f := fun i : Fin 4 => acc (i.val + 1) - acc i.val - (x i)^2)
  have hb := hs.trans (Finset.sum_le_sum fun i _ => hstep i)
  rw [Finset.sum_sub_distrib, Fin.sum_univ_eq_sum_range (fun i => acc (i+1) - acc i) 4,
    Finset.sum_range_sub, h.1, sub_zero] at hb
  change _ ≤ 8 * budget
  simpa [show (4:ℝ) * (2 * budget) = 8 * budget by ring] using hb

/-- The reference minimum norm of 1e-6 exceeds the sufficient lower bound
here. The square root is rounded after the first dot product. -/
theorem sqrt_residual {root exact : ℝ} (hroot : 1 / 10^7 ≤ root)
    (h : rounded root exact) (he : 0 ≤ exact) :
    |root^2 - exact^2| ≤ root^2 / 10^15 := by
  have hr : 0 ≤ root := by linarith
  unfold rounded at h
  rw [abs_of_nonneg hr] at h
  have hdiff : |root - exact| ≤ root / (3 * 10^15) := by linarith
  have hsum : |root + exact| ≤ 3 * root := by
    have := abs_le.mp hdiff
    rw [abs_of_nonneg (add_nonneg hr he)]
    linarith
  rw [sq_sub_sq, abs_mul]
  exact (mul_le_mul hsum hdiff (abs_nonneg _) (by positivity)).trans (by
    apply le_of_eq
    ring)

/-- Direct component division followed by a newly rounded dot product.
The bound is conditional on the backend operations, not on a prior bound
on the normalization error or on each normalized coefficient. -/
theorem normalization_prior {x px y py : Fin 4 → ℝ} {a b : ℕ → ℝ} {root exact : ℝ}
    (hmin : 1 / 10^7 ≤ root) (hin : squaredDot x px a)
    (he : 0 ≤ exact) (hs : exact^2 = a 4) (hrnd : rounded root exact)
    (hdiv : ∀ i, rounded (y i) (x i / root)) (hout : squaredDot y py b) :
    |(∑ i, (y i)^2) - 1| ≤ 3 / 10^14 ∧ |b 4 - 1| ≤ 4 / 10^14 := by
  have hroot : 0 < root := by linarith
  have hsqrt := sqrt_residual hmin hrnd he
  rw [hs] at hsqrt
  have hl : 1 / 10^14 ≤ root^2 := by nlinarith
  have hr := sq_pos_of_pos hroot
  have hscale : |(∑ i, (x i / root)^2) - 1| ≤ 9 / 10^15 := by
    simp only [div_pow]
    simp only [div_eq_mul_inv, ← Finset.sum_mul]
    rw [← div_eq_mul_inv]
    rw [abs_le]
    have ha := abs_le.mp (dot_residual hin)
    have hb := abs_le.mp hsqrt
    constructor
    · rw [le_sub_iff_add_le, le_div_iff₀ hr]
      linarith
    · rw [sub_le_iff_le_add, div_le_iff₀ hr]
      linarith
  have hs (i : Fin 4) : |(y i)^2 - (x i / root)^2| ≤ 5 / 10^15 := by
    have hxi := Finset.single_le_sum (s := Finset.univ)
      (fun j _ => sq_nonneg (x j / root)) (Finset.mem_univ i)
    have hu := (abs_le.mp hscale).2
    have hv : |x i / root| ≤ 2 := by
      rw [abs_le]
      constructor <;> nlinarith
    have hd : |y i - x i / root| ≤ 1 / 10^15 := by
      have hround := hdiv i
      unfold rounded at hround
      have hb : |y i| ≤ |y i - x i / root| + |x i / root| := by
        simpa only [sub_add_cancel] using abs_add_le (y i - x i / root) (x i / root)
      linarith only [hround, hb, hv]
    have he : |y i + x i / root| ≤ 5 := by
      have h1 := abs_le.mp hv
      have h2 := abs_le.mp hd
      rw [abs_le]
      constructor <;> linarith
    rw [sq_sub_sq, abs_mul, mul_comm]
    exact (mul_le_mul hd he (abs_nonneg _) (by norm_num)).trans (by norm_num)
  have ht := (Finset.abs_sum_le_sum_abs (s := Finset.univ)
    (f := fun i : Fin 4 => (y i)^2 - (x i / root)^2)).trans
    (Finset.sum_le_sum fun i _ => hs i)
  rw [Finset.sum_sub_distrib, Finset.sum_const, Finset.card_univ, Fintype.card_fin,
    nsmul_eq_mul] at ht
  have h1 := abs_le.mp ht
  have h2 := abs_le.mp hscale
  have h3 := abs_le.mp (dot_residual hout)
  constructor <;> rw [abs_le] <;> constructor <;> linarith

#print axioms normalization_prior
end
end FormalESKF.SO3.Numerical
