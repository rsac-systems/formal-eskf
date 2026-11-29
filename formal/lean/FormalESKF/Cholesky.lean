/-
formal-eskf is freely redistributable under the BSD 3-Clause License.
See the file "LICENSE" for information on usage and redistribution of this
file.

SPDX-License-Identifier: BSD-3-Clause
-/

import FormalESKF.Solve
import Mathlib.Tactic.FieldSimp
import Mathlib.Tactic.Linarith
import Mathlib.Tactic.Ring

/-!
# Constructive exact Cholesky factorization

Dimension-independent real arithmetic for F-SOLVE. Leading-column elimination
constructs the factor recursively; positive definiteness of each Schur complement
establishes positive pivots. The SPD solve theorem assumes neither a finished
factor nor positive pivots. Empty dimensions and multiple right-hand sides are
included; no minimum eigenvalue or condition-number bound is needed over reals.

This is a mathematical algorithm, not a proof of rounded C++ execution or external
backend internals. The recurrence correspondence does not assert identical floating
evaluation order, finite intermediates, conditioning or a residual/error bound.
-/

namespace FormalESKF.ESKF

noncomputable section
open Matrix

/-- Eliminate the leading scalar without forming a matrix inverse. -/
def choleskySchur {n : ℕ} (S : Covariance (n + 1)) : Covariance n :=
  fun i j => S i.succ j.succ - S i.succ 0 * S 0 j.succ / S 0 0

private def elimination {n : ℕ} (S : Covariance (n + 1)) : Matrix (Fin (n + 1)) (Fin n) ℝ :=
  Fin.cases (fun j => -S 0 j.succ / S 0 0) (1 : Covariance n)

@[simp] private theorem elimination_zero {n : ℕ} (S : Covariance (n + 1)) (j : Fin n) :
    elimination S 0 j = -S 0 j.succ / S 0 0 := rfl

@[simp] private theorem elimination_succ {n : ℕ} (S : Covariance (n + 1)) (i j : Fin n) :
    elimination S i.succ j = (1 : Covariance n) i j := rfl

private theorem elimination_mul {n : ℕ} (S : Covariance (n + 1)) (i : Fin (n + 1)) (j : Fin n) :
    (S * elimination S) i j = S i j.succ - S i 0 * S 0 j.succ / S 0 0 := by
  simp [Matrix.mul_apply, Fin.sum_univ_succ, Matrix.one_apply]
  ring

private theorem elimination_injective {n : ℕ} (S : Covariance (n + 1)) :
    Function.Injective (elimination S).mulVec := by
  intro x y h
  ext i
  have hi := congrFun h i.succ
  simpa [mulVec, dotProduct, Matrix.one_apply] using hi

theorem choleskySchur_posDef {n : ℕ} {S : Covariance (n + 1)} (hS : S.PosDef) :
    (choleskySchur S).PosDef := by
  have ha : S 0 0 ≠ 0 := ne_of_gt (hS.diag_pos (i := 0))
  have hEq : (elimination S)ᵀ * S * elimination S = choleskySchur S := by
    rw [Matrix.mul_assoc]
    ext i j
    simp only [Matrix.mul_apply, transpose_apply]
    simp only [← Matrix.mul_apply, elimination_mul]
    simp [Fin.sum_univ_succ, Matrix.one_apply, choleskySchur, ha]
  simpa only [conjTranspose_eq_transpose_of_trivial, hEq] using
    hS.conjTranspose_mul_mul_same (elimination_injective S)

/-- Exact LLT construction by the leading column and its Schur complement.
The empty factor makes the recursion total without restricting positive sizes. -/
def choleskyFactor : {n : ℕ} → Covariance n → Covariance n
  | 0, _ => 0
  | _n + 1, S =>
      let a := Real.sqrt (S 0 0)
      let L := choleskyFactor (choleskySchur S)
      Fin.cases (Fin.cases a (fun _ => 0))
        (fun i => Fin.cases (S i.succ 0 / a) (L i))

@[simp] private theorem choleskyFactor_zero_zero {n : ℕ} (S : Covariance (n + 1)) :
    choleskyFactor S 0 0 = Real.sqrt (S 0 0) := rfl

@[simp] private theorem choleskyFactor_zero_succ {n : ℕ} (S : Covariance (n + 1)) (j : Fin n) :
    choleskyFactor S 0 j.succ = 0 := rfl

@[simp] private theorem choleskyFactor_succ_zero {n : ℕ} (S : Covariance (n + 1)) (i : Fin n) :
    choleskyFactor S i.succ 0 = S i.succ 0 / Real.sqrt (S 0 0) := rfl

@[simp] private theorem choleskyFactor_succ_succ {n : ℕ} (S : Covariance (n + 1)) (i j : Fin n) :
    choleskyFactor S i.succ j.succ = choleskyFactor (choleskySchur S) i j := rfl

theorem choleskyFactor_lower {n : ℕ} (S : Covariance n) :
    ∀ i j, i < j → choleskyFactor S i j = 0 := by
  induction n with
  | zero => intro i; exact Fin.elim0 i
  | succ n ih =>
    intro i j
    refine Fin.cases ?_ (fun i => ?_) i
    · refine Fin.cases ?_ (fun j => ?_) j
      · intro hij; exact (lt_irrefl _ hij).elim
      · intro _; simp
    · refine Fin.cases ?_ (fun j => ?_) j
      · intro hij; exact (Fin.not_lt_zero _ hij).elim
      · intro hij; exact ih (choleskySchur S) i j ((Fin.succ_lt_succ_iff).mp hij)

theorem choleskyFactor_diag_pos {n : ℕ} {S : Covariance n} (hS : S.PosDef) :
    ∀ i, 0 < choleskyFactor S i i := by
  induction n with
  | zero => intro i; exact Fin.elim0 i
  | succ n ih =>
    intro i
    refine Fin.cases ?_ (fun i => ?_) i
    · exact Real.sqrt_pos.mpr hS.diag_pos
    · exact ih (choleskySchur_posDef hS) i

theorem choleskyFactor_factor {n : ℕ} {S : Covariance n} (hS : S.PosDef) :
    S = choleskyFactor S * (choleskyFactor S)ᵀ := by
  induction n with
  | zero => ext i; exact Fin.elim0 i
  | succ n ih =>
    have ha : 0 < S 0 0 := hS.diag_pos
    have hs : Real.sqrt (S 0 0) ≠ 0 := ne_of_gt (Real.sqrt_pos.mpr ha)
    have hsq := Real.sq_sqrt ha.le
    have htail := ih (choleskySchur_posDef hS)
    have hsymm (i j) : S i j = S j i := congrFun (congrFun hS.isHermitian j) i
    ext i j
    refine Fin.cases ?_ (fun i => ?_) i <;> refine Fin.cases ?_ (fun j => ?_) j
    · simpa [Matrix.mul_apply, Fin.sum_univ_succ, pow_two] using hsq.symm
    · simp [Matrix.mul_apply, Fin.sum_univ_succ, hsymm 0 j.succ]
      field_simp
    · simp [Matrix.mul_apply, Fin.sum_univ_succ, hs]
    · have ht := congrFun (congrFun htail i) j
      simp only [Matrix.mul_apply, transpose_apply, Fin.sum_univ_succ,
        choleskyFactor_succ_zero, choleskyFactor_succ_succ]
      change choleskySchur S i j = ∑ k,
        choleskyFactor (choleskySchur S) i k * choleskyFactor (choleskySchur S) j k at ht
      rw [← ht]
      simp only [choleskySchur]
      rw [div_mul_div_comm, ← pow_two, hsq, hsymm 0 j.succ]
      ring

/-- The residual used as a square-root input is strictly positive at every
column. Positive pivots follow from SPD, not a precondition on a finished L. -/
theorem choleskyFactor_pivot_pos {n : ℕ} {S : Covariance n} (hS : S.PosDef) (j : Fin n) :
    0 < S j j - choleskyPrefix (choleskyFactor S) j j := by
  have h := congrFun (congrFun (choleskyFactor_factor hS) j) j
  rw [cholesky_product_entry (choleskyFactor_lower S)] at h
  have hd := choleskyFactor_diag_pos hS j
  nlinarith

theorem choleskyFactor_diagonal_recurrence {n : ℕ} {S : Covariance n} (hS : S.PosDef)
    (j : Fin n) :
    choleskyFactor S j j = Real.sqrt (S j j - choleskyPrefix (choleskyFactor S) j j) := by
  have h := congrFun (congrFun (choleskyFactor_factor hS) j) j
  rw [cholesky_product_entry (choleskyFactor_lower S)] at h
  have hs : S j j - choleskyPrefix (choleskyFactor S) j j = (choleskyFactor S j j) ^ 2 := by
    nlinarith
  rw [hs, Real.sqrt_sq (choleskyFactor_diag_pos hS j).le]

theorem choleskyFactor_division_recurrence {n : ℕ} {S : Covariance n} (hS : S.PosDef)
    (i j : Fin n) :
    choleskyFactor S i j =
      (S i j - choleskyPrefix (choleskyFactor S) i j) / choleskyFactor S j j := by
  apply (eq_div_iff (ne_of_gt (choleskyFactor_diag_pos hS j))).mpr
  have h := congrFun (congrFun (choleskyFactor_factor hS) i) j
  rw [cholesky_product_entry (choleskyFactor_lower S)] at h
  linarith

/-- Forward substitution, sharing one factor across all right-hand sides. -/
def choleskyForward {r : ℕ} : {n : ℕ} → Covariance n → Matrix (Fin n) (Fin r) ℝ →
    Matrix (Fin n) (Fin r) ℝ
  | 0, _, _ => 0
  | _n + 1, L, B =>
      let first := fun j => B 0 j / L 0 0
      Fin.cases first (choleskyForward (L.submatrix Fin.succ Fin.succ)
        (fun i j => B i.succ j - L i.succ 0 * first j))

/-- Back substitution through L transpose, beginning with its trailing block. -/
def choleskyBackward {r : ℕ} : {n : ℕ} → Covariance n → Matrix (Fin n) (Fin r) ℝ →
    Matrix (Fin n) (Fin r) ℝ
  | 0, _, _ => 0
  | _n + 1, L, Y =>
      let tail := choleskyBackward (L.submatrix Fin.succ Fin.succ) (fun i => Y i.succ)
      Fin.cases (fun j => (Y 0 j - ∑ i, L i.succ 0 * tail i j) / L 0 0) tail

@[simp] private theorem choleskyForward_zero {n r : ℕ} (L : Covariance (n + 1))
    (B : Matrix (Fin (n + 1)) (Fin r) ℝ) (j : Fin r) :
    choleskyForward L B 0 j = B 0 j / L 0 0 := rfl

@[simp] private theorem choleskyForward_succ {n r : ℕ} (L : Covariance (n + 1))
    (B : Matrix (Fin (n + 1)) (Fin r) ℝ) (i : Fin n) (j : Fin r) :
    choleskyForward L B i.succ j = choleskyForward (L.submatrix Fin.succ Fin.succ)
      (fun k c => B k.succ c - L k.succ 0 * (B 0 c / L 0 0)) i j := rfl

@[simp] private theorem choleskyBackward_zero {n r : ℕ} (L : Covariance (n + 1))
    (Y : Matrix (Fin (n + 1)) (Fin r) ℝ) (j : Fin r) :
    choleskyBackward L Y 0 j = (Y 0 j - ∑ i, L i.succ 0 *
      choleskyBackward (L.submatrix Fin.succ Fin.succ) (fun k => Y k.succ) i j) / L 0 0 := rfl

@[simp] private theorem choleskyBackward_succ {n r : ℕ} (L : Covariance (n + 1))
    (Y : Matrix (Fin (n + 1)) (Fin r) ℝ) (i : Fin n) (j : Fin r) :
    choleskyBackward L Y i.succ j =
      choleskyBackward (L.submatrix Fin.succ Fin.succ) (fun k => Y k.succ) i j := rfl

theorem choleskyForward_equation {n r : ℕ} (L : Covariance n)
    (hLower : ∀ i k, i < k → L i k = 0) (hdiag : ∀ i, L i i ≠ 0)
    (B : Matrix (Fin n) (Fin r) ℝ) : L * choleskyForward L B = B := by
  induction n with
  | zero => ext i; exact Fin.elim0 i
  | succ n ih =>
    have hl : ∀ i k : Fin n, i < k → L i.succ k.succ = 0 :=
      fun i k h => hLower _ _ (Fin.succ_lt_succ_iff.mpr h)
    have hz (k : Fin n) : L 0 k.succ = 0 := hLower _ _ (Fin.succ_pos k)
    have ht := ih (L.submatrix Fin.succ Fin.succ) hl (fun i => hdiag i.succ)
      (fun i j => B i.succ j - L i.succ 0 * (B 0 j / L 0 0))
    ext i j
    refine Fin.cases ?_ (fun i => ?_) i
    · simp [Matrix.mul_apply, Fin.sum_univ_succ, hz]
      field_simp [hdiag 0]
    · have he := congrFun (congrFun ht i) j
      simp only [Matrix.mul_apply, Matrix.submatrix_apply] at he
      simp only [Matrix.mul_apply, Fin.sum_univ_succ, choleskyForward_zero, choleskyForward_succ]
      rw [he]
      ring

theorem choleskyBackward_equation {n r : ℕ} (L : Covariance n)
    (hLower : ∀ i k, i < k → L i k = 0) (hdiag : ∀ i, L i i ≠ 0)
    (Y : Matrix (Fin n) (Fin r) ℝ) : Lᵀ * choleskyBackward L Y = Y := by
  induction n with
  | zero => ext i; exact Fin.elim0 i
  | succ n ih =>
    have hl : ∀ i k : Fin n, i < k → L i.succ k.succ = 0 :=
      fun i k h => hLower _ _ (Fin.succ_lt_succ_iff.mpr h)
    have hz (k : Fin n) : L 0 k.succ = 0 := hLower _ _ (Fin.succ_pos k)
    have ht := ih (L.submatrix Fin.succ Fin.succ) hl (fun i => hdiag i.succ) (fun i => Y i.succ)
    ext i j
    refine Fin.cases ?_ (fun i => ?_) i
    · simp only [Matrix.mul_apply, transpose_apply, Fin.sum_univ_succ,
        choleskyBackward_zero, choleskyBackward_succ]
      field_simp [hdiag 0]
      ring
    · have he := congrFun (congrFun ht i) j
      simpa [Matrix.mul_apply, Fin.sum_univ_succ, hz] using he

theorem choleskyForward_recurrence {n r : ℕ} (L : Covariance n)
    (hLower : ∀ i k, i < k → L i k = 0) (hdiag : ∀ i, L i i ≠ 0)
    (B : Matrix (Fin n) (Fin r) ℝ) (i : Fin n) (j : Fin r) :
    choleskyForward L B i j = forwardSubstitutionStep L B (choleskyForward L B) i j := by
  unfold forwardSubstitutionStep
  apply (eq_div_iff (hdiag i)).mpr
  have h := congrFun (congrFun (choleskyForward_equation L hLower hdiag B) i) j
  rw [lower_mul_entry hLower] at h
  linarith [mul_comm (L i i) (choleskyForward L B i j)]

theorem choleskyBackward_recurrence {n r : ℕ} (L : Covariance n)
    (hLower : ∀ i k, i < k → L i k = 0) (hdiag : ∀ i, L i i ≠ 0)
    (Y : Matrix (Fin n) (Fin r) ℝ) (i : Fin n) (j : Fin r) :
    choleskyBackward L Y i j = backwardSubstitutionStep L Y (choleskyBackward L Y) i j := by
  unfold backwardSubstitutionStep
  apply (eq_div_iff (hdiag i)).mpr
  have h := congrFun (congrFun (choleskyBackward_equation L hLower hdiag Y) i) j
  rw [transpose_lower_mul_entry hLower] at h
  linarith [mul_comm (L i i) (choleskyBackward L Y i j)]

def choleskySolve {n r : ℕ} (S : Covariance n) (B : Matrix (Fin n) (Fin r) ℝ) :
    Matrix (Fin n) (Fin r) ℝ :=
  let L := choleskyFactor S
  choleskyBackward L (choleskyForward L B)

theorem choleskySolve_equation {n r : ℕ} {S : Covariance n} (hS : S.PosDef)
    (B : Matrix (Fin n) (Fin r) ℝ) : S * choleskySolve S B = B := by
  have hd := fun i => ne_of_gt (choleskyFactor_diag_pos hS i)
  exact choleskySubstitutions_solve (choleskyFactor_factor hS) (choleskyFactor_lower S) hd
    (choleskyForward_recurrence _ (choleskyFactor_lower S) hd B)
    (choleskyBackward_recurrence _ (choleskyFactor_lower S) hd _)

theorem choleskySolve_rightSolve {n r : ℕ} {S : Covariance n} (hS : S.PosDef)
    (B : Matrix (Fin r) (Fin n) ℝ) : (choleskySolve S Bᵀ)ᵀ = rightSolve B S := by
  apply rightSolve_unique hS
  have h := congrArg Matrix.transpose (choleskySolve_equation hS Bᵀ)
  simpa [Matrix.transpose_mul, posSemidef_symmetric hS.posSemidef] using h

theorem choleskySolve_unique {n r : ℕ} {S : Covariance n} (hS : S.PosDef)
    {B X : Matrix (Fin n) (Fin r) ℝ} (hX : S * X = B) : X = choleskySolve S B := by
  have h := congrArg Matrix.transpose hX
  have ht : Xᵀ * S = Bᵀ := by
    simpa [Matrix.transpose_mul, posSemidef_symmetric hS.posSemidef] using h
  have hsame := (rightSolve_unique hS ht).trans (choleskySolve_rightSolve hS Bᵀ).symm
  simpa using congrArg Matrix.transpose hsame

end
end FormalESKF.ESKF
