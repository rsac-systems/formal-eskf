/-
formal-eskf is freely redistributable under the BSD 3-Clause License.
See the file "LICENSE" for information on usage and redistribution of this
file.

SPDX-License-Identifier: BSD-3-Clause
-/
import Mathlib.Tactic.Linarith
import Mathlib.Tactic.NormNum
import Mathlib.Tactic.SplitIfs

/-! Exact timing/capacity arithmetic. These theorems justify the integer
formula used by the C++ observer; ESBMC separately checks the production
operations and frames. This is not a machine-checked Lean-to-C++ translation. -/
namespace FormalESKF.Runtime.Timing

/-- Minimum number of whole sampling intervals covering a nonnegative lag. -/
def intervalCount (lag period : ℕ) : ℕ :=
  lag / period + if lag % period = 0 then 0 else 1

/-- An interval count is sufficient exactly when its duration covers the lag. -/
theorem intervalCount_le_iff (lag period count : ℕ) (hp : 0 < period) :
    intervalCount lag period ≤ count ↔ lag ≤ count * period := by
  have hd := Nat.div_add_mod lag period
  have hr := Nat.mod_lt lag hp
  unfold intervalCount
  split_ifs with hz
  · simp only [Nat.add_zero]
    constructor <;> intro h <;> nlinarith
  · have hzpos := Nat.pos_of_ne_zero hz
    constructor
    · intro h
      nlinarith
    · intro h
      by_contra hn
      have hcount : count ≤ lag / period := by omega
      have hmul := Nat.mul_le_mul_right period hcount
      nlinarith

/-- The chosen count covers the entire lag, including a partial last interval. -/
theorem intervalCount_covers (lag period : ℕ) (hp : 0 < period) :
    lag ≤ intervalCount lag period * period :=
  (intervalCount_le_iff lag period _ hp).mp (le_refl _)

/-- Every smaller count fails to cover the lag. -/
theorem intervalCount_minimal (lag period count : ℕ) (hp : 0 < period)
    (hc : count < intervalCount lag period) : count * period < lag := by
  have h := (intervalCount_le_iff lag period count hp).not
  omega

/-- At least one microsecond per interval bounds the count by the lag. -/
theorem intervalCount_le_lag (lag period : ℕ) (hp : 0 < period) :
    intervalCount lag period ≤ lag := by
  apply (intervalCount_le_iff lag period lag hp).mpr
  nlinarith

/-- The retained sample count adds the second endpoint of the first interval. -/
theorem endpoints_fit (lag period capacity : ℕ) :
    intervalCount lag period + 1 ≤ capacity ↔ intervalCount lag period < capacity := by
  omega

/-- Accepted uint32 lag and period bounds make the widened duration product safe. -/
theorem duration_fits_uint64 (lag period maximumPeriod : ℕ) (hp : 0 < period)
    (hl : lag ≤ 2 ^ 32 - 1) (hm : maximumPeriod ≤ 2 ^ 32 - 1) :
    intervalCount lag period * maximumPeriod < 2 ^ 64 := by
  have hc := intervalCount_le_lag lag period hp
  calc
    intervalCount lag period * maximumPeriod ≤ (2 ^ 32 - 1) * (2 ^ 32 - 1) :=
      Nat.mul_le_mul (le_trans hc hl) hm
    _ < 2 ^ 64 := by norm_num

/-- Adding period minus one before division implements the same ceiling. -/
theorem intervalCount_eq_shifted_div (lag period : ℕ) (hp : 0 < period) :
    intervalCount lag period = (lag + period - 1) / period := by
  apply Nat.le_antisymm
  · apply (intervalCount_le_iff lag period _ hp).mpr
    exact (Nat.le_mul_iff_le_left hp).mpr (le_refl _)
  · exact (Nat.le_mul_iff_le_left hp).mp (intervalCount_covers lag period hp)

/-- Effective observation count: round 3/2 of lag/period, with half ties upward. -/
def observationCount (lag period : ℕ) : ℕ := (3 * lag + period) / (2 * period)

/-- The exact integer brackets specify nearest rounding and its tie direction. -/
theorem observationCount_rounding (lag period : ℕ) (hp : 0 < period) :
    2 * observationCount lag period * period ≤ 3 * lag + period ∧
    3 * lag + period < 2 * (observationCount lag period + 1) * period := by
  have hpos : 0 < 2 * period := by omega
  constructor
  · simpa [observationCount, Nat.mul_assoc, Nat.mul_left_comm, Nat.mul_comm] using
      Nat.div_mul_le_self (3 * lag + period) (2 * period)
  · have h := (Nat.div_lt_iff_lt_mul hpos).mp
      (Nat.lt_succ_self ((3 * lag + period) / (2 * period)))
    simpa [observationCount, Nat.mul_assoc, Nat.mul_left_comm, Nat.mul_comm] using h

/-- An exact half step rounds to the next observation count. -/
theorem observationCount_half_up (lag period count : ℕ) (hp : 0 < period)
    (ht : 3 * lag = (2 * count + 1) * period) : observationCount lag period = count + 1 := by
  unfold observationCount
  apply Nat.div_eq_of_lt_le <;> nlinarith

/-- Reserved slots reduce the capacity available to cover the retention duration. -/
theorem reserved_slots_fit (lag period capacity reserved : ℕ) (hp : 0 < period)
    (hr : reserved ≤ capacity) :
    intervalCount lag period + reserved ≤ capacity ↔ lag ≤ (capacity - reserved) * period := by
  rw [← intervalCount_le_iff lag period (capacity - reserved) hp]
  omega

end FormalESKF.Runtime.Timing
