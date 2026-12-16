/- SPDX-License-Identifier: BSD-3-Clause -/
import Mathlib.Data.ZMod.Basic

/-! Natural-number models of admitted runtime events. A monotone clock
precondition is explicit wherever subtraction represents elapsed time.
The producer of each event and the corresponding C++ branches require
separate checks. -/
namespace FormalESKF.Runtime

/-- The enabled, new-sample branch of the magnetic startup counter.
Changes of device or calibration clear the count before this branch. -/
def magneticSamples : ℕ → ℕ → ℕ
  | count, 0 => count
  | count, n + 1 =>
    let old := magneticSamples count n
    if old < 4 then old + 1 else old

theorem magneticSamples_saturated (count n : ℕ) (hc : count ≤ 4) :
    magneticSamples count n = min 4 (count + n) := by
  induction n with
  | zero => simp [magneticSamples, min_eq_right hc]
  | succ n ih =>
    rw [magneticSamples, ih]
    split <;> omega

/-- A positive clip count decays even on a clipped sample at the limit. -/
def clippingCount (count limit : ℕ) (clipped : Bool) : ℕ :=
  if clipped && decide (count < limit) then count + 1 else count - 1

theorem clippingCount_range (n limit : ℕ) (clipped : Bool) (h : n ≤ limit) :
    clippingCount n limit clipped ≤ limit := by
  unfold clippingCount
  split
  · rename_i hclip
    simp at hclip
    omega
  · omega

theorem clippingCount_at_limit (limit : ℕ) (h : 2 ≤ limit) :
    clippingCount limit limit true < limit ∧ limit / 2 ≤ clippingCount limit limit true := by
  simp [clippingCount]
  omega

/-- Bias stability earns only uninterrupted intervals. A pause clears the
previous eligible timestamp while preserving the accrued duration. -/
def eligibleDuration (cap accrued previous now : ℕ) : ℕ :=
  if previous = 0 then accrued else accrued + min (now - previous) (cap - accrued)

theorem eligibleDuration_exact {cap accrued previous now : ℕ}
    (hc : accrued ≤ cap) (hp : 0 < previous) (ht : previous ≤ now) :
    eligibleDuration cap accrued previous now = min cap (accrued + (now - previous)) := by
  unfold eligibleDuration
  split <;> omega

theorem eligibleDuration_pause (cap accrued now : ℕ) :
    eligibleDuration cap accrued 0 now = accrued := by
  simp [eligibleDuration]

theorem eligibleDuration_stable {cap accrued previous now : ℕ}
    (hc : accrued ≤ cap) (hp : 0 < previous) (ht : previous ≤ now) (hl : 10000000 < cap) :
    10000000 < eligibleDuration cap accrued previous now ↔
      previous + 10000000 < now + accrued := by
  rw [eligibleDuration_exact hc hp ht]
  omega

/-- Start, successful measurement and successful reset are separate clocks.
An attempted or rejected update cannot replace any of these clocks. -/
def gnssExpired (start fused reset now duration : ℕ) : Prop :=
  let progress := max (max start fused) reset
  progress = 0 ∨ duration < now - progress

theorem gnssExpired_all (start fused reset now duration : ℕ)
    (hs : start ≤ now) (hf : fused ≤ now) (hr : reset ≤ now) :
    gnssExpired start fused reset now duration ↔
      (start = 0 ∧ fused = 0 ∧ reset = 0) ∨
      (start + duration < now ∧ fused + duration < now ∧ reset + duration < now) := by
  unfold gnssExpired
  omega

/-- Availability has an exclusive age limit, unlike GNSS group expiry. -/
def freshOutput (sample now age : ℕ) : Prop := sample ≤ now ∧ now - sample < age

theorem freshOutput_window (sample now age : ℕ) :
    freshOutput sample now age ↔ sample ≤ now ∧ now < sample + age := by
  unfold freshOutput
  omega

theorem freshOutput_no_revival {sample now later age : ℕ} (h : sample ≤ now)
    (expired : ¬freshOutput sample now age) (hm : now ≤ later) :
    ¬freshOutput sample later age := by
  unfold freshOutput at *
  omega

/-- Configuration gates optional GNSS checks. Invalid data or an invalid
fix remain unconditional reasons for rejection under every mask. -/
def gnssReject {ι : Type} (invalid badFix : Prop) (fail enabled : ι → Prop) : Prop :=
  invalid ∨ badFix ∨ ∃ i, fail i ∧ enabled i

theorem gnssReject_mask {ι : Type} (invalid badFix : Prop) (fail enabled : ι → Prop) :
    ¬gnssReject invalid badFix fail enabled ↔
      ¬invalid ∧ ¬badFix ∧ ∀ i, enabled i → ¬fail i := by
  unfold gnssReject
  grind

theorem gnssReject_monotone {ι : Type} {invalid badFix : Prop} {fail a b : ι → Prop}
    (h : ∀ i, a i → b i) (rejected : gnssReject invalid badFix fail a) :
    gnssReject invalid badFix fail b := by
  unfold gnssReject at *
  grind

/-- Counts from record, including rolled-back fusions as failed attempts.
A check with no attempt leaves all four attempt totals unchanged. Wrap at
the unsigned counter width, independently of the enclosing snapshot. -/
inductive DiagnosticEvent where
  | check | corrected | rejected | failed | rolledBack

abbrev Counter := ZMod (2^64)

structure Attempts where
  total : Counter
  corrected : Counter
  rejected : Counter
  failed : Counter

def Attempts.record (s : Attempts) : DiagnosticEvent → Attempts
  | .check => s
  | .corrected => { s with total := s.total + 1, corrected := s.corrected + 1 }
  | .rejected => { s with total := s.total + 1, rejected := s.rejected + 1 }
  | .failed | .rolledBack => { s with total := s.total + 1, failed := s.failed + 1 }

theorem Attempts.accounted (s : Attempts) (events : List DiagnosticEvent)
    (h : s.total = s.corrected + s.rejected + s.failed) :
    let result := events.foldl Attempts.record s
    result.total = result.corrected + result.rejected + result.failed := by
  induction events generalizing s with
  | nil => exact h
  | cons event rest ih =>
    simp only [List.foldl_cons]
    apply ih
    cases event <;> simp [Attempts.record, h, add_comm, add_left_comm, add_assoc]

end FormalESKF.Runtime
