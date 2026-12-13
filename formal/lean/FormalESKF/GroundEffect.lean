/-
formal-eskf is freely redistributable under the BSD 3-Clause License.
See the file "LICENSE" for information on usage and redistribution of this
file.

SPDX-License-Identifier: BSD-3-Clause
-/
import FormalESKF.RingBuffer

/-! Ground-event counting and selection composition. The list contains the
active history only. Typed C++ steps separately establish storage, unsigned
arithmetic and policy publication; this file is not a C++ translation. -/
namespace FormalESKF.Runtime.GroundEffect

def fresh {α : Type} (time : α → ℕ) (horizon age : ℕ) (a : α) : Prop :=
  time a ≤ horizon ∧ horizon - time a < age

instance {α : Type} (time : α → ℕ) (horizon age : ℕ) (a : α) :
    Decidable (fresh time horizon age a) := inferInstanceAs (Decidable (_ ∧ _))

def eligibleCount {α : Type} (time : α → ℕ) (horizon age : ℕ) (xs : List α) : ℕ :=
  (xs.filter fun a => decide (fresh time horizon age a)).length

def expiredCount {α : Type} (time : α → ℕ) (horizon age : ℕ) (xs : List α) : ℕ :=
  (xs.filter fun a => decide (time a ≤ horizon ∧ age ≤ horizon - time a)).length

/-- Mathematical counter loop, including the uint64 expired-counter wrap. -/
def countLoop {α : Type} (time : α → ℕ) (horizon age : ℕ) :
    List α → ℕ → ℕ → ℕ × ℕ
  | [], eligible, expired => (eligible, expired)
  | a :: rest, eligible, expired =>
      if time a ≤ horizon then
        if horizon - time a < age then
          countLoop time horizon age rest (eligible + 1) expired
        else countLoop time horizon age rest eligible ((expired + 1) % 2 ^ 64)
      else countLoop time horizon age rest eligible expired

theorem eligibleCount_le {α : Type} (time : α → ℕ) (horizon age : ℕ) (xs : List α) :
    eligibleCount time horizon age xs ≤ xs.length := by
  exact List.length_filter_le _ _

theorem eligibleCount_pos_iff {α : Type} (time : α → ℕ) (horizon age : ℕ) (xs : List α) :
    0 < eligibleCount time horizon age xs ↔ ∃ a ∈ xs, fresh time horizon age a := by
  simp [eligibleCount, List.length_filter_pos_iff]

theorem eligibleCount_reverse {α : Type} (time : α → ℕ) (horizon age : ℕ) (xs : List α) :
    eligibleCount time horizon age xs.reverse = eligibleCount time horizon age xs := by
  simp [eligibleCount, List.filter_reverse]

/-- Starting from zero, the eligibility accumulator never exceeds capacity. -/
theorem countLoop_result {α : Type} (time : α → ℕ) (horizon age : ℕ) (xs : List α)
    (eligible expired : ℕ) (he : expired < 2 ^ 64) :
    countLoop time horizon age xs eligible expired =
      (eligible + eligibleCount time horizon age xs,
       (expired + expiredCount time horizon age xs) % 2 ^ 64) := by
  induction xs generalizing eligible expired with
  | nil =>
    simp only [countLoop, eligibleCount, expiredCount, List.filter_nil, List.length_nil, Nat.add_zero]
    exact congrArg (fun x => (eligible, x)) (Nat.mod_eq_of_lt he).symm
  | cons a rest ih =>
    by_cases hp : time a ≤ horizon
    · by_cases hf : horizon - time a < age
      · simpa [countLoop, hp, hf, eligibleCount, expiredCount, fresh, Nat.not_le.mpr hf,
          Nat.add_assoc, Nat.add_comm, Nat.add_left_comm] using ih (eligible + 1) expired he
      · have he' : (expired + 1) % 2 ^ 64 < 2 ^ 64 := Nat.mod_lt _ (by norm_num)
        simpa [countLoop, hp, hf, eligibleCount, expiredCount, fresh, Nat.le_of_not_gt hf,
          Nat.add_assoc, Nat.add_comm, Nat.add_left_comm] using
          ih eligible ((expired + 1) % 2 ^ 64) he'
    · simpa [countLoop, hp, eligibleCount, expiredCount, fresh] using ih eligible expired he

/-- An ordered suffix starting in the future contributes no counts. If it is
the entire history, searching from the newest end would retire nothing. -/
theorem future_suffix {α : Type} (time : α → ℕ) (horizon age : ℕ)
    (a : α) (xs : List α) (eligible expired : ℕ)
    (hs : (a :: xs).Pairwise fun x y => time x ≤ time y) (hf : horizon < time a) :
    countLoop time horizon age (a :: xs) eligible expired = (eligible, expired) ∧
    (Ring.search time horizon (a :: xs).reverse).candidate = none ∧
    (Ring.search time horizon (a :: xs).reverse).removed = 0 := by
  have future : ∀ x ∈ a :: xs, horizon < time x := by
    intro x hx
    rcases List.mem_cons.mp hx with rfl | hx
    · exact hf
    · exact lt_of_lt_of_le hf ((List.pairwise_cons.mp hs).1 x hx)
  have noMatch := (Ring.search_none_iff time horizon (a :: xs).reverse).mpr
    (fun x hx => future x (List.mem_reverse.mp hx))
  refine ⟨?_, noMatch, Ring.search_none_removed _ _ _ noMatch⟩
  suffices ∀ ys : List α, (∀ x ∈ ys, horizon < time x) →
      countLoop time horizon age ys eligible expired = (eligible, expired) from this _ future
  intro ys
  induction ys with
  | nil => intro _; rfl
  | cons y rest ih =>
    intro later
    simpa only [countLoop, if_neg (Nat.not_le.mpr (later y (by simp)))] using
      ih (fun x hx => later x (List.mem_cons_of_mem _ hx))

/-- In newest-first ordered history, the first nonfuture event is fresh exactly
when any event in that history is fresh. An expired newest match ends search. -/
theorem selected_iff_fresh {α : Type} (time : α → ℕ) (horizon age : ℕ) (old : α)
    (xs : List α) (hs : xs.Pairwise fun a b => time b ≤ time a) :
    (Ring.publish time horizon age old (Ring.search time horizon xs).candidate).1 = true ↔
      ∃ a ∈ xs, fresh time horizon age a := by
  induction xs with
  | nil => simp [Ring.search, Ring.publish]
  | cons a rest ih =>
    obtain ⟨hhead, htail⟩ := List.pairwise_cons.mp hs
    by_cases hp : time a ≤ horizon
    · by_cases hf : horizon - time a < age
      · simp only [Ring.search, hp, ↓reduceIte, Ring.publish, hf]
        exact iff_of_true True.intro ⟨a, by simp, hp, hf⟩
      · have hnone : ¬ ∃ b ∈ a :: rest, fresh time horizon age b := by
          rintro ⟨b, hb, hbp, hbf⟩
          rcases List.mem_cons.mp hb with rfl | hb
          · exact hf hbf
          · have hba := hhead b hb
            omega
        constructor
        · intro h
          simp [Ring.search, hp, Ring.publish, hf] at h
        · intro h
          exact False.elim (hnone h)
    · simpa [Ring.search, hp, fresh, List.mem_cons] using ih htail

/-- This is the premise used by the C++ publication suffix before subtracting
one from eligible. It follows from the two loops, not from assumed success. -/
theorem selected_iff_positive_count {α : Type} (time : α → ℕ) (horizon age : ℕ) (old : α)
    (xs : List α) (hs : xs.Pairwise fun a b => time b ≤ time a) :
    (Ring.publish time horizon age old (Ring.search time horizon xs).candidate).1 = true ↔
      0 < eligibleCount time horizon age xs := by
  rw [selected_iff_fresh time horizon age old xs hs, eligibleCount_pos_iff]

theorem eligibility_fits {α : Type} (time : α → ℕ) (horizon age : ℕ) (xs : List α)
    (hc : xs.length ≤ 64) : eligibleCount time horizon age xs ≤ 64 :=
  le_trans (eligibleCount_le time horizon age xs) hc

/-- Admission supplies an event newer than every retained event. Ring insertion
either appends it or first drops the overwritten oldest entry. -/
theorem ordered_enqueue {α : Type} (time : α → ℕ) (xs : List α) (value : α) (removed : ℕ)
    (hs : xs.Pairwise fun a b => time a ≤ time b)
    (hv : ∀ a ∈ xs, time a ≤ time value) :
    (xs.drop removed ++ [value]).Pairwise fun a b => time a ≤ time b := by
  rw [List.pairwise_append]
  refine ⟨hs.drop, by simp, ?_⟩
  intro a ha b hb
  have hb' : b = value := by simpa using hb
  subst b
  exact hv a (List.mem_of_mem_drop ha)

/-- Retiring an oldest prefix preserves the ordering needed by the next update. -/
theorem ordered_retirement {α : Type} (time : α → ℕ) (xs : List α) (removed : ℕ)
    (hs : xs.Pairwise fun a b => time a ≤ time b) :
    (xs.drop removed).Pairwise fun a b => time a ≤ time b := hs.drop

theorem newest_first_order {α : Type} (time : α → ℕ) (xs : List α)
    (hs : xs.Pairwise fun a b => time a ≤ time b) :
    xs.reverse.Pairwise (fun a b => time b ≤ time a) := by
  simpa only [List.pairwise_reverse] using hs

end FormalESKF.Runtime.GroundEffect
