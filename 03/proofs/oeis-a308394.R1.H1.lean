import OMAReductions.R_oeis_a308394_R1
import Mathlib

/- An elementary descent for the full base-two branch of OEIS A308394 (R1.H1).
   See R. Scott, J. Number Theory 44 (1993), 153-165, Theorem 3.
   For q > 3 the two representations q = (q - 2) + 2 and q^(2t) = (q - 2) + 2 y^2
   use the same positive binary quadratic form; q = 3 is excluded directly via
   (3^t - 1)(3^t + 1) = 2^(r + 1). -/

namespace A308394

/-- Remove a factor of q^2 while preserving integral representability. -/
private lemma descend {q n x y : ℤ} (hp : Prime q) (hodd : ¬ q ∣ 2)
    (h : (q - 2) * x ^ 2 + 2 * y ^ 2 = q ^ 2 * n) :
    ∃ u v : ℤ, (q - 2) * u ^ 2 + 2 * v ^ 2 = n := by
  have hd : q ∣ 2 * ((y - x) * (y + x)) := by
    refine ⟨q * n - x ^ 2, ?_⟩
    linear_combination h
  -- Change the sign of y if needed so that it agrees with x modulo q.
  obtain ⟨b, hb, hdif⟩ : ∃ b : ℤ, b ^ 2 = y ^ 2 ∧ q ∣ b - x := by
    rcases hp.dvd_or_dvd ((hp.dvd_or_dvd hd).resolve_left hodd) with hm | hp'
    · exact ⟨y, rfl, hm⟩
    · obtain ⟨d, hd⟩ := hp'
      exact ⟨-y, neg_sq y, -d, by linear_combination -hd⟩
  obtain ⟨z, hz⟩ := hdif
  have hb' : b = x + q * z := by linear_combination hz
  rw [← hb, hb'] at h
  have he : x * (x + 4 * z) + 2 * q * z ^ 2 = q * n := by
    apply mul_left_cancel₀ hp.ne_zero
    linear_combination h
  have hd' : q ∣ x * (x + 4 * z) := by
    refine ⟨n - 2 * z ^ 2, ?_⟩
    linear_combination he
  -- Divide both coordinates by q, or use the second factor to set w = (x + 4z)/q.
  rcases hp.dvd_or_dvd hd' with hx | hw
  · obtain ⟨a, rfl⟩ := hx
    refine ⟨a, a + z, ?_⟩
    apply mul_left_cancel₀ hp.ne_zero
    linear_combination he
  · obtain ⟨w, hw⟩ := hw
    refine ⟨w, z - w, ?_⟩
    apply mul_left_cancel₀ hp.ne_zero
    linear_combination he - (x + q * w) * hw

/-- The form cannot represent 1, hence cannot represent an even power of q. -/
private lemma no_even_power {q : ℤ} (hp : Prime q) (hodd : ¬ q ∣ 2) (hq : 3 < q)
    (t : ℕ) (x y : ℤ) (h : (q - 2) * x ^ 2 + 2 * y ^ 2 = q ^ (2 * t)) : False := by
  induction t generalizing x y with
  | zero =>
    norm_num at h
    by_cases hx : x = 0
    · rw [hx] at h
      norm_num at h
      omega
    · have hpos : 1 ≤ x ^ 2 := by
        have := sq_pos_of_ne_zero hx
        omega
      nlinarith [sq_nonneg y]
  | succ t ih =>
    rw [Nat.mul_succ, pow_add, mul_comm (q ^ (2 * t))] at h
    obtain ⟨u, v, huv⟩ := descend hp hodd h
    exact ih u v huv

/-- Odd h forces s odd. Eliminate h and write the new exponent as 2t. -/
private lemma eliminate {q r s h : ℕ} (hq8 : q % 8 = 3) (hr : 0 < r)
    (e : 2 ^ r = q * h + 1) (f : q ^ s = 2 * h + 1) :
    ∃ t : ℕ, 0 < t ∧ q ^ (2 * t) + 2 = 2 ^ (r + 1) + q := by
  have hpar : h % 2 = 1 := by
    have h2 : 2 ∣ 2 ^ r := dvd_pow_self 2 hr.ne'
    rw [e, Nat.dvd_iff_mod_eq_zero, Nat.add_mod, Nat.mul_mod,
      show q % 2 = 1 by omega, one_mul] at h2
    omega
  have hs : s % 2 = 1 := by
    by_contra hs'
    have hsq : q ^ 2 % 4 = 1 := by
      rw [Nat.pow_mod, show q % 4 = 3 by omega]
    have hmod : q ^ s % 4 = 1 := by
      rw [show s = 2 * (s / 2) by omega, pow_mul, Nat.pow_mod, hsq, one_pow]
      decide
    rw [f] at hmod
    omega
  refine ⟨(s + 1) / 2, by omega, ?_⟩
  rw [show 2 * ((s + 1) / 2) = s + 1 by omega, pow_succ, pow_succ, e, f]
  ring

private lemma even_case {q r t : ℕ} (hp : q.Prime) (hq : 3 < q) (hr : r % 2 = 0)
    (h : q ^ (2 * t) + 2 = 2 ^ (r + 1) + q) : False := by
  have hodd : ¬ (q : ℤ) ∣ 2 := by
    intro hd
    have hd' : q ∣ 2 := by exact_mod_cast hd
    have := Nat.le_of_dvd (by decide : 0 < 2) hd'
    omega
  have he : (q : ℤ) ^ (2 * t) + 2 = 2 ^ (r + 1) + q := by exact_mod_cast h
  rw [show r + 1 = r / 2 * 2 + 1 by omega, pow_succ, pow_mul] at he
  apply no_even_power (Nat.prime_iff_prime_int.mp hp) hodd (by omega) t 1 (2 ^ (r / 2))
  linear_combination -he

/-- If r is odd, both powers are squares and their gap is too small. -/
private lemma force_even {q r t : ℕ} (hq : 3 < q) (ht : 0 < t)
    (h : q ^ (2 * t) + 2 = 2 ^ (r + 1) + q) : r % 2 = 0 := by
  by_contra hodd
  let m := (r + 1) / 2
  have hm : m * 2 = r + 1 := by
    unfold m
    omega
  have hs : (q ^ t) ^ 2 - (2 ^ m) ^ 2 = q - 2 := by
    rw [← pow_mul, ← pow_mul, hm, mul_comm t]
    omega
  have hd : q ^ t + 2 ^ m ∣ q - 2 := by
    rw [← hs, Nat.sq_sub_sq]
    exact dvd_mul_right _ _
  have hle := Nat.le_of_dvd (by omega : 0 < q - 2) hd
  have hqt : q ≤ q ^ t := by
    simpa using Nat.pow_le_pow_right (by omega : 0 < q) ht
  exact (show q - 2 < q by omega).not_ge ((hqt.trans (Nat.le_add_right _ _)).trans hle)

/-- Exclude q = 3 when h > 1: (3^t + 1)(3^t - 1) = 2^(r + 1) forces t = 1, hence h = 1. -/
private lemma three_case {r s h : ℕ} (hh : 1 < h) (hr : 0 < r)
    (e : 2 ^ r = 3 * h + 1) (f : 3 ^ s = 2 * h + 1) : False := by
  obtain ⟨t, ht, he⟩ := eliminate (q := 3) (by decide) hr e f
  have ht2 : 2 ≤ t := by
    by_contra hlt
    have ht1 : t = 1 := by omega
    have h3 : 3 ^ (2 * t) = 9 := by rw [ht1]; norm_num
    have h2r : 2 ^ (r + 1) = 8 := by omega
    have hr2 : r = 2 := by
      rcases lt_trichotomy r 2 with h1 | h2 | h3'
      · have : 2 ^ (r + 1) ≤ 2 ^ 2 := Nat.pow_le_pow_right (by decide) (by omega)
        norm_num at this
        omega
      · exact h2
      · have : 2 ^ 4 ≤ 2 ^ (r + 1) := Nat.pow_le_pow_right (by decide) (by omega)
        norm_num at this
        omega
    rw [hr2] at e
    omega
  have h3t : 9 ≤ 3 ^ t := by
    have := Nat.pow_le_pow_right (by decide : 0 < 3) ht2
    norm_num at this
    exact this
  have hfac : (3 ^ t + 1) * (3 ^ t - 1) = 2 ^ (r + 1) := by
    rw [← Nat.sq_sub_sq, show (3 ^ t) ^ 2 = 3 ^ (2 * t) by rw [← pow_mul, mul_comm]]
    omega
  have hd1 : 3 ^ t - 1 ∣ 2 ^ (r + 1) := ⟨3 ^ t + 1, by rw [mul_comm]; exact hfac.symm⟩
  have hd2 : 3 ^ t + 1 ∣ 2 ^ (r + 1) := ⟨3 ^ t - 1, hfac.symm⟩
  obtain ⟨a, -, ha⟩ := (Nat.dvd_prime_pow Nat.prime_two).mp hd1
  obtain ⟨b, -, hb⟩ := (Nat.dvd_prime_pow Nat.prime_two).mp hd2
  have ha2 : 2 ≤ a := by
    by_contra hlt
    have : 2 ^ a ≤ 2 ^ 1 := Nat.pow_le_pow_right (by decide) (by omega)
    norm_num at this
    omega
  have hb2 : 2 ≤ b := by
    by_contra hlt
    have : 2 ^ b ≤ 2 ^ 1 := Nat.pow_le_pow_right (by decide) (by omega)
    norm_num at this
    omega
  have ha4 : 2 ^ a % 4 = 0 :=
    Nat.mod_eq_zero_of_dvd ((show (4 : ℕ) = 2 ^ 2 by norm_num) ▸ Nat.pow_dvd_pow 2 ha2)
  have hb4 : 2 ^ b % 4 = 0 :=
    Nat.mod_eq_zero_of_dvd ((show (4 : ℕ) = 2 ^ 2 by norm_num) ▸ Nat.pow_dvd_pow 2 hb2)
  omega

end A308394

theorem OMA.solution : OMA.R_oeis_a308394_R1.H1 := by
  intro q r s h hp hq8 hh hr _hs e f
  by_cases hq3 : q = 3
  · subst hq3
    exact A308394.three_case hh hr e f
  · have hq : 3 < q := by
      have := hp.two_le
      omega
    obtain ⟨t, ht, he⟩ := A308394.eliminate hq8 hr e f
    exact A308394.even_case hp hq (A308394.force_even hq ht he) he
