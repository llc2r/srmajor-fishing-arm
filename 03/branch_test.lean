open OMA.R_oeis_a308394_R1 in
theorem audited_base_two (N : ℕ) (pos : 0 < N) :
    (∃ a q b : ℕ, Nat.Prime q ∧ 2 < q ∧ 0 < a ∧ 0 < b ∧
      N = 2^a - 2 ∧ N = q^b - q) ↔ N = 6 := by
  constructor
  · rintro ⟨a,q,b,hq,hlt,ha,hb,ea,eb⟩
    obtain ⟨r,hr,er⟩ := factor_rep ha pos ea
    obtain ⟨s,hs,es⟩ := factor_rep hb pos eb
    have hd : q ∣ 2*(2^r-1) := er ▸ (es ▸ dvd_mul_right q (q^s-1) : q ∣ N)
    have hnd : ¬ q ∣ 2 := fun h => hlt.not_ge (Nat.le_of_dvd (by decide) h)
    obtain ⟨h,eh⟩ := (hq.dvd_mul.mp hd).resolve_left hnd
    have big := Nat.one_le_pow r 2 (by decide)
    have big' := Nat.one_le_pow s q hq.pos
    have left : 2^r = q*h+1 := by omega
    have val : N = 2*q*h := by rw [er,eh]; ring
    have ee : q*(q^s-1)=q*(2*h) := by rw [← es,val]; ring
    have right : q^s=2*h+1 := by
      have := Nat.eq_of_mul_eq_mul_left hq.pos ee
      omega
    have hh : 0 < h := by
      by_contra! h0
      simp [show h=0 by omega] at val
      omega
    by_cases hu : h=1
    · subst h
      have low : q ≤ q^s := by
        simpa using Nat.pow_le_pow_right hq.pos (show 1 ≤ s by omega)
      omega
    · exact (OMA.solution q r s h hq (two_base_residue hq hlt hh left right)
        (by omega) hr hs left right).elim
  · rintro rfl
    exact ⟨3,3,2,by decide,by decide,by decide,by decide,by decide,by decide⟩

#print axioms audited_base_two
#check audited_base_two

