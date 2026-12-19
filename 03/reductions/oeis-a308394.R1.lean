import OMAStatements.S_oeis_a308394

namespace OMA.R_oeis_a308394_R1
open OMA.S_oeis_a308394

/-- Exclude nonunit cofactors in the remaining residue class for base two. -/
def H1 : Prop := ∀ q r s h : ℕ, q.Prime → q % 8 = 3 → 1 < h →
    0 < r → 0 < s → 2^r = q*h+1 → q^s = 2*h+1 → False

/-- Uniqueness in the coupled predecessor equations for odd prime bases. -/
def H2 : Prop := ∀ p q r s h : ℕ, p.Prime → q.Prime → 2 < p → p < q →
    1 < h → Even h → 0 < r → 0 < s → p^r = q*h+1 → q^s = p*h+1 →
    p*q*h = 2184

lemma factor_rep {p a N : ℕ} (ha : 0 < a) (hN : 0 < N)
    (e : N = p^a-p) : ∃ r : ℕ, 0 < r ∧ N = p*(p^r-1) := by
  obtain ⟨r,rfl⟩ := Nat.exists_eq_succ_of_ne_zero ha.ne'
  refine ⟨r,?_,?_⟩
  · by_contra! h
    have : r=0 := by omega
    simp [this] at e
    omega
  · simpa [pow_succ, Nat.mul_sub, Nat.mul_comm] using e

lemma two_base_residue {q r s h : ℕ} (hq : q.Prime) (lt : 2 < q) (hh : 0 < h)
    (e : 2^r = q*h+1) (e' : q^s = 2*h+1) : q % 8 = 3 := by
  have big : 2 ≤ r := by
    by_contra! small
    have hqh := Nat.le_mul_of_pos_right q hh
    interval_cases r <;> norm_num at e <;> omega
  obtain ⟨d,hd⟩ := Nat.exists_eq_add_of_le big
  have hm : (2^(r+1))%8=0 := by
    rw [show r+1=3+d by omega, pow_add]
    simp
  have sum : q^(s+1)+2 = 2^(r+1)+q := by
    rw [pow_succ, pow_succ, e, e']
    ring
  have oddq := hq.eq_two_or_odd.resolve_left (by omega)
  have sq : q^2 % 8 = 1 := by
    rw [Nat.pow_mod]
    have hz : q%8=1 ∨ q%8=3 ∨ q%8=5 ∨ q%8=7 := by
      omega
    rcases hz with hz|hz|hz|hz <;> rw [hz] <;> decide
  have evenpow (k : ℕ) : q^(2*k)%8 = 1 := by
    induction k with
    | zero => simp
    | succ k ih =>
      rw [Nat.mul_succ, pow_add, Nat.mul_mod, ih, sq]
  have hmod := congrArg (· % 8) sum
  change (q^(s+1)+2)%8=(2^(r+1)+q)%8 at hmod
  rw [Nat.add_mod (2^(r+1)), hm, zero_add, Nat.mod_mod] at hmod
  by_cases hs : (s+1)%2=0
  · rw [show s+1=2*((s+1)/2) by omega, Nat.add_mod, evenpow] at hmod
    omega
  · have hodd : q^(s+1)%8=q%8 := by
      rw [show s+1=2*((s+1)/2)+1 by omega, pow_succ, Nat.mul_mod, evenpow]
      simp
    rw [Nat.add_mod, hodd] at hmod
    omega

lemma ordered (one : H1) (two : H2) {p q a b N : ℕ}
    (hp : p.Prime) (hq : q.Prime) (lt : p<q) (ha : 0<a) (hb : 0<b)
    (pos : 0<N) (ea : N=p^a-p) (eb : N=q^b-q) : N=6 ∨ N=2184 := by
  obtain ⟨r,hr,er⟩ := factor_rep ha pos ea
  obtain ⟨s,hs,es⟩ := factor_rep hb pos eb
  have hd : q ∣ p*(p^r-1) := er ▸ (es ▸ dvd_mul_right q (q^s-1) : q ∣ N)
  have hnd : ¬ q ∣ p := fun h => lt.not_ge (Nat.le_of_dvd hp.pos h)
  obtain ⟨h,eh⟩ := (hq.dvd_mul.mp hd).resolve_left hnd
  have ep := Nat.one_le_pow r p hp.pos
  have eq := Nat.one_le_pow s q hq.pos
  have left : p^r=q*h+1 := by omega
  have val : N=p*q*h := by rw [er,eh]; ring
  have ee : q*(q^s-1)=q*(p*h) := by rw [← es,val]; ring
  have right : q^s=p*h+1 := by
    have := Nat.eq_of_mul_eq_mul_left hq.pos ee
    omega
  have hh : 0<h := by
    by_contra! small
    simp [show h=0 by omega] at val
    omega
  by_cases hu : h=1
  · subst h
    simp only [Nat.mul_one] at val right left
    have qb : q ≤ q^s := by
      simpa using Nat.pow_le_pow_right hq.pos (show 1 ≤ s by omega)
    have succ : q=p+1 := by omega
    have pe := hp.eq_two_or_odd
    have qe := hq.eq_two_or_odd
    obtain h | hi := pe
    · subst p
      have : q=3 := by omega
      simp [val,this]
    · have := hp.two_le
      omega
  · by_cases p2 : p=2
    · subst p
      exact (one q r s h hq (two_base_residue hq lt hh left right) (by omega)
        hr hs left right).elim
    · right
      have op := hp.eq_two_or_odd.resolve_left p2
      have oq := hq.eq_two_or_odd.resolve_left (by have := hp.two_le; omega)
      have even : Even h := by
        have hi : p^r%2=1 := by rw [Nat.pow_mod, op]; simp
        have e := congrArg (·%2) left
        change p^r%2=(q*h+1)%2 at e
        rw [Nat.add_mod, Nat.mul_mod, oq, one_mul] at e
        exact ⟨h/2, by omega⟩
      exact val.trans (two p q r s h hp hq (by have := hp.two_le; omega) lt (by omega)
        even hr hs left right)

theorem main : H1 → H2 → type_of% @OMA.S_oeis_a308394.main := by
  intro one two N pos
  constructor
  · rintro ⟨p,a,q,b,hp,hq,ha,hb,ne,ea,eb⟩
    rcases lt_trichotomy p q with lt|h|lt
    · exact ordered one two hp hq lt ha hb pos ea eb
    · subst q
      have pa : p ≤ p^a := by simpa using Nat.pow_le_pow_right hp.pos ha
      have pb : p ≤ p^b := by simpa using Nat.pow_le_pow_right hp.pos hb
      have e := Nat.pow_right_injective hp.two_le (show p^a=p^b by omega)
      exact (ne (by rw [e])).elim
    · exact ordered one two hq hp lt hb ha pos eb ea
  · rintro (rfl|rfl)
    · exact ⟨2,3,3,2,by decide,by decide,by decide,by decide,by decide,by decide,by decide⟩
    · exact ⟨3,7,13,3,by decide,by decide,by decide,by decide,by decide,by decide,by decide⟩

end OMA.R_oeis_a308394_R1
