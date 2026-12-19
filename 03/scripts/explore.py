#!/usr/bin/env python3
"""Numerical & structural exploration for oeis-a308394.R1.H1.R1.H1 & R1.H1.R2.H1.

Target system:
  q prime, q % 8 == 3, q != c^2 + 2, h > 1, r > 0, s > 0,
  2^r = q * h + 1,   q^s = 2 * h + 1.
Equivalently (eliminating h):
  q^(s+1) - 2^(r+1) = q - 2.
"""
import math

def is_prime(n: int) -> bool:
    if n < 2:
        return False
    if n % 2 == 0:
        return n == 2
    d = 3
    while d * d <= n:
        if n % d == 0:
            return False
        d += 2
    return True

def is_square(n: int) -> bool:
    if n < 0:
        return False
    r = math.isqrt(n)
    return r * r == n

def main():
    print("=== 1. Brute-force check of 2^r = q*h + 1 and q^s = 2*h + 1 ===")
    # Check all r <= 200 and small primes q ≡ 3 (mod 8)
    hits = []
    for q in range(3, 20000, 8):
        if not is_prime(q):
            continue
        # q^(s+1) - q + 2 = 2^(r+1)
        val = q
        for s in range(1, 40, 2):
            val_next = val * q  # q^(s+1)
            lhs = val_next - q + 2
            if lhs > 0 and (lhs & (lhs - 1)) == 0:
                r = lhs.bit_length() - 2
                h = (q**s - 1) // 2
                hits.append((q, r, s, h, is_square(q - 2)))
            val = val_next * q
            if val_next > 10**60:
                break
    print(f"Solutions found (q < 20000, odd s, q^(s+1) <= 10^60): {hits}")
    print("Expected ONLY (q=3, r=2, s=1, h=1, q-2=1^2), which has h = 1 (excluded by 1 < h).")

    print("\n=== 2. Verify elementary modular / structural reductions ===")
    print("  - From 2^r = q*h + 1 (r>=1, q odd): h is odd.")
    print("  - From q^s = 2*h + 1 == 3 (mod 4) and q == 3 (mod 4): s is odd (write s+1 = 2t).")
    print("  - Eliminating h: q^(2t) - 2^(r+1) = q - 2.")
    print("  - If r is odd (r+1 = 2m): (q^t - 2^m)(q^t + 2^m) = q - 2, impossible since q^t + 2^m >= q + 2 > q - 2.")
    print("    Hence r = 2k is EVEN (with k >= 2 since h > 1, q >= 3 => 2^r >= 7 => r >= 4).")
    print("  - Mod 3 check (for q > 3): q^(2t) == 1 (mod 3) and 2^(2k+1) == 2 (mod 3) => 1 - 2 == q - 2 (mod 3) => q == 1 (mod 3).")
    print("    Combined with q == 3 (mod 8): EVERY candidate q > 3 satisfies q == 19 (mod 24)!")
    print("  - Factoring 2^(2k) - 1 = (2^k - 1)(2^k + 1) = q * h:")
    print("    Case A: 2^k - 1 = q*u  => h = u(qu+2) => q^s = 2qu^2 + 4u + 1 => q | 4u+1 => 4u+1 = m*q => q^(s-1) = 2u^2 + m >= 3 => s >= 3.")
    print("    Case B: 2^k + 1 = q*u  => h = u(qu-2) => q^s = 2qu^2 - 4u + 1 => q | 4u-1 => 4u-1 = m*q => q^(s-1) = 2u^2 - m.")
    print("      If s=1 then m = 2u^2 - 1, so 4u - 1 = q(2u^2 - 1) >= 3(2u^2 - 1), impossible for u > 1 (u=1 gives q=3, h=1).")
    print("    Hence s >= 3 (odd), i.e., t >= 2 in BOTH cases!")

    print("\n=== 3. Check 2-adic / q-adic congruence chain for small primes q == 19 (mod 24) ===")
    for q in [19, 43, 67, 139, 163, 211]:
        # ord_q(2)
        ord2 = 1
        cur = 2 % q
        while cur != 1:
            cur = (cur * 2) % q
            ord2 += 1
        # Check v_2(q^2 - q + 2) etc.
        v2_s1 = ((q**2 - q + 2) & -(q**2 - q + 2)).bit_length() - 1
        v2_s3 = ((q**4 - q + 2) & -(q**4 - q + 2)).bit_length() - 1
        print(f"  q={q:3d} (q-2={q-2:3d}, sq={is_square(q-2)}): ord_q(2)={ord2:3d}, (q-1)/ord={((q-1)//ord2)}, v2(q^2-q+2)={v2_s1}, v2(q^4-q+2)={v2_s3}")

if __name__ == "__main__":
    main()
