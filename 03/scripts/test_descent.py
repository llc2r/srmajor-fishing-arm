"""Small exact-integer checks for both branches of the descent."""
from math import isqrt

def test(q):
    def form(x, y):
        return (q - 2)*x*x + 2*y*y
    counts = [0, 0]
    for x in range(-100, 101):
        for y in range(-100, 101):
            n, rem = divmod(form(x, y), q*q)
            if rem:
                continue
            b = y if (y - x) % q == 0 else -y
            z, rem = divmod(b - x, q)
            assert rem == 0 and form(x, b) == form(x, y)
            assert x*(x + 4*z) + 2*q*z*z == q*n
            if x % q == 0:
                counts[0] += 1
                assert form(x//q, b//q) == n
            else:
                w, rem = divmod(x + 4*z, q)
                counts[1] += 1
                assert rem == 0 and form(w, z-w) == n
    return counts

totals = [0, 0]
for p in range(5, 201, 2):
    if all(p % d for d in range(2, isqrt(p)+1)):
        totals = [a+b for a,b in zip(totals, test(p))]
print('Primes from 5 to 200, x,y in [-100,100]')
print('q divides x:', totals[0], 'other branch:', totals[1])
assert all(totals)
print('All descent identities passed.')
