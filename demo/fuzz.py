"""Send the filter over 20,000 lines of wild requests and check every answer against the limits file."""
import random, subprocess
from pathlib import Path

here = Path(__file__).resolve().parent
rows = [l.split() for l in (here / 'so101.txt').read_text().splitlines() if l and l[0] != '#']
lo, hi, speed, accel, start = ([int(r[k]) for r in rows] for k in range(1, 6))
r = random.Random(7)
def field():
    if r.random() < 0.8: return str(r.choice([-1, 1]) * r.randint(0, 10 ** r.randint(5, 40)))
    return r.choice(['nan', '-inf', '', 'left', '1e9', '٣', '--5'])
lines = []
while len(lines) < 20000:                       # hold a request for a while, so the joints build up speed
    lines += [','.join(field() for _ in range(r.choice([6, 6, 6, 0, 3, 9])))] * r.randint(1, 60)
run = subprocess.run([here.parent / '.lake/build/bin/arm-limits', here / 'so101.txt'],
                     input='\n'.join(lines) + '\n', capture_output=True, text=True, check=True)
answers = [[int(x) for x in l.split(',')] for l in run.stdout.splitlines()]
assert len(answers) >= len(lines)
last, moved, fastest = start, [0] * len(rows), 0
for a in answers:
    step = [p - q for p, q in zip(a, last)]
    assert all(l <= p <= h for l, p, h in zip(lo, a, hi)), a
    assert all(abs(s) <= m for s, m in zip(step, speed)), step
    assert all(abs(s - t) <= m for s, t, m in zip(step, moved, accel)), (step, moved)
    last, moved, fastest = a, step, max(fastest, *map(abs, step))
assert moved == [0] * len(rows) and fastest == max(speed)
print(f'{len(answers)} answers, all inside the limits, and the arm ends standing still')
