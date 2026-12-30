"""Draw demo/hostile.svg: the shoulder during the hostile run, with clamping and with the filter.

uv run --with mujoco==4.2.0 --with numpy demo/plot.py MENAGERIE_CHECKOUT
"""
import math
from run import SUB, here, hi, hostile, lo, trial

JOINT, FROM, TO = 1, 0, 8                       # shoulder_lift, seconds
W, H, L, R, T, B = 860, 420, 64, 150, 76, 54
TOP, BOTTOM = 30, -90
low, high = math.degrees(lo[JOINT]), math.degrees(hi[JOINT])
x = lambda s: L + (s - FROM) / (TO - FROM) * (W - L - R)
y = lambda a: T + (TOP - a) / (TOP - BOTTOM) * (H - T - B)
text = lambda px, py, s, extra='': f'<text x="{px:.1f}" y="{py:.1f}" {extra}>{s}</text>'
out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" font-family="system-ui, sans-serif" font-size="13" fill="#666666" role="img" '
       'aria-label="Shoulder lift angle over eight seconds. With clamping the arm repeatedly swings past both limits. With the filter it stays at or just past them.">',
       f'<rect width="{W}" height="{H}" fill="#ffffff"/>',
       text(L, 26, 'A controller swings the arm from one end to the other', 'font-size="16" font-weight="600" fill="#191919"')]
lines = [('clamp', '#f47230', 'Requests clamped to the limits'), ('filter', '#257de0', 'Requests filtered')]
px = L
for _, colour, name in lines:
    out += [f'<line x1="{px}" x2="{px + 18}" y1="47" y2="47" stroke="{colour}" stroke-width="2"/>', text(px + 25, 51.5, name)]
    px += 45 + 7.2 * len(name)
for a in (-90, -60, -30, 0, 30):
    out += [f'<line x1="{L}" x2="{W - R}" y1="{y(a):.1f}" y2="{y(a):.1f}" stroke="#ececec"/>', text(L - 8, y(a) + 4.5, f'{a}°'.replace('-', '−'), 'text-anchor="end"')]
for s in range(FROM, TO + 1, 2): out.append(text(x(s), H - B + 22, f'{s} s', 'text-anchor="middle"'))
for a, name in ((high, 'Upper limit'), (low, 'Lower limit')):
    out += [f'<line x1="{L}" x2="{W - R}" y1="{y(a):.1f}" y2="{y(a):.1f}" stroke="#666666" stroke-width="1.5" stroke-dasharray="6 4"/>',
            text(W - R + 8, y(a) + 4.5, f'{name}, {a:.1f}°'.replace('-', '−'))]
for mode, colour, _ in lines:
    trace = []; trial(hostile, mode, 0, trace)
    dt = 0.02 / SUB
    points = [(FROM + i * dt, p[JOINT]) for i, p in enumerate(trace) if i * dt <= TO][::2]
    out.append(f'<polyline fill="none" stroke="{colour}" stroke-width="2" stroke-linejoin="round" stroke-linecap="round" points="'
               + ' '.join(f'{x(s):.1f},{y(a):.1f}' for s, a in points) + '"/>')
out += [text(L, H - 8, 'Angle of the shoulder lift joint, simulated SO-101 arm.', 'font-size="12"'), '</svg>']
(here / 'hostile.svg').write_text('\n'.join(out) + '\n')
