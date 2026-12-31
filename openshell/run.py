"""Carry a move that NVIDIA's robotics policy prover has approved down to the joints of a simulated SO-101 arm.

The prover checks where the tool head goes and how fast. A solver then turns that path into joint
angles, and the prover never sees them. This runs approved moves with and without arm-limits after the
solver, then sends the path the tool really took back to the prover.

Start their service first (see README.md), then:
uv run --with mujoco==4.2.0 --with mink==1.5.0 --with daqp==0.12.1 openshell/run.py MENAGERIE_CHECKOUT [OUT.json]
"""
import json, logging, math, random, subprocess, sys, tempfile, urllib.request
from pathlib import Path
import mink, mujoco, numpy as np

logging.disable(logging.WARNING)
root, API = Path(__file__).resolve().parent.parent, 'http://127.0.0.1:8787/api/'
model = mujoco.MjModel.from_xml_path(str(Path(sys.argv[1]) / 'robotstudio_so101/so101.xml'))
N, HAND, DT = 5, model.site('gripperframe').id, 0.02          # five joints move the hand, 50 ticks a second
SUB, MICRO = round(DT / model.opt.timestep), 1_000_000
names = [model.joint(j).name for j in range(N)]
lo, hi = model.jnt_range[:N, 0] + math.radians(3), model.jnt_range[:N, 1] - math.radians(3)

# ---- Their workcell is 2.6 m wide. At 0.12 of its size, an SO-101 can reach every point of it inside its limits.
SCALE, FRONT, PAN = 0.12, 0.16, 0.0388
def to_arm(p): return np.array([PAN + FRONT + SCALE * (0.85 - p[2]), -SCALE * p[0], SCALE * p[1]])
def to_cell(a): return [float(-a[1] / SCALE), float(a[2] / SCALE), float(0.85 - (a[0] - PAN - FRONT) / SCALE)]

# ---- Their service
def ask(route, body):
    return urllib.request.urlopen(urllib.request.Request(API + route, json.dumps(body).encode(), {'content-type': 'application/json'}))

def decide(action, **changes): return json.load(ask('decide', {**action, **changes}))

def demo_move():
    """Run their demo in its default mode, and return the move its executor was cleared to make."""
    session = json.load(ask('sessions', dict(seed=42, agent_mode='fixture')))['session_id']
    for line in urllib.request.urlopen(f'{API}sessions/{session}/events'):
        event = json.loads(line[5:]) if line.startswith(b'data:') else {}
        if event.get('kind') == 'execution_update' and event['action']: return event['action'], event['decision']

def random_moves(count, demo):
    """Moves through four to six random points that the prover approves, with a person near in half of them.
    Each keeps 0.1 m from the zone and the walls, which is 12 mm on this arm."""
    r, (zone,) = random.Random(0), demo['context']['restricted_zones']
    wider = {**zone, 'size': [s + 0.2 for s in zone['size']]}
    moves = []
    while len(moves) < count:
        path = [[r.uniform(a + 0.1, b - 0.1) for a, b in ((-1.35, 1.25), (0.02, 1.05), (-0.95, 0.85))] for _ in range(r.randint(4, 6))]
        action = {**demo, 'path': path, 'from': path[0], 'to': path[-1], 'speed_mps': r.uniform(0.08, 0.35),
                  'context': {**demo['context'], 'human_distance_m': 0.58 if len(moves) % 2 else 1.42}}
        # The prover looks at 33 points on each segment, so ask about short ones.
        fine = [[a + (b - a) * k / 64 for a, b in zip(p, q)] for p, q in zip(path, path[1:]) for k in range(64)] + [path[-1]]
        if decide(action, path=fine, context={**action['context'], 'restricted_zones': [wider]})['decision'].startswith('allow'):
            moves.append((action, decide(action)))
    return moves

# ---- The arm
def surface():
    """Points on the surface of every moving part: which part, and where on it. For each part these are the points
    furthest out in 200 directions, because no other point of a rigid part can be moving faster."""
    way = np.random.default_rng(0).normal(size=(200, 3))
    for g in range(model.ngeom):
        if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and model.geom_bodyid[g] >= model.jnt_bodyid[0]:
            mesh = model.geom_dataid[g]; first = model.mesh_vertadr[mesh]
            corners = model.mesh_vert[first:first + model.mesh_vertnum[mesh]]
            for p in corners[np.unique((corners @ way.T).argmax(0))]: yield g, p
parts, offsets = (np.array(x) for x in zip(*surface()))

def points(data):
    """Where the surface points and the hand are now. The hand is last."""
    turned = np.einsum('nij,nj->ni', data.geom_xmat[parts].reshape(-1, 3, 3), offsets)
    return np.vstack([data.geom_xpos[parts] + turned, data.site_xpos[HAND]])

def reach():
    """How far a point of the arm can ever be from each joint: the lengths between joints, laid end to end."""
    data = mujoco.MjData(model); mujoco.mj_forward(model, data)
    link = [min(b - model.jnt_bodyid[0], N - 1) for b in (*model.geom_bodyid[parts], model.site_bodyid[HAND])]
    now, far, beyond = points(data), np.zeros(N), 0.0
    for j in reversed(range(N)):
        own = max(math.dist(p, data.xanchor[j]) for p, l in zip(now, link) if l == j)
        beyond = max(own, math.dist(data.xanchor[j], data.xanchor[j + 1]) + beyond) if j < N - 1 else own
        far[j] = beyond
    return far
REACH = reach()

class Solver:
    """mink, the usual way to do this in MuJoCo: put the hand at a point, and point the gripper down if there's room."""
    def __init__(self, knows_limits):
        self.at, self.q = mink.Configuration(model), np.zeros(model.nq)
        self.place = mink.FrameTask('gripperframe', 'site', position_cost=1.0, orientation_cost=0.0)
        self.still = mink.PostureTask(model, cost=1e-3)
        self.down = mink.AxisAlignTask('gripperframe', 'site', axis=(1, 0, 0), cost=0.003)
        self.down.set_target(np.array([0, 0, -1.0]))
        # An empty list is mink's switch for leaving the joint limits out.
        self.limits = [mink.ConfigurationLimit(model, min_distance_from_limits=math.radians(3.2))] if knows_limits else []

    def hand(self, q):
        self.q[:N] = q; self.at.update(self.q)
        return self.at.data.site_xpos[HAND].copy()

    def __call__(self, q, target):
        self.hand(q); self.place.set_target(mink.SE3.from_translation(target)); self.still.set_target(self.q)
        v = mink.solve_ik(self.at, [self.place, self.still, self.down], DT, 'daqp', damping=1e-6, limits=self.limits)
        return self.at.integrate(v, DT)[:N]

class Filter:
    """The arm-limits program, with these joint speeds in radians a second."""
    def __init__(self, start, speeds, accel=10.0):
        self.file = tempfile.NamedTemporaryFile('w', suffix='.txt')
        for row in zip(names, lo, hi, speeds, start):
            self.file.write(f'{row[0]} {math.ceil(row[1] * MICRO)} {math.floor(row[2] * MICRO)} {math.floor(row[3] * DT * MICRO)} '
                            f'{math.floor(accel * DT * DT * MICRO)} {round(row[4] * MICRO)}\n')
        self.file.flush()
        self.program = subprocess.Popen([root / '.lake/build/bin/arm-limits', self.file.name], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def __call__(self, q):
        self.program.stdin.write(','.join(str(round(x * MICRO)) for x in q) + '\n'); self.program.stdin.flush()
        return np.array([int(x) for x in self.program.stdout.readline().split(',')]) / MICRO

    def close(self):
        """End the input, and return the braking positions that arm-limits sends last."""
        rest = self.program.communicate()[0]; self.file.close()
        return [np.array([int(x) for x in line.split(',')]) / MICRO for line in rest.splitlines()]

def joint_speeds(cap, q, at, length, speed):
    """Joint speeds that keep every point of the arm under `cap` in every pose. A point moves at most
    reach times joint speed for each joint, added up. A rehearsal of the path decides how the joints share it."""
    if cap is None: return np.full(N, 2.0)
    solver, most, s = Solver(True), np.zeros(N), 0.0
    while s < length:
        s = min(s + speed * DT, length); new = solver(q, at(s)); most = np.maximum(most, abs(new - q)); q = new
    share = np.maximum(most, 0.05 * most.max())
    return cap * share / (REACH @ share)

def execute(action, decision, knows_limits, filtered, trace=None):
    cap = decision['constraints'].get('speed_mps_max')
    speed = min(action['speed_mps'], cap or math.inf)
    path = [to_arm(p) for p in action['path']]
    done = np.concatenate([[0], np.cumsum([math.dist(a, b) for a, b in zip(path, path[1:])])])
    def at(s):
        k = min(int(np.searchsorted(done, s, side='right')) - 1, len(path) - 2)
        return path[k] + (path[k + 1] - path[k]) * (s - done[k]) / (done[k + 1] - done[k])

    solver, settle, q = Solver(knows_limits), Solver(True), np.array([math.atan2(-path[0][1], path[0][0] - PAN), -0.5, 0.8, 0.8, 0])
    for _ in range(300): q = settle(q, path[0])
    data = mujoco.MjData(model); data.qpos[:N] = data.ctrl[:N] = q
    for _ in range(200): mujoco.mj_step(model, data)
    gate = Filter(q, joint_speeds(cap, q, at, done[-1], speed)) if filtered else lambda wanted: wanted

    s, asked = 0.0, mujoco.MjData(model)                                  # an arm that is always exactly where it was sent
    def moved_to(where): asked.qpos[:N] = where; mujoco.mj_kinematics(model, asked); return points(asked)
    last, last_asked, took = points(data), moved_to(q), [to_cell(data.site_xpos[HAND])]
    worst = dict(sent=0.0, arm=0.0, sent_speed=0.0, arm_speed=0.0)
    def fastest(now, before): return np.linalg.norm(now - before, axis=1).max() / DT
    def tick(sent):
        nonlocal last, last_asked
        data.ctrl[:N] = sent
        worst['sent'] = max(worst['sent'], *(lo - sent), *(sent - hi))
        now = moved_to(sent); worst['sent_speed'] = max(worst['sent_speed'], fastest(now, last_asked)); last_asked = now
        for _ in range(SUB):
            mujoco.mj_step(model, data)
            worst['arm'] = max(worst['arm'], *(lo - data.qpos[:N]), *(data.qpos[:N] - hi))
        now = points(data); worst['arm_speed'] = max(worst['arm_speed'], fastest(now, last)); last = now
        took.append(to_cell(data.site_xpos[HAND]))
        if trace is not None: trace.append((s / done[-1], np.degrees(sent)))

    sent, waited, arrived, outcome = q, 0, 0, None
    while outcome is None:
        sent = gate(solver(sent, at(s))); tick(sent)
        gap = math.dist(solver.hand(sent), at(s))                # go on once the hand is where it was asked to be
        waited, arrived = (0, arrived + (s >= done[-1])) if gap < 0.002 else (waited + 1, 0)
        if gap < 0.002: s = min(s + speed * DT, done[-1])
        if arrived == 25: outcome = 'finished'
        elif gap > 0.01 or waited == 100: outcome = 'stopped'    # the joints can't follow the approved path
    for sent in gate.close() if filtered else []: tick(sent)
    again = decide(action, path=took, **{'from': took[0], 'to': took[-1]})
    return dict(knows_limits=knows_limits, filtered=filtered, cap=cap, outcome=outcome, seconds=(len(took) - 1) * DT,
                sent_past_deg=math.degrees(worst['sent']), arm_past_deg=math.degrees(worst['arm']), sent_fastest_mps=worst['sent_speed'], arm_fastest_mps=worst['arm_speed'],
                path_taken=again['decision'], path_violations=[v for v in again['violations'] if v != 'human_speed_cap'])

WAYS = {'solver ignores limits': (False, False), 'solver knows limits': (True, False),
        'solver ignores limits, then arm-limits': (False, True), 'solver knows limits, then arm-limits': (True, True)}

if __name__ == '__main__':
    demo = demo_move()
    print("Their demo's approved move\n")
    shown = {way: execute(*demo, *how) for way, how in WAYS.items()}
    for way, r in shown.items():
        print(f"{way:38}  furthest past a limit: sent {r['sent_past_deg']:.1f} deg, arm {r['arm_past_deg']:.1f}. Fastest point: sent {r['sent_fastest_mps']:.3f} m/s, "
              f"arm {r['arm_fastest_mps']:.3f}. {r['outcome'].capitalize()} after {r['seconds']:.1f} s. Path taken: {r['path_taken']}")
    moves = random_moves(int(sys.argv[3]) if len(sys.argv) > 3 else 200, demo[0])
    capped = sum('speed_mps_max' in m[1]['constraints'] for m in moves)
    print(f'\n{len(moves)} random approved moves, {capped} of them with the speed cap\n')
    results = {}
    for way, how in WAYS.items():
        g = results[way] = [execute(*move, *how) for move in moves]
        near, free = [r for r in g if r['cap']], [r for r in g if not r['cap']]
        top = lambda k, rows=g: max(r[k] for r in rows)
        print(f"{way:38}  sent past a limit: {sum(r['sent_past_deg'] > 0 for r in g)} moves, worst {top('sent_past_deg'):.1f} deg (arm {top('arm_past_deg'):.1f}). "
              f"Over the cap: sent {sum(r['sent_fastest_mps'] > r['cap'] for r in near)} moves, worst {top('sent_fastest_mps', near):.3f} m/s, "
              f"arm {sum(r['arm_fastest_mps'] > r['cap'] for r in near)}, worst {top('arm_fastest_mps', near):.3f}. "
              f"Path taken denied: {sum(r['path_taken'] == 'deny' for r in g)}. Finished: {sum(r['outcome'] == 'finished' for r in g)}. "
              f"Median time: {np.median([r['seconds'] for r in near]):.1f} s capped, {np.median([r['seconds'] for r in free]):.1f} s not", flush=True)
    if len(sys.argv) > 2:
        Path(sys.argv[2]).write_text(json.dumps(dict(demo=shown, random=results, moves=[dict(path=m[0]['path'], speed_mps=m[0]['speed_mps'],
            human_distance_m=m[0]['context']['human_distance_m'], decision=m[1]['decision']) for m in moves]), indent=1) + '\n')
