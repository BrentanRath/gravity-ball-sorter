"""Gravity ball sorter - PyBullet Monte-Carlo test.

Usage:
  python3 sorter_sim.py <stl_folder> <out_folder> [n_seeds]     run seeds 0..n-1 (RELEASE=all pours all 15 at once)
  SEED=12345 RELEASE=all python3 sorter_sim.py <stl_folder> <out_folder> 1
                                                                 one run with a fixed seed; exit 0 = 15/15 correct
Environment settings (all optional; see README.md, "Experiment settings"):
  RELEASE, SEED, RECORD, ATTEMPT, TILT1, CRR_TENNIS, FUNNEL_LIFT, LINER
"""
import sys, os, json, math, random
import numpy as np, trimesh, pybullet as p
from geom import shrink, load_parts

STL, OUT = sys.argv[1], sys.argv[2]
NSEEDS = int(sys.argv[3]) if len(sys.argv) > 3 else 10
os.makedirs(OUT, exist_ok=True)
MM = 0.001
DT = 1 / 1000.0
TMAX = 30.0

# ---------------- ball + material properties ----------------
# Bullet combines friction and restitution as a PRODUCT of the two bodies, and rolling/spinning
# friction as rf_a*mu_b + rf_b*mu_a. So wood = (mu 1, e 1, rf 0) and
# so the wood is set to 1.0 and each ball carries the ball-on-wood pair value.
WOOD = dict(lateralFriction=1.0, restitution=1.0, rollingFriction=0.0, spinningFriction=0.0)
BALLS = {
    #          dia mm  mass kg  e     mu(ball-wood)  c_rr (rolling resistance coeff)
    'Tennis': (68.6, 0.0580, 0.75, 0.55, 0.030),   # felt on wood: grippy, high rolling loss
    'Golf':   (42.7, 0.0459, 0.78, 0.35, 0.008),   # ionomer cover on wood
    'Marble': (15.9, 0.0050, 0.60, 0.30, 0.004),   # glass on wood
}
COUNTS = {'Tennis': 3, 'Golf': 5, 'Marble': 7}
COLORS = {'Tennis': [0.85, 0.95, 0.2, 1], 'Golf': [1, 1, 1, 1], 'Marble': [0.2, 0.45, 1, 1]}
TARGET = {'Tennis': 'Bin_Tennis', 'Golf': 'Bin_Golf', 'Marble': 'Bin_Marble'}

parts = load_parts(STL)

# Stage 1 rail slope (deg) that the STL files were drawn at. Measured from the rail geometry:
# v1_first_design = 5 deg, v2 and v3_final = 10 deg.
STL_TILT1 = 10
# Optional override of the Stage 1 slope, used for sensitivity tests. Default = the drawn slope.
TILT1 = float(os.environ.get('TILT1', STL_TILT1))
CRR_T = os.environ.get('CRR_TENNIS')        # optional override of the tennis rolling-resistance coefficient
if CRR_T: BALLS['Tennis'] = BALLS['Tennis'][:4] + (float(CRR_T),)
if TILT1 != STL_TILT1:
    # Rotate the rails by the difference. The pivot was chosen for the v1 rails (5 deg) so the drop
    # into the tennis chute stays put; it has not been re-derived for the 10 deg rails.
    piv = np.array([0.414, 0, 0.560 - (0.414 - 0.006) * math.tan(math.radians(5))])
    R = trimesh.transformations.rotation_matrix(math.radians(TILT1 - STL_TILT1), [0, 1, 0], piv)
    for n, i, pt, c in parts:
        if n == 'Stage1_Rails':
            pt.apply_transform(R)

# Bins: compartments between the two divider panels (from Bins.stl) and the enclosure
enc = [pt for n, i, pt, c in parts if n == 'Enclosure']
divs = sorted([pt.bounds for n, i, pt, c in parts if n == 'Bins'], key=lambda b: b[0][0])
left_in = max(b[1][0] for b in (x.bounds for x in enc) if b[1][0] < 0.05)       # inner face of left wall
right_in = min(b[0][0] for b in (x.bounds for x in enc) if b[0][0] > 0.45)      # inner face of right wall
floor = max(b[1][2] for b in (x.bounds for x in enc) if b[1][2] < 0.05)
bin_top = divs[0][1][2]
depth_in = min(b[0][1] for b in (x.bounds for x in enc) if b[0][1] > 0.05)     # back wall inner face
BINS = {
    'Bin_Marble': ((left_in, divs[0][0][0]), (0, depth_in), (floor, bin_top)),
    'Bin_Golf':   ((divs[0][1][0], divs[1][0][0]), (0, depth_in), (floor, bin_top)),
    'Bin_Tennis': ((divs[1][1][0], right_in), (0, depth_in), (floor, bin_top)),
}
ENC_BOX = ((0, 0.5), (0, 0.12), (0, 1.25))

CHUTE_TOP = max(pt.bounds[1][2] for n, i, pt, c in parts if n == 'Tennis_Chute')
def which_bin(pos):
    for name, (bx, by, bz) in BINS.items():
        if bx[0] <= pos[0] <= bx[1] and by[0] <= pos[1] <= by[1] and bz[0] <= pos[2] <= bz[1]:
            return name
    bx, by, bz = BINS['Bin_Tennis']   # enclosed chute column above the tennis bin
    if bx[0] <= pos[0] <= bx[1] and by[0] <= pos[1] <= by[1] and bz[1] < pos[2] <= CHUTE_TOP:
        return 'Bin_Tennis'
    return None

LIFT = float(os.environ.get('FUNNEL_LIFT', '0')) / 1000.0   # (v1 experiment only) raise funnel lip (m)
# --- funnel geometry read from Funnel.stl: the wide sloped panel (Y extent > 50 mm) ---
_fp = [pt for n, i, pt, c in parts if n == 'Funnel' and pt.bounds[1][1] - pt.bounds[0][1] > 0.05]
_fp = max(_fp, key=lambda m: m.bounds[1][0] - m.bounds[0][0])
_v = _fp.vertices
LIP_X = _v[:, 0].min()
LIP_Z = _v[np.abs(_v[:, 0] - LIP_X) < 1e-4][:, 2].max()
_xr = _v[:, 0].max(); _zr = _v[np.abs(_v[:, 0] - _xr) < 1e-4][:, 2].max()
SLOPE0 = SLOPE = math.atan2(_zr - LIP_Z, _xr - LIP_X)
if LIFT:
    SLOPE = math.atan2(_zr - LIP_Z - LIFT, _xr - LIP_X)
    _fp.apply_transform(trimesh.transformations.rotation_matrix(SLOPE0 - SLOPE, [0, 1, 0], [_xr, 0, _zr]))
    if _fp.bounds[0][2] < LIP_Z - 0.01:
        _fp.apply_transform(trimesh.transformations.rotation_matrix(-2 * (SLOPE0 - SLOPE), [0, 1, 0], [_xr, 0, _zr]))
    _fp.apply_translation([LIP_X - _fp.bounds[0][0], 0, 0])
    for n, i, pt, c in parts:
        if n == 'Funnel' and pt is not _fp and pt.bounds[1][1] - pt.bounds[0][1] > 0.05:
            pt.apply_translation([0, 0, LIFT])
    LIP_Z += LIFT
def funnel_z(x):  # top surface of the funnel panel; None where there is no panel (open drop zone)
    if x < LIP_X:
        return None
    return LIP_Z + (x - LIP_X) * math.tan(SLOPE)
CH_Y = (0.021, 0.093)   # guide channel
_top = [pt for n, i, pt, c in parts if n == 'Enclosure' and not c][0]
_tv = _top.vertices[(_top.vertices[:, 1] > 0.015) & (_top.vertices[:, 1] < 0.099) & (_top.vertices[:, 0] > 0.010) & (_top.vertices[:, 0] < 0.490)]
SLOT = (_tv[:, 0].min(), _tv[:, 0].max(), _tv[:, 1].min(), _tv[:, 1].max())
TOP_IN = 0.794


def build_world(gui_visual=True):
    p.resetSimulation()
    p.setGravity(0, 0, -9.81)
    p.setPhysicsEngineParameter(fixedTimeStep=DT, numSolverIterations=60, numSubSteps=0,
                                restitutionVelocityThreshold=0.05)
    names = {}
    for n, i, pt, convex in parts:
        pieces = []
        if convex:
            pieces.append(pt)
        else:  # top panel with loading slot -> exact 4-box decomposition
            (x0, y0, z0), (x1, y1, z1) = pt.bounds
            sx0, sx1, sy0, sy1 = SLOT
            for bx, by in (((x0, x1), (y0, sy0)), ((x0, x1), (sy1, y1)), ((x0, sx0), (sy0, sy1)), ((sx1, x1), (sy0, sy1))):
                bm = trimesh.creation.box([bx[1] - bx[0], by[1] - by[0], z1 - z0])
                bm.apply_translation([(bx[0] + bx[1]) / 2, (by[0] + by[1]) / 2, (z0 + z1) / 2])
                pieces.append(bm)
        for k, pc in enumerate(pieces):
            col = p.createCollisionShape(p.GEOM_MESH, vertices=shrink(pc).vertices.tolist())
            hide = n == 'Funnel' and pt.bounds[1][1] < 0.025   # Guide_Front: hidden in front view only
            vis = -1
            if gui_visual and not hide:
                rgba = {'Stage1_Rails': [0.55, 0.35, 0.15, 1], 'Stage2_Rails': [0.55, 0.35, 0.15, 1],
                        'Enclosure': [0.88, 0.80, 0.65, 1]}.get(n, [0.80, 0.66, 0.45, 1])
                vd = os.path.join(OUT, '_vis'); os.makedirs(vd, exist_ok=True)
                fn = os.path.join(vd, '%s_%d_%d.obj' % (n, i, k))
                pc.export(fn)
                vis = p.createVisualShape(p.GEOM_MESH, fileName=fn, rgbaColor=rgba)
            bid = p.createMultiBody(0, col, vis)
            p.changeDynamics(bid, -1, **WOOD)
            if n.startswith('Bumper_Felt') or n.startswith('Liner_Felt'):
                p.changeDynamics(bid, -1, restitution=0.25, lateralFriction=1.0)   # felt: soaks up bounce
            if os.environ.get('LINER') and n == 'Enclosure' and pc.bounds[1][2] <= 0.0061:
                p.changeDynamics(bid, -1, restitution=0.3, lateralFriction=1.0)   # felt liner on bin floor
            names[bid] = n
    # invisible front wall over the open front (collision only, no visual)
    fw = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.25, 0.003, 0.4])
    nov = p.createVisualShape(p.GEOM_SPHERE, radius=1e-5, rgbaColor=[0, 0, 0, 0], visualFramePosition=[0, 2, 0])
    bid = p.createMultiBody(0, fw, nov, basePosition=[0.25, -0.003, 0.4])  # renderer would otherwise draw the collision box
    p.changeDynamics(bid, -1, **WOOD)
    names[bid] = 'FrontWall(acrylic)'
    if ALL_AT_ONCE:   # invisible pouring collar around the top slot (stands in for a cup/hand)
        sx0, sx1, sy0, sy1 = SLOT; cx = (sx0 + sx1) / 2; hx = (sx1 - sx0) / 2 + 0.003
        for he, c in (([0.003, 0.036, 0.2], [sx0 - 0.003, 0.057, 1.0]), ([0.003, 0.036, 0.2], [sx1 + 0.003, 0.057, 1.0]),
                      ([hx, 0.003, 0.2], [cx, sy0 - 0.003, 1.0]), ([hx, 0.003, 0.2], [cx, sy1 + 0.003, 1.0])):
            cid = p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=he), nov, basePosition=c)
            p.changeDynamics(cid, -1, **WOOD); names[cid] = 'Collar'
    return names


def make_ball(kind, pos, vel):
    d, m, e, mu, crr = BALLS[kind]
    r = d / 2 * MM
    col = p.createCollisionShape(p.GEOM_SPHERE, radius=r)
    vis = p.createVisualShape(p.GEOM_SPHERE, radius=r, rgbaColor=COLORS[kind])
    bid = p.createMultiBody(m, col, vis, basePosition=pos)
    p.changeDynamics(bid, -1, lateralFriction=mu, restitution=e, rollingFriction=crr * r,
                     spinningFriction=crr * r, linearDamping=0.0, angularDamping=0.01,
                     ccdSweptSphereRadius=0.9 * r, contactProcessingThreshold=0.0)
    p.resetBaseVelocity(bid, vel)
    return bid


ALL_AT_ONCE = os.environ.get('RELEASE', '').lower() == 'all'

def dump_plan(rng):
    """All 15 balls at t=0: a random non-overlapping heap just above the top loading slot
    (X 120-420, Y 21-93 mm) inside an invisible collar, so they all pour into the funnel together."""
    kinds = [k for k, c in COUNTS.items() for _ in range(c)]
    rng.shuffle(kinds)
    placed, plan = [], []
    for kind in sorted(kinds, key=lambda k: -BALLS[k][0]):      # place big ones first
        r = BALLS[kind][0] / 2 * MM
        for _ in range(20000):
            pos = [rng.uniform(SLOT[0] + r + 0.002, SLOT[1] - r - 0.002),
                   rng.uniform(SLOT[2] + r + 0.001, SLOT[3] - r - 0.001),
                   rng.uniform(0.800 + r + 0.002, 0.800 + r + 0.300)]
            if all(np.linalg.norm(np.subtract(pos, q)) >= r + rq + 0.002 for q, rq in placed):
                break
        else:
            raise RuntimeError('could not fit balls above the slot')
        placed.append((pos, r))
        v = [rng.uniform(-0.05, 0.05), rng.uniform(-0.02, 0.02), rng.uniform(-0.05, 0.0)]
        plan.append((0.0, kind, pos, v))
    return plan


def release_plan(rng):
    """Random mixed order, batches of 3 with jitter. Funnel slots by X; tennis only fits in the
    two left slots (head-room under the top panel)."""
    if ALL_AT_ONCE:
        return dump_plan(rng)
    kinds = [k for k, c in COUNTS.items() for _ in range(c)]
    rng.shuffle(kinds)
    batches = [kinds[i:i + 3] for i in range(0, len(kinds), 3)]
    # repair any batch with 3 tennis balls (only 2 slots fit a tennis ball): swap one tennis
    # with a non-tennis ball from a batch that has room for another tennis
    for bi, bt in enumerate(batches):
        while bt.count('Tennis') > 2:
            for bj, other in enumerate(batches):
                if bj != bi and any(k != 'Tennis' for k in other) and other.count('Tennis') < 2:
                    j = next(i for i, k in enumerate(other) if k != 'Tennis')
                    t = bt.index('Tennis'); bt[t], other[j] = other[j], bt[t]
                    break
            else:
                raise RuntimeError('could not rebalance tennis balls across batches')
    if SLOT[0] >= LIP_X:     # slot only over the funnel panel: release everything onto the panel
        tx = max(SLOT[0] + 0.036, LIP_X + 0.020)
        slots = [tx, tx + 0.065, tx + 0.125]
    else:
        slots = [0.135, 0.215, 0.320] if LIFT else ([0.150, 0.240, 0.330] if LIP_X < 0.15 else [0.140, 0.240, 0.340])
    plan, t = [], 0.05
    for bt in batches:
        bt = sorted(bt, key=lambda k: -BALLS[k][0])   # biggest to leftmost slot
        sl = list(slots)
        if SLOT[0] >= LIP_X and bt.count('Tennis') == 2:
            sl = [slots[0], slots[0], slots[2]]     # 2nd tennis uses the same (only) tennis slot; waits until it is clear
        for kind, sx in zip(bt, sl):
            r = BALLS[kind][0] / 2 * MM
            x = sx + rng.uniform(-0.008, 0.008)
            yj = min(0.005, (CH_Y[1] - CH_Y[0]) / 2 - r - 0.001)
            y = 0.057 + rng.uniform(-yj, yj)
            z_hi = TOP_IN - r - 0.002
            fz = funnel_z(x)
            z = z_hi if fz is None else min(fz + (r + 0.002) / math.cos(SLOPE) + rng.uniform(0, 0.010), z_hi)
            v = [rng.uniform(-0.05, 0.05), rng.uniform(-0.02, 0.02), rng.uniform(-0.03, 0.0)]
            plan.append((t + rng.uniform(0, 0.05), kind, [x, y, z], v))
        t += 0.9 + rng.uniform(-0.1, 0.1)
    return sorted(plan, key=lambda q: q[0])


def run(seed, gif_path=None, only=None, record=False):
    rng = random.Random(seed)
    names = build_world(gui_visual=gif_path is not None)
    plan = release_plan(rng)
    if only:
        plan = [q for q in plan if q[1] == only][:1]
    balls = []          # (id, kind)
    frames = []
    step, t, pending = 0, 0.0, list(plan)
    still_since = None
    last_release = plan[-1][0]
    if gif_path:
        zc = 0.46 if ALL_AT_ONCE else 0.40
        view = p.computeViewMatrix([0.25, -1.6, zc], [0.25, 0.06, zc], [0, 0, 1])
        proj = p.computeProjectionMatrixFOV(34 if ALL_AT_ONCE else 30, 360 / 560, 0.1, 5)
    REC = {'frames': 0, 'start': [], 'traj': []} if record else None
    REC_EVERY = 20   # 20 ms per replay frame (50 fps)
    while t < TMAX:
        while pending and pending[0][0] <= t:
            tt, kind, pos, vel = pending[0]
            r = BALLS[kind][0] / 2 * MM
            # don't spawn into an existing ball - wait a little if occupied
            blocked = any(np.linalg.norm(np.subtract(p.getBasePositionAndOrientation(b)[0], pos)) <
                          r + BALLS[k][0] / 2 * MM + 0.002 for b, k in balls)
            if blocked:
                pending[0] = (tt + 0.05, kind, pos, vel); pending.sort(key=lambda q: q[0]); break
            pending.pop(0)
            balls.append((make_ball(kind, pos, vel), kind))
            if REC is not None:
                REC['start'].append(REC['frames']); REC['traj'].append([])
        p.stepSimulation()
        step += 1; t = step * DT
        if REC is not None and step % REC_EVERY == 0:
            for j, (b, k) in enumerate(balls):
                ps, q = p.getBasePositionAndOrientation(b)
                REC['traj'][j].extend([round(c * 1000, 1) for c in ps] + [round(c, 3) for c in q])
            REC['frames'] += 1
        if gif_path and step % 40 == 0:   # 25 fps of sim time
            w, h, rgb, _, _ = p.getCameraImage(360, 560, view, proj, renderer=p.ER_TINY_RENDERER,
                                                lightDirection=[0.3, -1, 1], shadow=0)
            frames.append(np.reshape(rgb, (h, w, 4))[:, :, :3].astype(np.uint8))
        if step % 100 == 0 and not pending and t > last_release + 0.5:
            moving = False
            for b, k in balls:
                v, w_ = p.getBaseVelocity(b)
                if np.linalg.norm(v) > 0.003 or np.linalg.norm(w_) > 0.3:
                    moving = True; break
            if not moving:
                still_since = still_since if still_since is not None else t
                if t - still_since >= 1.0:
                    break
            else:
                still_since = None
    results = []
    overflow = []
    for b, k in balls:
        pos = p.getBasePositionAndOrientation(b)[0]
        v = np.linalg.norm(p.getBaseVelocity(b)[0])
        bn = which_bin(pos)
        inside = all(lo - 0.001 <= c <= hi + 0.001 for c, (lo, hi) in zip(pos, ENC_BOX))
        if bn:
            status = bn
            if pos[2] > BINS[bn][2][1]:
                overflow.append(k)
        elif not inside:
            status = 'FELL_OUT'
        else:
            touching = sorted({names.get(c[2], 'ball') for c in p.getContactPoints(bodyA=b)})
            status = 'STUCK on/at ' + (', '.join(touching) if touching else 'mid-air (still moving)')
        results.append(dict(kind=k, bin=status, pos_mm=[round(c * 1000, 1) for c in pos], speed=round(v, 4)))
    for tt, kind, pos, vel in pending:
        results.append(dict(kind=kind, bin='NOT_RELEASED (funnel backed up)', pos_mm=None, speed=None))
    if gif_path and frames:
        import imageio
        frames = frames[::2] + [frames[-1]] * 15   # 12.5 fps, hold last frame
        imageio.mimsave(gif_path, frames, duration=0.08, loop=0)
    out = dict(seed=seed, sim_time=round(t, 2), released=len(balls), planned=len(plan), balls=results, overflow=overflow)
    if REC is not None:
        out['_rec'] = REC
    return out


PART_COLOURS = {'Enclosure': '#d9c4a0', 'Funnel': '#c9a46e', 'Stage1_Rails': '#7a4a22', 'Stage2_Rails': '#7a4a22',
                'Tray1': '#c49a62', 'Tray2': '#c49a62', 'Tennis_Chute': '#b98f58', 'Bins': '#b98f58', 'Bumper_Felt': '#5b6b7a'}

def write_replay(path, r, meta):
    """Self-contained 3D replay page: the sorter geometry (mm) + every ball's recorded path and spin."""
    rec = r['_rec']
    geo = []
    for n, i, pt, c in parts:
        role = 'rail' if 'Rails' in n else ('front' if n == 'Funnel' and pt.bounds[1][1] < 0.025 else ('felt' if n.startswith('Bumper') else 'panel'))
        geo.append({'name': n, 'role': role, 'color': PART_COLOURS.get(n, '#c9a46e'),
                    'v': [round(float(x) * 1000, 1) for x in pt.vertices.flatten()],
                    'f': [int(x) for x in pt.faces.flatten()]})
    balls = []
    for j, bl in enumerate(r['balls'][:len(rec['traj'])]):
        balls.append({'kind': bl['kind'], 'd': BALLS[bl['kind']][0], 'bin': bl['bin'], 'ok': bl['bin'] == TARGET[bl['kind']],
                      'start': rec['start'][j], 'traj': rec['traj'][j]})
    bins = [{'name': k, 'x0': round(v[0][0] * 1000), 'x1': round(v[0][1] * 1000)} for k, v in BINS.items()]
    data = {'meta': meta, 'frame_s': 0.02, 'frames': rec['frames'], 'parts': geo, 'balls': balls, 'bins': bins}
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'replay_template.html'), encoding='utf-8') as f:
        tpl = f.read()
    with open(path, 'w', encoding='utf-8') as f:
        f.write(tpl.replace('/*__DATA__*/null', json.dumps(data, separators=(',', ':'))))


if __name__ == '__main__':
    p.connect(p.DIRECT)
    if os.environ.get('SEED'):
        # single run with a given seed (used by run_attempts.bat / .sh); exit code 0 = all 15 sorted correctly
        seed = int(os.environ['SEED'])
        rec = os.environ.get('RECORD', '1') != '0'
        r = run(seed, gif_path=os.path.join(OUT, 'sorter_front.gif'), record=rec)
        wrong = [bl for bl in r['balls'] if bl['bin'] != TARGET[bl['kind']]]
        ok = len(r['balls']) - len(wrong)
        if rec:
            write_replay(os.path.join(OUT, 'replay_3d.html'), r, {
                'seed': seed, 'attempt': os.environ.get('ATTEMPT', ''), 'design': os.path.basename(os.path.normpath(STL)),
                'mode': 'all 15 poured in at once' if ALL_AT_ONCE else 'a few at a time',
                'correct': ok, 'total': len(r['balls']), 'sim_time': r['sim_time']})
            r.pop('_rec')
        with open(os.path.join(OUT, 'result.json'), 'w') as f:
            json.dump(r, f, indent=1)
        print('RESULT seed %d: %d/15 correct' % (seed, ok))
        for bl in wrong:
            print('   %s ended in %s' % (bl['kind'], bl['bin'].replace('_', ' ')))
        sys.exit(0 if ok == 15 and len(r['balls']) == 15 else 1)
    print('Bins (mm):', {k: [[round(a * 1000) for a in ax] for ax in v] for k, v in BINS.items()})
    allr = []
    for s in range(NSEEDS):
        r = run(s, gif_path=os.path.join(OUT, 'sorter_front_seed0.gif') if s == 0 else None)
        ok = sum(1 for bl in r['balls'] if bl['bin'] == TARGET[bl['kind']])
        print('seed %d: t=%.1fs released %d/%d correct %d  %s' % (
            s, r['sim_time'], r['released'], r['planned'], ok,
            [(bl['kind'], bl['bin'], bl['pos_mm']) for bl in r['balls'] if bl['bin'] != TARGET[bl['kind']]]), flush=True)
        allr.append(r)
    with open(os.path.join(OUT, 'results.json'), 'w') as f:
        json.dump(allr, f, indent=1)
