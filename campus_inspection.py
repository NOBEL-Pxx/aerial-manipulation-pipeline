"""RGB-D inspection mission with a geometric local world model."""

import heapq
import json
import os
import time
from pathlib import Path

import numpy as np


C_MIN = float(os.environ.get("WM_C_MIN", ".40"))
# Fail-closed arm of the same gate: when the forward tube stays unobserved after
# the look-around and forward probe, a strict reading does not fly the leg on no
# verdict, it forbids it and holds where it stands.
FAILCLOSED = os.environ.get("WM_FAILCLOSED", "0") != "0"
COV_SCOPE = os.environ.get("WM_COV_SCOPE", "local")  # local | leg
STICKY = os.environ.get("WM_STICKY", "0") != "0"
HOLD = os.environ.get("WM_HOLD", "0") != "0"
GUARDED = os.environ.get("WM_GUARDED", "0") == "1"
EVIDENCE = os.environ.get("WM_EVIDENCE", "0") == "1"
HOLD_MAX = int(os.environ.get("WM_HOLD_MAX", "3"))
HOLD_FRAMES = int(os.environ.get("WM_HOLD_FRAMES", "60"))
GUARDED = os.environ.get('WM_GUARDED', '0') == '1'
EVIDENCE = os.environ.get('WM_EVIDENCE', '0') == '1'
# Clearance threshold the gate uses to call a segment blocked. Made tunable so
# a stop-on-blocked trial can start from a verdict of clear and earn its stop
# further along the route, the way a short indoor approach would.
M_MIN = float(os.environ.get("WM_M_MIN", "1"))
TUBE_R = 1.5
TUBE_CELL = .75
LOOKAHEAD_M = 3.
PROBE_M = 1.5
# Consecutive forced stops before the gate gives up its own judgement for that
# stretch and hands control back to reactive replanning (B-group behaviour).
FORCED_LIMIT = 3
# A-group baseline switch: no gate, no observation, collision-shell route only.
STATIC_MODE = os.environ.get("WM_STATIC") == "1"
# Short-approach trial: a blocked verdict ends the mission as a hold instead of
# handing control to the replanner, which is what a one-metre indoor approach
# can afford to do.
HALT_ON_BLOCKED = os.environ.get("WM_HALT_ON_BLOCKED", "0") != "0"
# Radius over which a seen voxel stops the approach. The full-route trials ran
# at 20 m; a metre-scale indoor protocol needs the stop to happen near the box
# it is approaching, not twenty metres short of it.
PROX_STOP_M = float(os.environ.get("WM_PROX_STOP_M", "20"))
OBSERVE_OFFSETS = (60., -60., 120., -120.)
# Multi-seed robustness: seed 0 reproduces the frozen v5 exactly (no perturbation).
# A non-zero seed displaces the inspection viewpoint, which propagates through the
# A* route, the unmapped-barrier placement and therefore the gate/degrade positions.
WM_SEED = int(os.environ.get("WM_SEED", "0"))
WM_JITTER = float(os.environ.get("WM_JITTER", ".30"))
# Barrier geometry sweep: defaults are the values used for every published run,
# so leaving them unset reproduces the committed trajectories byte-for-byte.
BARRIER_SCALE = tuple(float(v) for v in os.environ.get("WM_BARRIER_SCALE", "5,5,8").split(","))
BARRIER_SIDE = float(os.environ.get("WM_BARRIER_SIDE", "0"))
# Along-route standoff of the injected barrier (metres from the start point).
# 28 reproduces every published run; the sweep varies it and the lateral offset.
BARRIER_DIST = float(os.environ.get("WM_BARRIER_DIST", "28"))
# 0 removes the barrier entirely, which is what a false-alarm trial needs.
BARRIER_ON = os.environ.get("WM_BARRIER", "1") != "0"
# Yaw of the injected barrier about +z, in degrees. 0 leaves its faces aligned
# with the route; 45 puts an edge on the flight line, which changes the angle
# at which the vehicle meets the box without moving where the box sits.
BARRIER_YAW = float(os.environ.get("WM_BARRIER_YAW", "0"))
# Metres between the body and the barrier's face at which the barrier is made
# real. 0 keeps the published behaviour (the box exists from t=0). A positive
# value creates the box switched off, lets the depth pipeline sweep the corridor
# and book it known-free, then activates the box this close in---inside the
# 0.7 m range gate of point_cloud(), so no later sense can put it in memory.
BARRIER_LATE_M = float(os.environ.get("WM_BARRIER_LATE_M", "0"))
# The box is solid from t=0 but never rendered, so the depth pipeline cannot
# return it. The map books the corridor it occupies as known-free, the criterion
# reads that map, and the vehicle flies into a body it was never shown.
BARRIER_UNSEEN = bool(os.environ.get("WM_BARRIER_UNSEEN", ""))
# Rays that terminate on a surface the prior already holds still swept empty
# space; the published configuration drops them with the surface. This switch
# books that free space without duplicating the prior voxel.
FREE_THROUGH_PRIOR = bool(os.environ.get("WM_FREE_THROUGH_PRIOR", ""))
# Half-width of the altitude band the map keeps. Published runs use goal.-3 m..
# goal.+3 m; climbing attitude pushes distant returns outside it.
Z_TOL = float(os.environ.get("WM_Z_TOL", "3"))
SENSE_DEBUG = bool(os.environ.get("WM_DEBUG_SENSE", ""))
BARRIER_YAW_RAD = np.deg2rad(BARRIER_YAW)
ABLATE_BOX = os.environ.get("WM_ABLATE_BOX", "0") != "0"
# Frame-indexed refusal input: replay a recorded decision point by frame number
# (global sample index, not the per-leg tick counter). -1 leaves it off.
AUDIT_REFUSE_FRAME = int(os.environ.get("WM_AUDIT_REFUSE_FRAME", "-1"))
# Stop-certificate permit. 'check' keeps the map verdict and additionally requires
# a certified stop from the pose one decision interval ahead; 'only' replaces the
# map verdict with that certificate. Empty keeps the deployed map-only permit.
PROSPECTIVE_MODE = os.environ.get("WM_PROSPECTIVE", "")
if PROSPECTIVE_MODE.lower() in ('off', '0', 'none'):
    PROSPECTIVE_MODE = ''
STOP_LOOKAHEAD_S = float(os.environ.get("WM_PROSPECTIVE_LOOKAHEAD_S", "0.4"))
# The certificate gates motion, not the decision to hover: below this speed the
# vehicle is already at rest and the stop it would execute is the one it is in.
PROSP_MIN_SPEED = float(os.environ.get("WM_PROSPECTIVE_MIN_SPEED_M_S", "0.05"))
# An unlabelled cell on the braking sweep vetoes at epsilon=0; 'allow' keeps the
# occupied veto only, which is the epsilon-infinite reading.
PROSP_UNKNOWN_VETO = os.environ.get("WM_PROSPECTIVE_UNKNOWN", "veto") == "veto"
# Optional late-strict condition: before this sample the certificate uses the
# configured unknown policy, from this sample onward it vetoes unknown cells.
# Negative disables it. Used only by the controlled geometry-branch experiment.
PROSP_STRICT_SAMPLE = int(os.environ.get("WM_PROSPECTIVE_STRICT_SAMPLE", "-1"))
# Per-frame timing of the live cell index and of the whole guard block.
TIME_INDEX = os.environ.get("WM_TIME_INDEX", "0") == "1"
# Stop-and-scan: revoke/hold on the current evidence before any blocking depth
# acquisition.  The hold command enters one physics step first; sensing happens
# only afterwards, so perception latency cannot delay the protective action.
SAFE_SCAN = os.environ.get("WM_SAFE_SCAN", "0") == "1"
MAP_GATE_DISABLED = os.environ.get("WM_MAP_GATE_DISABLED", "0") == "1"
SENSE_RENDER_STEPS = int(os.environ.get("WM_SENSE_RENDER_STEPS", "5"))
MAP_VECTORIZED = os.environ.get("WM_MAP_VECTORIZED", "0") == "1"
# Bootstrap a strict known-free mission by scanning at a fixed anchor before any
# horizontal task motion.  It never treats an unknown initial volume as free.
STRICT_BOOTSTRAP = os.environ.get("WM_STRICT_BOOTSTRAP", "0") == "1"
LEG_TIMEOUT_S = float(os.environ.get("WM_LEG_TIMEOUT_S", "180"))


def ablate_box_free(cells, barrier):
    """Counterfactual input: free labels inside the barrier volume are withdrawn.

    The observation pipeline is untouched; only the labels the gate reads change,
    from free to unknown. This reproduces "the misinformation had been known to be
    missing" without granting the gate any ground-truth obstacle."""
    kept = set()
    half = np.asarray(BARRIER_SCALE, dtype=float) / 2.
    for c in cells:
        d = np.asarray(c, dtype=float) - barrier
        if BARRIER_YAW_RAD:
            cc, ss = np.cos(-BARRIER_YAW_RAD), np.sin(-BARRIER_YAW_RAD)
            d = np.array([d[0] * cc - d[1] * ss, d[0] * ss + d[1] * cc, d[2]])
        if np.all(np.abs(d) <= half + 1e-9):
            continue
        kept.add(c)
    return kept


def barrier_box_dist(points, barrier):
    """Centre-to-box distance for a box yawed by BARRIER_YAW about its centre."""
    d = np.asarray(points, dtype=float) - barrier
    if BARRIER_YAW_RAD:
        c, s = np.cos(-BARRIER_YAW_RAD), np.sin(-BARRIER_YAW_RAD)
        d = np.stack((d[:, 0] * c - d[:, 1] * s,
                      d[:, 0] * s + d[:, 1] * c,
                      d[:, 2]), axis=1)
    gap = np.maximum(np.abs(d) - np.array(BARRIER_SCALE) / 2., 0.)
    return np.linalg.norm(gap, axis=1)
# Which reachable inspection facade to pick (0 = nearest, as published).
GOAL_K = int(os.environ.get("WM_GOAL_K", "0"))


def tube_counts(a, b, occupied, free, z, cell=TUBE_CELL, r=TUBE_R, z_layers=1):
    """Count known and total voxels inside the envelope tube of segment a->b."""
    a, b = np.asarray(a, dtype=float)[:2], np.asarray(b, dtype=float)[:2]
    n = max(2, int(np.linalg.norm(b-a)/.5)+1)
    offs = np.arange(-r, r+cell*.5, cell)
    layers = np.arange(-(z_layers//2), z_layers//2+1)*cell
    known = total = 0
    for p in np.linspace(a, b, n):
        for dx in offs:
            for dy in offs:
                if dx*dx+dy*dy > r*r+1e-9:
                    continue
                for dz in layers:
                    q = (round((p[0]+dx)/cell)*cell, round((p[1]+dy)/cell)*cell,
                         round((z+dz)/cell)*cell)
                    total += 1
                    if q in occupied or q in free:
                        known += 1
    return known, total


def tube_coverage(a, b, occupied, free, z, **kw):
    known, total = tube_counts(a, b, occupied, free, z, **kw)
    return known/total if total else 0.


def tube_breakdown(a, b, occupied, free, z, cell=TUBE_CELL, r=TUBE_R, z_layers=1,
                   lookahead=LOOKAHEAD_M, with_cells=False):
    """Same forward envelope as ahead_coverage, split into free / occupied / unknown."""
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    d = b - a
    n = float(np.linalg.norm(d))
    if n < 1e-6:
        out = dict(free=0, occupied=0, unknown=0, total=0)
        if with_cells:
            out["cells"] = []
        return out
    end = a + d*(min(lookahead, n)/n)
    a2, b2 = a[:2], end[:2]
    steps = max(2, int(np.linalg.norm(b2-a2)/.5)+1)
    offs = np.arange(-r, r+cell*.5, cell)
    layers = np.arange(-(z_layers//2), z_layers//2+1)*cell
    nf = no = nu = 0
    cells = []
    for p in np.linspace(a2, b2, steps):
        for dx in offs:
            for dy in offs:
                if dx*dx+dy*dy > r*r+1e-9:
                    continue
                for dz in layers:
                    q = (round((p[0]+dx)/cell)*cell, round((p[1]+dy)/cell)*cell,
                         round((z+dz)/cell)*cell)
                    if q in occupied:
                        no += 1
                        st = "O"
                    elif q in free:
                        nf += 1
                        st = "F"
                    else:
                        nu += 1
                        st = "U"
                    if with_cells:
                        cells.append((q[0], q[1], st, float(p[0]), float(p[1])))
    out = dict(free=nf, occupied=no, unknown=nu, total=nf+no+nu)
    if with_cells:
        out["cells"] = cells
    return out


def ahead_coverage(pos, target, occupied, free, z, lookahead=LOOKAHEAD_M, **kw):
    """Coverage of the first `lookahead` metres toward target, not the whole leg."""
    pos, target = np.asarray(pos, dtype=float), np.asarray(target, dtype=float)
    d = target-pos
    n = float(np.linalg.norm(d))
    if n < 1e-6:
        return 0.
    end = pos+d*(min(lookahead, n)/n)
    return tube_coverage(pos, end, occupied, free, z, **kw)


def segment_gate(coverage, clearance, c_min=C_MIN, m_min=M_MIN):
    """Undecidable wins over blocked: no clearance claim on unobserved space."""
    if coverage < c_min:
        return "undecidable"
    return "blocked" if clearance < m_min else "clear"


def route_evidence(start, route, boxes, voxels, facade, free=None,
                   c_min=C_MIN, m_min=M_MIN):
    """Predict sampled clearance, length, facade line-of-sight, and coverage."""
    positions = [np.asarray(start), *route]
    points = np.vstack([np.linspace(a, b, max(2, int(np.linalg.norm(b-a)/.5)+1))
                        for a,b in zip(positions[:-1],positions[1:])])
    offsets = np.maximum(np.maximum(boxes[None,:,0]-points[:,None],
                                   points[:,None]-boxes[None,:,1]),0.)
    clearance = float(np.linalg.norm(offsets,axis=2).min())
    obstacles = np.asarray(list(voxels))
    los = True
    if len(obstacles):
        clearance = min(clearance, float(np.linalg.norm(
            points[:,None]-obstacles[None],axis=2).min()))
        ray = np.linspace(route[-1],facade,20)[:-1]
        los = bool(np.linalg.norm(ray[:,None]-obstacles[None],axis=2).min() > .8)
    known = total = 0
    if route:
        seen = voxels if isinstance(voxels, set) else set(voxels)
        for a, b in zip(positions[:-1], positions[1:]):
            k, t = tube_counts(a, b, seen, free or set(), float(np.asarray(a)[2]))
            known += k
            total += t
    coverage = known/total if total else 0.
    return dict(length_m=float(sum(np.linalg.norm(b-a) for a,b in zip(positions[:-1],positions[1:]))),
                predicted_clearance_m=clearance, facade_ray_clear=los,
                coverage=coverage, gate=segment_gate(coverage, clearance, c_min, m_min))


def point_cloud(depth, intrinsics, eye, heading):
    """Backproject optical-axis depth from a level, Z-up camera."""
    depth = np.asarray(depth).squeeze()
    v, u = np.mgrid[0:depth.shape[0]:3, 0:depth.shape[1]:3]
    d = depth[v, u]
    valid = np.isfinite(d) & (d > .7) & (d < 35.)
    d = d[valid]
    right = np.array([heading[1], -heading[0], 0.])
    forward = np.r_[heading, 0.]
    return (eye+d[:, None]*forward
            + ((u[valid]-intrinsics[0, 2])*d/intrinsics[0, 0])[:, None]*right
            - ((v[valid]-intrinsics[1, 2])*d/intrinsics[1, 1])[:, None]*[0., 0., 1.])


def path_on_grid(start, goal, boxes, voxels, z, step=1.5, radius=2.):
    """Search a fixed-altitude slice of the 3-D map with a clearance margin."""
    start, goal = np.asarray(start)[:2], np.asarray(goal)[:2]
    lo = np.minimum(start, goal)-21
    hi = np.maximum(start, goal)+21
    shape = np.ceil((hi-lo)/step).astype(int)+1
    active = boxes[(boxes[:, 0, 2]-radius <= z) & (boxes[:, 1, 2]+radius >= z)]
    samples = np.array([p for p in voxels if abs(p[2]-z) <= radius])
    obstacle = set()
    if len(samples):
        cells = np.rint((samples[:, :2]-lo)/step).astype(int)
        for x, y in cells:
            for i in range(-2, 3):
                for j in range(-2, 3):
                    obstacle.add((x+i,y+j))

    def safe(cell):
        if cell in obstacle or not all(0 <= i < bound for i, bound in zip(cell, shape)):
            return False
        p = lo+step*np.asarray(cell)
        return not np.any(np.all((p >= active[:, 0, :2]-radius)
                                 & (p <= active[:, 1, :2]+radius), axis=1))

    a, b = (tuple(np.rint((p-lo)/step).astype(int)) for p in (start, goal))
    if not safe(a) or not safe(b):
        return []
    queue, parent, costs = [(0., a)], {a: None}, {a: 0.}
    while queue:
        _, node = heapq.heappop(queue)
        if node == b:
            break
        for dx, dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            nxt = (node[0]+dx,node[1]+dy)
            if not safe(nxt) or (dx and dy and
                    (not safe((node[0]+dx,node[1])) or not safe((node[0],node[1]+dy)))):
                continue
            cost = costs[node]+np.hypot(dx,dy)
            if cost < costs.get(nxt, float("inf")):
                parent[nxt], costs[nxt] = node, cost
                heapq.heappush(queue,(cost+np.hypot(nxt[0]-b[0],nxt[1]-b[1]),nxt))
    if b not in parent:
        return []
    nodes = [b]
    while parent[nodes[-1]] is not None:
        nodes.append(parent[nodes[-1]])
    nodes.reverse()
    def visible(a, b):
        count = max(2, 5*int(np.ceil(np.linalg.norm(np.subtract(b,a))))+1)
        return all(safe(tuple(p)) for p in np.rint(np.linspace(a,b,count)).astype(int))

    corners = []
    index = 0
    while index < len(nodes)-1:
        nxt = next(j for j in range(len(nodes)-1,index,-1) if visible(nodes[index],nodes[j]))
        corners.append(nodes[nxt])
        index = nxt
    return [np.r_[lo+step*np.array(n),z] for n in corners[:-1]]+[np.r_[goal,z]]


def run(campus, sim, sensor, position, velocity, reference, step, status, active,
        out, viewport=None, resume=None, handoff_checkpoint=None):
    import torch
    from PIL import Image
    from pxr import Gf, UsdGeom, UsdPhysics
    from campus_patrol import plan_perimeter

    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    boxes = plan_perimeter(campus)["boxes"]
    home = position().copy()
    # Use the closest facade face with a stand-off in the approach direction.
    candidates = []
    nearby = np.argsort(np.linalg.norm(boxes.mean(axis=1)[:,:2]-home[:2],axis=1))[:12]
    for box in boxes[nearby]:
        center = box.mean(axis=0)
        for dim in (0,1):
            for side in (-1,1):
                face = center.copy()
                face[dim] = box[int(side > 0),dim]
                face[2] = max(6., min(11., center[2]))
                view = face.copy()
                view[dim] += side*9.
                candidates.append((np.linalg.norm(view[:2]-home[:2]),view,face))
    for _, goal, facade in sorted(candidates,key=lambda c:c[0])[GOAL_K:]:
        route = path_on_grid(home, goal, boxes, (), goal[2])
        if route:
            break
    else:
        raise RuntimeError("Campus has no reachable inspection facade")
    if WM_SEED:
        rng = np.random.default_rng(WM_SEED)
        jittered = goal+np.r_[rng.uniform(-WM_JITTER,WM_JITTER,2),
                              rng.uniform(-.4*WM_JITTER,.4*WM_JITTER)]
        alt = path_on_grid(home, jittered, boxes, (), jittered[2])
        if alt:
            goal, route = jittered, alt
    start = np.r_[home[:2],goal[2]]
    direction = route[0][:2]-start[:2]
    direction /= np.linalg.norm(direction)
    barrier = start+np.r_[direction*min(BARRIER_DIST,.55*np.linalg.norm(route[0]-start)),0.]
    if BARRIER_SIDE:
        perp = np.array([-direction[1],direction[0]])
        barrier = barrier+np.r_[perp*BARRIER_SIDE,0.]
    if BARRIER_ON:
        cube = UsdGeom.Cube.Define(sim.stage,"/World/InspectionUnmappedObstacle")
        cube.CreateSizeAttr(1.)
        cube.CreateDisplayColorAttr([Gf.Vec3f(.95,.30,.08)])
        xf = UsdGeom.XformCommonAPI(cube)
        xf.SetTranslate(Gf.Vec3d(*barrier))
        xf.SetScale(Gf.Vec3f(*BARRIER_SCALE))
        if BARRIER_YAW:
            xf.SetRotate(Gf.Vec3f(0., 0., BARRIER_YAW),
                         UsdGeom.XformCommonAPI.RotationOrderXYZ)
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        late_prim = cube.GetPrim()
        if BARRIER_LATE_M > 0:
            # Present in the stage but inert: no collision, no depth return, and
            # no way for the map to learn about it until we arm it.
            late_prim.SetActive(False)
        elif BARRIER_UNSEEN:
            # Collides, never rendered. Visibility is a render-traversal property,
            # so PhysX keeps the box while the depth AOV never sees a surface.
            UsdGeom.Imageable(late_prim).MakeInvisible()
    else:
        # No barrier in the world: keep a far-away sentinel so the post-hoc
        # clearance term stays finite and obviously non-binding.
        barrier = np.array([1e6,1e6,goal[2]])
        late_prim = None
    late_state = dict(armed=False, box_gap=None, gate=None, segment=None,
                      sample=None, position=None)
    memory = set()
    free = set()
    events = []
    samples = []
    observe_actions = []
    observe_drift = [0.]
    gate_state = ["?"]
    gate_forced = [0]
    halted = [False]
    forced_streak = [0]
    gate_enabled = [True]
    degraded_count = [0]
    clears = []
    # Controller-level stop. 'hold' is the deployed behaviour: the setpoint is re-anchored
    # to the drifting body on every guarded frame, so the loop commands no deceleration.
    # 'brake' freezes the setpoint at the position where the gate refused (one full stop
    # command) and the leg ends only when the body is inside the certified-stop box.
    STOP_MODE = os.environ.get('WM_STOP_MODE', 'hold')
    EPS_V = float(os.environ.get('WM_STOP_EPS_V_M_S', '.02'))
    EPS_P = float(os.environ.get('WM_STOP_EPS_P_M', '.05'))
    STOP_WINDOW = round(float(os.environ.get('WM_STOP_WINDOW_S', '15')) * 60)
    STOP_FIXED = round(float(os.environ.get('WM_STOP_FIXED_S', '0')) * 60)
    stop_state = dict(mode=STOP_MODE, refusal=None, certified=None, timeout=None,
                      eps_v_m_s=EPS_V, eps_p_m=EPS_P, window_s=STOP_WINDOW / 60,
                      reason=None)
    from live_index import CellIndex, summarize
    index = CellIndex()
    timing = dict(frames=0, t_index=[], t_gate=[], t_query=[], delta=[],
                  sense_stages=[], scan_timeline=[], budget_ms=1000. / 60.)
    evidence_sequence = [0]
    recorded_free, recorded_occupied = set(), set()
    evidence_path = out / "evidence.jsonl"
    if EVIDENCE:
        if evidence_path.exists():
            raise RuntimeError("Refusing to overwrite existing evidence journal")
        evidence_path.write_text('', encoding='utf-8')

    def record_evidence(kind, **values):
        if not EVIDENCE:
            return
        row = dict(sequence=evidence_sequence[0], kind=kind,
                   sample=len(samples), position=position().tolist(), **values)
        with evidence_path.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(row) + '\n')
        evidence_sequence[0] += 1

    def record_map():
        record_evidence('map_delta', added_free=sorted(free-recorded_free),
                        removed_free=sorted(recorded_free-free),
                        added_occupied=sorted(memory-recorded_occupied),
                        removed_occupied=sorted(recorded_occupied-memory))
        recorded_free.clear()
        recorded_free.update(free)
        recorded_occupied.clear()
        recorded_occupied.update(memory)
    summary = dict(passed=False, goal=goal.tolist(), facade=facade.tolist(),
                   seed=WM_SEED, jitter_m=WM_JITTER,
                   original_route=[p.tolist() for p in route], events=events,
                   initial_prediction=route_evidence(start,route,boxes,(),facade,free))

    def sense(heading):
        stage_t0 = time.perf_counter()
        eye = position()+np.r_[heading*.35,.12]
        tensor = lambda p: torch.tensor([p.tolist()],dtype=torch.float32)
        sensor.set_world_poses_from_view(tensor(eye),tensor(eye+np.r_[heading,0.]))
        # Hold the commanded optical pose while the asynchronous RTX pipeline
        # catches up, then use the capture pose when the backend exposes it.
        for _ in range(max(1, SENSE_RENDER_STEPS)):
            sim.render()
            sensor.update(1/60,force_recompute=True)
            _ = sensor.data.output["distance_to_image_plane"]
        t_capture = time.perf_counter()
        depth = sensor.data.output["distance_to_image_plane"].torch[0].cpu().numpy()
        if SENSE_DEBUG:
            finite = depth[np.isfinite(depth)]
            kept = int((np.isfinite(depth) & (depth > .7) & (depth < 35.)).sum())
            print("[sense] shape=%s finite=%d min=%.3f max=%.3f kept=%d"
                  % (depth.shape, finite.size,
                     float(finite.min()) if finite.size else float("nan"),
                     float(finite.max()) if finite.size else float("nan"),
                     kept), flush=True)
        k = sensor.data.intrinsic_matrices.torch[0].cpu().numpy()
        info = sensor.data.info or {}
        capture = info.get("capture") or (info.get("distance_to_image_plane") or {}).get("capture")
        if capture:
            from scipy.spatial.transform import Rotation

            def array(value):
                value = value.torch if hasattr(value, "torch") else value
                return np.asarray(value)

            eye = array(capture["pos_w"]).reshape(-1,3)[0]
            rotation = Rotation.from_quat(array(capture["quat_w_world"]).reshape(-1,4)[0])
            heading = rotation.apply([1.,0.,0.])[:2]
            heading /= np.linalg.norm(heading)
            k = array(capture["intrinsic_matrices"]).reshape(-1,3,3)[0]
        t_readback = time.perf_counter()
        points = point_cloud(depth,k,eye,heading)
        selected = points[np.abs(points[:,2]-goal[2]) < Z_TOL][::4]
        t_cloud = time.perf_counter()
        if MAP_VECTORIZED:
            prior = np.zeros(len(selected), dtype=bool)
            for lo in range(0, len(selected), 256):
                pp = selected[lo:lo+256]
                prior[lo:lo+len(pp)] = np.any(np.all(
                    (pp[:,None,:] >= boxes[None,:,0]-.35)
                    & (pp[:,None,:] <= boxes[None,:,1]+.35),axis=2),axis=1)
            for p,in_prior in zip(selected,prior):
                if in_prior and not FREE_THROUGH_PRIOR:
                    continue
                if not in_prior:
                    memory.add(tuple(np.round(p/.75)*.75))
                delta = p-eye
                steps = max(1,int(np.linalg.norm(delta)/.75))
                if steps <= 1:
                    continue
                q = eye[None,:]+delta[None,:]*(np.arange(steps)[:,None]/steps)
                q = q[np.abs(q[:,2]-goal[2]) < Z_TOL]
                cells = np.unique(np.round(q/.75).astype(np.int64),axis=0)*.75
                free.update(map(tuple,cells.tolist()))
        else:
            # Building surfaces already represented by the prior need no duplicate voxels.
            for p in selected:
                in_prior = bool(np.any(np.all((p >= boxes[:,0]-.35) & (p <= boxes[:,1]+.35),
                                              axis=1)))
                if in_prior and not FREE_THROUGH_PRIOR:
                    continue
                if not in_prior:
                    memory.add(tuple(np.round(p/.75)*.75))
                # Ray traversal: cells the beam passed through are observed-empty.
                delta = p-eye
                steps = max(1, int(np.linalg.norm(delta)/.75))
                for i in range(steps):
                    q = eye+delta*(i/steps)
                    if abs(q[2]-goal[2]) < Z_TOL:
                        free.add((round(q[0]/.75)*.75, round(q[1]/.75)*.75, round(q[2]/.75)*.75))
        t_map = time.perf_counter()
        if SENSE_DEBUG:
            nprior = int(prior.sum()) if MAP_VECTORIZED else int(sum(1 for q in selected
                                 if np.any(np.all((q >= boxes[:,0]-.35) & (q <= boxes[:,1]+.35),
                                                  axis=1))))
            print("[map] eye=(%.2f,%.2f,%.2f) sel=%d prior=%d other=%d nfree=%d nocc=%d"
                  % (eye[0], eye[1], eye[2], len(selected), nprior, len(selected)-nprior,
                     len(free), len(memory)), flush=True)
        if EVIDENCE:
            record_map()
        t_end = time.perf_counter()
        if TIME_INDEX:
            timing["sense_stages"].append(dict(
                sample=len(samples),render_steps=max(1,SENSE_RENDER_STEPS),
                vectorized=MAP_VECTORIZED,points=int(len(selected)),
                capture_ms=round((t_capture-stage_t0)*1000.,4),
                readback_ms=round((t_readback-t_capture)*1000.,4),
                cloud_ms=round((t_cloud-t_readback)*1000.,4),
                map_ms=round((t_map-t_cloud)*1000.,4),
                journal_ms=round((t_end-t_map)*1000.,4),
                total_ms=round((t_end-stage_t0)*1000.,4)))
        return sensor.data.output["rgb"].torch[0].cpu().numpy()

    def settle_clears(seg):
        """Turn a gate-clear verdict into a real measurement once the leg is flown.

        The gate decides on *predicted* clearance; false-pass is only knowable
        from the track actually flown. Same clearance formulas as the summary.
        """
        track = np.asarray(samples)
        for c in clears:
            if c["segment"] != seg or "measured_clearance_m" in c:
                continue
            block = track[c["start"]:]
            if len(block) == 0:
                continue
            nearest_barrier = float(barrier_box_dist(block, barrier).min())
            nearest_building = float("inf")
            for chunk in np.array_split(block,max(1,len(block)//1024)):
                if len(chunk):
                    offsets = np.maximum(np.maximum(boxes[None,:,0]-chunk[:,None],
                                                    chunk[:,None]-boxes[None,:,1]),0.)
                    nearest_building = min(nearest_building,
                                           float(np.linalg.norm(offsets,axis=2).min()))
            measured = min(nearest_barrier,nearest_building)
            c["measured_clearance_m"] = measured
            c["false_pass"] = bool(measured < M_MIN)

    def fly(target, phase, watch=False):
        observed_segment = False
        sticky_clear = [False]
        seg_id = len(samples)
        guard_wait = 0
        guard_permitted = False
        guard_verdict = [None]
        fixed_stop_anchor = None
        if ABLATE_BOX:
            events.append(dict(kind="ablate_box", segment=seg_id,
                               barrier=np.asarray(barrier, dtype=float).tolist(),
                               scale=list(BARRIER_SCALE), yaw_deg=BARRIER_YAW,
                               mode="free_inside_box_withdrawn_to_unknown"))
        for tick in range(round(60*LEG_TIMEOUT_S)):
            if not active():
                events.append(dict(kind="manual_takeover", position=position().tolist()))
                if resume is None or not resume():
                    return "takeover"
                events.append(dict(kind="manual_resume", position=position().tolist()))
                if watch:
                    return "replan"
            p = position()
            if TIME_INDEX:
                dt_index, changed = index.sync(free, memory)
                timing["frames"] += 1
                timing["t_index"].append(dt_index)
                timing["delta"].append(changed)
            if late_prim is not None and not late_state["armed"]:
                gap = float(barrier_box_dist(np.array([p]), barrier)[0])
                if gap <= BARRIER_LATE_M:
                    late_state.update(armed=True, box_gap=gap,
                                      gate=gate_state[0], segment=seg_id,
                                      sample=len(samples), position=p.tolist())
                    late_prim.SetActive(True)
                    events.append(dict(kind="barrier_armed", gate=gate_state[0],
                                       box_gap_m=gap, segment=seg_id,
                                       position=p.tolist()))
            delta = target-p
            if np.linalg.norm(delta) < .45 and np.linalg.norm(velocity()) < .4:
                forced_streak[0] = 0
                settle_clears(seg_id)
                return "reached"
            error = target-reference
            # External calibration triggers are independent of the map gate.
            # Keep this branch outside GUARDED: disabling the map policy must not
            # disable the preregistered frame-indexed braking fixture itself.
            if not GUARDED and AUDIT_REFUSE_FRAME >= 0 and fixed_stop_anchor is None \
                    and len(samples) >= AUDIT_REFUSE_FRAME:
                fixed_stop_anchor = position().copy()
                stop_state['refusal'] = dict(frame=int(tick), position=fixed_stop_anchor.tolist(),
                    velocity=velocity().tolist(), speed_m_s=float(np.linalg.norm(velocity())))
                record_evidence('frame_refusal_trigger', frame_index=int(len(samples)),
                                threshold_frame=AUDIT_REFUSE_FRAME, velocity=velocity().tolist(),
                                fixture='frame-indexed stop input; map gate disabled')
                record_evidence('fixed_stop_anchor', anchor=fixed_stop_anchor.tolist(),
                                velocity=velocity().tolist())
                reference[:] = fixed_stop_anchor
                halted[0] = True
                return certify_stop('frame_refusal', seg_id)
            if GUARDED and watch:
                from guarded_inspection_select import guarded_motion_evidence
                if TIME_INDEX:
                    gate_t0 = time.perf_counter()
                pre_scan_permitted = True
                if SAFE_SCAN and tick % 24 == 0:
                    # Safety decision precedes depth acquisition. If the cached
                    # certificate permits more motion, first command a one-step
                    # scan hold; only then perform blocking perception. If it
                    # refuses, no new sensing is allowed to delay that refusal.
                    scan_t0 = time.perf_counter()
                    pre_free = ablate_box_free(free, barrier) if ABLATE_BOX else free
                    pre_guard = guarded_motion_evidence(position(), target, velocity(), memory, pre_free)
                    pre_scan_permitted = pre_guard['verdict'] == 'clear'
                    pre_cert = None
                    speed_now = float(np.linalg.norm(velocity()))
                    if PROSPECTIVE_MODE and fixed_stop_anchor is None \
                            and (speed_now >= PROSP_MIN_SPEED or STRICT_BOOTSTRAP):
                        query_velocity = velocity()
                        if speed_now < PROSP_MIN_SPEED:
                            query_velocity = np.r_[.5*delta[:2]/max(np.linalg.norm(delta[:2]),1e-9),0.]
                        pre_cert = index.stop_certificate(position(), query_velocity,
                                                          lookahead=STOP_LOOKAHEAD_S,
                                                          unknown_vetoes=PROSP_UNKNOWN_VETO
                                                          or (0 <= PROSP_STRICT_SAMPLE <= len(samples)))
                        if PROSPECTIVE_MODE == "only":
                            pre_scan_permitted = pre_cert["verdict"] == "certified"
                        elif pre_cert["verdict"] != "certified":
                            pre_scan_permitted = False
                    record_evidence('pre_scan_decision', segment=seg_id,
                                    frame_index=int(len(samples)),
                                    permitted=bool(pre_scan_permitted),
                                    map_verdict=pre_guard['verdict'],
                                    certificate=None if pre_cert is None else pre_cert['verdict'])
                    scan_event = dict(sample=int(len(samples)), permitted=bool(pre_scan_permitted),
                                      decision_start_wall=scan_t0,
                                      decision_ms=round((time.perf_counter()-scan_t0)*1e3,4))
                    if pre_scan_permitted:
                        reference[:] = position()
                        scan_event['hold_command_wall'] = time.perf_counter()
                        step()
                        samples.append(position().copy())
                        physical_step = getattr(step, 'last', None)
                        if physical_step:
                            scan_event.update(physical_step)
                        scan_event['physics_return_wall'] = time.perf_counter()
                        scan_event['sample_after_hold'] = int(len(samples))
                        heading_guard = delta[:2] / max(np.linalg.norm(delta[:2]), 1e-9)
                        sense(heading_guard)
                        scan_event['sense_end_wall'] = time.perf_counter()
                        scan_event['decision_to_hold_command_ms'] = round(
                            (scan_event['hold_command_wall']-scan_t0)*1e3,4)
                        scan_event['decision_to_physics_return_ms'] = round(
                            (scan_event['physics_return_wall']-scan_t0)*1e3,4)
                        if physical_step:
                            scan_event['decision_to_actuator_write_ms'] = round(
                                (physical_step['actuator_write_wall']-scan_t0)*1e3,4)
                            scan_event['decision_to_simulation_return_ms'] = round(
                                (physical_step['simulation_return_wall']-scan_t0)*1e3,4)
                        scan_event['blocking_sense_after_hold_ms'] = round(
                            (scan_event['sense_end_wall']-scan_event['physics_return_wall'])*1e3,4)
                    else:
                        scan_event['action'] = 'refuse_before_sense'
                    if TIME_INDEX:
                        timing['scan_timeline'].append(scan_event)
                if tick % 24 == 0:
                    heading_guard = delta[:2] / max(np.linalg.norm(delta[:2]), 1e-9)
                    if not SAFE_SCAN:
                        sense(heading_guard)
                    guard_free = ablate_box_free(free, barrier) if ABLATE_BOX else free
                    guarded = guarded_motion_evidence(position(), target, velocity(), memory, guard_free)
                    guard_permitted = True if MAP_GATE_DISABLED else guarded['verdict'] == 'clear'
                    record_evidence('guarded_query', segment=seg_id, target=np.asarray(target).tolist(),
                                    velocity=velocity().tolist(), **guarded)
                    guard_verdict[0] = guarded['verdict']
                    if not guard_permitted and (not SAFE_SCAN or pre_scan_permitted):
                        for offset in OBSERVE_OFFSETS:
                            angle = np.deg2rad(offset)
                            rot = np.array([[np.cos(angle), -np.sin(angle)],
                                            [np.sin(angle), np.cos(angle)]])
                            sense(rot @ heading_guard)
                        guarded = guarded_motion_evidence(position(), target, velocity(), memory, guard_free)
                        guard_permitted = True if MAP_GATE_DISABLED else guarded['verdict'] == 'clear'
                        record_evidence('guarded_recheck', segment=seg_id, **guarded)
                        guard_verdict[0] = guarded['verdict']
                    if SAFE_SCAN and not pre_scan_permitted:
                        guard_permitted = False
                # Experimental stop-input fixture, not an operational detector.
                # Earlier map refusals are deliberately overridden to isolate
                # brake response at a predefined physical distance.
                audit_distance = float(os.environ.get('WM_AUDIT_REFUSE_DISTANCE_M', '-1'))
                if audit_distance >= 0 and fixed_stop_anchor is None:
                    audit_gap = float(barrier_box_dist(np.array([position()]), barrier)[0])
                    guard_permitted = audit_gap > audit_distance
                    if not guard_permitted:
                        record_evidence('audit_refusal_trigger', threshold_center_m=audit_distance,
                                        actual_center_m=audit_gap, velocity=velocity().tolist(),
                                        fixture='external truth-based stop input; preceding map verdicts overridden')
                if fixed_stop_anchor is not None:
                    guard_permitted = False
                if AUDIT_REFUSE_FRAME >= 0 and fixed_stop_anchor is None \
                        and len(samples) >= AUDIT_REFUSE_FRAME:
                    guard_permitted = False
                    record_evidence('frame_refusal_trigger',
                                    frame_index=int(len(samples)),
                                    threshold_frame=AUDIT_REFUSE_FRAME,
                                    velocity=velocity().tolist(),
                                    fixture='frame-indexed stop input; map verdicts overridden')
                cert = None
                speed_now = float(np.linalg.norm(velocity()))
                if PROSPECTIVE_MODE and fixed_stop_anchor is None \
                        and tick % 24 == 0 \
                        and (speed_now >= PROSP_MIN_SPEED or STRICT_BOOTSTRAP):
                    query_velocity = velocity()
                    if speed_now < PROSP_MIN_SPEED:
                        query_velocity = np.r_[.5*delta[:2]/max(np.linalg.norm(delta[:2]),1e-9),0.]
                    cert = index.stop_certificate(position(), query_velocity,
                                                  lookahead=STOP_LOOKAHEAD_S,
                                                  unknown_vetoes=PROSP_UNKNOWN_VETO
                                                  or (0 <= PROSP_STRICT_SAMPLE <= len(samples)))
                    record_evidence('prospective_check', segment=seg_id,
                                    frame_index=int(len(samples)),
                                    effective_sample=int(len(samples)),
                                    effective_sim_time_s=float(len(samples)/60.),
                                    issued_wall=time.perf_counter(),
                                    map_verdict=guard_verdict[0],
                                    map_permitted=bool(guard_permitted), **cert)
                    if PROSPECTIVE_MODE == "only":
                        guard_permitted = cert["verdict"] == "certified"
                    elif cert["verdict"] != "certified":
                        guard_permitted = False
                if TIME_INDEX:
                    timing["t_gate"].append((time.perf_counter() - gate_t0) * 1e3)
                    timing["t_query"].append(None if cert is None else cert["query_ms"])
                if not guard_permitted:
                    refusal_timing = None
                    if STOP_MODE == 'brake' or os.environ.get('WM_FIXED_STOP_ANCHOR', '0') == '1':
                        if fixed_stop_anchor is None:
                            refusal_timing = dict(sample=int(len(samples)),
                                                  refusal_wall=time.perf_counter())
                            fixed_stop_anchor = position().copy()
                            stop_state['refusal'] = dict(
                                frame=int(tick), position=fixed_stop_anchor.tolist(),
                                velocity=velocity().tolist(),
                                speed_m_s=float(np.linalg.norm(velocity())))
                            record_evidence('fixed_stop_anchor', anchor=fixed_stop_anchor.tolist(),
                                            velocity=velocity().tolist())
                        reference[:] = fixed_stop_anchor
                        if STOP_MODE == 'brake':
                            # One implementation of the stop decision: certify_stop freezes
                            # the setpoint here and returns only when the body is at rest.
                            halted[0] = True
                            return certify_stop('guard_refusal', seg_id)
                    else:
                        reference[:] = position()
                    guard_wait += 1
                    if refusal_timing is not None:
                        refusal_timing['command_wall'] = time.perf_counter()
                    step()
                    samples.append(position().copy())
                    physical_step = getattr(step, 'last', None)
                    if refusal_timing is not None and physical_step:
                        refusal_timing.update(physical_step)
                        refusal_timing['refusal_to_actuator_write_ms'] = round(
                            (physical_step['actuator_write_wall']-refusal_timing['refusal_wall'])*1e3,4)
                        refusal_timing['refusal_to_simulation_return_ms'] = round(
                            (physical_step['simulation_return_wall']-refusal_timing['refusal_wall'])*1e3,4)
                    if refusal_timing is not None:
                        refusal_timing['physics_return_wall'] = time.perf_counter()
                        refusal_timing['refusal_to_command_ms'] = round(
                            (refusal_timing['command_wall']-refusal_timing['refusal_wall'])*1e3,4)
                        refusal_timing['refusal_to_physics_return_ms'] = round(
                            (refusal_timing['physics_return_wall']-refusal_timing['refusal_wall'])*1e3,4)
                        timing['scan_timeline'].append(dict(action='fixed_anchor_refusal', **refusal_timing))
                    status('Guarded fallback | observing | supervision ACTIVE')
                    if guard_wait >= round(float(os.environ.get('WM_GUARD_WAIT_S', '3'))*60):
                        events.append(dict(kind='guarded_halt', segment=seg_id,
                                           position=position().tolist(), supervision_active=True))
                        halted[0] = True
                        return 'halt'
                    continue
                guard_wait = 0
            reference[:] += error*min(1.,(.5*float(os.environ.get('WM_GUARD_SPEED_FACTOR', '1'))/60 if GUARDED and watch else .035)/max(np.linalg.norm(error),1e-12))
            lead = reference-p
            reference[:] = p+lead*min(1.,1.2/max(np.linalg.norm(lead),1e-12))
            step()
            samples.append(position().copy())
            if tick % 24 == 0:
                status(f"{phase} | {np.linalg.norm(delta):.1f} m | {len(memory)} mapped cells")
                if viewport is not None:
                    viewport(p)
                if watch and not GUARDED and gate_enabled[0] and np.linalg.norm(delta[:2]) > 2.:
                    heading = delta[:2]/np.linalg.norm(delta[:2])
                    sense(heading)
                    judge = not (STICKY and sticky_clear[0])
                    if judge:
                        # Undecidable triggers an in-place observe-and-recheck pass.
                        anchor = position()
                        cov = ahead_coverage(anchor, target, memory, free, goal[2])
                        if cov < C_MIN:
                            for offset in OBSERVE_OFFSETS:
                                angle = np.deg2rad(offset)
                                rot = np.array([[np.cos(angle), -np.sin(angle)],
                                                [np.sin(angle), np.cos(angle)]])
                                sense(rot@heading)
                                after = ahead_coverage(position(), target, memory, free, goal[2])
                                observe_actions.append(dict(segment=seg_id, offset_deg=offset,
                                                            coverage_before=float(cov),
                                                            coverage_after=float(after),
                                                            flipped=bool(after >= C_MIN)))
                                if after >= C_MIN:
                                    break
                            cov = ahead_coverage(position(), target, memory, free, goal[2])
                            if cov < C_MIN:
                                # Probe forward: turning in place never grows the front tube.
                                d3 = target-position()
                                nn = max(float(np.linalg.norm(d3)), 1e-9)
                                reference[:] = position()+d3*(min(PROBE_M, nn)/nn)
                                for _ in range(24):
                                    step()
                                    samples.append(position().copy())
                                h2 = (target-position())[:2]
                                if np.linalg.norm(h2) > 1e-6:
                                    sense(h2/np.linalg.norm(h2))
                                after = ahead_coverage(position(), target, memory, free, goal[2])
                                observe_actions.append(dict(segment=seg_id, offset_deg=0.,
                                                            probe_m=PROBE_M,
                                                            coverage_before=float(cov),
                                                            coverage_after=float(after),
                                                            flipped=bool(after >= C_MIN)))
                                observe_drift[0] += float(PROBE_M)
                                cov = after
                        observe_drift[0] += float(np.linalg.norm(position()[:2]-anchor[:2]))
                        observed_segment = True
                        record_evidence('coverage_query', segment=seg_id, target=np.asarray(target).tolist(),
                                        coverage=float(cov), threshold=C_MIN)
                        if cov < C_MIN and HOLD:
                            # Bounded wait: hold in place, look again, resume only on
                            # new evidence; no verdict at the end of the budget still
                            # means the leg is not flown.
                            for attempt in range(1, HOLD_MAX + 1):
                                events.append(dict(kind="gate_hold", gate="undecidable",
                                                   coverage=float(cov), segment=seg_id,
                                                   attempt=attempt,
                                                   position=position().tolist()))
                                reference[:] = position()
                                for _ in range(HOLD_FRAMES):
                                    step()
                                    samples.append(position().copy())
                                h3 = (target-position())[:2]
                                if np.linalg.norm(h3) > 1e-6:
                                    sense(h3/np.linalg.norm(h3))
                                after_hold = ahead_coverage(position(), target, memory,
                                                            free, goal[2])
                                events.append(dict(kind="gate_recheck",
                                                   coverage=float(after_hold),
                                                   segment=seg_id, attempt=attempt,
                                                   position=position().tolist()))
                                cov = after_hold
                                if cov >= C_MIN:
                                    break
                            if cov < C_MIN:
                                events.append(dict(kind="gate_hold_exhausted",
                                                   coverage=float(cov), segment=seg_id,
                                                   position=position().tolist()))
                                gate_forced[0] += 1
                                forced_streak[0] += 1
                                events.append(dict(kind="gate_failclosed", gate="undecidable",
                                                   coverage=float(cov), segment=seg_id,
                                                   position=position().tolist()))
                                return "halt"
                        if cov < C_MIN:
                            # Still unseen after looking around: never fly it as passable.
                            gate_forced[0] += 1
                            forced_streak[0] += 1
                            if forced_streak[0] > FORCED_LIMIT:
                                # Grinding against a wall at 0.45 m a verdict: hand
                                # the stretch back to reactive replanning instead.
                                events.append(dict(kind="gate_degraded", gate="undecidable",
                                                   coverage=float(cov), segment=seg_id,
                                                   streak=int(forced_streak[0]),
                                                   position=position().tolist()))
                                return "degraded"
                            events.append(dict(kind="gate_forced", gate="undecidable",
                                               coverage=float(cov), segment=seg_id,
                                               position=position().tolist()))
                            if FAILCLOSED:
                                # No verdict is not a licence to fly the leg.
                                events.append(dict(kind="gate_failclosed", gate="undecidable",
                                                   coverage=float(cov), segment=seg_id,
                                                   position=position().tolist()))
                                return "halt"
                            return "blocked"
                    segment = route_evidence(p, [np.asarray(target)], boxes,
                                             memory, facade, free)
                    if COV_SCOPE == "local":
                        segment["coverage"] = ahead_coverage(p, target, memory,
                                                             free, goal[2])
                    segment["gate"] = segment_gate(segment["coverage"],
                                                   segment["predicted_clearance_m"])
                    record_evidence('segment_query', segment=seg_id, target=np.asarray(target).tolist(), **segment)
                    if segment["gate"] == "clear":
                        # Book the clearance verdict now; measured value is filled
                        # in by settle_clears() once this leg is actually flown.
                        # The first pre-contact clear leg also keeps the cell grid,
                        # so the tube's free / occupied / unknown pattern can be
                        # drawn from the run rather than reconstructed.
                        pre = len(clears) == 0
                        clears.append(dict(segment=seg_id, start=len(samples),
                                           coverage=float(segment["coverage"]),
                                           predicted_clearance_m=float(
                                               segment["predicted_clearance_m"]),
                                           tube=tube_breakdown(p, target, memory, free,
                                                               goal[2], with_cells=pre),
                                           position=position().tolist(),
                                           origin=p.tolist(),
                                           target=np.asarray(target).tolist()))
                        if STICKY:
                            sticky_clear[0] = True
                    if judge and segment["gate"] != gate_state[0]:
                        gate_state[0] = segment["gate"]
                        events.append(dict(kind="gate", gate=segment["gate"],
                                           coverage=float(segment["coverage"]),
                                           predicted_clearance_m=float(segment["predicted_clearance_m"]),
                                           segment=seg_id,
                                           position=position().tolist()))
                    near = [np.asarray(q)-p for q in memory if abs(q[2]-p[2]) < 2.]
                    lookahead = min(PROX_STOP_M, np.linalg.norm(delta[:2])+.3)
                    if sum(0 < d[:2]@heading < lookahead and
                           abs(d[0]*heading[1]-d[1]*heading[0]) < 1.35 for d in near) >= 4:
                        return "blocked"
        return "timeout"

    def certify_stop(reason, segment=None):
        """Bring the airframe to rest and decide whether it got there.

        In 'brake' mode the setpoint is frozen at the current position (one full stop
        command) and the loop runs until |v| <= EPS_V and |p - anchor| <= EPS_P, or the
        window expires. In 'hold' mode the deployed holder (300 steps) is kept.
        Either way the outcome is written into the evidence stream, not into prose.
        """
        anchor = position().copy()
        stop_state['reason'] = reason
        stop_state['refusal'] = dict(frame=None, position=anchor.tolist(),
                                     velocity=velocity().tolist(),
                                     speed_m_s=float(np.linalg.norm(velocity())),
                                     reason=reason)
        events.append(dict(kind='stop_entered', reason=reason, segment=segment,
                           position=anchor.tolist(), velocity=velocity().tolist()))
        if STOP_MODE != 'brake':
            for _ in range(300):
                if not active():
                    break
                step()
            return 'hold'
        overshoot = 0.
        speed = float(np.linalg.norm(velocity()))
        error = 0.
        count = -1
        entry = None
        entry_pos = None
        post_speed_max = 0.
        post_drift_max = 0.
        for count in range(STOP_WINDOW):
            if not active():
                break
            reference[:] = anchor
            step()
            samples.append(position().copy())
            speed = float(np.linalg.norm(velocity()))
            error = float(np.linalg.norm(position()-anchor))
            overshoot = max(overshoot, error)
            if speed <= EPS_V and error <= EPS_P:
                if entry is None:
                    entry = count
                    entry_pos = position().copy()
                if STOP_FIXED <= 0:
                    stop_state['certified'] = dict(frame=None, segment=segment,
                                                   stop_time_s=round(count/60., 4),
                                                   speed_m_s=round(speed, 6),
                                                   anchor_error_m=round(error, 6))
                    stop_state['overshoot_m'] = round(overshoot, 6)
                    events.append(dict(kind='certified_stop', segment=segment,
                                       stop_time_s=stop_state['certified']['stop_time_s'],
                                       speed_m_s=stop_state['certified']['speed_m_s'],
                                       anchor_error_m=stop_state['certified']['anchor_error_m'],
                                       overshoot_m=stop_state['overshoot_m'],
                                       position=position().tolist(), supervision_active=True))
                    return 'certified_stop'
            elif entry is not None:
                post_speed_max = max(post_speed_max, speed)
                post_drift_max = max(post_drift_max,
                                     float(np.linalg.norm(position()-entry_pos)))
            if STOP_FIXED > 0 and count >= STOP_FIXED - 1:
                break
        if STOP_FIXED > 0:
            # Fixed-window protocol: the run does not stop when the thresholds are met;
            # it runs the pre-registered window to its last frame and is judged there.
            stop_state['overshoot_m'] = round(overshoot, 6)
            stop_state['window'] = dict(segment=segment, window_s=round((count+1)/60., 4),
                                        frames=count+1,
                                        entry_s=None if entry is None else round(entry/60., 4),
                                        speed_end_m_s=round(speed, 6),
                                        anchor_error_end_m=round(error, 6),
                                        rebound_m_s=round(post_speed_max, 6),
                                        drift_after_entry_m=round(post_drift_max, 6),
                                        inside_at_end=bool(speed <= EPS_V and error <= EPS_P))
            passed = bool(entry is not None and speed <= EPS_V and error <= EPS_P)
            events.append(dict(kind='certified_stop_window' if passed else 'stop_window_fail',
                               segment=segment, window_s=round((count+1)/60., 4),
                               entry_s=stop_state['window']['entry_s'],
                               speed_end_m_s=round(speed, 6),
                               anchor_error_end_m=round(error, 6),
                               rebound_m_s=round(post_speed_max, 6),
                               drift_after_entry_m=round(post_drift_max, 6),
                               position=position().tolist()))
            return 'certified_stop_window' if passed else 'stop_window_fail'
        stop_state['timeout'] = dict(frame=None, segment=segment, window_s=count/60.,
                                     speed_m_s=round(speed, 6), anchor_error_m=round(error, 6))
        stop_state['overshoot_m'] = round(overshoot, 6)
        events.append(dict(kind='certified_stop_timeout', segment=segment,
                           window_s=count/60., speed_m_s=round(speed, 6),
                           anchor_error_m=round(error, 6), overshoot_m=stop_state['overshoot_m'],
                           position=position().tolist()))
        return 'stop_timeout'

    def bootstrap_known_free(target):
        """Acquire evidence at a fixed anchor before strict horizontal motion."""
        anchor = position().copy()
        records = []
        for round_index in range(4):
            for angle_deg in range(0, 360, 45):
                reference[:] = anchor
                step()
                samples.append(position().copy())
                angle = np.deg2rad(angle_deg)
                heading = np.array([np.cos(angle), np.sin(angle)])
                sense(heading)
            dt_index, changed = index.sync(free, memory)
            if TIME_INDEX:
                timing['frames'] += 1
                timing['t_index'].append(dt_index)
                timing['delta'].append(changed)
            direction = np.asarray(target)[:2]-position()[:2]
            direction /= max(np.linalg.norm(direction), 1e-9)
            probe_velocity = np.r_[.5*direction, 0.]
            cert = index.stop_certificate(position(), probe_velocity,
                                          lookahead=STOP_LOOKAHEAD_S,
                                          unknown_vetoes=True)
            guard_free = ablate_box_free(free, barrier) if ABLATE_BOX else free
            from guarded_inspection_select import guarded_motion_evidence
            map_verdict = guarded_motion_evidence(position(), target, probe_velocity,
                                                  memory, guard_free)
            record = dict(round=round_index, certified=cert['verdict'] == 'certified',
                          map_permitted=map_verdict['verdict'] == 'clear',
                          free_cells=cert['free_cells'], occupied_cells=cert['occupied_cells'],
                          unknown_cells=cert['unknown_cells'], bootstrap_sample=len(samples))
            records.append(record)
            record_evidence('strict_bootstrap', **record)
            if record['certified']:
                stop_state['bootstrap'] = records
                return True
        stop_state['bootstrap'] = records
        return False

    try:
        status("Inspection takeoff | Take over / Hold or F8")
        outcome = fly(start,"Takeoff")
        if outcome == 'reached' and STRICT_BOOTSTRAP and PROSP_UNKNOWN_VETO:
            if not bootstrap_known_free(route[0]):
                outcome = 'bootstrap_incomplete'
                events.append(dict(kind='strict_bootstrap_incomplete',
                                   position=position().tolist()))
        if outcome == "reached" and handoff_checkpoint is not None:
            checkpoint = start+.12*(route[0]-start)
            outcome = fly(checkpoint,"Open flight segment")
            if outcome == "reached":
                events.append(dict(kind="manual_checkpoint",position=position().tolist()))
                if not handoff_checkpoint():
                    summary["result"] = "checkpoint_cancelled"
                    return summary
                events.append(dict(kind="manual_takeover",position=position().tolist()))
                if not resume():
                    summary["result"] = "manual_cancelled"
                    return summary
                events.append(dict(kind="manual_resume",position=position().tolist()))
                if abs(position()[2]-goal[2]) > .10:
                    outcome = fly(np.r_[position()[:2],goal[2]],"Rejoin cruise altitude")
                route = path_on_grid(position(),goal,boxes,memory,goal[2])
                if not route:
                    outcome = "resume_route_unavailable"
        route, replan_count = list(route), 0
        while route and outcome == "reached":
            outcome = fly(route[0],"Inspect route",watch=not STATIC_MODE)
            if outcome == "halt":
                events.append(dict(kind="halt_on_failclosed",
                                   mapped_cells=len(memory),
                                   position=position().tolist()))
                status(f"Halting | {len(memory)} mapped cells | fail-closed")
                certify_stop('halt_on_failclosed')
                halted[0] = True
                break
            if outcome in ("blocked", "replan", "degraded"):
                reference[:] = position()
                if HALT_ON_BLOCKED and outcome == "blocked":
                    # Hold where the gate stopped it, then end the run: the
                    # one-metre indoor protocol has nowhere to replan to.
                    events.append(dict(kind="halt_on_blocked",
                                       mapped_cells=len(memory),
                                       position=position().tolist(),
                                       prediction=route_evidence(position(), route,
                                                                 boxes, memory, facade, free)))
                    status(f"Halting | {len(memory)} mapped cells | blocked")
                    certify_stop('halt_on_blocked')
                    halted[0] = True
                    break
                if outcome == "replan" and abs(position()[2]-goal[2]) > .10:
                    result = fly(np.r_[position()[:2],goal[2]],"Rejoin cruise altitude")
                    if result != "reached":
                        outcome = result
                        break
                if outcome == "degraded":
                    # Repeated forced stops mean this stretch is unobservable;
                    # stop judging and let reactive replanning take over.
                    gate_enabled[0] = False
                    degraded_count[0] += 1
                replan_count += 1
                route = path_on_grid(position(),goal,boxes,memory,goal[2])
                events.append(dict(kind={"blocked": "depth_blocked",
                                         "replan": "resume_replan",
                                         "degraded": "reactive_fallback"}[outcome],
                                   mapped_cells=len(memory),
                                   position=position().tolist(), route=[p.tolist() for p in route],
                                   prediction=route_evidence(position(),route,boxes,memory,facade,free)
                                   if route else None))
                status(f"Replanning | {len(memory)} mapped cells | {len(route)} waypoints")
                if not route or replan_count > 12:
                    break
                outcome = "reached"
            elif outcome == "reached":
                route.pop(0)
        if outcome == "reached" and not route:
            status("Inspection | Holding for photograph")
            reference[:] = goal
            for _ in range(60):
                if not active():
                    return summary
                step()
            heading = facade[:2]-position()[:2]
            rgb = sense(heading/np.linalg.norm(heading))
            Image.fromarray(rgb[:,:,:3].astype(np.uint8)).save(out/"facade_rgb.png")
            summary["inspection_error_m"] = float(np.linalg.norm(position()-goal))
            ret = path_on_grid(position(),start,boxes,memory,goal[2])
            for target in ret:
                outcome = fly(target,"Return", watch=GUARDED)
                if outcome != "reached":
                    break
            if ret and outcome == "reached":
                outcome = fly(home,"Return to launch hover")
            summary["return_error_m"] = float(np.linalg.norm(position()-home))
            summary["passed"] = bool(ret and outcome == "reached" and
                                     any(e["kind"] == "depth_blocked" for e in events)
                                     and summary["inspection_error_m"] < .8)
        summary["result"] = outcome
        summary["halted"] = halted[0]
        summary["stop"] = stop_state
        return summary
    finally:
        if samples:
            path = np.asarray(samples)
            summary["obstacle_min_center_clearance_m"] = float(barrier_box_dist(path, barrier).min())
            building_clearance = float("inf")
            for block in np.array_split(path,max(1,len(path)//1024)):
                if len(block):
                    offsets = np.maximum(np.maximum(boxes[None,:,0]-block[:,None],
                                                    block[:,None]-boxes[None,:,1]),0.)
                    building_clearance = min(building_clearance,float(np.linalg.norm(offsets,axis=2).min()))
            summary["building_min_center_clearance_m"] = building_clearance
            summary["passed"] &= min(summary["obstacle_min_center_clearance_m"],building_clearance) >= 1.
            np.save(out/"flight.npy",path)
        summary["occupied_voxels"] = len(memory)
        summary["known_free_voxels"] = len(free)
        total_distance = float(sum(np.linalg.norm(b-a) for a,b in
                                   zip(np.asarray(samples)[:-1], np.asarray(samples)[1:]))) \
            if len(samples) > 1 else 0.
        summary["observe_actions"] = observe_actions
        summary["observe_drift_m"] = float(observe_drift[0])
        summary["observe_cost_ratio"] = float(observe_drift[0]/total_distance) if total_distance else 0.
        gates = [e["gate"] for e in events if e.get("kind") == "gate"]
        summary["gate_counts"] = dict(clear=gates.count("clear"),
                                      blocked=gates.count("blocked"),
                                      undecidable=gates.count("undecidable"))
        summary["gate_forced"] = gate_forced[0]
        summary["c_min"] = float(C_MIN)
        summary["failclosed"] = bool(FAILCLOSED)
        summary["guarded"] = GUARDED
        summary["evidence_schema"] = ('map_delta_and_queries_v3' if os.environ.get('WM_GUARD_V3', '0') == '1'
                                      else 'map_delta_and_queries_v2' if os.environ.get('WM_GUARD_V2', '0') == '1'
                                      else 'map_delta_and_queries_v1') if EVIDENCE else None
        summary["barrier_late_m"] = BARRIER_LATE_M
        summary["barrier_unseen"] = BARRIER_UNSEEN
        summary["barrier_late"] = late_state
        if late_state["armed"]:
            # The verdict the gate was holding at the moment the box became real.
            summary["gate_at_arm"] = late_state["gate"]
        summary["degraded_count"] = degraded_count[0]
        gate_clears = [e for e in events if e.get("kind") == "gate" and e.get("gate") == "clear"]
        summary["false_pass_proxy"] = 0. if not gate_clears else float(sum(
            1 for e in gate_clears if e.get("predicted_clearance_m", 0.) < M_MIN))/len(gate_clears)
        # Real false-pass: only measurable on legs the gate actually released.
        settled = [c for c in clears if "measured_clearance_m" in c]
        summary["false_pass_samples"] = len(settled)
        summary["false_pass_rate"] = (float(sum(1 for c in settled if c["false_pass"]))/len(settled)
                                      if settled else None)
        summary["clear_legs"] = len(clears)
        summary["min_measured_clear_m"] = (round(min(c["measured_clearance_m"]
                                                     for c in settled), 4)
                                           if settled else None)
        summary["false_pass_legs"] = [dict(segment=c["segment"],
                                           measured_m=round(c["measured_clearance_m"], 4))
                                      for c in settled if c["false_pass"]]
        # Per-leg evidence behind every CLEAR: what the queried envelope held.
        summary["clear_leg_detail"] = [
            dict(segment=c["segment"],
                 start=int(c["start"]),
                 coverage=round(c["coverage"], 4),
                 predicted_m=round(c["predicted_clearance_m"], 4),
                 tube=c.get("tube"),
                 measured_m=(round(c["measured_clearance_m"], 4)
                             if "measured_clearance_m" in c else None),
                 false_pass=bool(c.get("false_pass", False)))
            for c in clears]
        summary["last_clear"] = (dict(segment=settled[-1]["segment"],
                                      measured_m=round(settled[-1]["measured_clearance_m"], 4))
                                  if settled else None)
        # A4 (redesigned): within one anchor+window, observation must not lower coverage.
        inplace = [a for a in observe_actions if not a.get("probe_m")]
        summary["a4_same_window_regressions"] = int(sum(
            1 for a in inplace if a["coverage_after"] < a["coverage_before"]-1e-9))
        (out/"occupied_voxels.json").write_text(json.dumps(sorted(memory)),encoding="utf-8")
        (out/"known_free_voxels.json").write_text(json.dumps(sorted(free)),encoding="utf-8")
        if TIME_INDEX:
            stats = dict(
                budget_ms=timing["budget_ms"], frames=timing["frames"],
                index_update=summarize(timing["t_index"]),
                gate_block=summarize(timing["t_gate"]),
                stop_query=summarize([q for q in timing["t_query"] if q is not None]),
                delta_cells=summarize(timing["delta"]),
                index_overruns=int(sum(1 for v in timing["t_index"] if v > timing["budget_ms"])),
                gate_overruns=int(sum(1 for v in timing["t_gate"] if v > timing["budget_ms"])),
                worst_decision_ms=(round(max(timing["t_index"]) + max(timing["t_gate"]), 4)
                                   if timing["t_gate"] and timing["t_index"] else None),
                note="wall clock inside the control loop; budget is 16.67 ms at 60 Hz; "
                     "gate_block includes the depth observation pass when one runs",
                sense_capture=summarize([s['capture_ms'] for s in timing['sense_stages']]),
                sense_readback=summarize([s['readback_ms'] for s in timing['sense_stages']]),
                sense_cloud=summarize([s['cloud_ms'] for s in timing['sense_stages']]),
                sense_map=summarize([s['map_ms'] for s in timing['sense_stages']]),
                sense_journal=summarize([s['journal_ms'] for s in timing['sense_stages']]),
                sense_total=summarize([s['total_ms'] for s in timing['sense_stages']]),
                decision_to_hold_command=summarize([
                    s['decision_to_hold_command_ms'] for s in timing['scan_timeline']
                    if 'decision_to_hold_command_ms' in s]),
                decision_to_physics_return=summarize([
                    s['decision_to_physics_return_ms'] for s in timing['scan_timeline']
                    if 'decision_to_physics_return_ms' in s]),
                decision_to_actuator_write=summarize([
                    s['decision_to_actuator_write_ms'] for s in timing['scan_timeline']
                    if 'decision_to_actuator_write_ms' in s]),
                decision_to_simulation_return=summarize([
                    s['decision_to_simulation_return_ms'] for s in timing['scan_timeline']
                    if 'decision_to_simulation_return_ms' in s]),
                blocking_sense_after_hold=summarize([
                    s['blocking_sense_after_hold_ms'] for s in timing['scan_timeline']
                    if 'blocking_sense_after_hold_ms' in s]),
                refusal_to_command=summarize([
                    s['refusal_to_command_ms'] for s in timing['scan_timeline']
                    if 'refusal_to_command_ms' in s]),
                refusal_to_physics_return=summarize([
                    s['refusal_to_physics_return_ms'] for s in timing['scan_timeline']
                    if 'refusal_to_physics_return_ms' in s]),
                refusal_to_actuator_write=summarize([
                    s['refusal_to_actuator_write_ms'] for s in timing['scan_timeline']
                    if 'refusal_to_actuator_write_ms' in s]),
                refusal_to_simulation_return=summarize([
                    s['refusal_to_simulation_return_ms'] for s in timing['scan_timeline']
                    if 'refusal_to_simulation_return_ms' in s]),
                scan_events=len(timing['scan_timeline']))
            summary["timing"] = stats
            (out / "timing.json").write_text(json.dumps(
                dict(stats=stats, index_series=timing["t_index"],
                     gate_series=timing["t_gate"], query_series=timing["t_query"],
                     delta_series=timing["delta"], sense_stages=timing['sense_stages'],
                     scan_timeline=timing['scan_timeline']), indent=2), encoding="utf-8")
        (out/"summary.json").write_text(json.dumps(summary,indent=2),encoding="utf-8")
