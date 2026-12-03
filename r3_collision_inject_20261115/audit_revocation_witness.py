"""A constructed witness that separates the endpoint reading from the stationwise one,
with braking taken in the direction the vehicle is actually travelling.

Earlier versions of this witness flew parallel to a wall and charged the full braking
travel against the wall-normal clearance. That is the wrong direction to charge it in:
a vehicle braking along a tangential velocity keeps its wall-normal gap. The
construction here heads at the wall and turns away, so the closing speed is real and a
revocation on the approach leaves the stopped body inside the wall.

Geometry: wall plane y = 0, occupied y < 0, free y > 0. In arclength:

  1. vertical descent at x = 0, clearance 1.60 -> 0.85 m, speed 1.00 m/s, heading (0,-1)
  2. quarter fillet of radius 0.15, heading (0,-1) -> (1,0), clearance 0.85 -> 0.70 m
  3. horizontal run, clearance 0.70 m, speed 1.00 -> 0.10 m/s over 0.35 m

At the fillet entry the vehicle is 0.85 m from the wall closing at 1.00 m/s: it needs
r_env + c(1.00) = 0.433 + 0.645 = 1.078 m of normal room and has 0.85 m, so the stopped
body sits 0.23 m inside the wall. The nominal path itself never touches: the deepest
clearance is 0.70 m against a 0.433 m reach. At the endpoint the vehicle is 0.70 m away
at 0.10 m/s and passes both readings.

Readings, per 0.02 m station:
  isotropic   - clearance >= r_env + c(|v|)
  directional - clearance >= r_env + c(v_close), v_close = max(0, -v.n) |v|
  stop set    - the body swept over [0, c(|v|)] along the heading stays outside the wall

Output: results/revocation_witness_20261120/witness.json
"""
import json, math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/revocation_witness_20261120'

RENV = {'inscribed': 0.2505, 'worst': 0.4330}
Y_TOP = 1.60
Y_LEG = 0.85          # clearance where the descent hands over to the fillet
Y_PAR = 0.70          # clearance of the parallel run
R_FIL = 0.15
V_FAST = 1.00
V_END = 0.10
L_RUN = 0.2144         # chosen so the three segments sum to 1.200 m exactly
STEP = 0.02


def closure(v):
    return 0.47 * v + v * v / 5.7


def admissible(room, cos, renv):
    """Speed at which the projected brake just consumes the available room."""
    need = max(room - renv, 0.0) / max(cos, 1e-9)
    lo, hi = 0.0, 3.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if closure(mid) < need else (lo, mid)
    return lo


def stations():
    """(s, y, heading unit vector, speed) sampled at 0.02 m of arclength."""
    L1 = Y_TOP - Y_LEG
    L2 = R_FIL * math.pi / 2
    L3 = L_RUN
    total = L1 + L2 + L3
    out, n = [], int(math.ceil(total / STEP)) + 1
    for i in range(n):
        s = total * i / (n - 1)
        if s <= L1:
            y, h, v = Y_TOP - s, (0., -1.), V_FAST
        elif s <= L1 + L2:
            a = math.pi + (s - L1) / R_FIL          # 180 -> 270 deg
            cx, cy = R_FIL, Y_LEG
            y = cy + R_FIL * math.sin(a)
            h = (-math.sin(a), math.cos(a))
        elif True:
            t = (s - L1 - L2) / L3
            y, h = Y_PAR, (1., 0.)
            v = V_FAST + (V_END - V_FAST) * t
        else:
            raise AssertionError
        if s > L1 and s <= L1 + L2:
            v = V_FAST
        out.append((s, y, h, v))
    return out, dict(L1=round(L1, 4), L2=round(L2, 4), L3=round(L3, 4), H=round(total, 4))


def main():
    OUT.mkdir(exist_ok=True)
    st, geom = stations()
    out = dict(geometry=geom, renv=RENV, closure_law='0.47 v + v^2/5.7',
               speeds=[V_FAST, V_END], clearances=[Y_LEG, Y_PAR, Y_TOP],
               fillet_radius=R_FIL, per_radius={},
               rows=[dict(s=round(s, 4), y=round(y, 4), heading=[round(x, 4) for x in h],
                          v=round(v, 4)) for s, y, h, v in st])
    for key, renv in RENV.items():
        iso, dire, proj, sett = [], [], [], []
        for s, y, h, v in st:
            cos = max(0.0, -h[1])
            v_close = cos * v
            iso.append(y - renv - closure(v))
            dire.append(y - renv - closure(v_close))
            proj.append(y - renv - closure(v) * cos)
            # the fallback brakes along its own velocity vector, so the room it consumes
            # in the wall normal is the projection of the along-velocity brake
            y_end = y + h[1] * closure(v)
            sett.append(min(y, y_end) - renv)
        i = min(range(len(st)), key=lambda j: dire[j])
        out['per_radius'][key] = dict(
            isotropic_min=round(min(iso), 4),
            directional_min=round(min(dire), 4),
            projection_min=round(min(proj), 4),
            stop_set_min=round(min(sett), 4),
            isotropic_end=round(iso[-1], 4),
            directional_end=round(dire[-1], 4),
            projection_end=round(proj[-1], 4),
            stop_set_end=round(sett[-1], 4),
            endpoint_passes=bool(dire[-1] >= 0),
            stationwise_passes=bool(min(dire) >= 0),
            witness=bool(dire[-1] >= 0 > min(dire)),
            witness_station=dict(s=round(st[i][0], 3), y=round(st[i][1], 4),
                                 v_close=round(max(0.0, -st[i][2][1]) * st[i][3], 4),
                                 heading=[round(x, 3) for x in st[i][2]]),
            needed_normal_room=round(renv + closure(max(0.0, -st[i][2][1]) * st[i][3]), 4),
            available_normal_room=round(st[i][1], 4),
            body_penetration=round(-min(sett), 4),
            closure_at_witness=round(closure(st[i][3]), 4),
            admissible_at_witness=round(admissible(st[i][1], max(0.0, -st[i][2][1]), renv), 4))
    (OUT / 'witness.json').write_text(json.dumps(out, indent=1), encoding='utf-8')
    print(json.dumps(out['per_radius'], indent=2))


if __name__ == '__main__':
    main()
