"""A second wall in front of the vehicle, and the scalar brake does not see it.

The revision replaced the isotropic brake with the closing speed toward the *nearest*
surface. That fixes the parallel-wall over-conservatism and opens a worse hole: the
nearest surface decides the brake term, and the surface the vehicle is actually
driving into need not be the nearest one.

Scene: vehicle at the origin, velocity (1, 0, 0) at 1.00 m/s. A side wall at y = +0.50
and a front wall at x = +0.70. The fitted brake is c(v) = 0.47 v + v^2/5.7, the body
envelope 0.433 m, the margin 0.

Readings, all at the same query:

  isotropic       nearest obstacle 0.50, full speed brake      -> fails (over-conservative)
  nearest-normal  v_perp = max(0, -v . n_nearest) = 0           -> passes  <-- the hole
  projection      c(v) * (v . n_nearest) / v = 0                -> passes  <-- same hole
  stop sweep      brake along v from every station, capsule    -> fails  <-- correct

The sweep's threshold is c(v) + r_env = 1.078 m of front-wall clearance, so the
two-wall scene is not vacuous: put the front wall at 1.20 m and it passes.

The file also records the second arithmetic the reviewer asked for: the closing-speed
form c(v_perp) is not the projection of the fitted along-velocity brake. For convex c
with c(0) = 0, c(v cos t) <= cos t * c(v), so the closing-speed form *underestimates*
the along-velocity projection whenever the fit is convex, by 0.044 m at 60 degrees.

Output: results/multi_obstacle_20261120/witness.json
"""
import json, math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/multi_obstacle_20261120'
RENV = 0.4330
MARGIN = 0.0
V = 1.00
SIDE = 0.50
FRONT = 0.70


def closure(v):
    return 0.47 * v + v * v / 5.7


def readings(side, front, v=V, renv=RENV, margin=MARGIN):
    b = closure(v)
    nearest = min(side, front)
    # nearest surface is the side wall unless the front wall is closer
    if side <= front:
        cos = 0.0                    # velocity is parallel to the side wall
    else:
        cos = 1.0                    # velocity points at the front wall
    sweep_gap = front - b - renv - margin
    iso_gap = nearest - renv - b - margin
    close_gap = nearest - renv - closure(cos * v) - margin
    proj_gap = nearest - renv - closure(v) * cos - margin
    return dict(nearest=round(nearest, 4), brake=round(b, 4), cos=cos,
                isotropic=round(iso_gap, 4), nearest_normal=round(close_gap, 4),
                projection=round(proj_gap, 4), stop_sweep=round(sweep_gap, 4),
                front_threshold=round(b + renv + margin, 4))


def main():
    OUT.mkdir(exist_ok=True)
    head = readings(SIDE, FRONT)
    clear = readings(SIDE, 1.20)
    out = dict(geometry=dict(side_wall_y=SIDE, front_wall_x=FRONT, speed=V,
                             renv=RENV, margin=MARGIN,
                             note='vehicle at the origin, velocity along +x'),
               at_query=head, front_wall_at_1_20=clear)
    # closing-speed form vs along-velocity projection, at 60 degrees
    v, t = 1.0, math.radians(60.)
    out['closure_vs_projection'] = dict(
        speed=v, angle_deg=60, closing_speed=round(v * math.cos(t), 4),
        c_of_closing=round(closure(v * math.cos(t)), 4),
        c_times_cos=round(closure(v) * math.cos(t), 4),
        gap_underestimate=round(closure(v) * math.cos(t) - closure(v * math.cos(t)), 4),
        convexity_note=('c(v cos t) <= cos t c(v) for c convex with c(0)=0, so '
                        'the closing-speed form is a relaxation of the projection'))
    (OUT / 'witness.json').write_text(json.dumps(out, indent=1), encoding='utf-8')
    print(json.dumps(out, indent=2))


if __name__ == '__main__':
    main()
