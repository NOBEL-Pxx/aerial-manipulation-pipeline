"""Pre-registered challenge: retain positive and negative cases; no retuning."""
from pathlib import Path
import hashlib
ROOT=Path(__file__).resolve().parent.parent
original=ROOT/'r3_collision_inject_20261115/run_pose_bound_validation.py'
text=original.read_text(encoding='utf-8')
edits={"OUT=ROOT/'results/pose_bound_validation_20261122'":"OUT=ROOT/'results/pose_collision_challenge_20261203'",
       '[(809,22.),(947,34.)]':'[(2027,24.),(2203,32.)]',
       '[(.35,.475),(.35,.6),(.7,.7),(.7,.8)]':'[(.35,.4),(.35,.475),(.7,.6),(.7,.8)]',
       "schema='conditional_pose_bound_shadow_v1'":"schema='conditional_pose_collision_challenge_v1'"}
for old,new in edits.items():
    assert text.count(old)==1,old
    text=text.replace(old,new)
# The standard scorer is hard-bound to the previous cohort; score this challenge
# through its own explicit output override rather than overwriting old metrics.
text=text.replace("str(ROOT/'r3_collision_inject_20261115/score_pose_bound_validation.py')],",
                  "str(ROOT/'r3_collision_inject_20261115/score_pose_bound_validation.py'),str(OUT)],")
namespace={'__name__':'__main__','__file__':str(original)}
exec(compile(text,str(original),'exec'),namespace)
