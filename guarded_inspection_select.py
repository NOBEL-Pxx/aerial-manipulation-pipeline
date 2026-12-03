"""Select the guard rule by environment, leaving the v1 path untouched by default."""

import os

if os.environ.get('WM_GUARD_FACTOR', '0') == '1':
    # 2x2 factorial: corridor enumeration and ring geometry fixed separately.
    from guarded_inspection_factor import guarded_motion_evidence as _gate_f
    _COR = os.environ.get('WM_F_CORRIDOR', 'walk')
    _RING = os.environ.get('WM_F_RING', 'impl')
    _PADD = float(os.environ.get('WM_F_RADIUS', '0.55'))

    def guarded_motion_evidence(*args, **kwargs):
        kwargs.setdefault('corridor', _COR)
        kwargs.setdefault('ring', _RING)
        kwargs.setdefault('radius', _PADD)
        return _gate_f(*args, **kwargs)
elif os.environ.get('WM_GUARD_V4', '0') == '1':
    # Second gate: same claim, independent arithmetic (closed-form slab clipping).
    # The radius is a parameter rather than a constant so the audit can ask the same
    # rule at the documented radius and at one cell per axis.
    from guarded_inspection_v4 import guarded_motion_evidence as _gate_v4
    _PAD = float(os.environ.get('WM_GUARD_V4_RADIUS', '0.55'))

    def guarded_motion_evidence(*args, **kwargs):
        kwargs.setdefault('radius', _PAD)
        return _gate_v4(*args, **kwargs)
elif os.environ.get('WM_GUARD_V3', '0') == '1':
    from guarded_inspection_v3 import guarded_motion_evidence
elif os.environ.get('WM_GUARD_V2', '0') == '1':
    from guarded_inspection_v2 import guarded_motion_evidence
else:
    from guarded_inspection import guarded_motion_evidence
