"""Select the guard rule by environment, leaving the v1 path untouched by default."""

import os

if os.environ.get('WM_GUARD_V2', '0') == '1':
    from guarded_inspection_v2 import guarded_motion_evidence
else:
    from guarded_inspection import guarded_motion_evidence
