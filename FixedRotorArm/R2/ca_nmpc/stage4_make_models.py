from pathlib import Path

src = Path('model/underactuated_arm_stage3.xml').read_text(encoding='utf-8')
# D2: no wall collision geometry, all else identical.
lines = [ln for ln in src.splitlines() if '<geom name="wall"' not in ln]
nowall = '\n'.join(lines) + '\n'
Path('model/underactuated_arm_stage4_nowall.xml').write_text(nowall, encoding='utf-8')
# D3: ideal actuator, no wall.
ideal = nowall.replace('dyntype="filter" dynprm="0.05"', 'dyntype="none"')
Path('model/underactuated_arm_stage4_ideal_actuator.xml').write_text(ideal, encoding='utf-8')
print('nowall bytes', len(nowall), 'ideal bytes', len(ideal))
