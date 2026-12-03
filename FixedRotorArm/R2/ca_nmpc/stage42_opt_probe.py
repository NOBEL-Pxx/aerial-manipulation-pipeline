import mujoco, stage3_common as c
m,_=c.load()
print([a for a in dir(m.opt) if 'filter' in a.lower() or 'act' in a.lower()])
print('enable', m.opt.enableflags, 'disable', m.opt.disableflags)
print('filterexact default?', 'FilterExact' in dir(mujoco.mjtEnableBit))
