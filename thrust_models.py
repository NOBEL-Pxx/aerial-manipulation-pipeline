"""Explicit virtual-rotor models, independent of visual/link origins.

The 0.13 candidate changes lever magnitude only, retaining our virtual channel
order and yaw convention. It is NOT the stock ARL matrix copied by name.
"""
import numpy as np

NAMES=('back_left_prop','back_right_prop','front_left_prop','front_right_prop')

def get_model(name='baseline010'):
    if name not in ('baseline010','candidate013_same_channels','unsat_yaw010','sat_forced'):
        raise ValueError('Unknown thrust model '+name)
    lever=.1 if name!='candidate013_same_channels' else .13
    positions=np.array([[-lever,lever,0.],[-lever,-lever,0.],
                        [lever,lever,0.],[lever,-lever,0.]])
    # unsat_yaw010: E3 对照语料专用——偏航臂 0.07→0.10，降低分配伪逆放大（3.57→2.5 倍），
    # 使悬停 scale≈1（不饱和）。仅改这一个量，其余与 baseline010 完全一致。
    # sat_forced: E3 强制饱和专用——偏航臂 0.07→0.03，伪逆放大 3.57→8.33 倍，
    # 把 k 缩放顶到饱和体制（δpk 必触限）。仅改这一个量。
    if name=='unsat_yaw010':
        yaw=np.array([.10,-.10,-.10,.10])
    elif name=='sat_forced':
        yaw=np.array([.03,-.03,-.03,.03])
    else:
        yaw=np.array([.07,-.07,-.07,.07])
    moments=np.cross(positions,np.array([0.,0.,1.])).T
    moments[2]=yaw
    A=np.vstack([np.ones(4),moments]).astype('float32')
    return dict(name=name,virtual_channel_names=list(NAMES),points_body_m=positions,
                yaw_Nm_per_N=yaw,allocation=A,force_direction_body=np.array([0.,0.,1.]),
                applied_body='base_link',application='combined wrench at base_link COM',
                virtual_z_identified=False,
                point_interpretation='xy of equivalent vertical thrust lines; z=0 is a display convention',
                provenance=('existing validated controller' if name=='baseline010' else
                    ('official 0.13m magnitude sensitivity; original channel/yaw convention retained'
                     if name=='candidate013_same_channels' else
                     ('E3 unsaturated-control contrast: yaw arm 0.10 (vs 0.07), all else identical'
                      if name=='unsat_yaw010' else
                      'E3 forced-saturation: yaw arm 0.03 (vs 0.07), all else identical'))),
                hardware_mapping_verified=False)
