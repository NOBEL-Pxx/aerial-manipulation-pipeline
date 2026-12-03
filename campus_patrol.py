# -*- coding: utf-8 -*-
"""Campus perimeter route derived from authored collision bounds."""
import numpy as np


def plan_perimeter(path, margin=40., roof_margin=30.):
    from pxr import Usd, UsdGeom, UsdPhysics
    stage = Usd.Stage.Open(path)
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default','render','proxy'])
    boxes=[]
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            bound=cache.ComputeWorldBound(prim).ComputeAlignedRange()
            lo,hi=np.asarray(bound.GetMin()),np.asarray(bound.GetMax())
            if hi[2]-lo[2]>2.:
                boxes.append([lo,hi])
    if not boxes:
        raise RuntimeError('校园未提供建筑碰撞体，拒绝生成验收航线')
    boxes=np.asarray(boxes)
    lo=boxes[:,0,:].min(0); hi=boxes[:,1,:].max(0)
    visual=cache.ComputeWorldBound(stage.GetDefaultPrim()).ComputeAlignedRange()
    altitude=max(float(visual.GetMax()[2]),float(hi[2]))+roof_margin
    west,south=lo[:2]-margin; east,north=hi[:2]+margin
    # Start at the north edge near the existing launch site, clockwise once,
    # then return to exactly the same edge point. Takeoff/transit are separate.
    start=np.array([0.,north,altitude])
    route=np.array([start,[east,north,altitude],[east,south,altitude],
                    [west,south,altitude],[west,north,altitude],start])
    return dict(route=route,boxes=boxes,altitude=altitude,
                length=float(np.linalg.norm(np.diff(route,axis=0),axis=1).sum()),
                building_count=len(boxes),lower=lo,upper=hi)


def distance_to_segments(position, route):
    a,b=route[:-1],route[1:]
    d=b-a
    fraction=np.clip(np.sum((position-a)*d,axis=1)/np.sum(d*d,axis=1),0.,1.)
    return float(np.linalg.norm(position-(a+fraction[:,None]*d),axis=1).min())
