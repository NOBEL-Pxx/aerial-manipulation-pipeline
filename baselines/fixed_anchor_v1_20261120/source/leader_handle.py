# -*- coding: utf-8 -*-
"""Primitive-only leader handle and trigger; no follower asset mutation."""
def install_leader_handle(stage, leader_prim_path):
    from pxr import Usd, UsdGeom, Gf
    gripper = None
    for prim in Usd.PrimRange(stage.GetPrimAtPath(leader_prim_path)):
        path = str(prim.GetPath())
        if path.endswith('/gripper_link'):
            gripper = prim
        if path.endswith('/moving_jaw_so101_v1_link') or path.endswith('/wrist_roll_follower_so101_v1'):
            UsdGeom.Imageable(prim).MakeInvisible()
    if gripper is None:
        raise RuntimeError('主臂gripper_link未找到')
    base = str(gripper.GetPath()) + '/TeleopHandle'
    UsdGeom.Xform.Define(stage, base)
    grip = UsdGeom.Cylinder.Define(stage,base+'/Grip')
    grip.CreateRadiusAttr(.0125)
    grip.CreateHeightAttr(.10)
    grip.CreateAxisAttr('Z')
    grip.CreateDisplayColorAttr([Gf.Vec3f(.10,.13,.17)])
    UsdGeom.XformCommonAPI(grip).SetTranslate(Gf.Vec3d(0.,0.,-.05))
    trigger = UsdGeom.Xform.Define(stage,base+'/TriggerHinge')
    UsdGeom.XformCommonAPI(trigger).SetTranslate(Gf.Vec3d(0.,.022,-.015))
    block = UsdGeom.Cube.Define(stage,base+'/TriggerHinge/Trigger')
    block.CreateSizeAttr(1.)
    block.CreateDisplayColorAttr([Gf.Vec3f(1.,.28,.025)])
    transform = UsdGeom.XformCommonAPI(block)
    transform.SetScale(Gf.Vec3f(.012,.012,.045))
    transform.SetTranslate(Gf.Vec3d(0.,0.,-.0225))
    return str(trigger.GetPath())


def update_trigger(stage,path,g):
    from pxr import UsdGeom,Gf
    UsdGeom.XformCommonAPI(stage.GetPrimAtPath(path)).SetRotate(Gf.Vec3f(-25.*float(g),0.,0.))
