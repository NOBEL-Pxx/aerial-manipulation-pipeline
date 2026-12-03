"""Bind a controlled material pair in the runtime stage, before physics reset."""
def bind_pair_material(stage,coefficient):
    from pxr import Usd,UsdShade,UsdPhysics,PhysxSchema
    material=UsdShade.Material.Define(stage,'/World/ControlledGripMaterial')
    api=UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    api.CreateStaticFrictionAttr(coefficient);api.CreateDynamicFrictionAttr(coefficient)
    api.CreateRestitutionAttr(0.)
    PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr('average')
    roots=['/World/envs/env_0/Payload',
        '/World/envs/env_0/Follower/base_link/MountedArm/SO101/gripper',
        '/World/envs/env_0/Follower/base_link/MountedArm/SO101/moving_jaw_so101_v1']
    report=[]
    for path in roots:
        body=stage.GetPrimAtPath(path)
        UsdShade.MaterialBindingAPI.Apply(body).Bind(material,
            bindingStrength=UsdShade.Tokens.strongerThanDescendants,materialPurpose='physics')
        shapes=[p for p in Usd.PrimRange(body,Usd.TraverseInstanceProxies()) if p.HasAPI(UsdPhysics.CollisionAPI)]
        if not shapes:raise RuntimeError('Missing collision shapes '+path)
        for shape in shapes:
            bound,_=UsdShade.MaterialBindingAPI(shape).ComputeBoundMaterial(materialPurpose='physics')
            if bound.GetPath()!=material.GetPath():raise RuntimeError('Material override did not bind '+str(shape.GetPath()))
        report.append(dict(body=path,colliders=len(shapes),material=str(material.GetPath()),
                           static_friction=coefficient,dynamic_friction=coefficient,combine='average'))
    return report
