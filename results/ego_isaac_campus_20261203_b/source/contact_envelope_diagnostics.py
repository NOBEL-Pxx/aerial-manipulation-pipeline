"""Read-only PhysX contact reports and matched articulation state."""
import json
from pathlib import Path
import numpy as np
class ContactEnvelopeDiagnostics:
    def __init__(self,stage,robot,out):
        from omni.physx import get_physx_simulation_interface
        self.stage,self.robot,self.out=stage,robot,Path(out)
        self.frame=None;self.pending=[];self.errors=[];self.geometry={}
        self.contacts=(self.out/'contact_pairs.jsonl').open('w',encoding='utf-8')
        self.states=(self.out/'body_pose_frames.jsonl').open('w',encoding='utf-8')
        self.sub=get_physx_simulation_interface().subscribe_contact_report_events(self.on_contacts)
    def on_contacts(self,headers,data,*extra):
        from pxr import PhysicsSchemaTools
        for h in headers:
            try:
                paths={n:str(PhysicsSchemaTools.intToSdfPath(getattr(h,n))) for n in ['actor0','actor1','collider0','collider1']}
                if not any('Follower' in p for p in paths.values()):continue
                points=[]
                for j in range(h.contact_data_offset,h.contact_data_offset+h.num_contact_data):
                    c=data[j]
                    points.append(dict(position=list(c.position),normal=list(c.normal),impulse=list(c.impulse),
                        separation=float(c.separation),face0=int(c.face_index0),face1=int(c.face_index1)))
                self.pending.append(dict(frame=self.frame,event_type=str(h.type),**paths,contacts=points))
            except Exception as exc:self.errors.append('callback '+repr(exc))
    def collider(self,path,actor):
        from pxr import UsdGeom,UsdPhysics,PhysxSchema
        prim=self.stage.GetPrimAtPath(path)
        result=dict(path=path,type=prim.GetTypeName(),actor=actor)
        api=PhysxSchema.PhysxCollisionAPI(prim)
        for name,attr in [('contact_offset',api.GetContactOffsetAttr()),('rest_offset',api.GetRestOffsetAttr())]:
            value=attr.Get();result[name]=str(value) if value is None or not np.isfinite(value) else float(value)
            result[name+'_authored']=attr.HasAuthoredValueOpinion()
        result['approximation']=UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get()
        points=UsdGeom.Mesh(prim).GetPointsAttr().Get() if prim.IsA(UsdGeom.Mesh) else None
        if prim.IsA(UsdGeom.Cube):
            half=float(UsdGeom.Cube(prim).GetSizeAttr().Get())/2
            from pxr import Gf
            points=[Gf.Vec3d(x,y,z) for x in [-half,half] for y in [-half,half] for z in [-half,half]]
        if points is not None:
            cache=UsdGeom.XformCache()
            relative=cache.GetLocalToWorldTransform(prim)*cache.GetLocalToWorldTransform(self.stage.GetPrimAtPath(actor)).GetInverse()
            local=np.array([relative.Transform(p) for p in points],dtype=float)
            result['points_in_actor']=local.tolist()
            result['support_semantics']='USD source mesh support, not proof of cooked rounded collider support'
        return result
    def after_step(self,frame):
        r=self.robot.data
        def host(v):
            v=v.torch if hasattr(v,'torch') else v
            return v.cpu().numpy()
        positions=host(r.body_pos_w)[0];quats=host(r.body_quat_w)[0]
        row=dict(frame=int(frame),body_names=self.robot.body_names,
            positions=positions.tolist(),quaternions_xyzw=quats.tolist(),
            angular_velocity_world=host(r.body_ang_vel_w)[0].tolist(),
            joint_positions=host(r.joint_pos)[0].tolist(),joint_velocities=host(r.joint_vel)[0].tolist())
        self.states.write(json.dumps(row)+'\n')
        for event in self.pending:
            for index in [0,1]:
                path=event['collider'+str(index)];actor=event['actor'+str(index)]
                if path not in self.geometry:
                    try:self.geometry[path]=self.collider(path,actor)
                    except Exception as exc:self.geometry[path]=dict(error=repr(exc),actor=actor)
            event['pose_frame']=int(frame)
            self.contacts.write(json.dumps(event)+'\n')
        self.pending.clear()
    def finish(self):
        self.states.flush();self.contacts.flush()
        offsets={}
        meta=self.robot.root_physx_view.shared_metatype
        offsets['metatype_fields']={name:str(getattr(meta,name)) for name in dir(meta)
            if not name.startswith('_') and ('shape' in name or 'link' in name)}
        for name in ['get_contact_offsets','get_rest_offsets']:
            try:
                v=getattr(self.robot.root_physx_view,name)()
                offsets[name]=v.numpy().tolist() if hasattr(v,'numpy') else v.tolist()
            except Exception as exc:offsets[name]=dict(error=repr(exc))
        (self.out/'collider_geometry.json').write_text(json.dumps(self.geometry,indent=2))
        (self.out/'contact_diagnostics.json').write_text(json.dumps(dict(errors=self.errors,
            runtime_offsets_unmapped_shape_order=offsets,
            note='USD sentinel/default values are not resolved effective offsets; runtime arrays not assigned to colliders without shape mapping'),indent=2))
