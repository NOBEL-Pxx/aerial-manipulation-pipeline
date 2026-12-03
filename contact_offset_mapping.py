"""Mapping-only perturbation AFTER the frozen scored physical window."""
from contact_envelope_diagnostics import ContactEnvelopeDiagnostics as Base
from pathlib import Path
import json
import numpy as np
class ContactEnvelopeDiagnostics(Base):
    def finish(self,simulation,scene):
        super().finish()
        from pxr import PhysxSchema
        path='/World/envs/env_0/Follower/base_link/collisions/mesh_0/box'
        view=self.robot.root_physx_view
        read=lambda:np.asarray(view.get_contact_offsets().numpy()).copy()
        before=read();prim=self.stage.GetPrimAtPath(path)
        applied=prim.HasAPI(PhysxSchema.PhysxCollisionAPI)
        api=PhysxSchema.PhysxCollisionAPI.Apply(prim)
        attr=api.GetContactOffsetAttr();authored=attr.HasAuthoredValueOpinion();old=attr.Get()
        result=dict(phase='mapping after contact_probe and task output; exclude from controller evaluation',
                    collider=path,before=before.tolist(),marker=.0314159)
        try:
            api.CreateContactOffsetAttr(.0314159)
            simulation.step(render=False);scene.update(1/60)
            tagged=read();changed=np.argwhere(np.abs(tagged-before)>1e-7)
            result.update(tagged=tagged.tolist(),changed_indices=changed.tolist(),
                marker_seen=bool(len(changed)==1 and abs(tagged[tuple(changed[0])]-.0314159)<1e-6))
            if result['marker_seen']:
                result['mapped_original_contact_offset_m']=float(before[tuple(changed[0])])
                result['mapped_original_rest_offset_m']=float(view.get_rest_offsets().numpy()[tuple(changed[0])])
        except Exception as exc:result['error']=repr(exc)
        finally:
            if authored:attr.Set(old)
            else:attr.Clear()
            if not applied:prim.RemoveAPI(PhysxSchema.PhysxCollisionAPI)
            simulation.step(render=False);scene.update(1/60)
            restored=read();result['restored']=restored.tolist();result['restoration_matches']=bool(np.allclose(before,restored,atol=1e-7))
            (self.out/'offset_path_mapping.json').write_text(json.dumps(result,indent=2))
