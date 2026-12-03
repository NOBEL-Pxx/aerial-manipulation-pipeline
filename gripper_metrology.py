"""Surface intersections along opening X at y=constant,z=-depth.

Uses instance-proxy mesh vertices only for body-local surface geometry, and
physics poses (xyzw) for motion. No world USD bounds or body-origin distances.
"""
import numpy as np


def rotation(q):
    x,y,z,w = q
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])


class FingerMetrology:
    def __init__(self, stage, root):
        from pxr import Usd, UsdGeom, UsdPhysics
        self.geometry = {}
        cache = UsdGeom.XformCache()
        for prim in Usd.PrimRange(stage.GetPrimAtPath(root), Usd.TraverseInstanceProxies()):
            path = str(prim.GetPath())
            if not prim.IsA(UsdGeom.Mesh) or not any(s in path for s in (
                '/visuals/wrist_roll_follower_so101_v1/', '/visuals/moving_jaw_so101_v1/')):
                continue
            body = prim
            while body and not body.HasAPI(UsdPhysics.RigidBodyAPI):
                body = body.GetParent()
            mesh = UsdGeom.Mesh(prim)
            vertices = np.asarray(mesh.GetPointsAttr().Get(), dtype=float)
            matrix = np.asarray(cache.GetLocalToWorldTransform(prim)*cache.GetLocalToWorldTransform(body).GetInverse())
            vertices = (np.c_[vertices,np.ones(len(vertices))] @ matrix)[:,:3]
            counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
            if not np.all(counts == 3):
                raise ValueError('metrology requires triangulated fingers')
            self.geometry[body.GetName()] = vertices[np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1,3)]
        if len(self.geometry) != 2:
            raise ValueError('expected exactly two physical finger meshes')

    @staticmethod
    def intersections(triangles, depth, x_line=0.0):
        a = triangles[:,0,:]
        u = triangles[:,1,:]-a
        v = triangles[:,2,:]-a
        det = u[:,1]*v[:,2]-u[:,2]*v[:,1]
        good = np.abs(det)>1.e-12
        a,u,v,det = a[good],u[good],v[good],det[good]
        dx,dz = x_line-a[:,1], -depth-a[:,2]
        b = (dx*v[:,2]-dz*v[:,1])/det
        c = (u[:,1]*dz-u[:,2]*dx)/det
        good = (b>=-1.e-7)&(c>=-1.e-7)&(b+c<=1+1.e-7)
        return a[good,0]+b[good]*u[good,0]+c[good]*v[good,0]

    def measure(self, robot):
        names = list(robot.body_names)
        ids = [names.index('gripper'),names.index('moving_jaw_so101_v1')]
        p = robot.data.body_pos_w.torch[0,ids].cpu().numpy()
        q = robot.data.body_quat_w.torch[0,ids].cpu().numpy()
        rf,rj = rotation(q[0]), rotation(q[1])
        fixed = self.geometry['gripper']
        moving = (self.geometry['moving_jaw_so101_v1'] @ rj.T + p[1]-p[0]) @ rf
        result = {'moving_bounds_m': [moving.reshape(-1,3).min(0).tolist(),
                                      moving.reshape(-1,3).max(0).tolist()]}
        for x_line in (0.,):
            for depth in (.02,.03,.04,.05,.06,.08):
                f = self.intersections(fixed,depth,x_line)
                j = self.intersections(moving,depth,x_line)
                key = f'y{x_line*1000:.0f}_depth{depth*1000:.0f}'
                if not len(f) or not len(j):
                    result[key] = None
                else:
                    result[key] = float(max(j.min()-f.max(),f.min()-j.max(),0.)*1000.)
        patch=[]
        for depth in (.07,.0725,.075):
            for line in (-.004,0.,.004):
                f=self.intersections(fixed,depth,line)
                j=self.intersections(moving,depth,line)
                if len(f) and len(j):
                    patch.append(max(j.min()-f.max(),f.min()-j.max(),0.)*1000.)
        result['patch70_75_min_mm']=float(min(patch)) if len(patch)==9 else None
        return result
