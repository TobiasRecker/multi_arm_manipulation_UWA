"""Conservative sphere unions enclosing complete URDF collision-body boxes.

Each slice of a body's local AABB lies inside its circumsphere. This encloses
the entire mesh/primitive volume, not merely a finite set of mesh vertices.
Finger mimic FK uses measured driving joints, including the open configuration.
"""
import xml.etree.ElementTree as ET
import numpy as np

from uwa_cell_control.scan_separation import Geometry, Body
from .common import PAIRS,arm_velocity_limit,joint_velocity_limits,BODY_RESERVE_MODEL
from .stopping_reserve import GeometricPairQuery, body_budgets, critical_pair, sphere_distances


def box_spheres(lo, hi, spacing):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    if lo.shape != (3,) or hi.shape != (3,) or not np.isfinite([lo, hi]).all() or np.any(hi < lo) or not spacing > 0:
        raise ValueError('Invalid box/sphere spacing')
    axis = int(np.argmax(hi-lo))
    count = max(1, int(np.ceil((hi[axis]-lo[axis])/spacing)))
    half = (hi-lo)/2
    half[axis] /= count
    centres = np.tile((lo+hi)/2, (count, 1))
    centres[:, axis] = lo[axis]+half[axis]+np.arange(count)*2*half[axis]
    return centres, np.full(count, np.linalg.norm(half)+1e-9)


def sphere_aabb(centres,radii):
    """Outward-rounded bounds of complete spheres, not their centres."""
    return np.array([np.nextafter(np.min(centres-radii[:,None],axis=0),-np.inf),
                     np.nextafter(np.max(centres+radii[:,None],axis=0),np.inf)])


def aabb_separated(a,b,threshold):
    # A lower bound above the required clearance proves this pair clear.
    # Near equality/roundoff always falls back to the original fine query.
    gap=np.maximum(np.maximum(a[0]-b[1],b[0]-a[1]),0.)
    reserve=1e-12*(1+abs(threshold)+np.max(abs(a))+np.max(abs(b)))
    return bool(np.dot(gap,gap)>(threshold+reserve)**2)


class SphereModel:
    def __init__(self, description, names, spacing=.05):
        self.geometry = Geometry(description, names)
        self.names = names
        self.local, self.radii, self.links, self.motion_radii = {}, {}, {}, {}
        self.coverage = []
        self.environment=[]
        for link in ET.fromstring(description).findall('link'):
            name=link.get('name')
            if any(name.removeprefix('calibrated/').startswith(r+'_') for r in names):continue
            for index,collision in enumerate(link.findall('collision')):
                self.environment.append(Body('environment',name,index,collision,lambda _:np.zeros(1)))
        for rid, bodies in self.geometry.bodies.items():
            centres, radii, links, motion = [], [], [], []
            for body in bodies:
                vertices = body.visual_vertices
                c,r=(np.zeros((1,3)),np.asarray([body.radius])) if body.kind=='sphere' else box_spheres(vertices.min(axis=0),vertices.max(axis=0),spacing)
                c = c @ body.fixed[:3, :3].T + body.fixed[:3, 3]
                centres.extend(c); radii.extend(r); links.extend([body.link]*len(r))
                motion.extend([body.radii]*len(r))
                self.coverage.append(dict(arm=rid, link=body.link, collision_index=body.index,
                                          spheres=len(r), method='exact sphere primitive' if body.kind=='sphere' else 'complete local AABB slice circumspheres'))
            self.local[rid], self.radii[rid] = np.asarray(centres), np.asarray(radii)
            self.links[rid], self.motion_radii[rid] = links, np.asarray(motion)
        # The entire upstream chain, including mimic drivers, identifies one
        # arm's world geometry. Each model owns its own bounded caches.
        joints={j[0]:j for j in self.geometry.fk.joints};dependencies={'world':set()}
        def source(name):
            mimic=joints[name][6]
            return source(mimic.get('joint')) if mimic is not None else name
        for name,kind,parent,child,fixed,axis,mimic in self.geometry.fk.joints:
            dependencies[child]=dependencies[parent]|({source(name)} if kind in ('revolute','continuous','prismatic') else set())
        self.planning_dependencies={r:tuple(sorted(set().union(*(dependencies[l] for l in self.links[r])))) for r in names}
        self._planning_cache={}
        self._guard_pair_distances={}
        self._guard_geometric_queries={pair:GeometricPairQuery() for pair in PAIRS}
        self.planning_stats=dict(cache_hits=0,cache_misses=0,pair_queries=0,prefilter_clear=0,fine_queries=0)

    def planning_world(self,positions,partial=False):
        required={j for n in self.names.values() for j in n}
        present=required & positions.keys()
        if (not partial and present!=required) or not np.isfinite([positions[j] for j in present]).all():
            raise ValueError('Missing/nonfinite measured arm or gripper joints')
        keys={r:tuple(positions.get(j,0.) for j in deps) for r,deps in self.planning_dependencies.items()
              if not partial or all(j in positions for j in self.names[r])}
        if not all(np.isfinite(k).all() for k in keys.values()):raise ValueError('Nonfinite upstream joint state')
        changed=[r for r,k in keys.items() if r not in self._planning_cache or self._planning_cache[r][0]!=k]
        frames=self.geometry.fk.frames(positions) if changed else None
        for rid in changed:
            transforms=np.asarray([frames[l] for l in self.links[rid]])
            points=np.einsum('nij,nj->ni',transforms[:,:3,:3],self.local[rid])+transforms[:,:3,3]
            bounds=sphere_aabb(points,self.radii[rid]);points.setflags(write=False);bounds.setflags(write=False)
            self._planning_cache[rid]=(keys[rid],points,bounds)
        self.planning_stats['cache_misses']+=len(changed);self.planning_stats['cache_hits']+=len(keys)-len(changed)
        return ({r:self._planning_cache[r][1] for r in keys},{r:self._planning_cache[r][2] for r in keys})

    def pair_clear(self,world,bounds,a,b,threshold):
        """Same strict threshold decision as nearest(), with a broad phase."""
        if not np.isfinite(threshold) or threshold<0:raise ValueError('Invalid clearance threshold')
        self.planning_stats['pair_queries']+=1
        if aabb_separated(bounds[a],bounds[b],threshold):
            self.planning_stats['prefilter_clear']+=1;return True
        self.planning_stats['fine_queries']+=1
        return bool(self.nearest(world,a,b)['clearance_m']>threshold)

    def planning_body_clear(self,positions,cfg):
        """Boolean v2 reserve check with the same exact fallback as the guard.

        Expand each sphere by its own complete stopping budget before forming
        the arm box. A clear box pair proves every fine sphere pair clear.
        Recompute budgets/bounds per call; cache only state-bound geometry.
        """
        margin=cfg['model_margin_m']
        if not np.isfinite(margin) or margin<0:raise ValueError('Invalid model margin')
        world,_=self.planning_world(positions)
        budgets={r:self.body_budget(r,np.zeros(len(n)),cfg['state_timeout_s'],cfg) for r,n in self.names.items()}
        bounds={}
        for rid in world:
            expanded=np.nextafter(self.radii[rid]+budgets[rid]['total_m'],np.inf)
            if not np.isfinite(expanded).all() or np.any(expanded<0):raise ValueError('Invalid expanded stopping envelope')
            bounds[rid]=sphere_aabb(world[rid],expanded)
        for a,b in PAIRS:
            self.planning_stats['pair_queries']+=1
            if aabb_separated(bounds[a],bounds[b],margin):
                self.planning_stats['prefilter_clear']+=1;continue
            self.planning_stats['fine_queries']+=1
            if critical_pair(a,b,world,self.radii,self.links,budgets,cfg)['remaining_clearance_m']<=0:return False
        return True

    def world(self, positions, partial=False):
        required = {j for names in self.names.values() for j in names}
        if (not partial and not required <= positions.keys()) or not np.isfinite([positions[j] for j in required if j in positions]).all():
            raise ValueError('Missing/nonfinite measured arm or gripper joints')
        frames = self.geometry.fk.frames(positions)
        result = {}
        for rid, centres in self.local.items():
            if partial and not all(j in positions for j in self.names[rid]):continue
            transforms = np.asarray([frames[link] for link in self.links[rid]])
            result[rid] = np.einsum('nij,nj->ni', transforms[:, :3, :3], centres)+transforms[:, :3, 3]
        return result

    def nearest(self, world, a, b, distances=None):
        if distances is None:
            distances=sphere_distances(world[a],world[b],self.radii[a],self.radii[b])
        clearances,(i,j),_=distances
        direction=world[b][j]-world[a][i];length=np.linalg.norm(direction)
        direction=direction/length if length>1e-12 else np.array([1.,0.,0.])
        return dict(clearance_m=float(clearances[i, j]), sphere_indices=[int(i), int(j)],
                    links=[self.links[a][i], self.links[b][j]],
                    surface_points=[(world[a][i]+direction*self.radii[a][i]).tolist(),
                                    (world[b][j]-direction*self.radii[b][j]).tolist()],
                    centres=[world[a][i].tolist(), world[b][j].tolist()])

    def clearance_distances(self, positions, moving_arms, *, held_box=None, held_arms=()):
        """Return (robot, object) clearance of the requested moving arms.

        Robot clearance covers every arm pair that involves a moving arm.
        Object clearance covers the moving spheres against the modeled cell
        boxes, the floor, and an optional held box. The structural hover of a
        shoulder pivot (and the proximal upper-arm spheres) over its own
        mounting table is excluded, because it is present at every pose.
        """
        world = self.world(positions)
        frames = self.geometry.fk.frames(positions)
        moving_set = set(moving_arms)
        held_set = set(held_arms)
        names = list(self.names)
        robot_clearance_m = float('inf')
        for index, a in enumerate(names):
            for b in names[index + 1:]:
                if a in moving_set or b in moving_set:
                    robot_clearance_m = min(
                        robot_clearance_m, float(self.nearest(world, a, b)['clearance_m']))
        object_clearance_m = float('inf')
        for rid in moving_set:
            moving = np.any(self.motion_radii[rid] > 1e-5, axis=1)
            if not np.any(moving):
                continue
            side_table = rid.split('_')[0] + '_table_plate'
            links = self.links[rid]
            local_norm = np.linalg.norm(self.local[rid], axis=1)
            for body in self.environment:
                T = frames[body.link] @ body.fixed
                local = (world[rid] - T[:3, 3]) @ T[:3, :3]
                lo, hi = body.visual_vertices.min(axis=0), body.visual_vertices.max(axis=0)
                dist = np.linalg.norm(local - np.clip(local, lo, hi), axis=1) - self.radii[rid]
                mask = moving.copy()
                if body.link == side_table:
                    for k in np.flatnonzero(mask):
                        if (links[k].endswith('_shoulder_link')
                                or (links[k].endswith('_upper_arm_link') and local_norm[k] < 0.18)):
                            mask[k] = False
                if np.any(mask):
                    object_clearance_m = min(object_clearance_m, float(np.min(dist[mask])))
            floor_d = world[rid][:, 2] - self.radii[rid] + 0.003
            object_clearance_m = min(object_clearance_m, float(np.min(floor_d[moving])))
        if held_box is not None:
            box_pose, half = held_box
            box_pose = np.asarray(box_pose, dtype=float)
            half = np.asarray(half, dtype=float)
            both_moving = bool(held_set & moving_set)
            for rid in names:
                if rid in held_set or not (rid in moving_set or both_moving):
                    continue
                moving = np.any(self.motion_radii[rid] > 1e-5, axis=1)
                if np.any(moving):
                    local = (world[rid] - box_pose[:3, 3]) @ box_pose[:3, :3]
                    dist = np.linalg.norm(local - np.clip(local, -half, half), axis=1) - self.radii[rid]
                    object_clearance_m = min(object_clearance_m, float(np.min(dist[moving])))
            if both_moving:
                faces = np.vstack([np.eye(3), -np.eye(3)])
                corners = np.array(list(np.ndindex(2, 2, 2)), dtype=float)
                corners = np.where(corners == 0, -half, half)
                face_points = faces * half
                sample_local = np.vstack([corners, face_points])
                sample_world = sample_local @ box_pose[:3, :3].T + box_pose[:3, 3]
                for body in self.environment:
                    T = frames[body.link] @ body.fixed
                    local = (sample_world - T[:3, 3]) @ T[:3, :3]
                    lo, hi = body.visual_vertices.min(axis=0), body.visual_vertices.max(axis=0)
                    dist = np.linalg.norm(local - np.clip(local, lo, hi), axis=1)
                    object_clearance_m = min(object_clearance_m, float(np.min(dist)))
                object_clearance_m = min(object_clearance_m, float(np.min(sample_world[:, 2])))
        return (float(robot_clearance_m), float(object_clearance_m))

    def arm_budget(self, rid, velocities, age, cfg):
        if cfg.get('stopping_reserve_model')==BODY_RESERVE_MODEL:
            budget=self.body_budget(rid,velocities,age,cfg)
            return float(np.max(budget['total_m'])),float(np.max(budget['speed_m_s']))
        # Joint-space triangle-inequality bounds cover every point in every body.
        v = np.maximum(np.abs(velocities), arm_velocity_limit(cfg,rid))
        radii = self.motion_radii[rid]
        speed = float(np.max(radii @ v))
        braking = float(np.max(radii @ (v*v/(2*cfg['braking_acceleration_rad_s2']))))
        latency = 1/cfg['rate_hz']+age+cfg['stop_latency_s']
        return speed*latency+braking, speed

    def body_budget(self,rid,velocities,age,cfg):
        caps=joint_velocity_limits(cfg,rid,len(velocities))
        v=np.asarray(velocities,float).copy()
        for index in getattr(self,'enveloped_dofs',{}).get(rid,()):
            # Only HardwareProblem supplies this proof: the complete opening
            # sweep is already in fixed model-coordinate geometry.
            if v[index]!=0.:raise ValueError('Enveloped tool coordinate must remain fixed in the model')
            caps[index]=0.
        return body_budgets(self.motion_radii[rid],v,caps,age,cfg)

    def _guard_distances(self,world,a,b,margin):
        # planning_world returns the same read-only array while every source
        # coordinate is exactly equal. Keep just the latest matrix per pair.
        left,right=world[a],world[b]
        entry=self._guard_pair_distances.get((a,b))
        if entry is None or entry[0] is not left or entry[1] is not right or entry[2]!=margin:
            entry=(left,right,margin,sphere_distances(left,right,self.radii[a],self.radii[b],margin))
            self._guard_pair_distances[a,b]=entry
        return entry[3]

    def pairs(self, positions, velocities, ages, cfg,partial=False):
        world = self.planning_world(positions,partial=True)[0] if partial else self.world(positions)
        body_specific=cfg.get('stopping_reserve_model')==BODY_RESERVE_MODEL
        margin=cfg['model_margin_m'] if body_specific and cfg.get('stopping_reserve_policy')=='geometric_only' else None
        budget=self.body_budget if body_specific else self.arm_budget
        budgets={r:budget(r,velocities[r],ages[r],cfg) for r in world}
        result = []
        for a, b in PAIRS:
            if a not in world or b not in world:continue
            distances = minimum = None
            if partial:
                if margin is None:
                    distances = self._guard_distances(world,a,b,margin)
                else:
                    minimum = self._guard_geometric_queries[a,b].minimum(
                        world[a], world[b], self.radii[a], self.radii[b], margin)
            if body_specific:
                result.append(critical_pair(a,b,world,self.radii,self.links,budgets,cfg,distances,minimum))
                continue
            nearest = self.nearest(world,a,b,distances)
            threshold = cfg['model_margin_m']+budgets[a][0]+budgets[b][0]
            result.append(dict(arms=[a, b], threshold_m=threshold,
                               relative_speed_bound_m_s=budgets[a][1]+budgets[b][1], **nearest))
        return world, result

    def jacobians(self, positions, selected, epsilon=1e-5):
        names = [j for rid in selected for j in self.names[rid][:6]]
        world = self.world(positions)
        jac = {rid: np.zeros((len(points), 3, len(names))) for rid, points in world.items()}
        frames=self.geometry.fk.frames(positions)
        joints={entry[0]:entry for entry in self.geometry.fk.joints}
        for k,name in enumerate(names):
            _,kind,parent,child,fixed,axis,mimic=joints[name]
            transform=frames[parent]@fixed;world_axis=transform[:3,:3]@axis
            rid=next(r for r in selected if name in self.names[r]);index=self.names[rid].index(name)
            mask=self.motion_radii[rid][:,index]>0
            jac[rid][mask,:,k]=np.cross(world_axis,world[rid][mask]-transform[:3,3])
        return world, jac

    def environment_nearest(self,positions,world,jac):
        """Oriented collision-body boxes and floor used for field steering only.

        Full FCL validation remains authoritative, including attached bases.
        Return the nearest movable control point for each environment body.
        """
        frames=self.geometry.fk.frames(positions);terms=[]
        for rid,centres in world.items():
            moving=np.linalg.norm(jac[rid],axis=(1,2))>1e-5
            for body in self.environment:
                T=frames[body.link]@body.fixed
                local=(centres-T[:3,3])@T[:3,:3]
                lo,hi=body.visual_vertices.min(axis=0),body.visual_vertices.max(axis=0)
                nearest=np.clip(local,lo,hi);delta=local-nearest
                distance=np.linalg.norm(delta,axis=1)-self.radii[rid]
                distance[~moving]=np.inf;i=int(np.argmin(distance))
                if not np.isfinite(distance[i]):continue
                normal=T[:3,:3]@delta[i];normal/=max(np.linalg.norm(normal),1e-9)
                terms.append((float(distance[i]),normal,jac[rid][i]))
            distances=centres[:,2]-self.radii[rid]+.003;distances[~moving]=np.inf
            i=int(np.argmin(distances))
            if np.isfinite(distances[i]):terms.append((float(distances[i]),np.array([0.,0.,1.]),jac[rid][i]))
        return terms
