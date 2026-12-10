"""Uniform retiming using exact extrema of the controller's quintic segments."""
from copy import deepcopy
import numpy as np
from scipy.interpolate import BPoly, PPoly


def interpolation_peaks(trajectory, derivative):
    """Position/velocity/acceleration points select quintic interpolation in JTC."""
    points=trajectory['points']
    times=np.array([p['time'] for p in points])
    if len(times)<2 or np.any(np.diff(times)<=0):
        raise ValueError('Strictly increasing trajectory times required')
    peak=np.zeros(len(points[0]['positions']))
    # Bound native interpolation construction so the ROS executor can service
    # its heartbeat while long recipes are checked. Each segment is independent;
    # one shared endpoint keeps the exact controller polynomial unchanged.
    for start in range(0,len(points)-1,128):
        batch=points[start:start+129]
        batch_times=times[start:start+len(batch)]
        values=[[p['positions'],p['velocities'],p['accelerations']] for p in batch]
        polynomial=PPoly.from_bernstein_basis(BPoly.from_derivatives(batch_times,values)).derivative(derivative)
        for i,width in enumerate(np.diff(batch_times)):
            for joint in range(len(points[0]['positions'])):
                coefficients=polynomial.c[:,i,joint]
                roots=np.roots(np.polyder(coefficients))
                candidates=[0.,width]+[float(r.real) for r in roots if abs(r.imag)<1e-9 and 0<r.real<width]
                peak[joint]=max(peak[joint],float(np.max(np.abs(np.polyval(coefficients,candidates)))))
    return peak


def interpolation_peak(trajectory,derivative):
    return float(np.max(interpolation_peaks(trajectory,derivative)))


def limit_shared_jerk(trajectory, limit):
    """Scale every joint by the SAME time factor; geometry and grasp stay fixed."""
    if not np.isfinite(limit) or limit<=0:raise ValueError('Positive finite jerk limit required')
    result=deepcopy(trajectory)
    peak=interpolation_peak(result,3)
    factor=max(1.,(peak/limit)**(1/3)*(1.000001 if peak>limit else 1.))
    for point in result['points']:
        point['time']*=factor
        point['velocities']=(np.asarray(point['velocities'])/factor).tolist()
        point['accelerations']=(np.asarray(point['accelerations'])/factor**2).tolist()
    result['duration_s']*=factor
    result['jerk_retiming']=dict(limit_rad_s3=limit,shared_time_factor=factor,
        controller_interpolation_peak_rad_s3=interpolation_peak(result,3),
        interpretation='Planned quintic command jerk; not measured actuator jerk or stop qualification')
    return result


def object_law_duration(spline, velocity_limit, acceleration_limit):
    """Conservative local bounds for q(s(u)), s(u)=10u³-15u⁴+6u⁵.

    Unlike multiplying unrelated global maxima, each spline interval is paired
    with its own quintic time interval. All joints still share one duration.
    """
    from scipy.optimize import brentq
    def progress(u):return 10*u**3-15*u**4+6*u**5
    times=np.array([0. if x==0 else 1. if x==1 else brentq(lambda u:progress(u)-x,0,1,xtol=1e-14) for x in spline.x])
    speed_bound=0.;acceleration_bound=0.
    for i,(lo,hi) in enumerate(zip(times[:-1],times[1:])):
        width=spline.x[i+1]-spline.x[i];c3,c2,c1,_=spline.c[:,i]
        grad=np.maximum(abs(c1),abs(3*c3*width**2+2*c2*width+c1))
        root=np.divide(-c2,3*c3,out=np.zeros_like(c2),where=c3!=0)
        valid=(c3!=0)&(root>0)&(root<width)
        grad=np.maximum(grad,np.where(valid,abs(3*c3*root**2+2*c2*root+c1),0.))
        curvature=np.maximum(abs(2*c2),abs(6*c3*width+2*c2))
        candidates=[lo,hi]+[u for u in (.5,) if lo<u<hi]
        ds=max(abs(30*u*u*(1-u)**2) for u in candidates)
        candidates=[lo,hi]+[u for u in ((3-np.sqrt(3))/6,(3+np.sqrt(3))/6) if lo<u<hi]
        dds=max(abs(60*u-180*u*u+120*u**3) for u in candidates)
        speed_bound=max(speed_bound,float(np.max(grad))*ds)
        acceleration_bound=max(acceleration_bound,float(np.max(curvature))*ds**2+float(np.max(grad))*dds)
    return max(speed_bound/velocity_limit,np.sqrt(acceleration_bound/acceleration_limit))


def scale_object_time(trajectory,cfg):
    """Compress the complete object's time law; never retime members separately."""
    from .core import seal,verify,digest
    from .operating import velocity_limits
    verify(trajectory)
    factor=cfg.get('carrying_speed_multiplier',1.)
    if not np.isfinite(factor) or not 1<=factor<=5:raise ValueError('Invalid carrying speed multiplier')
    velocity_peaks=interpolation_peaks(trajectory,1)*factor
    acceleration_peak=interpolation_peak(trajectory,2)*factor**2
    if np.any(velocity_peaks>velocity_limits(trajectory['joint_names'],cfg)+1e-8):
        raise ValueError('Time-scaled controller exceeds bound per-joint velocity')
    if acceleration_peak>cfg['joint_acceleration_rad_s2']+1e-8:
        raise ValueError('Time-scaled controller exceeds acceleration envelope')
    result=deepcopy(trajectory)
    for p in result['points']:
        p['time']/=factor
        p['velocities']=(np.asarray(p['velocities'])*factor).tolist()
        p['accelerations']=(np.asarray(p['accelerations'])*factor**2).tolist()
        if np.any(abs(np.asarray(p['velocities']))>velocity_limits(result['joint_names'],cfg)+1e-8):
            raise ValueError('Time-scaled motion exceeds bound per-joint velocity')
        if np.max(abs(np.asarray(p['accelerations'])))>cfg['joint_acceleration_rad_s2']+1e-8:
            raise ValueError('Time-scaled motion exceeds acceleration envelope')
    result['duration_s']/=factor
    if 'jerk_retiming' in result:
        result['jerk_retiming']['controller_interpolation_peak_rad_s3']*=factor**3
        if result['jerk_retiming']['controller_interpolation_peak_rad_s3']>cfg['joint_jerk_rad_s3']*(1+1e-5):
            raise ValueError('Time-scaled motion exceeds jerk envelope')
    result['time_scaling']=dict(multiplier=factor,controller_velocity_peaks_rad_s=velocity_peaks.tolist(),
        controller_acceleration_peak_rad_s2=float(acceleration_peak),source_trajectory_sha256=trajectory['sha256'],
        position_path_sha256=digest(dict(joint_names=trajectory['joint_names'],
            points=[dict(positions=p['positions'],object_pose=p.get('object_pose')) for p in trajectory['points']])),
        statement='Identical positions and object poses, t/f, v*f, a*f^2, jerk*f^3')
    return seal(result)


def timing_efficiency(trajectories, joint_limit_rad_s, *, duration_s=None, envelope=None,
                      min_warn_duration_s=15., min_peak_utilization=.55, effective_limit_rad_s=None):
    """Measure joint speed utilization and flag unnecessarily slow non-probing motions."""
    if not np.isfinite(joint_limit_rad_s) or joint_limit_rad_s<=0:
        raise ValueError('Positive finite joint speed limit required')
    limit=float(effective_limit_rad_s) if effective_limit_rad_s is not None else float(joint_limit_rad_s)
    if not np.isfinite(limit) or limit<=0:
        raise ValueError('Positive finite effective joint speed limit required')
    max_path=0.;peak_speed=0.;dur=float(duration_s) if duration_s is not None else 0.
    for trajectory in trajectories.values():
        pts=trajectory['points']
        if len(pts)<2:continue
        qs=np.asarray([p['positions'] for p in pts],dtype=float)
        vs=np.asarray([p.get('velocities') or np.zeros_like(pts[0]['positions']) for p in pts],dtype=float)
        ts=np.asarray([p['time'] for p in pts],dtype=float)
        max_path=max(max_path,float(np.max(np.sum(np.abs(np.diff(qs,axis=0)),axis=0))))
        peak_speed=max(peak_speed,float(np.max(np.abs(vs))))
        if duration_s is None:dur=max(dur,float(ts[-1]-ts[0]))
    theoretical_min=max_path/limit
    peak_util=peak_speed/limit
    mean_util=min(1.,theoretical_min/dur) if dur>1e-9 else 1.
    tcp_limited=False
    if envelope is not None and peak_speed*1.25<=float(joint_limit_rad_s)+1e-9 and max_path>.05:
        factor=1.25
        for arm,trajectory in trajectories.items():
            pts=[dict(time=p['time']/factor,positions=p['positions'],
                      velocities=(np.asarray(p['velocities'])*factor).tolist(),
                      accelerations=(np.asarray(p['accelerations'])*factor**2).tolist())
                 for p in trajectory['points'] if p.get('velocities') is not None]
            if len(pts)<2:continue
            try:envelope.check_trajectory(arm,pts)
            except ValueError:
                tcp_limited=True
                break
    slow=bool(dur>=min_warn_duration_s and max_path>.05 and peak_util<min_peak_utilization and not tcp_limited)
    reason=(f'Slow motion: {dur:.1f}s for {max_path:.2f} rad (peak {peak_speed:.4f}/{limit:.4f} '
            f'rad/s = {100*peak_util:.1f}%, theoretical min {theoretical_min:.1f}s)' if slow else None)
    return dict(duration_s=dur,max_joint_path_rad=max_path,theoretical_min_s=theoretical_min,
                peak_joint_speed_rad_s=peak_speed,peak_utilization=peak_util,mean_utilization=mean_util,
                tcp_limited=tcp_limited,slow_warning=slow,warning_reason=reason)


def _scale_group_times(trajectories, scale):
    """Uniformly stretch joint times and rescale derivatives in place."""
    for trajectory in trajectories.values():
        for point in trajectory['points']:
            point['time']=round(float(point['time'])*scale*1e9)/1e9
            point['velocities']=(np.asarray(point['velocities'])/scale).tolist()
            point['accelerations']=(np.asarray(point['accelerations'])/scale**2).tolist()
        trajectory['duration_s']=float(trajectory['points'][-1]['time']) if trajectory['points'] else 0.


def retime_trajectory_group(trajectories, limits, *, envelope=None, target_step=0.015, max_knots=200,
                            velocity_profile_fn=None, is_contact_or_probe=False, force=False,
                            enforce_efficiency=False, min_warn_duration_s=15., min_peak_utilization=.55):
    """Replace one synchronized group by a chord-resampled TOPP retime when slow.

    Contact and probe groups keep their reviewed timing. The returned flag
    reports whether the new trajectories replaced the inputs.
    """
    from uwa_cell_motion.smooth_paths import chord_parameterize, plan_time_optimal
    joint_vel, accel, jerk = limits
    eff = timing_efficiency(trajectories, joint_vel, envelope=envelope,
                            min_warn_duration_s=min_warn_duration_s,
                            min_peak_utilization=min_peak_utilization)
    if is_contact_or_probe:
        return trajectories, eff, False
    final_trajs, final_eff, retimed = trajectories, eff, False
    if force or eff['slow_warning']:
        arms = list(trajectories)
        ts_ref = None
        position_blocks = []
        velocity_blocks = []
        accel_blocks = []
        columns = []
        has_v = all(all(p.get('velocities') is not None and len(p['velocities'])
                        for p in trajectories[arm]['points']) for arm in arms)
        has_a = has_v and all(all(p.get('accelerations') is not None and len(p['accelerations'])
                                  for p in trajectories[arm]['points']) for arm in arms)
        for arm in arms:
            points = trajectories[arm]['points']
            t = np.asarray([float(p['time']) for p in points], dtype=float)
            if ts_ref is None:
                ts_ref = t
            elif not np.allclose(t, ts_ref, atol=1e-6):
                raise ValueError('Arm trajectories are not synchronized for retiming')
            position_blocks.append(np.asarray([p['positions'] for p in points], dtype=float))
            if has_v:
                velocity_blocks.append(np.asarray([p['velocities'] for p in points], dtype=float))
            if has_a:
                accel_blocks.append(np.asarray([p['accelerations'] for p in points], dtype=float))
            columns.append(list(trajectories[arm]['joint_names']))
        ts = ts_ref
        keep_t = np.concatenate(([True], np.diff(ts) > 1e-9))
        ts = ts[keep_t]
        derivs = [np.hstack(position_blocks)[keep_t]]
        if has_v:
            derivs.append(np.hstack(velocity_blocks)[keep_t])
        if has_a:
            derivs.append(np.hstack(accel_blocks)[keep_t])
        vals = np.stack(derivs, axis=1)
        spline = BPoly.from_derivatives(ts, vals)
        n_dense = max(200, min(4000, len(ts) * 4))
        t_dense = np.linspace(float(ts[0]), float(ts[-1]), n_dense)
        samples = spline(t_dense)
        cum = np.concatenate(([0.], np.cumsum(np.max(np.abs(np.diff(samples, axis=0)), axis=1))))
        new_trajs = None
        eff_lim = float(joint_vel)
        if cum[-1] > 1e-9:
            n_out = min(max_knots, max(3, int(np.ceil(cum[-1] / target_step)) + 1))
            s_grid = np.linspace(0., float(cum[-1]), n_out)
            q_grid = np.column_stack([np.interp(s_grid, cum, samples[:, j])
                                      for j in range(samples.shape[1])])
            q_grid[0] = vals[0, 0]
            q_grid[-1] = vals[-1, 0]
            q_k, knots = chord_parameterize(q_grid, min_step=1e-9)
            v_prof = velocity_profile_fn(q_k) if velocity_profile_fn is not None else None
            eff_lim = float(np.max(v_prof)) if v_prof is not None else float(joint_vel)
            times, values = plan_time_optimal(q_k, knots, velocity=joint_vel, acceleration=accel,
                                              jerk=jerk, velocity_profile=v_prof)
            fixed_cols = np.all(np.abs(q_k - q_k[0][None, :]) <= 1e-12, axis=0)
            offsets = np.cumsum([0] + [len(names) for names in columns])
            new_trajs = {}
            for index, arm in enumerate(arms):
                sl = slice(int(offsets[index]), int(offsets[index + 1]))
                positions = values[:, 0, sl]
                velocities = values[:, 1, sl].copy()
                accelerations = values[:, 2, sl].copy()
                fixed = fixed_cols[sl]
                if np.any(fixed):
                    velocities[:, fixed] = 0.
                    accelerations[:, fixed] = 0.
                points = [dict(time=round(float(t) * 1e9) / 1e9, positions=p.tolist(),
                               velocities=v.tolist(), accelerations=a.tolist())
                          for t, p, v, a in zip(times, positions, velocities, accelerations)]
                new_trajs[arm] = dict(joint_names=columns[index], points=points,
                                      duration_s=float(times[-1]))
            if envelope is not None:
                has_time_scale = all(hasattr(envelope, 'time_scale') for _ in arms)
                if has_time_scale:
                    scale = 1.
                    for arm, tr in new_trajs.items():
                        scale = max(scale, float(envelope.time_scale(arm, tr['points'])))
                else:
                    def _ok(factor):
                        for arm, tr in new_trajs.items():
                            pts = [dict(time=round(float(p['time']) * factor * 1e9) / 1e9,
                                        positions=p['positions'],
                                        velocities=(np.asarray(p['velocities']) / factor).tolist(),
                                        accelerations=(np.asarray(p['accelerations']) / factor**2).tolist())
                                   for p in tr['points']]
                            try:
                                envelope.check_trajectory(arm, pts)
                            except ValueError:
                                return False
                        return True
                    scale = 1.
                    if not _ok(1.):
                        lo, hi = 1., 4.
                        for _ in range(20):
                            mid = 0.5 * (lo + hi)
                            if _ok(mid):
                                hi = mid
                            else:
                                lo = mid
                        scale = hi
                if scale > 1. + 1e-12:
                    _scale_group_times(new_trajs, scale)
            eff_new = timing_efficiency(new_trajs, joint_vel, envelope=envelope,
                                        min_warn_duration_s=min_warn_duration_s,
                                        min_peak_utilization=min_peak_utilization,
                                        effective_limit_rad_s=eff_lim)
            if force or eff_new['duration_s'] < eff['duration_s'] - 1e-6:
                final_trajs, final_eff, retimed = new_trajs, eff_new, True
            else:
                # Keep the reviewed timing, but measure it against the actual
                # clearance-limited speed so close proximity does not false-fail.
                final_eff = timing_efficiency(trajectories, joint_vel, envelope=envelope,
                                              min_warn_duration_s=min_warn_duration_s,
                                              min_peak_utilization=min_peak_utilization,
                                              effective_limit_rad_s=eff_lim)
    if enforce_efficiency and final_eff['slow_warning'] and not final_eff['tcp_limited']:
        raise ValueError(final_eff['warning_reason'])
    return final_trajs, final_eff, retimed
