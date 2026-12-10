"""Offline C3 timing and minimally changed C4 Cartesian joint interpolation."""
from copy import deepcopy
from math import comb
import numpy as np
from scipy.interpolate import BPoly,CubicSpline,make_interp_spline,PPoly


def curve(segment):
    if segment['kind']=='JOINT':
        return make_interp_spline([0.,1.],segment['positions'],k=1)
    return make_interp_spline(segment['knots'],segment['positions'],k=5)


def curve_bounds(segment):
    """Conservative derivative bounds via local power-to-Bernstein coefficients."""
    sp=curve(segment);dimension=np.asarray(segment['positions']).shape[1]
    result=np.zeros((3,dimension))
    for joint in range(dimension):
        pp=PPoly.from_spline((sp.t,sp.c[:,joint],sp.k))
        for derivative in range(1,4):
            polynomial=pp.derivative(derivative)
            for i,width in enumerate(np.diff(polynomial.x)):
                if width<=0 or polynomial.x[i+1]<=0 or polynomial.x[i]>=1:continue
                power=polynomial.c[:,i][::-1]*width**np.arange(len(polynomial.c))
                degree=len(power)-1
                bernstein=[sum(power[j]*comb(k,j)/comb(degree,j) for j in range(k+1)) for k in range(degree+1)]
                result[derivative-1,joint]=max(result[derivative-1,joint],max(abs(np.asarray(bernstein))))
    return result*(1+1e-10)+1e-12


def ramp_profile(vmax,amax,jmax):
    """Unit progress; quintic velocity ramps and optional constant-speed cruise."""
    if not np.isfinite([vmax,amax,jmax]).all() or min(vmax,amax,jmax)<=0:
        raise ValueError('Positive finite limits required')
    acceleration_peak=1.875;jerk_peak=10*np.sqrt(3)/3
    v=min(vmax,np.sqrt(amax/acceleration_peak),(jmax/jerk_peak)**(1/3))
    ramp=max(acceleration_peak*v/amax,np.sqrt(jerk_peak*v/jmax))
    cruise=max(0.,1/v-ramp)
    return dict(peak_progress_speed=v,ramp_s=ramp,cruise_s=cruise,duration_s=2*ramp+cruise)


def progress(profile,t):
    """Position through jerk. Velocity, acceleration and jerk match at joins."""
    t=np.asarray(t,float);r=profile['ramp_s'];c=profile['cruise_s'];v=profile['peak_progress_speed']
    def ramp(u):
        u=np.clip(u,0,1)
        h=10*u**3-15*u**4+6*u**5
        H=2.5*u**4-3*u**5+u**6
        hp=30*u*u*(1-u)**2;hpp=60*u-180*u*u+120*u**3
        return H,h,hp,hpp
    H,h,hp,hpp=ramp(t/r)
    values=[v*r*H,v*h,v/r*hp,v/r**2*hpp]
    cruise=(t>=r)&(t<r+c)
    values=[np.where(cruise,z,y) for y,z in zip(values,[v*(.5*r+t-r),v,0.,0.])]
    u=(t-r-c)/r;H,h,hp,hpp=ramp(u)
    down=(t>=r+c)&(t<=2*r+c)
    values=[np.where(down,z,y) for y,z in zip(values,[v*(.5*r+c+r*(np.clip(u,0,1)-H)),v*(1-h),-v/r*hp,-v/r**2*hpp])]
    values[0]=np.where(t<=0,0.,np.where(t>=2*r+c,1.,values[0]))
    for i in range(1,4):values[i]=np.where((t<=0)|(t>=2*r+c),0.,values[i])
    return values


def plan_segment(segment,*,velocity=.45,acceleration=.4,jerk=2.):
    if not np.isfinite([velocity,acceleration,jerk]).all() or min(velocity,acceleration,jerk)<=0:
        raise ValueError('Positive finite joint limits required')
    bound=curve_bounds(segment);g,c,k=np.max(bound,axis=1)
    law=ramp_profile(velocity/g,acceleration/g,jerk/g)
    v=law['peak_progress_speed'];a=1.875*v/law['ramp_s'];j=(10*np.sqrt(3)/3)*v/law['ramp_s']**2
    joint_bounds=np.array([g*v,c*v*v+g*a,k*v**3+3*c*v*a+g*j])
    scale=max(1.,joint_bounds[0]/velocity,np.sqrt(joint_bounds[1]/acceleration),(joint_bounds[2]/jerk)**(1/3))*(1+1e-8)
    law['peak_progress_speed']/=scale
    for key in ['ramp_s','cruise_s','duration_s']:law[key]*=scale
    out=deepcopy(segment);out['time_law']=law
    out['check']['duration_s']=law['duration_s']
    out['check']['validation']='PENDING_NEW_CURVE_AND_TIME_CHECK'
    out['smooth_bounds']=dict(velocity_rad_s=float(joint_bounds[0]/scale),
                              acceleration_rad_s2=float(joint_bounds[1]/scale**2),
                              jerk_rad_s3=float(joint_bounds[2]/scale**3))
    out['spatial_interpolation']='linear' if segment['kind']=='JOINT' else 'quintic_interpolating_bspline'
    return out


def sample_segment(segment,t,derivative=0):
    s,v,a,j=progress(segment['time_law'],t);sp=curve(segment)
    if derivative==0:return sp(s)
    def d(n):return sp(s,nu=n) if n<=sp.k else np.zeros_like(sp(s))
    if derivative==1:return d(1)*np.expand_dims(v,-1)
    if derivative==2:return d(2)*np.expand_dims(v*v,-1)+d(1)*np.expand_dims(a,-1)
    if derivative==3:return d(3)*np.expand_dims(v**3,-1)+3*d(2)*np.expand_dims(v*a,-1)+d(1)*np.expand_dims(j,-1)
    raise ValueError('Supported derivatives: 0..3')


def plan_path(path,**limits):
    result=deepcopy(path);result['segments']=[plan_segment(s,**limits) for s in path['segments']]
    result['duration_s']=sum(s['time_law']['duration_s'] for s in result['segments'])
    result['limits']=limits;result['time_law_kind']='C3 progress ramps with cruise; C4 Cartesian joint spline'
    return result


def path_at(path,t,derivative=0):
    remaining=float(t)
    for segment in path['segments']:
        duration=segment['time_law']['duration_s']
        if remaining<=duration:return sample_segment(segment,max(0.,remaining),derivative)
        remaining-=duration
    return np.asarray(path['segments'][-1]['positions'][-1]) if derivative==0 else np.zeros(6)


def spatial_deviation(original,smoothed,s):
    return curve(smoothed)(s)-CubicSpline(original['knots'],original['positions'],bc_type='natural')(s)


def chord_parameterize(positions,*,min_step=0.,min_points=None):
    """Deduplicate near-identical waypoints and compute L_inf chord-length knots on [0, 1]."""
    arr=np.asarray(positions,dtype=float)
    if arr.ndim!=2 or not np.isfinite(arr).all():
        raise ValueError('Finite 2D waypoint array required')
    if len(arr)<=1:return arr.copy(),np.zeros(len(arr),dtype=float)
    if len(arr)==2:return arr.copy(),np.array([0.,1.],dtype=float)
    def _select(step):
        keep=[0]
        for i in range(1,len(arr)-1):
            if np.max(np.abs(arr[i]-arr[keep[-1]]))>=step:keep.append(i)
        if len(keep)>1 and np.max(np.abs(arr[-1]-arr[keep[-1]]))<.5*step:keep[-1]=len(arr)-1
        else:keep.append(len(arr)-1)
        return keep
    step=max(float(min_step),1e-9)
    keep=_select(step)
    if min_points is not None and len(keep)<min(int(min_points),len(arr)):
        keep=_select(1e-12)
        if len(keep)<2:keep=[0,len(arr)-1]
    qc=arr[keep]
    d=np.max(np.abs(np.diff(qc,axis=0)),axis=1)
    while len(qc)>2 and np.any(d<=1e-12):
        drop=int(np.flatnonzero(d<=1e-12)[0])
        keep.pop(drop if drop<len(qc)-1 else len(qc)-2)
        qc=arr[keep]
        d=np.max(np.abs(np.diff(qc,axis=0)),axis=1)
    total=float(np.sum(d))
    if total<=1e-12:return arr.copy(),np.linspace(0.,1.,len(arr))
    knots=np.concatenate(([0.],np.cumsum(d)))
    knots/=knots[-1]
    knots[0],knots[-1]=0.,1.
    return qc,knots


def _bernstein_scale(times,values,limits):
    spline=BPoly.from_derivatives(times,values)
    widths=np.diff(times)
    scale=1.
    for k,limit in enumerate(limits,1):
        poly=PPoly.from_bernstein_basis(spline.derivative(k))
        power=np.arange(len(poly.c)-1,-1,-1)
        scaled=poly.c*widths[None,:,None]**power[:,None,None]
        unit=PPoly(scaled,np.arange(len(times),dtype=float))
        peak=float(np.max(np.abs(BPoly.from_power_basis(unit).c)))
        if k==3 and peak>limit:
            q2,q1,q0=scaled
            vx=np.clip(np.divide(-q1,2*q2,out=np.zeros_like(q1),where=q2!=0),0.,1.)
            peak=float(np.max(np.abs([q0,q2+q1+q0,(q2*vx+q1)*vx+q0])))
        if peak>limit:scale=max(scale,(peak/limit)**(1./k)*(1.+1e-8))
    return scale


def _sample_planned(segment,point_period=.04):
    dur=segment['time_law']['duration_s']
    vmax=segment['smooth_bounds']['velocity_rad_s']
    period=min(float(point_period),.004/vmax) if vmax>1e-12 else float(point_period)
    times=np.linspace(0.,dur,max(3,int(np.ceil(dur/period))+1))
    values=np.stack([sample_segment(segment,times,k) for k in (0,1,2)],axis=1)
    pts=np.asarray(segment['positions'],dtype=float)
    values[[0,-1],0]=pts[[0,-1]]
    values[[0,-1],1:]=0.
    return times,values


ROBOT_RAMP_LOW_M = 0.060
ROBOT_RAMP_HIGH_M = 0.100
OBJECT_RAMP_LOW_M = 0.080
OBJECT_RAMP_HIGH_M = 0.120
CLOSE_PROXIMITY_RATIO = 2.0 / 3.0


def _ramp_alpha(value, low, high):
    """Linear ramp from 0 at ``low`` to 1 at ``high`` with clear inf/None ends."""
    if value is None:
        return 1.0
    value = float(value)
    if np.isnan(value):
        raise ValueError('Clearance may not be NaN')
    if value == float('inf'):
        return 1.0
    if value == float('-inf'):
        return 0.0
    if value <= low:
        return 0.0
    return float(np.clip((value - low) / (high - low), 0.0, 1.0))


def proximity_scale(robot_clearance_m, object_clearance_m, *, close_ratio=CLOSE_PROXIMITY_RATIO,
                    robot_low=ROBOT_RAMP_LOW_M, robot_high=ROBOT_RAMP_HIGH_M,
                    object_low=OBJECT_RAMP_LOW_M, object_high=OBJECT_RAMP_HIGH_M):
    """Speed scale from 2/3 in close proximity to 1.0 once both ramps open."""
    alpha_r = _ramp_alpha(robot_clearance_m, robot_low, robot_high)
    alpha_o = _ramp_alpha(object_clearance_m, object_low, object_high)
    return float(close_ratio + (1.0 - close_ratio) * min(alpha_r, alpha_o))


def clearance_velocity_profile(spheres, states, moving_arms, max_velocity_rad_s, *,
                               held_box_fn=None, held_arms=(), close_ratio=CLOSE_PROXIMITY_RATIO):
    """Per-state speed limit following the dual clearance ramps."""
    scales = []
    for st in states:
        robot_clearance_m, object_clearance_m = spheres.clearance_distances(
            st, moving_arms,
            held_box=(held_box_fn(st) if held_box_fn is not None else None),
            held_arms=held_arms)
        scales.append(proximity_scale(robot_clearance_m, object_clearance_m, close_ratio=close_ratio))
    return np.asarray(scales, dtype=float) * float(max_velocity_rad_s)


def plan_time_optimal(positions,knots,*,velocity=.45,acceleration=.4,jerk=2.,point_period=.04,velocity_profile=None):
    """Jerk-bounded time-optimal path parameterization (TOPP) along a C4/C2 spline."""
    if not np.isfinite([velocity,acceleration,jerk,point_period]).all() or min(velocity,acceleration,jerk,point_period)<=0:
        raise ValueError('Positive finite limits required')
    pts=np.asarray(positions,dtype=float)
    k_arr=np.asarray(knots,dtype=float)
    if pts.ndim!=2 or k_arr.shape!=(len(pts),):
        raise ValueError('Matching 2D positions and 1D knots required')
    v_prof=None
    if velocity_profile is not None:
        v_prof=np.asarray(velocity_profile,dtype=float)
        if v_prof.shape!=(len(pts),) or not np.isfinite(v_prof).all() or np.any(v_prof<=0):
            raise ValueError('Positive finite velocity profile matching the positions required')
        v_prof=np.minimum(v_prof,float(velocity))
    def _baseline(v):
        kind='JOINT' if len(pts)<=2 else 'CARTESIAN_LINE'
        return plan_segment(dict(kind=kind,knots=k_arr.tolist(),positions=pts.tolist(),check={}),
                            velocity=v,acceleration=acceleration,jerk=jerk)
    total_arc=float(np.sum(np.max(np.abs(np.diff(pts,axis=0)),axis=1))) if len(pts)>1 else 0.
    if v_prof is not None and len(pts)==2:
        if total_arc>0.05 and float(np.max(v_prof)-np.min(v_prof))>1e-6:
            # Densify the straight run so the local profile can change along it.
            u=np.linspace(0.,1.,25)
            pts=np.column_stack([np.interp(u,k_arr,pts[:,j]) for j in range(pts.shape[1])])
            v_prof=np.interp(u,k_arr,v_prof)
            k_arr=u
            total_arc=float(np.sum(np.max(np.abs(np.diff(pts,axis=0)),axis=1)))
        else:
            return _sample_planned(_baseline(float(np.min(v_prof))),point_period)
    baseline=_baseline(float(np.min(v_prof)) if v_prof is not None else velocity)
    if len(pts)<=2 or total_arc<1e-9:
        return _sample_planned(baseline,point_period)
    sp=make_interp_spline(k_arr,pts,k=5) if len(pts)>=6 else CubicSpline(k_arr,pts,bc_type='not-a-knot')
    n_grid=max(400,min(1200,len(pts)*8))
    s=np.linspace(0.,1.,n_grid)
    ds=s[1]-s[0]
    q1,q2,q3=sp(s,1),sp(s,2),sp(s,3)
    vl,al,jl=.96*velocity,.90*acceleration,.80*jerk
    g1=np.maximum(np.max(np.abs(q1),axis=1),1e-12)
    g2=np.maximum(np.max(np.abs(q2),axis=1),1e-12)
    g3=np.maximum(np.max(np.abs(q3),axis=1),1e-12)
    vl_s=(.96*np.interp(s,k_arr,v_prof)) if v_prof is not None else vl
    sd_cap=np.minimum.reduce([vl_s/g1,np.sqrt(al/g2),np.cbrt(jl/g3)])
    sd_cap[0]=sd_cap[-1]=0.
    u=sd_cap**2
    for i in range(n_grid-1):
        sdd_hi=max(0.,(al-g2[i]*u[i])/g1[i])
        u[i+1]=min(u[i+1],u[i]+2.*sdd_hi*ds)
    for i in range(n_grid-2,-1,-1):
        sdd_hi=max(0.,(al-g2[i+1]*u[i+1])/g1[i+1])
        u[i]=min(u[i],u[i+1]+2.*sdd_hi*ds)
    sd=np.sqrt(np.maximum(u,0.))
    denom=sd[:-1]+sd[1:]
    dt_s=np.where(denom>1e-12,2.*ds/np.maximum(denom,1e-12),0.)
    t_s=np.concatenate(([0.],np.cumsum(dt_s)))
    t_raw=float(t_s[-1])
    if t_raw<=1e-9:return _sample_planned(baseline,point_period)
    dt_u=min(.02,max(1e-4,t_raw/80.))
    t_u=np.arange(0.,t_raw+.5*dt_u,dt_u)
    keep_t=np.concatenate(([True],np.diff(t_s)>1e-9))
    if np.count_nonzero(keep_t)<2:return _sample_planned(baseline,point_period)
    sd_t=np.interp(t_u,t_s[keep_t],sd[keep_t])
    tau=min(.25,max(.05,1.5*acceleration/jerk),max(.02,t_raw/4.))
    w=max(3,int(round(tau/dt_u)))
    kern=np.ones(w)/w
    sd_sm=np.convolve(np.convolve(np.convolve(sd_t,kern,mode='full'),kern,mode='full'),kern,mode='full')
    sd_sm=np.concatenate(([0.],sd_sm,[0.]))
    s_int=np.concatenate(([0.],np.cumsum(.5*(sd_sm[:-1]+sd_sm[1:])*dt_u)))
    total_s=float(s_int[-1])
    if total_s<=1e-12:return _sample_planned(baseline,point_period)
    s_of_t=s_int/total_s
    t_sm=(np.arange(len(sd_sm))*dt_u)/total_s
    t_topp=float(t_sm[-1])
    s_spline=CubicSpline(t_sm,s_of_t,bc_type=((1,0.),(1,0.)))
    dt_out=min(float(point_period),.004/float(velocity))
    n_out=max(3,int(np.ceil(t_topp/dt_out))+1)
    times=np.linspace(0.,t_topp,n_out)
    sv=np.clip(s_spline(times),0.,1.)
    sdv=np.maximum(0.,s_spline(times,1))
    sddv=s_spline(times,2)
    sv[0],sv[-1]=0.,1.
    sdv[0]=sdv[-1]=0.
    sddv[0]=sddv[-1]=0.
    q_out=sp(sv)
    v_out=sp(sv,1)*sdv[:,None]
    a_out=sp(sv,2)*(sdv[:,None]**2)+sp(sv,1)*sddv[:,None]
    values=np.stack([q_out,v_out,a_out],axis=1)
    values[[0,-1],0]=pts[[0,-1]]
    values[[0,-1],1:]=0.
    scale=_bernstein_scale(times,values,(velocity,acceleration,jerk))
    if v_prof is not None:
        v_lim_out=np.interp(sv,k_arr,v_prof)
        local_ratio=float(np.max(np.max(np.abs(v_out),axis=1)/np.maximum(v_lim_out,1e-12)))
        if local_ratio>1.0:
            scale=max(scale,local_ratio*(1.0+1e-8))
    if scale>1.:
        times=times*scale
        values[:,1]/=scale
        values[:,2]/=scale**2
    if times[-1]<baseline['time_law']['duration_s']:return times,values
    return _sample_planned(baseline,point_period)
