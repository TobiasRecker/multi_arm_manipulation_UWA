from pathlib import Path
import sys
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).parents[1]))
from uwa_cell_motion.smooth_paths import (
    CLOSE_PROXIMITY_RATIO, chord_parameterize, curve, curve_bounds, path_at,
    plan_path, plan_segment, plan_time_optimal, progress, proximity_scale,
    ramp_profile, sample_segment, spatial_deviation,
)


def segment(kind='JOINT'):
    x=np.linspace(0,1,61) if kind!='JOINT' else np.array([0.,1.])
    y=np.array([a*x+.03*np.sin(x*2) if kind!='JOINT' else a*x for a in np.linspace(.1,5,6)]).T
    return dict(kind=kind,knots=x.tolist(),positions=y.tolist(),check=dict(duration_s=20.))


@pytest.mark.parametrize('caps',[(.1,.4,2.),(10.,.1,1.),(2.,5.,.01)])
def test_monotone_unit_progress_and_c3_joins(caps):
    law=ramp_profile(*caps);times=np.linspace(0,law['duration_s'],10001)
    s,v,a,j=progress(law,times)
    assert s[0]==0 and s[-1]==1 and np.min(np.diff(s))>=-1e-12
    assert max(v)<=caps[0]*(1+1e-9)
    assert max(abs(a))<=caps[1]*(1+1e-9)
    assert max(abs(j))<=caps[2]*(1+1e-9)
    for boundary in [0,law['ramp_s'],law['ramp_s']+law['cruise_s'],law['duration_s']]:
        left=progress(law,boundary-1e-8);right=progress(law,boundary+1e-8)
        assert np.allclose(left,right,atol=2e-6)


@pytest.mark.parametrize('kind',['JOINT','CARTESIAN_LINE'])
def test_joint_limits_and_fixed_geometry(kind):
    source=segment(kind);new=plan_segment(source)
    s=np.linspace(0,1,20001);t=np.linspace(0,new['time_law']['duration_s'],20001)
    assert np.max(abs(spatial_deviation(source,new,s)))<2e-6
    assert np.allclose(sample_segment(new,0),source['positions'][0])
    assert np.allclose(sample_segment(new,t[-1]),source['positions'][-1])
    for derivative,limit in [(1,.45),(2,.4),(3,2.)]:
        assert np.max(abs(sample_segment(new,t,derivative)))<=limit*(1+1e-6)
        assert np.allclose(sample_segment(new,[0,t[-1]],derivative),0,atol=1e-10)


def test_curve_bounds_cover_dense_derivatives():
    s=segment('CARTESIAN_LINE');sp=curve(s);bound=curve_bounds(s);x=np.linspace(0,1,100001)
    for i in range(1,4):assert np.all(np.max(abs(sp(x,nu=i)),axis=0)<=bound[i-1]+1e-8)


@pytest.mark.parametrize('caps',[(0,1,1),(1,-1,1),(1,1,float('nan'))])
def test_invalid_limits(caps):
    with pytest.raises(ValueError):ramp_profile(*caps)


def test_chord_parameterize_deduplicates_clusters_and_keeps_endpoints():
    cluster=np.vstack([
        np.zeros((8,2)),
        np.column_stack([np.linspace(0.,2.,25),np.linspace(0.,1.,25)]),
        np.tile([2.,1.],(6,1))+1e-4*np.random.default_rng(0).normal(size=(6,2)),
    ])
    cluster[-1]=[2.,1.]
    qc,knots=chord_parameterize(cluster,min_step=.05)
    assert len(qc)<len(cluster)-8
    assert np.allclose(qc[0],cluster[0]) and np.allclose(qc[-1],cluster[-1])
    assert knots[0]==0. and knots[-1]==1. and np.all(np.diff(knots)>0)


def test_plan_time_optimal_eliminates_two_phase_ramp_slowdown():
    # Two joined segments with dense standstill/ramp clusters and a corner turn,
    # mimicking archive_path(present_z_min + present_y_min).
    t1=np.linspace(0.,1.,50)
    s1=.5-.5*np.cos(np.pi*t1)
    seg1=np.column_stack([2.0*s1,0.5*s1,0.2*np.sin(np.pi*s1)])
    seg2=np.column_stack([2.0+0.8*s1,0.5-2.5*s1,0.2*s1])
    raw=np.vstack([seg1,seg2[1:]])
    # Classic uniform-knot global scaling chokes on the dense ramp clusters.
    classic=plan_segment(dict(kind='CARTESIAN_LINE',knots=np.linspace(0.,1.,len(raw)).tolist(),
                              positions=raw.tolist(),check={}),velocity=.1,acceleration=.2,jerk=2.)
    qc,knots=chord_parameterize(raw,min_step=.04)
    times,values=plan_time_optimal(qc,knots,velocity=.1,acceleration=.2,jerk=2.)
    assert times[0]==0. and np.all(np.diff(times)>0)
    assert np.allclose(values[0,0],raw[0]) and np.allclose(values[-1,0],raw[-1])
    assert np.allclose(values[[0,-1],1:],0.,atol=1e-10)
    assert np.max(abs(values[:,1]))<=.1*(1+1e-6)
    assert np.max(abs(values[:,2]))<=.2*(1+1e-6)
    assert np.max(abs(values[:,1]))>=.080
    assert times[-1]<classic['time_law']['duration_s']*0.65


def test_proximity_scale_distinguishes_robot_and_object_ramps():
    assert proximity_scale(float('inf'), float('inf')) == pytest.approx(1.0)
    # Robot ramp 100 -> 60 mm
    assert proximity_scale(0.100, 0.250) == pytest.approx(1.0)
    assert proximity_scale(0.080, 0.250) == pytest.approx(CLOSE_PROXIMITY_RATIO + (1.0 - CLOSE_PROXIMITY_RATIO) * 0.5)
    assert proximity_scale(0.060, 0.250) == pytest.approx(CLOSE_PROXIMITY_RATIO)
    # Object ramp 120 -> 80 mm: at 80 mm, object is already at close floor while robot would be mid-ramp
    assert proximity_scale(0.250, 0.120) == pytest.approx(1.0)
    assert proximity_scale(0.250, 0.100) == pytest.approx(CLOSE_PROXIMITY_RATIO + (1.0 - CLOSE_PROXIMITY_RATIO) * 0.5)
    assert proximity_scale(0.250, 0.080) == pytest.approx(CLOSE_PROXIMITY_RATIO)
    assert proximity_scale(0.090, 0.080) == pytest.approx(CLOSE_PROXIMITY_RATIO)


def test_plan_time_optimal_respects_spatially_varying_velocity_profile():
    # Multi-point move [0 -> 3.0] rad: close ends (<=0.10), free middle (0.15)
    n = 31
    s = np.linspace(0., 1., n)
    pts = np.column_stack([3.0 * s, np.zeros(n)])
    v_prof = np.where((s < 0.3) | (s > 0.7), 0.10, 0.15)
    times, values = plan_time_optimal(pts, s, velocity=0.15, acceleration=0.2, jerk=2.0, velocity_profile=v_prof)
    q = values[:, 0, 0]
    v = np.abs(values[:, 1, 0])
    assert np.max(v) > 0.135
    close_mask = (q <= 0.80) | (q >= 2.20)
    assert np.max(v[close_mask]) <= 0.10 * (1 + 1e-6)
    assert np.max(np.abs(values[:, 2])) <= 0.2 * (1 + 1e-6)

    # 2-point straight line with asymmetric velocity profile [0.10 -> 0.15]
    times2, values2 = plan_time_optimal([[0., 0.], [3.0, 0.]], [0., 1.], velocity=0.15,
                                        acceleration=0.2, jerk=2.0, velocity_profile=[0.10, 0.15])
    assert times2[-1] < 30.5
    assert np.max(np.abs(values2[:, 1])) <= 0.15 * (1 + 1e-6)


def test_sphere_model_clearance_distances_separates_robot_and_environment():
    from types import SimpleNamespace
    from uwa_cell_motion.geometry import SphereModel

    sp = SphereModel.__new__(SphereModel)
    sp.names = {'right_front': ['j0'], 'right_rear': ['j1'], 'left_rear': ['j2']}
    sp.radii = {'right_front': np.array([0.05, 0.05]), 'right_rear': np.array([0.05]), 'left_rear': np.array([0.05])}
    sp.motion_radii = {
        'right_front': np.array([[0.1], [0.2]]),
        'right_rear': np.array([[0.2]]),
        'left_rear': np.array([[0.2]]),
    }
    sp.links = {
        'right_front': ['right_front_shoulder_link', 'right_front_forearm_link'],
        'right_rear': ['right_rear_forearm_link'],
        'left_rear': ['left_rear_forearm_link'],
    }
    sp.local = {
        'right_front': np.array([[0., 0., 0.05], [0., 0., 0.30]]),
        'right_rear': np.array([[0., 0., 0.30]]),
        'left_rear': np.array([[0., 0., 0.30]]),
    }
    table = SimpleNamespace(
        link='right_table_plate', fixed=np.eye(4),
        visual_vertices=np.array([[-1., -1., 0.70], [1., 1., 0.75]]),
    )
    sp.environment = [table]
    world = {
        # shoulder sits 30 mm over right_table_plate (excluded); forearm sits 200 mm above (0.95 - 0.05 - 0.75 = 0.15 m)
        'right_front': np.array([[0., 0., 0.83], [0.4, 0., 0.95]]),
        'right_rear': np.array([[0.4, 0.5, 1.0]]),
        'left_rear': np.array([[-0.5, 0., 1.0]]),
    }
    sp.world = lambda pos: world
    sp.geometry = SimpleNamespace(fk=SimpleNamespace(frames=lambda pos: {'right_table_plate': np.eye(4)}))
    pair_gaps = {('right_front', 'right_rear'): 0.09, ('right_front', 'left_rear'): 0.50, ('right_rear', 'left_rear'): 0.60}
    sp.nearest = lambda w, a, b: {'clearance_m': pair_gaps[tuple(sorted((a, b))) if (a, b) not in pair_gaps else (a, b)]}

    rob, obj = sp.clearance_distances({}, ['right_front'])
    assert rob == pytest.approx(0.09)
    assert obj == pytest.approx(0.15)  # 30 mm shoulder pivot over own table excluded!

    # Add held box 90 mm above table -> box corners determine object clearance (0.09 m)
    box_pose = np.eye(4)
    box_pose[:3, 3] = [0., 0., 0.94]
    rob_b, obj_b = sp.clearance_distances({}, ['right_front'], held_box=(box_pose, np.array([0.1, 0.1, 0.1])), held_arms=['right_front'])
    assert rob_b == pytest.approx(0.09)
    assert obj_b == pytest.approx(0.09)
