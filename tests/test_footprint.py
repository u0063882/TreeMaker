import numpy as np
import pytest
import trimesh
from treemaker.lidar.footprint import sample_hits, select_returns, strongest_returns
from treemaker.lidar.raycast import prepare_scene


def test_selection_reproducible():
    r=np.tile([2.,2.01,4.,np.inf],(4000,1))
    f=np.tile([0,1,2,-1],(4000,1))
    a=select_returns(r,f,seed=42,frame=0,min_fraction=.2)
    b=select_returns(r,f,seed=42,frame=0,min_fraction=.2)
    for x,y in zip(a,b):
        np.testing.assert_array_equal(x,y)
    assert .45<np.mean(a[1]<2)-np.mean(a[1]<0)<.55
    assert .20<np.mean(a[1]==2)<.30
    assert .20<np.mean(a[1]<0)<.30
    _,face,_=select_returns(r,f,min_fraction=.3)
    assert not np.any(face==2)


def test_zero_divergence():
    pytest.importorskip("embreex")
    mesh=trimesh.Trimesh(vertices=[[2,-3,-3],[2,3,-3],[2,0,3]],
                         faces=[[0,1,2]],process=False)
    r,f=sample_hits(prepare_scene(mesh,"embree"),np.zeros((2,3)),
                    np.array([[1.,0,0],[-1.,0,0]]),divergence_deg=0,samples=4)
    np.testing.assert_allclose(r[0],2)
    assert np.all(f[0]==0)
    assert np.isinf(r[1]).all()
    assert np.all(f[1]==-1)


def test_strongest_prefers_signal_and_keeps_face():
    r=np.array([[2.,2.02,2.04,5.],[np.inf,8.,3.,8.01],[np.inf]*4])
    f=np.array([[4,5,6,7],[-1,1,2,3],[-1]*4])
    d,face,fraction,strength=strongest_returns(r,f)
    # Nearby twig (one sample at 3 m) outshines two samples at 8 m.
    np.testing.assert_array_equal(face,[5,2,-1])
    np.testing.assert_allclose(d[:2],[2.02,3.])
    assert np.isinf(d[2]) and strength[2]==0
    np.testing.assert_allclose(fraction,[.75,.25,0])
    # Explicit signals override the distance rule.
    s=np.array([[1,1,1,9.],[0,1,1,1],[0]*4],dtype=float)
    np.testing.assert_array_equal(strongest_returns(r,f,s)[1],[7,1,-1])


def test_strongest_minimum_fraction():
    r=np.array([[2.,np.inf,np.inf,np.inf]]); f=np.array([[0,-1,-1,-1]])
    assert strongest_returns(r,f,min_fraction=.25)[1][0]==0
    assert strongest_returns(r,f,min_fraction=.3)[1][0]==-1
    with pytest.raises(ValueError):
        strongest_returns(r,f,min_fraction=2)
    with pytest.raises(ValueError):
        strongest_returns(r,f,np.ones((2,4)))


def _frame(**options):
    """Thin pole in front of a wall, seen by a still sensor."""
    import json
    from pathlib import Path
    from treemaker.lidar.motion import Motion
    from treemaker.lidar.moving import acquire_frame
    pytest.importorskip("embreex")
    meta=json.loads((Path(__file__).resolve().parents[1]/"experimental/default_os0.json").read_text())
    wall=trimesh.creation.box((.1,30,30)); wall.apply_translation([-9,0,0])
    pole=trimesh.creation.cylinder(radius=.004,segment=[[-3,0,-2],[-3,0,2]])
    mesh=trimesh.util.concatenate([wall,pole])
    labels=dict(organ_type=np.r_[np.zeros(len(wall.faces),int),np.ones(len(pole.faces),int)])
    options={"mode":"footprint","samples":32,"jitter_mm":0.,"columns":2048,"window":[1000,1048],**options}
    motion=Motion([0,0,0],[0,0,0],[0,0,0],[0,0,0],[0,0,0])
    # The window may look either way along X, so place the target on both sides.
    mirrored=mesh.copy(); mirrored.apply_transform(np.diag([-1,-1,1,1]))
    both=trimesh.Trimesh(np.vstack([mesh.vertices,mirrored.vertices]),
        np.vstack([mesh.faces,mirrored.faces+len(mesh.vertices)]),process=False)
    labels["organ_type"]=np.tile(labels["organ_type"],2)
    if options["mode"]=="optical":
        options.update(normals=both.face_normals,reflectance=np.full(len(both.faces),.3))
    return acquire_frame(prepare_scene(both,"embree"),labels,motion,meta,0.,**options)


@pytest.mark.parametrize("mode",["footprint","optical"])
def test_strongest_acquisition_is_steady_and_sees_thin_wood(mode):
    a,b=(_frame(mode=mode,returns="strongest",frame=i) for i in (0,1))
    np.testing.assert_array_equal(a["range_image"],b["range_image"])
    random=[_frame(mode=mode,frame=i) for i in (0,1)]
    assert not np.array_equal(random[0]["range_image"],random[1]["range_image"],equal_nan=True)
    assert np.sum(a["organ_type"]==1)>1.3*np.sum(random[0]["organ_type"]==1)>0
    if mode=="optical":
        assert np.all(a["detection_probability"]==1) and np.all(a["relative_signal"]>0)


def test_return_selection_defaults_and_errors():
    a,b=_frame(),_frame(returns="random",min_fraction=.1)
    for key in a:
        np.testing.assert_array_equal(a[key],b[key])
    with pytest.raises(ValueError,match="require footprint"):
        _frame(mode="ideal",returns="strongest")
    with pytest.raises(ValueError,match="unknown return"):
        _frame(returns="last")


def test_range_sigma_models():
    from treemaker.lidar.stochastic import range_sigma
    assert range_sigma([1.,30.],"constant",10.)==.01
    s=range_sigma([0.,3.,10.,20.],"measured",jitter_mm=99.)
    np.testing.assert_allclose(s,np.array([5.3,6.58,14.04,26.53])/1000,atol=1e-5)
    for bad in (dict(noise="other"),dict(jitter_mm=-1)):
        with pytest.raises(ValueError):
            range_sigma([1.],**bad)


def test_measured_noise_in_acquisition():
    errors={1.:[],0.:[]}
    for i in range(10):
        a=_frame(returns="strongest",noise="measured",frame=i,samples=16)
        e=a["range"]-a["true_range"]
        for organ in errors: errors[organ].append(np.c_[a["true_range"],e][a["organ_type"]==organ])
    for organ,values in errors.items():
        r,e=np.concatenate(values).T
        assert len(e)>300
        np.testing.assert_allclose(np.std(e/np.hypot(5.3,1.3*r)*1000),1,atol=.08)
    # Default noise is unchanged.
    a,b=_frame(jitter_mm=10.),_frame(jitter_mm=10.,noise="constant")
    np.testing.assert_array_equal(a["range"],b["range"])
    with pytest.raises(ValueError,match="measured noise"):
        _frame(mode="ideal",noise="measured")


def test_signal_noise_grows_for_weak_returns():
    from treemaker.lidar.stochastic import range_sigma
    s=range_sigma([4.,4.,8.],"signal",reflectivity=[1.,16.,16.])
    np.testing.assert_allclose(s,np.hypot(3.75,5.47*np.array([4.,1.,2.]))/1000)
    with pytest.raises(ValueError):
        range_sigma([4.],"signal")
    with pytest.raises(ValueError):
        _frame(returns="strongest",noise="signal")  # footprint mode knows no signal
    scaled=[]
    for i in range(6):
        a=_frame(mode="optical",returns="strongest",noise="signal",frame=i,samples=16)
        sigma=range_sigma(a["true_range"],"signal",reflectivity=100*a["relative_signal"]*a["true_range"]**2)
        scaled.append((a["range"]-a["true_range"])/sigma)
    np.testing.assert_allclose(np.std(np.concatenate(scaled)),1,atol=.05)


def test_beam_offsets_are_constant_per_beam():
    plain=_frame(returns="strongest")
    a,b=(_frame(returns="strongest",beam_offset_mm=3.,frame=i) for i in (0,1))
    np.testing.assert_array_equal(a["range"],b["range"])
    shift=a["range"]-plain["range"]
    per_beam=[shift[a["ring"]==k] for k in np.unique(a["ring"])]
    assert max(np.ptp(s) for s in per_beam)<.0021  # whole millimetres
    assert .0015<np.std([s.mean() for s in per_beam])<.0045
    np.testing.assert_array_equal(a["true_range"],plain["true_range"])


def test_close_surfaces_merge_and_far_ones_do_not():
    from treemaker.lidar.footprint import merged_ranges
    ranges=np.array([[2.,2.,2.4,2.4],[2.,2.,3.5,np.inf],[2.,2.,2.,2.],[np.inf]*4])
    faces=np.where(np.isfinite(ranges),0,-1)
    chosen=np.array([2.,2.,2.,np.inf])
    even=np.where(faces>=0,1.,0.)
    np.testing.assert_allclose(merged_ranges(ranges,faces,chosen,even,depth=.8),[2+.4/3,2.,2.,np.inf])  # half weight at half the depth
    np.testing.assert_allclose(merged_ranges(ranges,faces,chosen,even,depth=0.),chosen)
    plain=_frame(returns="strongest")
    apart=_frame(returns="strongest",merge_depth=.7)  # pole and wall are 6 m apart
    np.testing.assert_allclose(apart["range"],plain["range"],atol=.02)
    joined=_frame(returns="strongest",merge_depth=10.)
    np.testing.assert_array_equal(joined["true_range"],plain["true_range"])
    np.testing.assert_array_equal(joined["organ_type"],plain["organ_type"])
    assert np.abs(joined["range"]-plain["range"]).max()>1
    with pytest.raises(ValueError):
        _frame(merge_depth=.7)  # random returns
    with pytest.raises(ValueError):
        _frame(returns="strongest",merge_depth=-1)
