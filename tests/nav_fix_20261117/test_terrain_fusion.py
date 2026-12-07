from types import SimpleNamespace as NS
import copy
import numpy as np
from outdoor_navigation.terrain_fusion import depth_points, TerrainMemory


def image(a, encoding, padding=0):
    raw=b''.join(row.tobytes()+b'\0'*padding for row in a)
    return NS(encoding=encoding,is_bigendian=a.dtype.byteorder=='>',height=a.shape[0],width=a.shape[1],
              step=a.shape[1]*a.dtype.itemsize+padding,data=raw,header=NS(frame_id='camera'))


def test_depth_units_padding_invalid():
    info=NS(width=3,height=2,k=[2.,0.,1.,0.,2.,.5,0.,0.,1.],header=NS(frame_id='camera'))
    a=np.array([[1.,0.,2.],[np.nan,-1.,3.]],np.float32)
    p=depth_points(image(a,'32FC1',8),info,1)
    assert np.allclose(p,[[-.5,-.25,1.],[1.,-.5,2.],[1.5,.75,3.]])
    b=np.array([[1000,0,2000],[0,0,3000]],dtype='>u2')
    assert np.allclose(p,depth_points(image(b,'16UC1',4),info,1))


def surface(step=True, altitude=0.):
    x,y=np.meshgrid(np.arange(.51,1.49,.0125),np.arange(-.49,.49,.0125))
    z=np.where(x>1.,.13,0.) if step else np.zeros_like(x)
    return np.column_stack((x.ravel(),y.ravel(),z.ravel()+altitude))


def test_blind_region_and_source_ownership():
    memory=TerrainMemory();origin=np.array([0.,0.,.5])
    memory.observe('rgbd',surface(),origin);before=memory.cells();assert len(before)>0
    memory.observe('lidar',surface(False),origin)
    assert memory.cells()==before  # Laser's lower surface does not erase depth step.
    memory.observe('rgbd',np.empty((0,3)),origin)
    assert memory.cells()==before  # Lost camera view does not erase it either.
    memory.observe('rgbd',surface(False),origin)
    assert not memory.cells()  # Reobserved supported lower surface clears its source.


def test_lidar_relative_upper_and_negative_world_altitude():
    memory=TerrainMemory();origin=np.array([0.,0.,-3.])
    memory.observe('rgbd',surface(altitude=-3.5),origin)
    assert memory.cells()  # Downhill/world-negative steps remain obstacles.
    high=TerrainMemory();high.observe('rgbd',surface(altitude=-2.6),origin)
    assert not high.cells()  # Everything more than .30 above instantaneous lidar.


def test_depth_malformed_contract_and_recovery():
    info=NS(width=3,height=2,k=[2.,0.,1.,0.,2.,.5,0.,0.,1.],header=NS(frame_id='camera'))
    good=image(np.ones((2,3),np.float32),'32FC1',4)
    expected=depth_points(good,info,1)
    cases=[]
    for attr,value in [('encoding','8UC1'),('width',0),('step',4),('data',b'123')]:
        bad=copy.deepcopy(good);setattr(bad,attr,value);cases.append((bad,info,1))
    bad=copy.deepcopy(good);bad.header.frame_id='unknown_frame';cases.append((bad,info,1))
    bad=copy.deepcopy(info);bad.width=4;cases.append((good,bad,1))
    for focal in (0.,-1.,float('nan')):
        bad=copy.deepcopy(info);bad.k[0]=focal;cases.append((good,bad,1))
    cases.extend((good,info,s)for s in (0,-1,1.5))
    for bad_image,bad_info,stride in cases:
        try:depth_points(bad_image,bad_info,stride)
        except ValueError:pass
        else:raise AssertionError('Malformed depth contract accepted')
        assert np.array_equal(depth_points(good,info,1),expected)


def test_memory_source_symmetry_blind_motion_and_point_equivalence():
    memory=TerrainMemory();origin=np.array([0.,0.,.5])
    memory.observe('lidar',surface(),origin)
    memory.observe('rgbd',surface(),origin)
    lidar_before=memory.sources['lidar'].copy()
    memory.observe('rgbd',surface(False),origin)
    assert memory.sources['lidar']==lidar_before and not memory.sources['rgbd']
    moved=np.array([1.,0.,.5])
    for _ in range(30):memory.observe('lidar',np.empty((0,3)),moved)
    assert memory.sources['lidar']==lidar_before
    expected=np.asarray([[(k[0]+dx)*.05,(k[1]+dy)*.05,z]
                         for k,z in lidar_before.items()for dx in(.2,.5,.8)for dy in(.2,.5,.8)],dtype=np.float32)
    assert np.array_equal(memory.points(),expected)
    memory.observe('lidar',surface(False),moved)
    assert not memory.cells()


def test_exact_threshold_step_clears_when_flat_is_reobserved():
    memory=TerrainMemory();origin=np.array([0.,0.,0.])
    p=surface();p[p[:,2]>0,2]=.06
    memory.observe('rgbd',p,origin)
    assert memory.cells()
    memory.observe('rgbd',surface(False),origin)
    assert not memory.cells()


if __name__=='__main__':
    test_depth_units_padding_invalid();test_blind_region_and_source_ownership()
    test_lidar_relative_upper_and_negative_world_altitude()
    test_depth_malformed_contract_and_recovery()
    test_memory_source_symmetry_blind_motion_and_point_equivalence()
    test_exact_threshold_step_clears_when_flat_is_reobserved()
    print('6 terrain fusion tests passed')
