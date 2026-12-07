import numpy as np
from outdoor_navigation.terrain_fusion import TerrainMemory
def sample():
    m=TerrainMemory();m.sources['rgbd'][(0,0)]=1.;m.sources['lidar'][(0,0)]=1.
    return m
def test_camera_free_and_occluded():
    k=[60,0,32,0,60,32,0,0,1];o=np.zeros(3);r=np.eye(3)
    for case in ('blocked','unknown','edge','free','blind'):
        m=sample();d=np.full((64,64),2.)
        if case=='blocked':d.fill(.6)
        if case=='unknown':d.fill(np.nan)
        if case=='edge':d[33,33]=0.
        if case=='blind':d=d[:10]
        assert m.clear_rgbd_free_space(d,k,r,o,1)==0
        assert m.clear_rgbd_free_space(d,k,r,o,2)==int(case=='free')
        assert m.sources['lidar']=={(0,0):1.}
def test_laser_free_and_occluded():
    o=np.array([0.,0.,0.]);u,v=np.meshgrid(np.arange(-.07,.11,.002),np.arange(-.07,.11,.002))
    rays=np.column_stack([u.ravel(),v.ravel(),np.ones(u.size)])
    for case in ('empty','blocked','occluded','free'):
        m=sample()
        cloud=rays*2
        if case=='empty': cloud=cloud[:0]
        if case=='blocked': cloud=np.vstack([cloud,rays[::17]])
        if case=='occluded': cloud=rays*.65
        assert m.clear_lidar_free_space(cloud,o,1000000000)==0
        assert m.clear_lidar_free_space(cloud,o,1400000000)==int(case=='free')
        assert m.sources['lidar']=={(0,0):1.}

def test_mixed_laser_occlusion_and_stale_time_keep_rgbd_cell():
    m = sample()
    origin = np.zeros(3)
    u,v = np.meshgrid(np.arange(-.07,.11,.002),np.arange(-.07,.11,.002))
    directions = np.column_stack([u.ravel(),v.ravel(),np.ones(u.size)])
    rays = directions*2
    mixed = np.vstack([rays, [.025*.6,.025*.6,.6]])
    for stamp in (1000000000,1400000000):
        assert m.clear_lidar_free_space(mixed,origin,stamp) == 0
    m._last_rgbd_hit[(0,0)] = 4000000000
    for stamp in (1800000000,2200000000):
        assert m.clear_lidar_free_space(rays,origin,stamp) == 0
    assert m.sources['rgbd'] and m.sources['lidar']
