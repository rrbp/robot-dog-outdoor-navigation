import pytest
import yaml
from dog_nav_map import map_package


def package(tmp_path, pose=None):
    (tmp_path / "grid.pgm").write_bytes(b"P5\n3 3\n255\n" + bytes([254])*9)
    (tmp_path / "nav.yaml").write_text(yaml.safe_dump(dict(image="grid.pgm", resolution=1., origin=[0,0,0], occupied_thresh=.65, free_thresh=.25)))
    a = dict(name="gate", type="point", vertices=[[1,1,2]])
    if pose is not None:
        a["approach_pose"] = pose
    (tmp_path / "annotations.yaml").write_text(yaml.safe_dump(dict(map_version="v1", annotations=[a])))
    m = tmp_path / "meta.yaml"
    m.write_text(yaml.safe_dump(dict(map_version="v1", frame="map", units="m", nav_grid="nav.yaml", annotations="annotations.yaml")))
    return m


def test_graph_free_queryable_unready(tmp_path):
    pkg = map_package.load_grid(str(package(tmp_path)))
    assert not pkg.nodes and not pkg.edges
    assert pkg.places[0]["area_polygon"] == [[1,1,2]]
    assert "approach_pose" not in pkg.places[0]
    assert "approach_node_id" not in pkg.places[0]
    assert not map_package.validate(pkg)
    assert pkg.cell_state(-.1, 1) == "outside"


def test_explicit_ready_pose(tmp_path):
    pose = dict(x=1., y=1., yaw=.7)
    pkg = map_package.load_grid(str(package(tmp_path, pose)))
    assert pkg.places[0]["approach_pose"] == pose


@pytest.mark.parametrize("pose", [dict(x=1,y=1), dict(x=1,y=1,yaw=float("nan")), dict(x=-.1,y=1,yaw=0)])
def test_reject_invalid_arrival(tmp_path, pose):
    with pytest.raises(ValueError):
        map_package.load_grid(str(package(tmp_path, pose)))


def test_reject_version_mismatch(tmp_path):
    meta = package(tmp_path)
    annotations = tmp_path / "annotations.yaml"
    doc = yaml.safe_load(annotations.read_text())
    doc["map_version"] = "v2"
    annotations.write_text(yaml.safe_dump(doc))
    with pytest.raises(ValueError, match="map_version"):
        map_package.load_grid(str(meta))


def test_xyz_polygon_and_point():
    from dog_nav_nodes.geometry import point_in_polygon
    polygon = [[0,0,3], [2,0,4], [2,2,5], [0,2,6]]
    assert point_in_polygon(1, 1, polygon)
    assert not point_in_polygon(3, 1, polygon)
    assert not point_in_polygon(1, 1, [[1,1,9]])
    assert polygon[0][2] == 3
