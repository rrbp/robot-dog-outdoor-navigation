"""Prepare the confirmed 192-second indoor corridor as a new portable bundle.
Edit the constants below before a different run. Existing output is never replaced.
No ROS nodes, sensor access, replay or robot commands are used.
"""
from pathlib import Path
import hashlib, json, os, shutil, subprocess, sys, time
import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

WORKSPACE = Path("/home/zhaolab/outdoor_navigation")
SOURCE = WORKSPACE / "maps/rtab_full192_frozen_v3"
OUTPUT = WORKSPACE / "maps/indoor_192s_v1"
BUILD = WORKSPACE / "build/native_navigation"
LOG_DIRECTORY = WORKSPACE / "runs/indoor_mapping"
THREADS = 4

def fingerprint(path):
    stat = path.stat()
    with path.open("rb") as stream:
        digest = hashlib.file_digest(stream, "sha256").hexdigest()
    return {"sha256": digest, "size": stat.st_size, "mtime_ns": stat.st_mtime_ns, "inode": stat.st_ino}

def main():
    if OUTPUT.exists():
        raise FileExistsError(f"Refusing to replace existing bundle: {OUTPUT}")
    protected = [SOURCE / "rtabmap.db", SOURCE / "extrinsics.yaml",
                 WORKSPACE / "maps/lite3_480s_b/map_meta.yaml",
                 WORKSPACE / "application/config/nav_grid.yaml",
                 WORKSPACE / "application/config/rtabmap_b.yaml"]
    before = {str(p): fingerprint(p) for p in protected}
    cpus = sorted(os.sched_getaffinity(0))[:THREADS]
    os.sched_setaffinity(0, cpus)
    os.environ.update(OMP_NUM_THREADS=str(THREADS), OPENBLAS_NUM_THREADS="1", OPENCV_FOR_THREADS_NUM="1")
    OUTPUT.mkdir()
    local = OUTPUT / "localization"
    local.mkdir()
    (OUTPUT / "config").mkdir()
    (OUTPUT / "annotations").mkdir()
    LOG_DIRECTORY.mkdir(parents=True, exist_ok=True)
    logfile = LOG_DIRECTORY / (OUTPUT.name + ".log")
    started = time.time()
    try:
        shutil.copy2(SOURCE / "rtabmap.db", local / "rtabmap.db")
        shutil.copy2(SOURCE / "extrinsics.yaml", local / "extrinsics.yaml")
        shutil.copy2(WORKSPACE / "application/config/rtabmap_b.yaml", OUTPUT / "config/rtabmap_b.yaml")
        shutil.copy2(WORKSPACE / "application/config/nav_grid_indoor.yaml", OUTPUT / "config/nav_grid.yaml")
        shutil.copy2(WORKSPACE / "tests/output/rtab_full192_stack_v3/rtabmap.yaml", OUTPUT / "config/source_mapping_rtabmap.yaml")
        with logfile.open("w") as log:
            for command in [
                [BUILD / "export_optimized_graph", local / "rtabmap.db", local],
                [BUILD / "export_nav_grid", OUTPUT / "config/nav_grid.yaml", local / "rtabmap.db", local / "optimized_poses.txt", OUTPUT],
                [sys.executable, WORKSPACE / "application/scripts/finalize_navigation_map.py", local, OUTPUT, BUILD / "bind_nav_graph"],
            ]:
                log.write("COMMAND " + " ".join(map(str, command)) + "\n")
                log.flush()
                import shlex
                subprocess.run(["bash", "-c", "source /opt/ros/jazzy/setup.bash && exec " + shlex.join(list(map(str, command)))], check=True, stdout=log, stderr=subprocess.STDOUT)
        meta = yaml.safe_load((OUTPUT / "map_meta.yaml").read_text())
        meta["scene"] = "indoor corridor; confirmed by operator and source RGB inspection"
        meta["source_frozen_map"] = str(SOURCE)
        meta["runtime_acceptance"] = {"status": "offline_export_only", "localization": "pending", "agent_nav2": "pending"}
        (OUTPUT / "map_meta.yaml").write_text(yaml.safe_dump(meta, sort_keys=False))
        annotations = {"frame": "map", "units": "m", "map_version": meta["map_version"], "annotations": []}
        (OUTPUT / "annotations/annotations.yaml").write_text(yaml.safe_dump(annotations, sort_keys=False))
        sys.path.insert(0, str(WORKSPACE / "application"))
        from outdoor_navigation.map_catalog import export_catalog
        export_catalog(OUTPUT / "map_meta.yaml")
        pixels = np.asarray(Image.open(OUTPUT / "nav_grid.pgm"))
        grid = yaml.safe_load((OUTPUT / "nav_grid.yaml").read_text())
        labels, components = ndimage.label(pixels == 254)
        sizes = np.bincount(labels.ravel())[1:]
        graph = json.loads((local / "optimized_poses.json").read_text())
        nodes = graph["nodes"]
        xy = np.asarray([np.asarray(n["map_from_base_link"])[:2, 3] for n in nodes])
        origin = np.asarray(grid["origin"][:2])
        cells = np.floor((xy-origin)/grid["resolution"]).astype(int)
        rows = pixels.shape[0] - 1 - cells[:,1]
        valid = (cells[:,0]>=0)&(cells[:,0]<pixels.shape[1])&(rows>=0)&(rows<pixels.shape[0])
        values = pixels[rows[valid],cells[valid,0]]
        frozen = json.loads((SOURCE / "semantic_keyframes/optimized_poses.json").read_text())
        differences = [float(np.max(np.abs(np.asarray(n["map_from_base_link"])-np.asarray(frozen[str(n["id"])]))))
                       for n in nodes if str(n["id"]) in frozen]
        report = {"source": str(SOURCE), "output": str(OUTPUT), "cpus": cpus,
                  "elapsed_seconds": time.time()-started, "graph": {k:v for k,v in graph.items() if k!="nodes"},
                  "free_components_4_connected": components, "largest_free_component_cells": int(max(sizes,default=0)),
                  "trajectory_nodes": len(nodes), "trajectory_nodes_inside_grid": int(valid.sum()),
                  "trajectory_free_fraction_all_nodes": float(np.count_nonzero(values==254)/len(nodes)),
                  "trajectory_occupied_nodes": int(np.count_nonzero(values==0)),
                  "trajectory_unknown_nodes": int(np.count_nonzero(values!=254)-np.count_nonzero(values==0)),
                  "frozen_graph_common_nodes": len(differences), "frozen_graph_max_matrix_absolute_delta": max(differences,default=None),
                  "limits": "Trajectory cell evidence only; no footprint sweep, route connectivity, localization, Agent/Nav2 or motion acceptance."}
        (OUTPUT / "offline_report.json").write_text(json.dumps(report, indent=2))
    finally:
        after = {str(p): fingerprint(p) for p in protected}
        evidence = {"before": before, "after": after, "unchanged": before == after}
        (OUTPUT / "source_preservation.json").write_text(json.dumps(evidence, indent=2))
        if before != after:
            raise RuntimeError("Protected source fingerprint changed")
    print(json.dumps(report, indent=2))

if __name__ == "__main__":
    main()
