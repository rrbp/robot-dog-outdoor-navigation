"""Export named map annotations, not navigation_agent's executable places.json."""
import json
from pathlib import Path

import yaml


def export_catalog(meta_path):
    """Write semantic_places.json beside the map meta and return its path.

    Names are the current place identities: renaming an annotation changes its ID.
    No arrival position, heading or route node is inferred from annotation geometry.
    """
    meta_path = Path(meta_path)
    meta = yaml.safe_load(meta_path.read_text(encoding="utf-8"))
    annotations = yaml.safe_load(
        (meta_path.parent / meta["annotations"]).read_text(encoding="utf-8")
    )
    places = []
    for annotation in annotations["annotations"]:
        place = {
            "place_id": annotation["name"],
            "name": annotation["name"],
            "type": annotation["type"],
            "vertices": annotation["vertices"],
            "map_version": meta["map_version"],
            "frame_id": meta["frame_id"],
            "units": annotations["units"],
            "approach_pose": annotation.get("approach_pose"),
            "approach_node_id": annotation.get("approach_node_id"),
            "navigation_ready": annotation.get("approach_pose") is not None,
            "reason": ("Explicit grid goal position and yaw configured; field safety and chassis readiness are not assessed."
                       if annotation.get("approach_pose") is not None else
                       "Arrival position and yaw have not been specified."),
        }
        if annotation["type"] == "polygon":
            place["area_polygon"] = [[vertex[0], vertex[1]] for vertex in annotation["vertices"]]
        places.append(place)

    catalog = {
        "schema": "outdoor_navigation.semantic_catalog.v1",
        "map_version": meta["map_version"],
        "frame_id": meta["frame_id"],
        "units": annotations["units"],
        "identity_policy": "place_id equals annotation name; renaming changes identity.",
        "navigation_contract": "Annotation catalog only, not navigation_agent places.json; cannot issue motion goals.",
        "places": places,
    }
    output = meta_path.parent / "semantic_places.json"
    temporary = output.with_suffix(".json.tmp")
    temporary.write_text(json.dumps(catalog, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(output)
    return output
