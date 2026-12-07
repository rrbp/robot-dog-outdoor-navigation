"""Exercise named point/polygon and RTAB keyframe-label interfaces on a test map."""
from pathlib import Path
import json
import os
import time

import rclpy
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParameters
from geometry_msgs.msg import Point, PointStamped
from std_srvs.srv import Trigger


def main():
    rclpy.init()
    node = rclpy.create_node("annotation_interface_exercise")
    publisher = node.create_publisher(PointStamped, "/clicked_point", 10)
    parameters = node.create_client(SetParameters, "/annotations/set_parameters")
    parameters.wait_for_service()
    clients = {name: node.create_client(Trigger, "/annotations/" + name)
               for name in ["finish", "save", "label_keyframe"]}
    for client in clients.values():
        client.wait_for_service()
    time.sleep(2)
    results = []
    for name, kind, vertices in [
            ("interface_test_point", "point", [[1.0, 2.0, 0.0]]),
            ("interface_test_region", "polygon", [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0]])]:
        request = SetParameters.Request(parameters=[Parameter("annotation_name", value=name).to_parameter_msg(),
                                                    Parameter("annotation_type", value=kind).to_parameter_msg()])
        future = parameters.call_async(request)
        rclpy.spin_until_future_complete(node, future)
        results.append({"set_parameters": name, "successful": [r.successful for r in future.result().results]})
        for xyz in vertices:
            point = PointStamped(point=Point(x=xyz[0], y=xyz[1], z=xyz[2]))
            point.header.frame_id = "map"
            publisher.publish(point)
            time.sleep(0.2)
        future = clients["finish"].call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future)
        results.append({"finish": name, "success": future.result().success, "message": future.result().message})
    for name in ["label_keyframe", "save"]:
        future = clients[name].call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future)
        results.append({"service": name, "success": future.result().success, "message": future.result().message})
    (Path(os.environ["MAP_RUN_OUTPUT"]) / "annotations_result.json").write_text(json.dumps(results, indent=2))
    print(json.dumps(results, indent=2))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
