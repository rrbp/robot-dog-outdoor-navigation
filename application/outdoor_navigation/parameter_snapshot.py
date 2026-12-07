"""Asynchronously record actual ROS parameters; never gate navigation startup."""
from pathlib import Path
import time
import yaml
from rcl_interfaces.msg import ParameterEvent
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import qos_profile_parameter_events

NODES = ('planner_server', 'controller_server', 'smoother_server', 'bt_navigator',
         'velocity_smoother', 'global_costmap/global_costmap',
         'local_costmap/local_costmap', 'local_traversability_25d',
         'nav_executive', 'lite3_base_bridge')


class ParameterSnapshot:
    def __init__(self, node, output, names=NODES):
        self.node, self.path = node, Path(output)
        self.started = time.monotonic()
        self.values, self.states, self.clients = {}, {}, {}
        self.pending_changes = {}
        for name in names:
            key = '/' + name.strip('/')
            self.states[key] = 'waiting_service'
            self.clients[key] = (node.create_client(ListParameters, key+'/list_parameters'),
                                 node.create_client(GetParameters, key+'/get_parameters'))
        self.dirty = True
        self.subscription = node.create_subscription(
            ParameterEvent, '/parameter_events', self.changed, qos_profile_parameter_events)
        self.timer = node.create_timer(.5, self.tick)

    def tick(self):
        for name, (listing, _) in self.clients.items():
            if self.states[name] != 'waiting_service':
                continue
            if listing.service_is_ready():
                self.states[name] = 'listing'
                future = listing.call_async(ListParameters.Request())
                future.add_done_callback(lambda f, k=name: self.listed(k, f))
            elif time.monotonic()-self.started > 30:
                self.states[name] = 'service_unavailable'
                self.dirty = True
        if self.dirty:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            data = {'_snapshot': {'node_status': self.states.copy()},
                    **{k: {'ros__parameters': v} for k, v in self.values.items()}}
            temporary = self.path.with_suffix('.tmp')
            temporary.write_text(yaml.safe_dump(data, sort_keys=True), encoding='utf-8')
            temporary.replace(self.path)
            self.dirty = False

    def listed(self, name, future):
        try:
            names = future.result().result.names
            request = GetParameters.Request(); request.names = names
            self.states[name] = 'reading'
            self.pending_changes[name] = {}
            pending = self.clients[name][1].call_async(request)
            pending.add_done_callback(lambda f, k=name, ns=names: self.received(k, ns, f))
        except Exception as error:
            self.states[name] = 'error: '+str(error)
            self.dirty = True

    def received(self, name, names, future):
        try:
            current = {k: parameter_value_to_python(v)
                       for k, v in zip(names, future.result().values)}
            # A newer event can arrive before the older service response.
            # Preserve events observed after the GetParameters request.
            for key, (deleted, value) in self.pending_changes.pop(name, {}).items():
                if deleted:
                    current.pop(key, None)
                else:
                    current[key] = value
            self.values[name] = current
            self.states[name] = 'captured'
        except Exception as error:
            self.states[name] = 'error: '+str(error)
        self.dirty = True

    def changed(self, event):
        if event.node not in self.clients:
            return
        current = self.values.setdefault(event.node, {})
        for p in list(event.new_parameters)+list(event.changed_parameters):
            value = parameter_value_to_python(p.value)
            current[p.name] = value
            if event.node in self.pending_changes:
                self.pending_changes[event.node][p.name] = (False, value)
        for p in event.deleted_parameters:
            current.pop(p.name, None)
            if event.node in self.pending_changes:
                self.pending_changes[event.node][p.name] = (True, None)
        self.dirty = True
