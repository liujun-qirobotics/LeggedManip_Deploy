"""Validate example workflow leaves against installed ROS messages, offline."""
import json
import ctypes
from pathlib import Path

from legged_skill_interfaces.action import ApproachObject, GraspObject, MoveEndEffector, PlaceObject
from rclpy.serialization import deserialize_message, serialize_message

root = Path(__file__).resolve().parents[4]
nodes = json.loads((root / 'docs/examples/qinav_skill_nodes.json').read_text())
actions = {a.__name__: a for a in (ApproachObject, GraspObject, MoveEndEffector, PlaceObject)}
assert len(nodes) == len(actions) == len({n['id'] for n in nodes})
assert {n['type'] for n in nodes} == set(actions)
for node in nodes:
    action = actions[node['type']]
    params = node['data']['params']
    assert set(params) == set(action.Goal.get_fields_and_field_types())
    if action is ApproachObject:
        params["target_yaw"] = ctypes.c_float(params["target_yaw"]).value
    goal = action.Goal(**params)
    assert deserialize_message(serialize_message(goal), action.Goal) == goal
    assert set(action.Result.get_fields_and_field_types()) == {'result_code', 'message'}
    for code, name in enumerate(('SUCCESS', 'MANUAL_TAKEOVER', 'CANCELED',
                                 'WBC_UNAVAILABLE', 'SESSION_FAILED', 'INVALID_GOAL',
                                 'INTERNAL_ERROR')):
        assert getattr(action.Result, name) == code
    print(node['type'], 'goal round-trip and result codes OK')

assert ApproachObject.Result.ALIGNMENT_FAILED == 7
