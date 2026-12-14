"""Żądania RPC Unitree przez ROS 2 (unitree_api/Request -> /api/<usługa>/request, odpowiedź po id).

Wzór: unitree_ros2 `example/src/include/h2/h2_loco_client.hpp` (oficjalny klient H2 w ROS 2 [OFF-kod]).
Treść żądania to JSON w polu `parameter`, numer funkcji w `header.identity.api_id`, a odpowiedź wraca
na /api/<usługa>/response z tym samym `header.identity.id`.
"""
import json
import time

_last_id = 0


def next_request_id():
    """Rosnący identyfikator żądania (jak GetSystemUptimeInNanoseconds w unitree_ros2)."""
    global _last_id
    _last_id = max(time.monotonic_ns(), _last_id + 1)
    return _last_id


def velocity_parameter(vx, vy, wz, duration):
    """SetVelocity 7105: {"velocity": [vx, vy, wz], "duration": s}."""
    return json.dumps({'velocity': [round(float(vx), 4), round(float(vy), 4), round(float(wz), 4)],
                       'duration': round(float(duration), 3)})


def data_parameter(value):
    """{"data": value} - SetFsmId 7101, SetArmSdkStatus 7109."""
    return json.dumps({'data': value})


def gesture_parameter(action_id):
    """Usługa arm 7106: {"action_id": n} - format oficjalnego klienta H2 (H2ArmActionClient, C++).

    Pythonowy klient G1 wysyła {"data": n}; na H2 sprawdzono format C++ (8.12.2026) [POM].
    """
    return json.dumps({'action_id': int(action_id)})


def make_request(api_id, parameter=''):
    from unitree_api.msg import Request

    req = Request()
    req.header.identity.id = next_request_id()
    req.header.identity.api_id = int(api_id)
    req.parameter = parameter
    return req


def parse_data(text, default=None):
    """Pole "data" z JSON odpowiedzi (np. 7001 -> {"data": 703}); default przy błędzie."""
    try:
        return json.loads(text)['data']
    except (ValueError, KeyError, TypeError):
        return default
