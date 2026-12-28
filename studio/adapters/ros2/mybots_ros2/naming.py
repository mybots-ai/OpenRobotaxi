"""Topic and frame names (documented in docs/ROS2_ADAPTER.md).

Frames come from the rig's sensor id. A sensor's topics hang under a prefix: the rig's `output.topic` when it is set,
otherwise /sensing/camera/<id> or /sensing/lidar/<id>. Nothing is rewritten: a name that is not valid is refused.
"""
from __future__ import annotations

import re
from typing import Dict, Optional

MAP, ODOM, BASE_LINK = "map", "odom", "base_link"
CLOCK, TF, TF_STATIC = "/clock", "/tf", "/tf_static"
ODOMETRY = "/ground_truth/odom"             # ground truth. /vehicle/odom is reserved for a simulated wheel odometry
RESERVED_ODOMETRY = "/vehicle/odom"
RECORDING_INFO = "/mybots/recording_info"
LIVE_STATUS = "/mybots/live_status"
RESERVED = (CLOCK, TF, TF_STATIC, ODOMETRY, RESERVED_ODOMETRY, RECORDING_INFO, LIVE_STATUS)
_NAME = re.compile(r"^[A-Za-z][A-Za-z0-9_]*$")


class NamingError(ValueError):
    pass


def _token_ok(tok: str) -> bool:
    return bool(_NAME.match(tok)) and "__" not in tok and not tok.endswith("_")


def check_sensor_id(sensor_id: str) -> str:
    """A sensor id is used unchanged as a ROS name token; an id that is not a valid token is refused, never rewritten
    (two rewritten ids could collide)."""
    if not _token_ok(sensor_id):
        raise NamingError(f"sensor id {sensor_id!r} is not a valid ROS name token ([A-Za-z][A-Za-z0-9_]*, no '__', "
                          f"no trailing '_'): rename the sensor in the rig")
    if sensor_id in (MAP, ODOM, BASE_LINK):
        raise NamingError(f"sensor id {sensor_id!r} collides with a reserved frame name")
    return sensor_id


def sensor_frame(sensor_id: str) -> str:
    """Sensor body frame (REP-103: +X forward, +Y left, +Z up). Lidar points are in this frame."""
    return check_sensor_id(sensor_id)


def optical_frame(sensor_id: str) -> str:
    """Camera optical frame (REP-103: +Z forward, +X right, +Y down). Images and CameraInfo use this frame."""
    return check_sensor_id(sensor_id) + "_optical"


def prefix(sensor_id: str, sensor_type: str, output_topic: Optional[str]) -> str:
    """The sensor's topic prefix: the rig's output.topic, or /sensing/<type>/<id>."""
    check_sensor_id(sensor_id)
    if not output_topic:
        return f"/sensing/{sensor_type}/{sensor_id}"
    t = str(output_topic)
    if not t.startswith("/") or t.endswith("/") or not all(_token_ok(tok) for tok in t[1:].split("/")):
        raise NamingError(f"sensor {sensor_id!r}: output.topic {t!r} is not a valid absolute ROS topic name "
                          f"(/token/token, tokens [A-Za-z][A-Za-z0-9_]*): correct it in the rig")
    return t


def camera_topics(pfx: str) -> dict:
    return dict(image_raw=f"{pfx}/image_raw", image_compressed=f"{pfx}/image_raw/compressed",
                camera_info=f"{pfx}/camera_info", lens_model=f"{pfx}/lens_model")


def lidar_topics(pfx: str) -> dict:
    return dict(points=f"{pfx}/points", points_deskewed=f"{pfx}/points_deskewed",
                points_deskewed_map=f"{pfx}/points_deskewed_map", scan_info=f"{pfx}/scan_info")


class TopicRegistry:
    """Every topic of an export, with its owner. A second claim on a topic is refused (no duplicate topics)."""

    def __init__(self):
        self.owner: Dict[str, str] = {t: "the adapter (reserved)" for t in RESERVED}

    def claim(self, sensor_id: str, sensor_type: str, output_topic: Optional[str]) -> dict:
        pfx = prefix(sensor_id, sensor_type, output_topic)
        topics = camera_topics(pfx) if sensor_type == "camera" else lidar_topics(pfx)
        for t in topics.values():           # every topic the sensor could publish, whatever the options
            if t in self.owner:
                raise NamingError(f"duplicate topic {t}: sensor {sensor_id!r} (prefix {pfx}) and {self.owner[t]} would "
                                  f"both publish it: give the sensors different output.topic values in the rig")
        for t in topics.values():
            self.owner[t] = f"sensor {sensor_id!r} (prefix {pfx})"
        return topics
