"""ROS 2 message definitions (field lists only, written out here: no ROS install is needed to write a bag).

`schema_text(type)` returns the `ros2msg` schema an MCAP ROS 2 bag stores per type: the definition followed by every
dependency, each introduced by the 80 `=` separator line and `MSG: pkg/Type`. Field names and types follow ROS 2 Jazzy;
`tests/test_msgdefs.py` compares them with the .msg files bundled in the local Isaac Sim install when present.
`builtin_interfaces/Time` (int32 sec, uint32 nanosec) is built into the encoder.
"""
from __future__ import annotations

from typing import Dict, List

DEFS: Dict[str, str] = {
    "builtin_interfaces/Time": "int32 sec\nuint32 nanosec",
    "std_msgs/Header": "builtin_interfaces/Time stamp\nstring frame_id",
    "std_msgs/String": "string data",
    "rosgraph_msgs/Clock": "builtin_interfaces/Time clock",
    "sensor_msgs/Image": "std_msgs/Header header\nuint32 height\nuint32 width\nstring encoding\nuint8 is_bigendian\n"
                         "uint32 step\nuint8[] data",
    "sensor_msgs/CompressedImage": "std_msgs/Header header\nstring format\nuint8[] data",
    "sensor_msgs/RegionOfInterest": "uint32 x_offset\nuint32 y_offset\nuint32 height\nuint32 width\nbool do_rectify",
    "sensor_msgs/CameraInfo": "std_msgs/Header header\nuint32 height\nuint32 width\nstring distortion_model\nfloat64[] d\n"
                              "float64[9] k\nfloat64[9] r\nfloat64[12] p\nuint32 binning_x\nuint32 binning_y\n"
                              "sensor_msgs/RegionOfInterest roi",
    "sensor_msgs/PointField": "uint8 INT8=1\nuint8 UINT8=2\nuint8 INT16=3\nuint8 UINT16=4\nuint8 INT32=5\nuint8 UINT32=6\n"
                              "uint8 FLOAT32=7\nuint8 FLOAT64=8\nstring name\nuint32 offset\nuint8 datatype\nuint32 count",
    "sensor_msgs/PointCloud2": "std_msgs/Header header\nuint32 height\nuint32 width\nsensor_msgs/PointField[] fields\n"
                               "bool is_bigendian\nuint32 point_step\nuint32 row_step\nuint8[] data\nbool is_dense",
    "geometry_msgs/Vector3": "float64 x\nfloat64 y\nfloat64 z",
    "geometry_msgs/Point": "float64 x\nfloat64 y\nfloat64 z",
    "geometry_msgs/Quaternion": "float64 x 0\nfloat64 y 0\nfloat64 z 0\nfloat64 w 1",
    "geometry_msgs/Transform": "geometry_msgs/Vector3 translation\ngeometry_msgs/Quaternion rotation",
    "geometry_msgs/TransformStamped": "std_msgs/Header header\nstring child_frame_id\ngeometry_msgs/Transform transform",
    "geometry_msgs/Pose": "geometry_msgs/Point position\ngeometry_msgs/Quaternion orientation",
    "geometry_msgs/PoseWithCovariance": "geometry_msgs/Pose pose\nfloat64[36] covariance",
    "geometry_msgs/Twist": "geometry_msgs/Vector3 linear\ngeometry_msgs/Vector3 angular",
    "geometry_msgs/TwistWithCovariance": "geometry_msgs/Twist twist\nfloat64[36] covariance",
    "tf2_msgs/TFMessage": "geometry_msgs/TransformStamped[] transforms",
    "nav_msgs/Odometry": "std_msgs/Header header\nstring child_frame_id\ngeometry_msgs/PoseWithCovariance pose\n"
                         "geometry_msgs/TwistWithCovariance twist",
}
_PRIMITIVES = {"bool", "byte", "char", "float32", "float64", "int8", "uint8", "int16", "uint16", "int32", "uint32",
               "int64", "uint64", "string", "wstring"}
SEPARATOR = "=" * 80


def _deps(short: str, seen: List[str]):
    for line in DEFS[short].splitlines():
        t = line.split()[0].split("[")[0]
        if t in _PRIMITIVES or "=" in line.split()[1]:
            continue
        if t != "builtin_interfaces/Time" and t not in seen:
            seen.append(t)
            _deps(t, seen)
    return seen


def full_name(short: str) -> str:
    pkg, name = short.split("/")
    return f"{pkg}/msg/{name}"


def schema_text(short: str) -> str:
    """The ros2msg schema text for `pkg/Type` (e.g. "sensor_msgs/Image")."""
    out = [DEFS[short]]
    for d in _deps(short, []):
        out += [SEPARATOR, f"MSG: {d}", DEFS[d]]
    return "\n".join(out) + "\n"
