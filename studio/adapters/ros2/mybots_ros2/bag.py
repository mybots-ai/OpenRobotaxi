"""A minimal ROS 2 bag writer on MCAP (profile `ros2`, schema encoding `ros2msg`, message encoding `cdr`): what
rosbag2's MCAP storage plugin reads. Uses the `mcap` writer and the CDR encoder of `mcap-ros2-support`; the channel
metadata carries the offered QoS so that latched topics (/tf_static, metadata) replay as transient-local.
"""
from __future__ import annotations

from typing import Dict

from mcap.well_known import SchemaEncoding
from mcap.writer import CompressionType, Writer as McapWriter
from mcap_ros2._dynamic import serialize_dynamic

from . import __version__, msgdefs
from .dds import FASTDDS_PLAYER_XML  # noqa: F401  (re-exported for the exporter)

_INF = "\n    sec: 9223372036\n    nsec: 854775807"


def qos_yaml(latched: bool) -> str:
    """rosbag2 `offered_qos_profiles` (the ROS 2 Jazzy text form). Latched topics replay as transient-local (checked
    with real rosbag2). History and depth are written in the usual form, but `ros2 bag play` does not use them: its
    publishers always get keep-last 10 (rosbag2's `default_history`), see docs/ROS2_ADAPTER.md "Playback"."""
    return (f"- history: keep_last\n  depth: {1 if latched else 10}\n  reliability: reliable\n"
            f"  durability: {'transient_local' if latched else 'volatile'}\n  deadline:{_INF}\n  lifespan:{_INF}\n"
            f"  liveliness: automatic\n  liveliness_lease_duration:{_INF}\n  avoid_ros_namespace_conventions: false\n")


COMPRESSION = {"zstd": CompressionType.ZSTD, "lz4": CompressionType.LZ4, "none": CompressionType.NONE}


class BagWriter:
    def __init__(self, path, compression: str = "zstd"):
        self._f = open(path, "wb")
        self._w = McapWriter(self._f, compression=COMPRESSION[compression])
        self._w.start(profile="ros2", library=f"mybots-ros2/{__version__}")
        self._schema: Dict[str, int] = {}
        self._encode: Dict[str, object] = {}
        self._channel: Dict[str, int] = {}
        self._seq: Dict[str, int] = {}
        self.types: Dict[str, str] = {}
        self.latched: Dict[str, bool] = {}

    def add_topic(self, topic: str, msg_type: str, latched: bool = False):
        """msg_type: `pkg/Type`, e.g. sensor_msgs/Image."""
        if topic in self._channel:
            raise ValueError(f"topic {topic} declared twice")
        if msg_type not in self._schema:
            text = msgdefs.schema_text(msg_type)
            name = msgdefs.full_name(msg_type)
            self._schema[msg_type] = self._w.register_schema(name, SchemaEncoding.ROS2, text.encode())
            self._encode[msg_type] = serialize_dynamic(name, text)[name]
        self._channel[topic] = self._w.register_channel(topic=topic, message_encoding="cdr", schema_id=self._schema[msg_type],
                                                        metadata={"offered_qos_profiles": qos_yaml(latched)})
        self._seq[topic] = 0
        self.types[topic], self.latched[topic] = msgdefs.full_name(msg_type), latched

    def write(self, topic: str, message: dict, log_time_ns: int):
        data = self._encode[self.types[topic].replace("/msg/", "/")](message)
        self._w.add_message(channel_id=self._channel[topic], log_time=int(log_time_ns), publish_time=int(log_time_ns),
                            sequence=self._seq[topic], data=data)
        self._seq[topic] += 1

    def counts(self) -> Dict[str, int]:
        return dict(self._seq)

    def add_metadata(self, name: str, data: Dict[str, str]):
        self._w.add_metadata(name, data)

    def close(self):
        self._w.finish()
        self._f.close()


def qos_overrides_yaml(topics: Dict[str, bool]) -> str:
    """Text of a rosbag2 `--qos-profile-overrides-path` file for these topics ({topic: latched}).
    `ros2 bag play` gives its publishers keep-last 10 whatever the bag says; with this file data topics are reliable
    keep-all (no message overwritten before a reliable subscriber has it) and latched topics stay transient-local."""
    out = ["# ros2 bag play <bag.mcap> --qos-profile-overrides-path <this file>",
           "# Without it rosbag2 publishes with keep-last 10 and can drop a message in a burst (docs/ROS2_ADAPTER.md)."]
    for t in sorted(topics):
        if topics[t]:
            out += [f"{t}:", "  history: keep_last", "  depth: 1", "  reliability: reliable", "  durability: transient_local"]
        else:
            out += [f"{t}:", "  history: keep_all", "  reliability: reliable", "  durability: volatile"]
    return "\n".join(out) + "\n"
