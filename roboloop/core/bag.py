"""Episode backed by a run directory: episode.json + an MCAP bag recorded by `ros2 bag record`."""
from __future__ import annotations

import dataclasses
import json
from pathlib import Path
from typing import Any, Iterator

from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory as Ros2DecoderFactory

from .adapter_api import Scenario
from .msgdefs import full_definition


class DecoderFactory(Ros2DecoderFactory):
    """mcap_ros2 decoder that fills in empty ros2msg schemas from installed interface files."""

    def decoder_for(self, message_encoding, schema):
        if schema is not None and not schema.data and schema.encoding in ("", "ros2msg") and "/" in schema.name:
            try:
                schema = dataclasses.replace(schema, encoding="ros2msg", data=full_definition(schema.name).encode())
            except FileNotFoundError:
                pass
        return super().decoder_for(message_encoding, schema)


class BagEpisode:
    """Implements adapter_api.Episode.

    messages() yields (topic, t, msg) in log-time order. t is seconds since episode start
    (meta["start_ns"], taken when the recorder was up and before any proc started), or since the
    first message when start_ns is absent. msg is a dynamically generated object from
    mcap_ros2: fields are attributes (msg.status_list[0].status), nested messages are objects,
    sequences are lists, uint8[] fields are bytes. Topics recorded with an empty schema are decoded
    from the installed .msg files (so the matching workspace must be sourced).
    """

    def __init__(self, run_dir: Path | str, meta: dict | None = None):
        self.run_dir = Path(run_dir)
        self.meta: dict[str, Any] = meta if meta is not None else json.loads((self.run_dir / "episode.json").read_text())
        s = self.meta.get("scenario", {})
        self.scenario = Scenario(id=s.get("id", "?"), split=s.get("split", "dev"), seed=s.get("seed", 0),
                                 params=s.get("params", {}),
                                 data_dir=Path(s["data_dir"]) if s.get("data_dir") else None)
        rel = self.meta.get("bag")
        if rel:
            self.bag_path = self.run_dir / rel
        else:
            found = sorted((self.run_dir / "bag").glob("*.mcap")) or sorted(self.run_dir.glob("*.mcap"))
            self.bag_path = found[0] if found else self.run_dir / "bag" / "missing.mcap"

    def bag_files(self) -> list[Path]:
        return sorted(self.bag_path.parent.glob("*.mcap")) if self.bag_path.exists() else []

    def topics(self) -> dict[str, str]:
        """topic -> ROS message type, from the bag summary."""
        out: dict[str, str] = {}
        for path in self.bag_files():
            with open(path, "rb") as f:
                summary = make_reader(f).get_summary()
                if summary is None:
                    continue
                for ch in summary.channels.values():
                    schema = summary.schemas.get(ch.schema_id)
                    out[ch.topic] = schema.name if schema else "?"
        return out

    def messages(self, topics: list[str] | None = None) -> Iterator[tuple[str, float, Any]]:
        start_ns = self.meta.get("start_ns")
        for path in self.bag_files():
            with open(path, "rb") as f:
                reader = make_reader(f, decoder_factories=[DecoderFactory()])
                for _schema, channel, message, decoded in reader.iter_decoded_messages(
                        topics=topics, log_time_order=True):
                    if start_ns is None:
                        start_ns = message.log_time
                    yield channel.topic, (message.log_time - start_ns) / 1e9, decoded
