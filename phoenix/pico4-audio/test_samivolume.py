# SPDX-License-Identifier: Unlicense
"""samivolume: the volume PICO OS's listener would send for what plays on the speakers."""

from __future__ import annotations

import importlib.machinery
import importlib.util
import json
import unittest
from pathlib import Path
from typing import Any

_loader = importlib.machinery.SourceFileLoader("samivolume", str(Path(__file__).with_name("samivolume")))
_spec = importlib.util.spec_from_loader("samivolume", _loader)
assert _spec is not None
samivolume = importlib.util.module_from_spec(_spec)
_loader.exec_module(samivolume)

SINK, OTHER_SINK, GAME, MUSIC, PAUSED = 40, 41, 50, 51, 52


def node(  # noqa: PLR0913  # a node's few facts, named at each call
    i: int,
    name: str,
    media_class: str,
    *,
    state: str = "running",
    volumes: tuple[float, ...] = (1.0, 1.0),
    mute: bool = False,
) -> dict[str, Any]:
    """Return a node as pw-dump writes it, with the facts samivolume reads."""
    params = {"Props": [{"volume": 1.0, "mute": mute, "channelVolumes": list(volumes)}]}
    props = {"node.name": name, "media.class": media_class, "api.alsa.card": 0}
    return {"id": i, "type": samivolume.NODE, "info": {"state": state, "props": props, "params": params}}


def link(i: int, out: int, into: int) -> dict[str, Any]:
    """Return a link from node @p out into node @p into."""
    return {"id": i, "type": samivolume.LINK, "info": {"output-node-id": out, "input-node-id": into}}


class SamiVolumeTests(unittest.TestCase):
    def objects(self, *, sink_volume: float = 0.5, sink_mute: bool = False) -> dict[int, dict[str, Any]]:
        objects = {}
        samivolume.apply(
            objects,
            [
                node(
                    SINK,
                    "alsa_output.platform-sound.HiFi__Speaker__sink",
                    "Audio/Sink",
                    volumes=(sink_volume,) * 2,
                    mute=sink_mute,
                ),
                node(OTHER_SINK, "bluez_output.headphones", "Audio/Sink"),
                node(GAME, "game", "Stream/Output/Audio", volumes=(0.6, 0.8)),
                node(MUSIC, "music", "Stream/Output/Audio", volumes=(0.6, 0.6)),
                node(PAUSED, "paused", "Stream/Output/Audio", state="idle"),
                link(60, GAME, SINK),
                link(64, GAME, SINK),  # its second channel
                link(61, MUSIC, SINK),
                link(62, PAUSED, SINK),
                link(63, GAME, OTHER_SINK),
            ],
        )
        return objects

    def test_running_streams_into_the_speakers_combine_as_the_listener_does(self):
        objects = self.objects()
        # each stream's loudest channel times the sink: 0.4 and 0.3, combined as 0.5
        self.assertAlmostEqual(samivolume.speaker_volume(objects), 0.5)
        self.assertEqual(samivolume.speaker_volume(self.objects(sink_volume=4.0)), 1.0)  # capped
        self.assertEqual(samivolume.speaker_volume(self.objects(sink_mute=True)), 0.0)
        # a change in a later batch takes only what changed; a stream that goes is left out
        samivolume.apply(objects, [{"id": GAME, "info": {"params": {"Props": [{"channelVolumes": [0.0, 0.0]}]}}}])
        self.assertAlmostEqual(samivolume.speaker_volume(objects), 0.3)
        samivolume.apply(objects, [{"id": MUSIC, "info": None}, {"id": GAME, "info": None}])
        self.assertIsNone(samivolume.speaker_volume(objects))  # nothing plays: nothing to send

    def test_the_volume_in_db_as_pico_os_hal_computes_it(self):
        self.assertEqual([samivolume.gain_db(v) for v in (1.0, 0.5, 0.2, 0.01, 0.0)], [0, -6, -14, -40, -96])
        self.assertEqual(samivolume.gain_db(1e-6), -96)

    def test_monitor_batches_split_across_lines_are_read_whole(self):
        batch = json.dumps([node(SINK, "x", "Audio/Sink")], indent=2).splitlines(keepends=True)
        batches = list(samivolume.updates(iter([*batch, *batch])))
        self.assertEqual([len(b) for b in batches], [1, 1])


if __name__ == "__main__":
    unittest.main()
