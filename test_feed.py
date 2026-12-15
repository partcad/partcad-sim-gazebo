#
# PartCAD, 2026
#
# Licensed under Apache License, Version 2.0.
#
"""What a run gives a PartCAD that draws it itself, and what it keeps of itself (PartCAD's 'partcad_utils.feed').

Run against the fake 'gz' of 'test_safety.py'. Asked for a feed, a run writes
where every body is into the spool the request names, frame by frame as each
pose message arrives, and says first in the manifest what the exporter added
to the world and what the run was; asked for none, it writes none, and a
PartCAD from before feeds is answered as it always was.

And the world that runs is a copy of the one exported: gravity, step, pace and
what reads the joints go into the copy, and the world PartCAD exported stays as
the exporter wrote it. Asked for a record, the copy is kept under a stable name
with the server's log beside it; asked for none, no copy is left.
"""

import json
import math
import os
import sys
from xml.etree import ElementTree

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
try:
    import partcad as pc

    sys.path.append(os.path.join(os.path.dirname(pc.__file__), "wrappers"))
except ImportError:
    pass

import simulate_gazebo as sim  # noqa: E402
from test_safety import JOINTED, WORLD, gazebo, run  # noqa: E402,F401 - 'gazebo' is a fixture

pytestmark = pytest.mark.skipif(os.name == "nt", reason="the fake Gazebo is a '#!' script; Windows runs none")

# A PartCAD from before feeds and records has neither module: what needs one
# is skipped there, and the rest - the world that runs is a copy - is not.
try:
    import feed
except ImportError:
    feed = None
needs_feed = pytest.mark.skipif(feed is None, reason="this PartCAD has no feeds")

# What 'export_world.py' adds to a world: the ground plane and the sun.
EXPORTED = WORLD.replace(
    "</world>",
    """  <model name="ground_plane"><static>true</static><pose>0 0 -0.5 0 0 0</pose><link name="link">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>
  </link></model>
  <light name="sun" type="directional"><direction>-0.5 0.1 -0.9</direction></light>
</world>""",
)


def _asked(tmp_path, rate=25.0):
    spool = tmp_path / "spool"
    spool.mkdir()
    return {"feed": {"spool": str(spool), "kind": "poses", "rate": rate}, "feed_spool": str(spool)}, spool


def _frames(spool):
    names = sorted(name for name in os.listdir(spool) if feed.frame_index(name) is not None)
    return [feed.decode_frame((spool / name).read_bytes(), k) for k, name in enumerate(names)]


@needs_feed
def test_a_run_asked_for_its_poses_writes_one_frame_a_due_instant_as_the_messages_arrive(gazebo, tmp_path):
    gazebo("ok")
    asked, spool = _asked(tmp_path)

    result, error, _ = run(tmp_path, **asked)

    assert error is None and result["success"]
    assert "manifest.json" in os.listdir(spool)
    assert not [name for name in os.listdir(spool) if feed.is_partial(name)]
    frames = _frames(spool)
    # The fake publishes every 25 ms of simulated time and a frame is due
    # every 40 ms: each frame is the first message at or after its instant.
    times = [frame["time"] for frame in frames]
    assert len(frames) >= 12
    for k, t in enumerate(times):
        assert t >= k / 25.0 - 1e-9 and t < k / 25.0 + 0.025 + 1e-9
    # Where the block is, in millimetres, as the run's own readings say it:
    # the first frame is 'before'.
    assert frames[0]["bodies"] == {
        name: {"pos": body["pos"], "quat": body["quat"]} for name, body in result["before"]["bodies"].items()
    }
    heights = [frame["bodies"]["block"]["pos"][2] for frame in frames]
    assert heights[0] == pytest.approx(1000.0) and heights == sorted(heights, reverse=True)
    # Nothing a frame would have said about the joints is the run's to warn of.
    assert not any("joints" in warning for warning in result.get("warnings", []))


@needs_feed
def test_the_manifest_says_what_the_exporter_added_and_what_the_run_was(gazebo, tmp_path):
    gazebo("ok")
    asked, spool = _asked(tmp_path)

    result, error, _ = run(tmp_path, world=EXPORTED, timestep=0.0005, gravity=[0, 0, -1.62], **asked)

    assert error is None
    manifest = feed.decode_manifest((spool / "manifest.json").read_bytes())
    assert manifest["bodies"] == ["block"]
    assert sorted(item["kind"] for item in manifest["added"]) == ["light", "plane"]
    (plane,) = [item for item in manifest["added"] if item["kind"] == "plane"]
    assert plane["origin"] == pytest.approx([0, 0, -500]) and plane["normal"] == pytest.approx([0, 0, 1])
    assert manifest["timestep"] == pytest.approx(0.0005)
    assert manifest["gravity"] == pytest.approx([0, 0, -1.62])
    assert manifest["duration"] == pytest.approx(0.5)


def test_a_turned_ground_plane_says_its_normal_turned(tmp_path):
    world = tmp_path / "w.world"
    world.write_text(
        EXPORTED.replace("<pose>0 0 -0.5 0 0 0</pose>", "<pose>1 2 3 %r 0 0</pose>" % (math.pi / 2)),
        encoding="utf-8",
    )
    (plane,) = [item for item in sim.added_to_world(str(world)) if item["kind"] == "plane"]
    assert plane["origin"] == pytest.approx([1000, 2000, 3000])
    # Rolled a quarter turn about X: up becomes minus Y.
    assert plane["normal"] == pytest.approx([0, -1, 0], abs=1e-9)
    assert sim.added_to_world(str(tmp_path / "missing.world")) == []


@needs_feed
def test_the_pace_is_extended_to_the_feed_rate(gazebo, tmp_path):
    """A pose message is a frame's chance: a feed asking for more a simulated second than Gazebo publishes slows it."""
    gazebo("ok")
    asked, _ = _asked(tmp_path, rate=200.0)

    _, error, _ = run(tmp_path, **asked)

    assert error is None
    (started,) = [(gazebo.worlds / name).read_bytes() for name in os.listdir(gazebo.worlds)]
    physics = ElementTree.fromstring(started).find("world/physics")
    assert float(physics.findtext("real_time_factor")) == pytest.approx(sim.pace(100, 0.5, sim.SDF_DEFAULT_STEP))


def test_a_run_asked_for_no_feed_writes_none(gazebo, tmp_path):
    gazebo("ok")
    spool = tmp_path / "spool"
    spool.mkdir()

    result, error, _ = run(tmp_path)

    assert error is None and result["success"] and os.listdir(spool) == []


def test_a_partcad_from_before_feeds_is_answered_as_it_was(gazebo, tmp_path, monkeypatch):
    """No 'feed' module to import: no producer, whatever the request holds."""
    import builtins

    real = builtins.__import__

    def without_feed(name, *args, **kwargs):
        if name == "feed":
            raise ImportError("no feed here")
        return real(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", without_feed)
    gazebo("ok")
    asked, spool = _asked(tmp_path)
    assert sim.feed_producer(asked) is None

    result, error, _ = run(tmp_path, **asked)

    assert error is None and result["success"] and os.listdir(spool) == []


@needs_feed
def test_a_spool_that_cannot_be_written_stops_the_feed_and_not_the_run(gazebo, tmp_path):
    gazebo("ok")
    asked, spool = _asked(tmp_path)
    spool.rmdir()
    spool.write_text("not a directory", encoding="utf-8")

    result, error, _ = run(tmp_path, **asked)

    assert error is None and result["success"]
    assert any(warning.startswith("the feed could not be written") for warning in result["warnings"])


def test_the_world_exported_is_left_as_written_and_no_copy_outlives_a_run_with_no_record(gazebo, tmp_path):
    gazebo("ok")

    result, error, _ = run(tmp_path, world=EXPORTED, timestep=0.0005, gravity=[0, 0, -1.62])

    assert error is None
    assert (tmp_path / "run" / "scene.world").read_text(encoding="utf-8") == EXPORTED
    assert sorted(os.listdir(tmp_path / "run")) == ["scene.world"]
    # The server was handed the copy, not the world exported, and asked for its
    # errors alone: nothing it says is kept.
    servers = [args for args in _invocations(gazebo) if args[:1] == ["sim"]]
    assert all(args[args.index("-v") + 1] == "1" for args in servers)
    assert servers and all(args[-1] != str(tmp_path / "run" / "scene.world") for args in servers)
    assert all(os.path.basename(args[-1]).startswith("scene.run.") for args in servers)


def test_a_record_keeps_the_world_that_ran_under_a_stable_name_and_the_server_s_log(gazebo, tmp_path):
    record = pytest.importorskip("record", reason="this PartCAD has no record writer")
    gazebo("chatty")

    result, error, _ = run(
        tmp_path, world=EXPORTED, timestep=0.0005, gravity=[0, 0, -1.62], record=str(tmp_path / "run")
    )

    assert error is None
    run_dir = tmp_path / "run"
    assert (run_dir / "scene.world").read_text(encoding="utf-8") == EXPORTED
    ran = ElementTree.parse(str(run_dir / "scene.run.world")).getroot().find("world")
    assert float(ran.findtext("physics/max_step_size")) == 0.0005
    assert [float(v) for v in ran.findtext("gravity").split()] == pytest.approx([0, 0, -1.62])
    servers = [args for args in _invocations(gazebo) if args[:1] == ["sim"]]
    assert servers and all(args[-1] == str(run_dir / "scene.run.world") for args in servers)
    # Asked for its messages, not its errors alone: a log of a run that went
    # well has nothing in it otherwise.
    assert all(args[args.index("-v") + 1] == "3" for args in servers)
    # What the server said, whole, without its colours.
    log = (run_dir / "scene.server.log").read_text(encoding="utf-8")
    # Both of its streams, each line whole; which came first is the server's.
    assert sorted(log.splitlines()) == ["[Msg] Loaded level [3D]", "[Msg] Serving world [w]", "[Wrn] [Physics] a warning"]
    assert log.index("[Msg] Serving world") < log.index("[Msg] Loaded level")
    manifest = record.read(str(run_dir))
    assert manifest["kept"] == {"world": ["scene.run.world"], "log": ["scene.server.log"]}


@needs_feed
def test_a_jointed_world_runs_its_kept_copy_with_the_joint_publisher_in_it_and_frames_say_its_joints(
    gazebo, tmp_path, monkeypatch
):
    """What reads the joints is written into the copy that runs, which is what the record keeps; nothing else is left."""
    record = pytest.importorskip("record", reason="this PartCAD has no record writer")
    gazebo("deaf-joints")
    monkeypatch.setattr(sim, "RESUBSCRIBE", 0.5)
    asked, spool = _asked(tmp_path)
    run_dir = tmp_path / "run"

    result, error, _ = run(tmp_path, world=JOINTED, record=str(run_dir), **asked)

    assert error is None and "swing" in result["after"]["joints"]
    # Its first subscriber heard nothing, so the first frames had no joint to
    # give: the run's readings, which did, say nothing of the kind.
    assert not any("are not reported" in warning for warning in result["warnings"])
    assert (run_dir / "scene.world").read_text(encoding="utf-8") == JOINTED
    assert sorted(os.listdir(run_dir)) == ["record.json", "scene.run.world", "scene.server.log", "scene.world"]
    ran = ElementTree.parse(str(run_dir / "scene.run.world")).getroot()
    assert [plugin.get("name") for plugin in ran.iter("plugin")] == ["gz::sim::systems::JointStatePublisher"]
    servers = [args for args in _invocations(gazebo) if args[:1] == ["sim"]]
    assert servers and all(args[-1] == str(run_dir / "scene.run.world") for args in servers)
    assert record.read(str(run_dir))["kept"]["world"] == ["scene.run.world"]
    # The joint is in the frames whose instant its stream had reached.
    assert any("swing" in (frame.get("joints") or {}) for frame in _frames(spool))


def test_a_record_keeps_the_files_the_world_names_beside_it_and_no_link(gazebo, tmp_path):
    record = pytest.importorskip("record", reason="this PartCAD has no record writer")
    gazebo("ok")
    run_dir = tmp_path / "run"
    (run_dir / "meshes").mkdir(parents=True)
    (run_dir / "meshes" / "block.stl").write_bytes(b"solid block\nendsolid block\n")
    outside = tmp_path / "outside.stl"
    outside.write_bytes(b"solid outside\nendsolid outside\n")
    os.symlink(str(outside), str(run_dir / "meshes" / "linked.stl"))
    world = WORLD.replace(
        '<link name="body">',
        '<link name="body"><visual name="v"><geometry><mesh><uri>meshes/block.stl</uri></mesh></geometry></visual>'
        '<visual name="l"><geometry><mesh><uri>meshes/linked.stl</uri></mesh></geometry></visual>'
        '<visual name="w"><geometry><mesh><uri>model://elsewhere/m.stl</uri></mesh></geometry></visual>'
        '<visual name="u"><geometry><mesh><uri>../outside.stl</uri></mesh></geometry></visual>',
    )

    result, error, _ = run(tmp_path, world=world, record=str(run_dir))

    assert error is None
    manifest = record.read(str(run_dir))
    assert manifest["kept"]["world"] == ["scene.run.world", "meshes/block.stl"]
    assert "'meshes/linked.stl' is not kept for 'pc qual sim export': it is a link" in result["warnings"]


def test_the_image_is_pinned_by_its_digest():
    """A ':latest' is whatever was pushed last: a run of one release reproduced with another's Gazebo."""
    import yaml

    with open(os.path.join(HERE, "partcad.yaml"), encoding="utf-8") as f:
        declared = yaml.safe_load(f)
    images = []

    def walk(value):
        if isinstance(value, dict):
            for key, inner in value.items():
                if key == "dockerImage":
                    images.append(inner)
                walk(inner)
        elif isinstance(value, list):
            for inner in value:
                walk(inner)

    walk(declared)
    assert images
    for image in images:
        name, _, digest = image.partition("@sha256:")
        assert name == "ghcr.io/partcad/partcad-sim-gazebo" and len(digest) == 64, image
        int(digest, 16)


def test_the_package_says_it_feeds_poses_and_keeps_the_world_and_the_log():
    import yaml

    with open(os.path.join(HERE, "partcad.yaml"), encoding="utf-8") as f:
        declared = yaml.safe_load(f)
    found = []

    def walk(value):
        if isinstance(value, dict):
            if value.get("feed") == "poses":
                found.append(value)
            for inner in value.values():
                walk(inner)
        elif isinstance(value, list):
            for inner in value:
                walk(inner)

    walk(declared)
    assert found and all(set(entry.get("keeps") or {}) == {"world", "log"} for entry in found), json.dumps(found)


def _invocations(gazebo):
    from test_safety import _invocations as invocations

    return invocations(gazebo)


def test_partcad_floor_is_one_lower_bound_set_when_partcad_s_change_is_released():
    """The release with what this needs is the one PartCAD's change is merged as, and is set then, as the last step.

    Until then the floor is one a checkout of that change satisfies, and no
    number here pins it: a number in a test is one more place to forget.
    """
    import re

    import yaml

    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "partcad.yaml"), encoding="utf-8") as f:
        text = f.read()
    assert re.fullmatch(r">=\d+\.\d+\.\d+", yaml.safe_load(text)["partcad"])
    said = " ".join(line.lstrip("# ") for line in text[: text.index("\npartcad:")].splitlines()[-8:])
    assert "set when PartCAD's change is released" in " ".join(said.split())
