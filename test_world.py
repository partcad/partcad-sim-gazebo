#!/usr/bin/env python3
#
# PartCAD, 2026
#
# Licensed under Apache License, Version 2.0.
#
"""Unit tests for the Gazebo world (SDFormat) reader and writer.

"SDF" is two unrelated things in PartCAD, and this is the other one: SDFormat,
what Gazebo describes a simulation world in, which PartCAD calls ``world`` after
the files it lives in. It is the format a scene has.

Everything here runs without a Gazebo. The reader and the writer are XML and
arithmetic; the only thing either needs a CAD library for is the geometry at the
ends of it -- the primitives a world names instead of a mesh, and triangulating
what the writer writes -- and both are stubbed, because what is under test is the
mapping between the two models. Running a world is `test_simulate_gazebo.py`,
which needs no Gazebo either and says why.

Run it with `pytest`. It needs `partcad` installed, which is where the sandbox
contract these scripts are written against lives: `ocp_serialize` (the shape and
assembly envelopes), `urdf_common` (poses and the packed location) and
`primitive_shapes` (a box, a cylinder or a sphere as geometry) are PartCAD's,
are on `sys.path` for anything PartCAD runs in a sandbox, and are imported here
the same way.
"""

import asyncio
import os
import shutil
import sys

import pytest
import yaml

import partcad as pc

HERE = os.path.dirname(os.path.abspath(__file__))

# This package's own scripts first, then the sandbox contract out of PartCAD.
# The order is the order a sandbox has them in, which matters for exactly one
# name: `gazebo_common` shipped inside the `partcad` wheel until 0.8.80, and a
# test run against an older PartCAD must still read this repository's copy.
sys.path.insert(0, HERE)
sys.path.append(os.path.join(os.path.dirname(pc.__file__), "wrappers"))

import gazebo_common  # noqa: E402
import import_world  # noqa: E402
import primitive_shapes  # noqa: E402
import urdf_common  # noqa: E402

DATA = os.path.join(HERE, "tests", "data")
WORLD_EXAMPLE = os.path.join(DATA, "warehouse.world")
STL_EXAMPLE = os.path.join(DATA, "cube.stl")


# Naming this package's reader by its full path -- `type: sim-gazebo:world` --
# has to resolve while the package that declares the object is still loading,
# because a package's objects are created as part of loading it. PartCAD grew
# `Context.get_project_from()` for exactly that in partcad/partcad#643; a release
# without it looks the package up from the root, which is not registered yet,
# records the object as broken on the way in, and answers None from then on.
#
# That is a fact about that PartCAD rather than about anything here, so the
# tests that build such a package say so and are skipped, while the rest -- the
# reader, the writer, and every pose and unit in between -- run against any
# release. A capability probe rather than a version comparison: what matters is
# whether this PartCAD can do it, and the check stops firing of its own accord
# the moment a release can.
RESOLVES_A_PLUGIN_TYPE = hasattr(pc.Context, "get_project_from")
NEEDS_NEWER_PARTCAD = (
    "this PartCAD (%s) cannot resolve 'sim-gazebo:world' while the package declaring it loads; "
    "it needs the 'Context.get_project_from()' fix from partcad/partcad#643" % pc.__version__
)


def dropped_labels():
    """How this package's own declaration words each counter the reader reports.

    Read out of `partcad.yaml` rather than repeated here, because that file is
    what PartCAD reads: a wording that drifts from it is a wording nobody sees.
    """
    declaration = yaml.safe_load(open(os.path.join(HERE, "partcad.yaml"), encoding="utf-8"))
    return declaration["import"]["world"].get("dropped") or {}


@pytest.fixture
def no_occt(monkeypatch, tmp_path):
    """Write a primitive as a named placeholder instead of as geometry."""
    written = []

    def write(kind, dimensions, name, context):
        path = str(tmp_path / ("%s.step" % str(name).replace("/", "_")))
        written.append((kind, tuple(round(v, 6) for v in dimensions), path))
        return path

    monkeypatch.setattr(primitive_shapes, "write_primitive_step", write)
    monkeypatch.setattr(import_world.primitive_shapes, "write_primitive_step", write)
    return written


#
# Poses
#


def test_a_pose_survives_the_round_trip():
    """SDFormat states a pose the way URDF states an origin: metres and radians."""
    import xml.etree.ElementTree as ElementTree

    for text in ("0 0 0 0 0 0", "1.5 -2 0.25 0 0 1.5707963267948966", "0 0 1 0.1 0.2 0.3"):
        pose = gazebo_common.parse_pose(ElementTree.fromstring("<pose>%s</pose>" % text), [])
        written = gazebo_common.format_pose(pose)
        again = gazebo_common.parse_pose(ElementTree.fromstring("<pose>%s</pose>" % written), [])
        # Twelve significant digits, because an angle is written in radians here
        # and six would move a right angle by a ten-thousandth of a degree.
        assert again[1] == pytest.approx(pose[1], abs=1e-6)
        assert again[0] == pytest.approx(pose[0], abs=1e-9)


def test_a_pose_is_read_in_millimetres_and_degrees():
    import xml.etree.ElementTree as ElementTree

    quaternion, translation = gazebo_common.parse_pose(ElementTree.fromstring("<pose>1 2 3 0 0 0</pose>"), [])
    assert translation == (1000.0, 2000.0, 3000.0)
    assert quaternion == pytest.approx(urdf_common.IDENTITY_Q)

    degrees = ElementTree.fromstring('<pose degrees="true">0 0 0 0 0 90</pose>')
    _, angle = urdf_common.quat_to_axis_angle(gazebo_common.parse_pose(degrees, [])[0])
    assert angle == pytest.approx(90.0)


def test_an_unreadable_pose_is_reported_and_treated_as_the_identity():
    import xml.etree.ElementTree as ElementTree

    warnings = []
    assert gazebo_common.parse_pose(ElementTree.fromstring("<pose>1 2</pose>"), warnings) == gazebo_common.IDENTITY
    assert warnings and "six numbers" in warnings[0]


#
# Reading a world
#


def test_the_example_world_becomes_a_tree_of_placed_models(no_occt):
    result = import_world.process(None, {"source_file": WORLD_EXAMPLE, "output_folder": "unused", "search_paths": []})

    assert result["world_name"] == "warehouse"
    root = result["root"]
    # The ground plane is a <plane>, which has no shape; the three models that
    # do have one are kept, in the order the file states them.
    assert [node["name"] for node in root["links"]] == ["pallet_a", "pallet_b", "drum"]

    # SDFormat's nesting is PartCAD's: a model holds its links, and nothing is
    # flattened the way the URDF reader has to flatten a joint chain.
    pallet = root["links"][0]
    assert pallet["type"] == "assembly"
    assert pallet["static"] is True
    assert pallet["location"][0] == pytest.approx([0.0, 0.0, 60.0])
    assert [link["name"] for link in pallet["links"]] == ["pallet_a/link"]

    link = pallet["links"][0]
    assert link["type"] == "part"
    assert link["part_type"] == "step"
    # The collision shape wins by default, and what the link says about itself
    # travels with the part in PartCAD's own names and units.
    assert link["physics"]["mass"] == 12.5
    assert link["physics"]["friction"] == 0.8

    # A pose in radians comes back in degrees.
    assert root["links"][1]["location"][2] == pytest.approx(90.0)


def test_the_primitives_are_written_out_at_the_right_size(no_occt):
    import_world.process(None, {"source_file": WORLD_EXAMPLE, "output_folder": "unused", "search_paths": []})

    # Metres in the file, millimetres in PartCAD. The two pallets are the same
    # box, so they share one file.
    assert ("box", (1200.0, 800.0, 120.0), no_occt[0][2]) == no_occt[0]
    assert ("cylinder", (290.0, 900.0)) == no_occt[-1][:2]


def test_what_a_scene_cannot_hold_is_counted_rather_than_dropped_in_silence(no_occt):
    result = import_world.process(None, {"source_file": WORLD_EXAMPLE, "output_folder": "unused", "search_paths": []})

    dropped = result["dropped"]
    assert dropped["light"] == 1
    # The ground plane's <plane>, which PartCAD has no shape for.
    assert dropped["geometry"] == 1
    # The visual of the link built from its collision geometry.
    assert dropped["visual"] == 1
    assert any("<plane>" in warning for warning in result["warnings"])


def test_the_geometry_not_placed_is_kept_as_parts_of_its_own(no_occt):
    result = import_world.process(None, {"source_file": WORLD_EXAMPLE, "output_folder": "unused", "search_paths": []})

    unplaced = result["root"]["parts"]
    assert [node["name"] for node in unplaced] == ["pallet_a/link/visual"]
    # Defined and exportable, but not part of this arrangement.
    assert "location" not in unplaced[0]
    assert unplaced[0]["color"] == "#B8874C"


def test_ignore_collision_builds_from_the_visual_geometry_instead(no_occt):
    result = import_world.process(
        None,
        {
            "source_file": WORLD_EXAMPLE,
            "output_folder": "unused",
            "search_paths": [],
            "ignoreCollision": True,
        },
    )

    pallet = result["root"]["links"][0]["links"][0]
    assert pallet["color"] == "#B8874C"
    assert [node["name"] for node in result["root"]["parts"]] == ["pallet_a/link/collision"]


def test_a_mesh_is_referenced_where_it_lies(tmp_path):
    world = tmp_path / "meshes.world"
    world.write_text("""<sdf version="1.9"><world name="w"><model name="m"><link name="l">
        <collision name="c"><geometry><mesh>
          <uri>%s</uri><scale>0.001 0.001 0.001</scale>
        </mesh></geometry></collision></link></model></world></sdf>""" % STL_EXAMPLE)

    result = import_world.process(None, {"source_file": str(world), "output_folder": str(tmp_path), "search_paths": []})
    node = result["root"]["links"][0]["links"][0]
    assert node["part_file"] == STL_EXAMPLE
    assert node["part_type"] == "stl"
    # Millimetre meshes, which is what PartCAD's own exporter writes.
    assert node["scale"] == pytest.approx(1.0)


def test_a_file_with_no_world_is_read_as_a_world_of_its_models(tmp_path):
    """Pointing a scene at a model file works rather than failing on a technicality."""
    model = tmp_path / "pallet.sdf"
    model.write_text("""<sdf version="1.9"><model name="pallet"><link name="l">
        <collision name="c"><geometry><mesh><uri>%s</uri></mesh></geometry></collision>
        </link></model></sdf>""" % STL_EXAMPLE)

    result = import_world.process(None, {"source_file": str(model), "output_folder": str(tmp_path), "search_paths": []})
    assert result["world_name"] == "pallet"
    assert [node["name"] for node in result["root"]["links"]] == ["pallet"]


def test_an_include_that_cannot_be_resolved_is_reported(tmp_path):
    world = tmp_path / "w.world"
    world.write_text("""<sdf version="1.9"><world name="w">
        <include><uri>model://nothing_like_this</uri></include>
        <model name="m"><link name="l">
          <collision name="c"><geometry><mesh><uri>%s</uri></mesh></geometry></collision>
        </link></model></world></sdf>""" % STL_EXAMPLE)

    result = import_world.process(None, {"source_file": str(world), "output_folder": str(tmp_path), "search_paths": []})
    assert result["dropped"]["include"] == 1
    assert any("nothing_like_this" in warning for warning in result["warnings"])
    # And the rest of the world is still read.
    assert [node["name"] for node in result["root"]["links"]] == ["m"]


def test_an_include_that_resolves_is_read(tmp_path):
    models = tmp_path / "models" / "pallet"
    models.mkdir(parents=True)
    (models / "model.sdf").write_text("""<sdf version="1.9"><model name="pallet"><link name="l">
        <collision name="c"><geometry><mesh><uri>%s</uri></mesh></geometry></collision>
        </link></model></sdf>""" % STL_EXAMPLE)
    world = tmp_path / "w.world"
    world.write_text("""<sdf version="1.9"><world name="w"><include>
        <uri>model://pallet</uri><name>left</name><pose>1 0 0 0 0 0</pose>
        </include></world></sdf>""")

    result = import_world.process(
        None,
        {
            "source_file": str(world),
            "output_folder": str(tmp_path),
            "search_paths": [str(tmp_path / "models")],
        },
    )
    node = result["root"]["links"][0]
    assert node["model"] == "left"
    assert node["location"][0] == pytest.approx([1000.0, 0.0, 0.0])


def test_an_included_file_with_more_than_one_model_says_which_one_it_placed(tmp_path):
    """An <include> places one model, so the rest of them go unplaced."""
    models = tmp_path / "models" / "pair"
    models.mkdir(parents=True)
    (models / "model.sdf").write_text("""<sdf version="1.9">
        <model name="first"><link name="l">
          <collision name="c"><geometry><mesh><uri>%s</uri></mesh></geometry></collision>
        </link></model>
        <model name="second"><link name="l">
          <collision name="c"><geometry><mesh><uri>%s</uri></mesh></geometry></collision>
        </link></model></sdf>""" % (STL_EXAMPLE, STL_EXAMPLE))
    world = tmp_path / "w.world"
    world.write_text("""<sdf version="1.9"><world name="w">
        <include><uri>model://pair</uri></include></world></sdf>""")

    result = import_world.process(
        None, {"source_file": str(world), "output_folder": str(tmp_path), "search_paths": [str(tmp_path / "models")]}
    )

    assert result["dropped"]["include"] == 1
    assert any("declares 2 models" in warning and "'first'" in warning for warning in result["warnings"])
    assert [node["model"] for node in result["root"]["links"]] == ["first"]


def test_a_model_nested_in_an_included_one_is_read_rather_than_counted_as_dropped(tmp_path):
    """The nested model is placed by the outer one, so nothing goes unplaced."""
    models = tmp_path / "models" / "stack"
    models.mkdir(parents=True)
    (models / "model.sdf").write_text("""<sdf version="1.9"><model name="outer">
        <link name="l">
          <collision name="c"><geometry><mesh><uri>%s</uri></mesh></geometry></collision>
        </link>
        <model name="inner"><link name="l">
          <collision name="c"><geometry><mesh><uri>%s</uri></mesh></geometry></collision>
        </link></model></model></sdf>""" % (STL_EXAMPLE, STL_EXAMPLE))
    world = tmp_path / "w.world"
    world.write_text("""<sdf version="1.9"><world name="w">
        <include><uri>model://stack</uri></include></world></sdf>""")

    result = import_world.process(
        None, {"source_file": str(world), "output_folder": str(tmp_path), "search_paths": [str(tmp_path / "models")]}
    )

    # 'summary()' keeps only the non-zero counters, so nothing dropped is no key.
    assert "include" not in result["dropped"]
    assert not any("declares" in warning for warning in result["warnings"])


def test_an_unreadable_mesh_scale_is_reported_and_the_mesh_read_as_millimetres():
    """As with an unreadable pose: a world that refuses to load helps nobody."""
    warnings = []

    assert gazebo_common.mesh_scale_factor("0.001 0.001 auto", warnings) == gazebo_common.MM_PER_M
    assert any("Unreadable mesh scale" in warning for warning in warnings)


def test_a_world_with_no_geometry_is_an_error(tmp_path):
    world = tmp_path / "empty.world"
    world.write_text('<sdf version="1.9"><world name="empty"/></sdf>')
    with pytest.raises(ValueError, match="No geometry"):
        import_world.process(None, {"source_file": str(world), "output_folder": str(tmp_path), "search_paths": []})


#
# The scene the reader's tree becomes
#


def scene_tree():
    """What the reader hands back for a world of one model of two shapes."""
    return {
        "world_name": "warehouse",
        "warnings": [],
        "dropped": {"light": 1},
        "root": {
            "type": "assembly",
            "name": "warehouse",
            "location": urdf_common.to_packed(gazebo_common.IDENTITY),
            "links": [
                {
                    "type": "assembly",
                    "name": "pallet",
                    "model": "pallet",
                    "location": [[0.0, 0.0, 60.0], [0.0, 0.0, 1.0], 0.0],
                    "links": [
                        {
                            "type": "part",
                            "name": "pallet/deck",
                            "model": "pallet",
                            "link": "deck",
                            "location": [[0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.0],
                            "part_file": STL_EXAMPLE,
                            "part_type": "stl",
                            "scale": 1.0,
                            "physics": {"mass": 12.5},
                        }
                    ],
                }
            ],
            "parts": [
                {
                    "type": "part",
                    "name": "pallet/deck/visual",
                    "model": "pallet",
                    "link": "deck",
                    "part_file": STL_EXAMPLE,
                    "part_type": "stl",
                    "scale": 1.0,
                    "color": "#B8874C",
                }
            ],
        },
    }


@pytest.fixture
def world_scene(tmp_path, monkeypatch):
    """This repository's test package, with the reader stubbed out.

    A copy rather than the directory itself: two of the tests below rewrite the
    package (`pc convert scene` does that by design), and a test that edits its
    own repository is a test that passes once.

    The plugin is declared there as a `local` dependency on `../..`, which is
    this checkout - true where the file sits and false once it has been copied
    somewhere else, so the copy's is rewritten to an absolute path. What a user
    writes instead is a `git` dependency on the published repository; the graph
    either produces is the same one.
    """
    if not RESOLVES_A_PLUGIN_TYPE:
        pytest.skip(NEEDS_NEWER_PARTCAD)

    root = tmp_path / "workspace"
    shutil.copytree(DATA, root)
    config = yaml.safe_load(open(root / "partcad.yaml", encoding="utf-8"))
    config["dependencies"]["sim-gazebo"]["path"] = HERE
    with open(root / "partcad.yaml", "w", encoding="utf-8") as f:
        yaml.safe_dump(config, f)

    project = pc.Context(str(root)).get_project("//")
    scene = project.get_scene("warehouse")

    async def read(_self=None):
        return scene_tree()

    monkeypatch.setattr(scene.import_factory, "_read_async", read)
    return project, scene


def test_a_world_scene_places_the_shapes_its_models_place(world_scene):
    _project, scene = world_scene
    asyncio.run(scene.do_instantiate())

    assert [child.name for child in scene.children] == ["pallet"]
    model = scene.children[0].item
    assert model.kind == "scene"
    assert model.config["child"] is True
    assert scene.children[0].location.as_packed()[0] == pytest.approx([0.0, 0.0, 60.0])
    assert [child.name for child in model.children] == ["pallet/deck"]


def test_a_world_scene_registers_every_shape_as_a_part_of_the_package(world_scene):
    project, scene = world_scene
    asyncio.run(scene.do_instantiate())

    # '<scene>/<model>/<link>', declared by the world file rather than by
    # 'partcad.yaml', and inspectable and exportable like any other part.
    assert "warehouse/pallet/deck" in project.parts
    part = project.parts["warehouse/pallet/deck"]
    assert part.config["type"] == "stl"
    assert part.config["properties"]["physics"]["mass"] == 12.5

    # Geometry the world defines but does not place is a part too.
    assert "warehouse/pallet/deck/visual" in project.parts


def test_the_scene_records_what_the_world_said_and_what_was_dropped(world_scene):
    """What 'pc info' reports about a world scene, without building its geometry."""
    DROPPED_LABELS = dropped_labels()

    _project, scene = world_scene
    factory = scene.import_factory
    factory._report(scene_tree())

    assert factory.import_info["world_name"] == "warehouse"
    assert factory.import_info["dropped"] == {"light": 1}
    assert DROPPED_LABELS["light"] == "lights"


def test_every_counter_the_reader_keeps_has_a_wording():
    """A counter with no label reads as a bare key in 'pc info'.

    The reader counts and `partcad.yaml` names, so the two are only ever right
    together: a counter added to the script and not to the declaration reports
    itself as 'joint_kinematics: 3' to a user.
    """
    assert set(import_world.DROPPABLE) == set(dropped_labels())


#
# Converting a world scene into the package's own objects
#


def test_convert_to_assy_copies_every_shape_in_and_writes_the_scene(world_scene):
    from partcad.actions.scene import convert_scene_action

    project, _scene = world_scene
    convert_scene_action(project, "warehouse", "assy")

    config = yaml.safe_load(open(os.path.join(project.config_dir, "partcad.yaml")))
    # The world file is not what the package ends up declaring - the ASSY is.
    assert config["scenes"]["warehouse"]["type"] == "assy"
    assert config["scenes"]["warehouse"]["path"] == "warehouse.assy"

    # One part per shape, the file copied in rather than re-rendered.
    entry = config["parts"]["warehouse/pallet/deck"]
    assert entry["type"] == "stl"
    assert os.path.isfile(os.path.join(project.config_dir, entry["path"]))
    assert entry["properties"]["physics"]["mass"] == 12.5
    assert config["parts"]["warehouse/pallet/deck/visual"]["properties"]["color"] == "#B8874C"

    # And the arrangement, with the world's nesting kept.
    document = yaml.safe_load(open(os.path.join(project.config_dir, "warehouse.assy")))
    assert document["links"][0]["name"] == "pallet"
    assert document["links"][0]["location"] == [[0.0, 0.0, 60.0], [0.0, 0.0, 1.0], 0.0]
    assert document["links"][0]["links"][0]["part"] == ":warehouse/pallet/deck"


def test_a_scene_does_not_convert_to_a_format_that_describes_one_product(world_scene):
    """A URDF is read as an assembly and says so, so it is not a scene format.

    Which is a claim the declaration makes and the core holds it to, rather than
    a list of formats anybody keeps: this package's own says `kinds: [scene]`
    and is accepted for the same reason.
    """
    from partcad.actions.scene import convert_scene_action

    project, _scene = world_scene
    with pytest.raises(ValueError, match="not a scene format"):
        convert_scene_action(project, "warehouse", "urdf")


def test_a_format_nothing_declares_says_to_name_the_package_that_does(world_scene):
    from partcad.actions.scene import convert_scene_action

    project, _scene = world_scene
    with pytest.raises(ValueError, match="nothing in this package graph declares"):
        convert_scene_action(project, "warehouse", "no-such-format")


def test_converting_a_scene_that_is_already_that_format_does_nothing(world_scene):
    from partcad.actions.scene import convert_scene_action

    project, _scene = world_scene
    assert convert_scene_action(project, "warehouse", "sim-gazebo:world") is None


def test_import_scene_refuses_to_overwrite_an_existing_scene(world_scene):
    from partcad.actions.scene import import_scene_action

    project, _scene = world_scene
    # Both wordings: PartCAD's own, which it has rephrased.
    with pytest.raises(ValueError, match="already (has a scene named|declares the scene) 'warehouse'"):
        import_scene_action(project, "sim-gazebo:world", os.path.join(project.config_dir, "warehouse.world"), {})


def test_only_a_format_read_as_a_scene_is_imported_as_one(world_scene):
    from partcad.actions.scene import import_scene_action

    project, _scene = world_scene
    with pytest.raises(ValueError, match="not a scene format"):
        import_scene_action(project, "urdf", os.path.join(project.config_dir, "warehouse.world"), {})


#
# Writing a world
#


@pytest.fixture
def export_world(monkeypatch):
    """The world exporter, with the two things that need OCCT stubbed out.

    Decoding an envelope and triangulating what it decodes to are OCCT's work
    and are tested where the other exporters test it; what is under test here is
    the SDFormat document the tree becomes. Nothing else needs OCCT any more:
    a link's mass is PartCAD's to work out, and adding several up is
    'mass_properties', which is arithmetic.
    """
    import export_world as module
    import ocp_serialize

    monkeypatch.setattr(ocp_serialize, "decode_shape", lambda obj: ("shape", obj.get("brep")))
    monkeypatch.setattr(module, "write_mesh", lambda shape, path, options: open(path, "wb").write(b"solid x\n"))
    return module


def exported(module, path, root, **request):
    import xml.etree.ElementTree as ElementTree

    result = module.process(str(path), dict({"wrapped": root}, **request))
    return result, ElementTree.parse(str(path)).getroot()


def envelope(name, label, brep, location=None):
    node = {"name": name, "label": label, "brep": brep}
    if location is not None:
        node["location"] = location
    return node


def test_the_tree_partcad_hands_beside_the_geometry_is_what_is_written(export_world, tmp_path, monkeypatch):
    """A PartCAD that hands 'shape_tree' is read from it, and its nodes are not decoded again.

    'wrapped' is then the geometry - here a stand-in nothing may touch - and
    every shape node of the tree carries its own geometry under 'shape'.
    """
    import xml.etree.ElementTree as ElementTree

    import ocp_serialize

    def decoded_already(obj):
        raise AssertionError("a node of 'shape_tree' carries its geometry decoded")

    monkeypatch.setattr(ocp_serialize, "decode_shape", decoded_already)
    cube = dict(envelope("//p:cube", "cube", b"CUBE"), shape=("shape", b"CUBE"))
    root = {"name": "//p:bench", "label": "bench", "kind": "scene", "assembly": [cube]}
    path = tmp_path / "bench.world"

    result = export_world.process(str(path), {"shape_tree": root, "wrapped": object()})

    assert result["success"], result
    world = ElementTree.parse(str(path)).getroot().find("world")
    assert [model.get("name") for model in world.findall("model")] == ["ground_plane", "cube"]


def test_a_scene_becomes_a_world_of_one_model_per_object(export_world, tmp_path):
    cube = envelope("//p:cube", "cube", b"CUBE")
    group = {
        "name": "//p:group",
        "label": "group",
        "location": [[100.0, 0.0, 0.0], [0.0, 0.0, 1.0], 90.0],
        "assembly": [envelope("//p:cyl", "cylinder", b"CYL", [[0.0, 0.0, 10.0], [0.0, 0.0, 1.0], 0.0])],
    }
    root = {"name": "//p:bench", "label": "bench", "kind": "scene", "assembly": [cube, group]}

    result, sdf = exported(export_world, tmp_path / "bench.world", root)

    assert result["success"]
    assert sdf.tag == "sdf"
    world = sdf.find("world")
    assert world.get("name") == "bench"

    models = [model.get("name") for model in world.findall("model")]
    assert models == ["ground_plane", "cube", "group"]

    # Every element of a scene is a body, and a body is a model: a group
    # placed in one is one body, a link holding a shape for each of its parts,
    # each where the group holds it. The link is never named like its model,
    # which Gazebo would report in the model's place.
    group_model = world.findall("model")[2]
    assert group_model.find("pose").text.split()[0] == "0.1"  # 100 mm -> 0.1 m
    assert [link.get("name") for link in group_model.findall("link")] == ["group_link"]
    assert group_model.find("link/visual/pose").text.split()[2] == "0.01"

    # Meshes in millimetres, referenced with the scale that says so.
    mesh = group_model.find("link/visual/geometry/mesh")
    assert mesh.find("uri").text == "bench_meshes/cylinder.stl"
    assert mesh.find("scale").text.split() == ["0.001"] * 3
    assert os.path.isfile(str(tmp_path / "bench_meshes" / "cylinder.stl"))


def test_a_shape_used_twice_is_written_once(export_world, tmp_path):
    cube = envelope("//p:cube", "cube", b"CUBE")
    twin = envelope("//p:cube", "cube", b"CUBE", [[10.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.0])
    root = {"name": "//p:bench", "label": "bench", "kind": "scene", "assembly": [cube, twin]}

    result, sdf = exported(export_world, tmp_path / "bench.world", root)

    assert result["meshes"] == ["bench_meshes/cube.stl"]
    uris = {mesh.find("uri").text for mesh in sdf.iter("mesh")}
    assert uris == {"bench_meshes/cube.stl"}
    # And the two models are still told apart.
    assert [model.get("name") for model in sdf.find("world").findall("model")] == [
        "ground_plane",
        "cube",
        "cube-2",
    ]


def test_everything_written_besides_the_world_is_said_so_partcad_can_cache_it(export_world, tmp_path):
    """'files' is what PartCAD caches an export with, and puts back under the name asked for next.

    Relative to the world's directory, and named after the world: the meshes
    under '<stem>_meshes/', and the sidecar of names when one is asked for.
    """
    cube = envelope("//p:cube", "cube", b"CUBE")
    root = {"name": "//p:bench", "label": "bench", "kind": "scene", "assembly": [cube]}

    result, _ = exported(export_world, tmp_path / "bench.world", root)
    assert result["files"] == ["bench_meshes/cube.stl"]

    result, _ = exported(export_world, tmp_path / "bench.world", root, names_file=True)
    assert result["files"] == ["bench_meshes/cube.stl", "bench.world.names.json"]
    for name in result["files"]:
        assert os.path.isfile(str(tmp_path / name))


# A part and an assembly may share a full name -- the assembly 'nut' that holds
# the part 'nut' -- and the core keys the assembly's entry under its kind as
# well wherever they do ('kinematics.properties_key', partcad/partcad#809).
SHARED_NAME = {
    "//p:nut": {"physics": {"friction": 0.1}},
    "assembly://p:nut": {"physics": {"friction": 0.9}},
}


def test_an_assembly_that_shares_its_full_name_with_a_part_gets_its_own_physics_and_the_part_its():
    import export_world

    state = {"properties": SHARED_NAME}
    assembly = {"name": "//p:nut", "label": "nut", "kind": "assembly", "assembly": []}
    part = {"name": "//p:nut", "label": "nut", "kind": "part", "brep": b"NUT"}

    assert export_world.physics_of(assembly, state)["friction"] == 0.9
    assert export_world.physics_of(part, state)["friction"] == 0.1
    # An index made by hand, or for a name nothing shares, has only the full name.
    assert (
        export_world.physics_of(assembly, {"properties": {"//p:nut": {"physics": {"friction": 0.3}}}})["friction"]
        == 0.3
    )


def test_a_body_rooted_at_such_an_assembly_touches_things_as_the_assembly_says(export_world, tmp_path):
    """Where its part says nothing about contact, the body's own entry does: the assembly's, not the part's."""
    root = {
        "name": "//p:bench",
        "label": "bench",
        "kind": "scene",
        "assembly": [
            {
                "name": "//p:nut",
                "label": "nut",
                "kind": "assembly",
                "assembly": [{"name": "//p:nut", "label": "nut", "kind": "part", "brep": b"NUT"}],
            }
        ],
    }
    properties = {
        "//p:nut": {"physics": {"mass": 0.1}},
        "assembly://p:nut": {"physics": {"friction": 0.9}},
    }

    _result, sdf = exported(export_world, tmp_path / "bench.world", root, properties=properties)

    friction = _shared_name_friction(sdf)
    assert friction is not None and float(friction.text) == pytest.approx(0.9)


def _shared_name_friction(sdf):
    link = sdf.find("world/model[@name='nut']/link")
    return link.find("collision/surface/friction/ode/mu")


def test_what_a_part_says_about_itself_is_written_rather_than_recomputed(export_world, tmp_path):
    root = {
        "name": "//p:bench",
        "label": "bench",
        "kind": "scene",
        "assembly": [envelope("//p:cube", "cube", b"CUBE")],
    }
    properties = {
        "//p:cube": {
            "physics": {"mass": 2.5, "friction": 0.7, "restitution": 0.2, "selfCollide": True, "torsion": 1},
            "color": "#FF8800",
        }
    }

    result, sdf = exported(export_world, tmp_path / "bench.world", root, properties=properties)

    link = sdf.find("world/model[@name='cube']/link")
    assert link.find("inertial/mass").text == "2.5"
    assert link.find("self_collide").text == "true"
    assert link.find("collision/surface/friction/ode/mu").text == "0.7"
    assert link.find("collision/surface/bounce/restitution_coefficient").text == "0.2"
    assert link.find("visual/material/diffuse").text.split()[0] == "1"

    # A property SDFormat cannot state is reported rather than dropped in silence.
    assert result["unsupported"] == ["torsion"]


# What PartCAD hands over for a 20 mm PTFE cube centred on its origin: its mass,
# centre and inertia already worked out from its solid at the material's
# 2200 kg/m^3 (see 'partcad.physics'), beside the density and the friction the
# material lent.
PTFE_CUBE = {
    "density": 2200.0,
    "friction": 0.04,
    "mass": 0.0176,
    "centerOfMass": [0.0, 0.0, 0.0],
    "inertia": {"ixx": 1.17333e-06, "ixy": 0.0, "ixz": 0.0, "iyy": 1.17333e-06, "iyz": 0.0, "izz": 1.17333e-06},
}


def test_a_link_weighs_what_partcad_says_its_part_weighs(export_world, tmp_path):
    """The resolved mass, centre and inertia go into the link, and nothing is worked out here.

    So a world Gazebo runs weighs what 'pc info' says, and what the URDF and
    MJCF exports of the same object weigh.
    """
    root = {"name": "//p:bench", "label": "bench", "kind": "scene", "assembly": [envelope("//p:ptfe", "ptfe", b"PTFE")]}
    properties = {"//p:ptfe": {"material": ":ptfe", "physics": dict(PTFE_CUBE)}}

    result, sdf = exported(export_world, tmp_path / "bench.world", root, properties=properties)

    inertial = sdf.find("world/model[@name='ptfe']/link/inertial")
    assert float(inertial.find("mass").text) == pytest.approx(0.0176)
    assert float(inertial.find("inertia/izz").text) == pytest.approx(1.17333e-06)
    assert sdf.find("world/model[@name='ptfe']/link/collision/surface/friction/ode/mu").text == "0.04"
    # 'density' has no SDFormat element here, and is not lost: it is what the
    # inertial was worked out from.
    assert result["unsupported"] == []


def test_a_link_of_several_shapes_is_added_up_by_partcad_s_helper(export_world, tmp_path):
    """Two materials in one link, each where the link holds it: 'mass_properties.of_body()'.

    The same function the URDF and MJCF exporters add a link up with, so the
    three formats agree on where it balances.
    """
    import mass_properties

    steel = {
        "mass": 0.064,
        "centerOfMass": [0.0, 0.0, 0.0],
        "inertia": {"ixx": 4.27e-06, "iyy": 4.27e-06, "izz": 4.27e-06},
    }
    foam = {
        "mass": 0.0008,
        "centerOfMass": [0.0, 0.0, 0.0],
        "inertia": {"ixx": 5.3e-08, "iyy": 5.3e-08, "izz": 5.3e-08},
    }
    apart = [[100.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.0]
    wrist = {
        "name": "//p:wrist",
        "label": "wrist",
        "assembly": [envelope("//p:steel", "wrist/1", b"STEEL"), envelope("//p:foam", "wrist/2", b"FOAM", apart)],
    }
    root = {"name": "//p:arm", "label": "arm", "kind": "scene", "assembly": [wrist]}
    properties = {"//p:steel": {"physics": steel}, "//p:foam": {"physics": foam}}

    _result, sdf = exported(export_world, tmp_path / "arm.world", root, properties=properties)

    expected = mass_properties.of_body([(steel, None), (foam, apart)])
    inertial = sdf.find("world/model[@name='wrist']/link/inertial")
    assert float(inertial.find("mass").text) == pytest.approx(0.0648)
    # SDFormat states the centre in metres, in the pose's first three numbers.
    assert float(inertial.find("pose").text.split()[0]) == pytest.approx(expected["centerOfMass"][0] / 1000.0)
    assert float(inertial.find("inertia/iyy").text) == pytest.approx(expected["inertia"]["iyy"])


def test_a_link_that_states_its_own_mass_beats_the_sum_of_its_shapes(export_world, tmp_path):
    wrist = {
        "name": "//p:wrist",
        "label": "wrist",
        "assembly": [
            envelope("//p:a", "wrist/1", b"A"),
            envelope("//p:b", "wrist/2", b"B", [[50.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.0]),
        ],
    }
    root = {"name": "//p:arm", "label": "arm", "kind": "scene", "assembly": [wrist]}
    properties = {
        "//p:wrist": {"physics": {"mass": 3.0}},
        "//p:a": {"physics": dict(PTFE_CUBE)},
        "//p:b": {"physics": dict(PTFE_CUBE)},
    }

    _result, sdf = exported(export_world, tmp_path / "arm.world", root, properties=properties)

    assert sdf.find("world/model[@name='wrist']/link/inertial/mass").text == "3.0"


def test_a_link_with_no_mass_is_written_without_an_inertial_and_says_so(export_world, tmp_path):
    """A mesh with no solid in it, which nobody weighed: no invented inertia."""
    root = {"name": "//p:bench", "label": "bench", "kind": "scene", "assembly": [envelope("//p:scan", "scan", b"SCAN")]}

    result, sdf = exported(export_world, tmp_path / "bench.world", root)

    assert sdf.find("world/model[@name='scan']/link/inertial") is None
    assert any("'scan_link' has no mass" in warning for warning in result["warnings"])


def test_a_scene_is_written_static_with_a_light_and_a_ground_unless_told_otherwise(export_world, tmp_path):
    root = {"name": "//p:bench", "label": "bench", "kind": "scene", "assembly": [envelope("//p:cube", "cube", b"CUBE")]}

    _result, sdf = exported(export_world, tmp_path / "a.world", root)
    assert sdf.find("world/light") is not None
    assert sdf.find("world/model[@name='ground_plane']") is not None
    assert sdf.find("world/model[@name='cube']/static").text == "true"

    _result, sdf = exported(
        export_world,
        tmp_path / "b.world",
        root,
        sun=False,
        ground_plane=False,
        static=False,
    )
    assert sdf.find("world/light") is None
    assert sdf.find("world/model[@name='ground_plane']") is None
    assert sdf.find("world/model[@name='cube']/static") is None


def test_the_parts_of_a_model_collide_only_when_asked_to(export_world, tmp_path):
    """SDFormat's links of one model pass through each other unless it says so.

    Which for a stack of blocks exported as one model is the top block falling
    straight through the bottom one: what a simulation asks for is the opposite.
    """
    root = {"name": "//p:bench", "label": "bench", "kind": "scene", "assembly": [envelope("//p:cube", "cube", b"CUBE")]}

    _result, sdf = exported(export_world, tmp_path / "a.world", root)
    assert sdf.find("world/model[@name='cube']/self_collide") is None

    _result, sdf = exported(export_world, tmp_path / "b.world", root, static=False, self_collide=True)
    assert sdf.find("world/model[@name='cube']/self_collide").text == "true"


def test_a_single_shape_is_a_world_of_one_model(export_world, tmp_path):
    root = envelope("//p:cube", "cube", b"CUBE", [[0.0, 0.0, 5.0], [0.0, 0.0, 1.0], 0.0])

    _result, sdf = exported(export_world, tmp_path / "cube.world", root)

    model = sdf.find("world/model[@name='cube']")
    assert model.find("pose").text.split()[2] == "0.005"
    assert model.find("link/visual") is not None


#
# The scene's world: its gravity and the fluid it is filled with
#


def one_cube():
    return {"name": "//p:tank", "label": "tank", "kind": "scene", "assembly": [envelope("//p:cube", "cube", b"CUBE")]}


def test_a_scene_that_states_no_gravity_leaves_gazebo_its_own(export_world, tmp_path):
    """No '<gravity>' at all, so the file is the one it always was and SDFormat's 9.8 applies."""
    _result, sdf = exported(export_world, tmp_path / "a.world", one_cube())

    assert sdf.find("world/gravity") is None


def test_the_scenes_gravity_is_the_worlds(export_world, tmp_path):
    _result, sdf = exported(export_world, tmp_path / "a.world", one_cube(), world={"gravity": [0.0, 0.0, -1.62]})

    assert [float(v) for v in sdf.find("world/gravity").text.split()] == [0.0, 0.0, -1.62]


def test_a_gravity_given_to_the_export_itself_beats_the_scenes(export_world, tmp_path):
    _result, sdf = exported(
        export_world, tmp_path / "a.world", one_cube(), gravity=[0.0, 0.0, -3.72], world={"gravity": [0.0, 0.0, -1.62]}
    )

    assert [float(v) for v in sdf.find("world/gravity").text.split()] == [0.0, 0.0, -3.72]


@pytest.mark.parametrize("gravity", [[0.0, -9.81], 9.81, [0.0, 0.0, "x"], [True, 0.0, -9.8]])
def test_a_gravity_that_is_not_three_numbers_is_refused_and_says_whose(export_world, gravity):
    with pytest.raises(ValueError, match="the scene's 'gravity'"):
        export_world.gravity_of({}, {"gravity": gravity})
    with pytest.raises(ValueError, match="the export's 'gravity'"):
        export_world.gravity_of({"gravity": gravity}, {})


def test_this_package_states_no_gravity_of_its_own_to_beat_the_scenes_with():
    """A default in the declaration would be an explicit option in every request."""
    with open(os.path.join(HERE, "partcad.yaml"), encoding="utf-8") as f:
        declared = yaml.safe_load(f)

    assert "gravity" not in declared["export"]["world"]
    assert "gravity" not in declared["simulation"]["gazebo"]


def test_a_fluid_is_not_modelled_and_the_export_says_so(export_world, tmp_path):
    """Gazebo's buoyancy system cannot be written for millimetre meshes; see MEDIUM_NOT_WRITTEN."""
    medium = {"material": "//pub/std/manufacturing/material/fluid:water", "density": 0.0009991}

    result, sdf = exported(export_world, tmp_path / "a.world", one_cube(), world={"medium": medium})

    assert sdf.find("world/plugin") is None
    assert any("fluid:water" in warning and "vacuum" in warning for warning in result["warnings"])


def test_where_partcad_measured_a_solid_is_not_reported_as_a_property_sdformat_cannot_state(export_world, tmp_path):
    """It is handed over beside every shape's mass, for the exporter that buoys a body."""
    properties = {
        "//p:cube": {
            "physics": {"mass": 0.0216, "density": 2700.0, "volume": 8000.0, "centerOfVolume": [0.0, 0.0, 0.0]}
        }
    }

    result, _sdf = exported(export_world, tmp_path / "a.world", one_cube(), properties=properties)

    assert result["unsupported"] == []


def test_the_exporter_needs_a_shape_or_a_scene(export_world, tmp_path):
    with pytest.raises(ValueError, match="needs a shape or a scene"):
        export_world.process(str(tmp_path / "x.world"), {"wrapped": None})


def test_a_name_that_is_not_an_sdf_name_is_made_into_one(export_world, tmp_path):
    """PartCAD names carry package paths; '::' is SDFormat's scope separator."""
    root = envelope("//pub/examples:logo", "//pub/examples:logo", b"CUBE")

    _result, sdf = exported(export_world, tmp_path / "logo.world", root)

    assert sdf.find("world").findall("model")[1].get("name") == "pub_examples_logo"


def test_a_world_written_here_reads_back_as_the_same_arrangement(export_world, tmp_path, no_occt):
    """The two halves are each other's inverse, which is what makes the pair useful.

    Written as models placed by their poses, read back as models placed by their
    poses -- names, nesting and placements all survive, and so do the properties
    a part states about itself.
    """
    root = {
        "name": "//p:bench",
        "label": "bench",
        "kind": "scene",
        "assembly": [
            envelope("//p:cube", "cube", b"CUBE"),
            {
                "name": "//p:group",
                "label": "group",
                "location": [[100.0, 0.0, 0.0], [0.0, 0.0, 1.0], 90.0],
                "assembly": [envelope("//p:cyl", "cylinder", b"CYL", [[0.0, 0.0, 10.0], [0.0, 0.0, 1.0], 0.0])],
            },
        ],
    }
    properties = {"//p:cube": {"physics": {"mass": 2.5, "friction": 0.7}}}

    path = tmp_path / "bench.world"
    export_world.process(str(path), {"wrapped": root, "properties": properties})

    result = import_world.process(
        None, {"source_file": str(path), "output_folder": str(tmp_path / "gen"), "search_paths": []}
    )

    models = result["root"]["links"]
    assert [node["name"] for node in models] == ["cube", "group"]
    # A right angle comes back a right angle: the pose is written with enough
    # digits for the radians to survive.
    assert models[1]["location"][0] == pytest.approx([100.0, 0.0, 0.0])
    assert models[1]["location"][2] == pytest.approx(90.0)

    cube = models[0]["links"][0]
    assert cube["physics"] == {"mass": 2.5, "friction": 0.7}
    assert os.path.basename(cube["part_file"]) == "cube.stl"

    cylinder = models[1]["links"][0]
    assert cylinder["location"][0] == pytest.approx([0.0, 0.0, 10.0])


#
# A friction per face
#


def _box():
    """A 10 x 20 x 30 mm box as a live shape: six faces, in 'TopExp::MapShapes' order -X, +X, -Y, +Y, -Z, +Z."""
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox

    return BRepPrimAPI_MakeBox(10.0, 20.0, 30.0).Shape()


def _faces(shape):
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopTools import TopTools_IndexedMapOfShape
    from OCP.TopExp import TopExp

    found = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, TopAbs_FACE, found)
    return found.Extent()


def test_the_faces_of_a_part_are_grouped_by_the_friction_partcad_hands_each():
    import export_world

    groups = export_world.collision_groups(_box(), [0.23, 0.23, 0.17, 0.17, 0.17, 0.17])

    # A bare number, as the first PartCAD to hand a friction per face wrote one,
    # is that figure every way.
    assert [surface for surface, _faces_of, _indices in groups] == [(0.23, 0.23, None), (0.17, 0.17, None)]
    assert [_faces(faces) for _surface, faces, _indices in groups] == [2, 4]
    # Which faces each surface is, by their place in 'TopExp::MapShapes' order.
    assert [indices for _surface, _faces_of, indices in groups] == [(1, 2), (3, 4, 5, 6)]


@pytest.mark.parametrize(
    "frictions",
    [
        None,
        [],
        [0.17] * 6,  # every face grips alike: the part, whole
        [[0.17, 0.17, None]] * 6,
        [0.17, 0.23],  # not the shape PartCAD counted
    ],
)
def test_a_part_with_nothing_to_split_is_collided_whole(frictions):
    import export_world

    assert export_world.collision_groups(_box(), frictions) is None


def test_a_part_finished_face_by_face_is_a_collision_per_friction_and_one_visual(tmp_path):
    """What Gazebo's DART applies friction to is a '<collision>', so one per friction, each its own mesh."""
    import xml.etree.ElementTree as ElementTree

    import export_world

    board = {"name": "//p:board", "label": "board", "kind": "part", "brep": b"BOARD", "shape": _box()}
    root = {"name": "//p:bench", "label": "bench", "kind": "scene", "assembly": [board]}
    properties = {
        "//p:board": {
            "physics": {
                "mass": 1.0,
                "friction": 0.3,
                "contactStiffness": 1e6,
                export_world.FACE_FRICTION: [0.23, 0.23, 0.17, 0.17, 0.17, 0.17],
            }
        }
    }
    path = tmp_path / "bench.world"

    result = export_world.process(
        str(path), {"shape_tree": root, "wrapped": object(), "properties": properties, "static": False}
    )

    assert result["success"], result
    link = ElementTree.parse(str(path)).getroot().find("world/model[@name='board']/link")
    (visual,) = link.findall("visual")
    collisions = link.findall("collision")
    assert [c.find("surface/friction/ode/mu").text for c in collisions] == ["0.23", "0.17"]
    # Everything else the part says about touching things is on every one.
    assert {c.find("surface/contact/ode/kp").text for c in collisions} == {"1000000.0"}
    assert len({c.get("name") for c in collisions}) == 2
    uris = [c.find("geometry/mesh/uri").text for c in collisions]
    assert len(set(uris + [visual.find("geometry/mesh/uri").text])) == 3
    for uri in uris:
        assert os.path.getsize(str(tmp_path / uri)) > 0
    assert sorted(result["meshes"]) == sorted(set(uris + [visual.find("geometry/mesh/uri").text]))
    # Written, so not reported as something SDFormat cannot say.
    assert export_world.FACE_FRICTION not in result["unsupported"]


def test_a_part_handed_one_friction_is_one_collision_as_it_always_was(tmp_path):
    import xml.etree.ElementTree as ElementTree

    import export_world

    board = {"name": "//p:board", "label": "board", "kind": "part", "brep": b"BOARD", "shape": _box()}
    root = {"name": "//p:bench", "label": "bench", "kind": "scene", "assembly": [board]}
    properties = {"//p:board": {"physics": {"mass": 1.0, "friction": 0.3}}}
    path = tmp_path / "bench.world"

    export_world.process(str(path), {"shape_tree": root, "wrapped": object(), "properties": properties})

    link = ElementTree.parse(str(path)).getroot().find("world/model[@name='board']/link")
    (collision,) = link.findall("collision")
    assert collision.get("name") == "board_link_collision_0"
    assert collision.find("surface/friction/ode/mu").text == "0.3"


def test_a_part_whose_faces_all_grip_alike_along_one_lay_is_one_collision_with_both_figures(tmp_path, monkeypatch):
    """The part's one friction is the lower figure; only its surface says the other and the way the lay runs."""
    import xml.etree.ElementTree as ElementTree

    import export_world

    # Every face's lay placed along +Y, as a grained plate's would be on its faces.
    monkeypatch.setattr(export_world, "_lay_vector", lambda face, angle: (0.0, 1.0, 0.0))
    grained = [[0.17, 0.2, 90.0]] * 6

    groups = export_world.collision_groups(_box(), grained)

    assert [(surface, indices) for surface, _faces_of, indices in groups] == [
        ((0.17, 0.2, (0.0, 1.0, 0.0)), (1, 2, 3, 4, 5, 6))
    ]

    board = {"name": "//p:board", "label": "board", "kind": "part", "brep": b"BOARD", "shape": _box()}
    root = {"name": "//p:bench", "label": "bench", "kind": "scene", "assembly": [board]}
    properties = {"//p:board": {"physics": {"mass": 1.0, "friction": 0.17, export_world.FACE_FRICTION: grained}}}
    path = tmp_path / "bench.world"

    result = export_world.process(str(path), {"shape_tree": root, "wrapped": object(), "properties": properties})

    assert result["success"], result
    link = ElementTree.parse(str(path)).getroot().find("world/model[@name='board']/link")
    (visual,) = link.findall("visual")
    (collision,) = link.findall("collision")
    assert collision.find("surface/friction/ode/mu").text == "0.17"
    assert collision.find("surface/friction/ode/mu2").text == "0.2"
    assert collision.find("surface/friction/ode/fdir1").text == "0.0 1.0 0.0"
    # Every face is the part: its own mesh, the visual's, rather than a copy of it.
    assert collision.find("geometry/mesh/uri").text == visual.find("geometry/mesh/uri").text
    assert len(result["meshes"]) == 1


def test_parts_of_one_shape_share_a_collision_mesh_only_where_their_faces_are_grouped_alike(tmp_path):
    """Two parts of one BREP finished differently are different meshes of the same figures, not one."""
    import xml.etree.ElementTree as ElementTree

    import export_world

    one_way = [0.2, 0.2, 0.3, 0.3, 0.3, 0.3]  # its 0.2 surface is faces 1 and 2
    another = [0.2, 0.4, 0.2, 0.4, 0.4, 0.4]  # its 0.2 surface is faces 1 and 3
    parts = [
        {"name": "//p:%s" % label, "label": label, "kind": "part", "brep": b"BOARD", "shape": _box()}
        for label in ("first", "second", "third")
    ]
    root = {"name": "//p:bench", "label": "bench", "kind": "scene", "assembly": parts}
    properties = {
        "//p:first": {"physics": {"mass": 1.0, "friction": 0.3, export_world.FACE_FRICTION: one_way}},
        "//p:second": {"physics": {"mass": 1.0, "friction": 0.4, export_world.FACE_FRICTION: another}},
        "//p:third": {"physics": {"mass": 1.0, "friction": 0.3, export_world.FACE_FRICTION: one_way}},
    }
    path = tmp_path / "bench.world"

    result = export_world.process(str(path), {"shape_tree": root, "wrapped": object(), "properties": properties})

    assert result["success"], result
    world = ElementTree.parse(str(path)).getroot().find("world")

    def collisions(label):
        link = world.find("model[@name='%s']/link" % label)
        return [
            (c.find("surface/friction/ode/mu").text, c.find("geometry/mesh/uri").text)
            for c in link.findall("collision")
        ]

    first, second, third = collisions("first"), collisions("second"), collisions("third")
    assert [mu for mu, _uri in first] == ["0.2", "0.3"]
    assert [mu for mu, _uri in second] == ["0.2", "0.4"]
    # The same figure on other faces is another mesh...
    assert second[0][1] != first[0][1]
    # ...and the same faces are the same mesh, written once.
    assert third == first
    assert len(set(uri for _mu, uri in first + second + third)) == 4


# A board along +Y, as PartCAD hands it: its four faces along the board planed,
# the grain at 90 on each by PartCAD's convention, and its two ends crosscut,
# which grip alike every way. The box's faces are -X, +X, -Y, +Y, -Z, +Z.
BOARD = [[0.17, 0.2, 90.0], [0.17, 0.2, 90.0], [0.3, 0.3, None], [0.3, 0.3, None], [0.17, 0.2, 90.0], [0.17, 0.2, 90.0]]


def _needs_lay():
    """The convention a lay's angle is read by ships with the PartCAD that hands one ('lay.py')."""
    pytest.importorskip("lay", reason="this PartCAD hands no lay, and has no 'lay' to read one with")


def test_faces_that_grip_differently_along_their_lay_are_one_surface_along_the_way_it_runs():
    import export_world

    _needs_lay()

    groups = export_world.collision_groups(_box(), BOARD)

    assert [surface for surface, _faces_of, _indices in groups] == [(0.17, 0.2, (0.0, 1.0, 0.0)), (0.3, 0.3, None)]
    assert [_faces(faces) for _surface, faces, _indices in groups] == [4, 2]


def test_lays_that_run_different_ways_are_different_surfaces():
    import export_world

    _needs_lay()

    # At 0 on the sides, the lay runs up them, +Z; at 90 on the top and bottom, along +Y.
    turned = [[0.17, 0.2, 0.0]] * 2 + [[0.3, 0.3, None]] * 2 + [[0.17, 0.2, 90.0]] * 2

    groups = export_world.collision_groups(_box(), turned)

    assert [surface for surface, _faces_of, _indices in groups] == [
        (0.17, 0.2, (0.0, 0.0, 1.0)),
        (0.3, 0.3, None),
        (0.17, 0.2, (0.0, 1.0, 0.0)),
    ]


def test_a_lay_that_cannot_be_placed_grips_with_its_lower_figure_every_way(monkeypatch):
    import export_world

    monkeypatch.setattr(export_world, "_lay_vector", lambda face, angle: None)

    groups = export_world.collision_groups(_box(), BOARD)

    assert [surface for surface, _faces_of, _indices in groups] == [(0.17, 0.17, None), (0.3, 0.3, None)]


def test_a_surface_with_a_lay_is_written_with_both_figures_and_the_way_it_runs(tmp_path):
    import xml.etree.ElementTree as ElementTree

    import export_world

    _needs_lay()

    board = {"name": "//p:board", "label": "board", "kind": "part", "brep": b"BOARD", "shape": _box()}
    root = {"name": "//p:bench", "label": "bench", "kind": "scene", "assembly": [board]}
    properties = {"//p:board": {"physics": {"mass": 1.0, "friction": 0.3, export_world.FACE_FRICTION: BOARD}}}
    path = tmp_path / "bench.world"

    result = export_world.process(str(path), {"shape_tree": root, "wrapped": object(), "properties": properties})

    assert result["success"], result
    planed, ends = ElementTree.parse(str(path)).getroot().find("world/model[@name='board']/link").findall("collision")
    assert planed.find("surface/friction/ode/mu").text == "0.17"
    assert planed.find("surface/friction/ode/mu2").text == "0.2"
    assert planed.find("surface/friction/ode/fdir1").text == "0.0 1.0 0.0"
    # The ends grip alike every way: one coefficient, and no direction to apply it along.
    assert ends.find("surface/friction/ode/mu").text == "0.3"
    assert ends.find("surface/friction/ode/mu2") is None
    assert ends.find("surface/friction/ode/fdir1") is None
