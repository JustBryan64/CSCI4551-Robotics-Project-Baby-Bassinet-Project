"""Prepare temporary ROS package data for the lighter Gazebo profile."""

from pathlib import Path
import sys
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory


def package_overlay(profile, package, replacements):
    """Link unchanged package data and return the share folder to customize."""
    source = Path(get_package_share_directory(package))
    target = profile / "share" / package
    target.mkdir(parents=True)
    for entry in source.iterdir():
        if entry.name not in replacements:
            (target / entry.name).symlink_to(entry, target_is_directory=entry.is_dir())
    index = profile / "share" / "ament_index" / "resource_index" / "packages"
    index.mkdir(parents=True, exist_ok=True)
    (index / package).touch()
    return source, target


def prepare_nursery(profile):
    source, target = package_overlay(profile, "baby_bassinet_sim", {"worlds", "launch"})
    launch = target / "launch"
    launch.mkdir()
    for launch_file in (source / "launch").glob("*.launch.py"):
        (launch / launch_file.name).symlink_to(launch_file)

    worlds = target / "worlds"
    worlds.mkdir()
    for world in (source / "worlds").glob("*.sdf"):
        tree = ET.parse(world)
        for shadow in tree.findall(".//light/cast_shadows"):
            shadow.text = "false"
        tree.write(worlds / world.name, encoding="utf-8", xml_declaration=True)


def prepare_robot(profile):
    source, target = package_overlay(profile, "turtlebot3_gazebo", {"models"})
    models = target / "models"
    models.mkdir()
    for entry in (source / "models").iterdir():
        if entry.name != "turtlebot3_waffle":
            (models / entry.name).symlink_to(entry, target_is_directory=entry.is_dir())
    waffle = models / "turtlebot3_waffle"
    waffle.mkdir()
    for entry in (source / "models" / waffle.name).iterdir():
        if entry.name != "model.sdf":
            (waffle / entry.name).symlink_to(entry, target_is_directory=entry.is_dir())

    tree = ET.parse(source / "models" / waffle.name / "model.sdf")
    camera = tree.find(".//sensor[@name='camera'][@type='camera']")
    if camera is None:
        raise ValueError("The installed TurtleBot3 Waffle model has no RGB camera")
    camera.find("update_rate").text = "10"
    camera.find("camera/image/width").text = "640"
    camera.find("camera/image/height").text = "360"
    tree.write(waffle / "model.sdf", encoding="utf-8", xml_declaration=True)


def prepare_gui(profile):
    vendor = Path(get_package_prefix("gz_sim_vendor"))
    stock = vendor / "opt/gz_sim_vendor/share/gz/gz-sim8/gui/gui.config"
    # Gazebo's GUI config has sibling top-level elements.
    xml = stock.read_text().split("?>", 1)[-1]
    config = ET.fromstring("<config>" + xml + "</config>")
    window = config.find("window")
    window.find("width").text = "800"
    window.find("height").text = "650"
    scene = config.find("plugin[@filename='MinimalScene']")
    anti_aliasing = scene.find("anti_aliasing")
    if anti_aliasing is None:
        anti_aliasing = ET.SubElement(scene, "anti_aliasing")
    anti_aliasing.text = "0"
    scene.find("camera_pose").text = "-1.6 -6 4.6 0 0.57 1.17"
    (profile / "gui.config").write_text(
        '<?xml version="1.0"?>\n' + "\n".join(ET.tostring(node, encoding="unicode") for node in config)
    )


if __name__ == "__main__":
    overlay = Path(sys.argv[1])
    prepare_nursery(overlay)
    prepare_robot(overlay)
    prepare_gui(overlay)
