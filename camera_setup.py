"""Configure the competition camera in the disposable VRX image before spawning."""
from pathlib import Path
from xml.etree import ElementTree as ET

XACRO = "http://ros.org/wiki/xacro"


def configure(root):
    ET.register_namespace("xacro", XACRO)
    robot = root / "wamv_gazebo.urdf.xacro"
    tree = ET.parse(robot)
    standard = next(n for n in tree.iter(f"{{{XACRO}}}if") if n.get("value") == "$(arg vrx_sensors_enabled)")
    for sensor in list(standard):
        kind = sensor.tag.rsplit("}", 1)[-1]
        if kind == "wamv_camera" and sensor.get("name") != "front_left_camera":
            standard.remove(sensor)
    tree.write(robot, encoding="utf-8", xml_declaration=True)
    camera = root / "components/wamv_camera.xacro"
    tree = ET.parse(camera)
    sensor = tree.find(".//sensor[@type='camera']")
    sensor.find("update_rate").text = "6"
    sensor.find("camera/image/width").text = "192"
    sensor.find("camera/image/height").text = "108"
    tree.write(camera, encoding="utf-8", xml_declaration=True)
    lidar = root / "components/wamv_3d_lidar.xacro"
    tree = ET.parse(lidar)
    sensor = tree.find(".//sensor[@type='gpu_ray']")
    sensor.find("update_rate").text = "4"
    sensor.find(".//horizontal/samples").text = "120"
    sensor.find(".//vertical/samples").text = "8"
    tree.write(lidar, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    configure(Path("/ws/install/share/wamv_gazebo/urdf"))
