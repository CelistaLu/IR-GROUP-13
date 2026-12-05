"""Generate B's runtime robot copy; A's tracked files remain untouched."""
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml

CAMERA_XYZ = (0.064, -0.047, 0.107)
LIDAR_XYZ = (-0.064, 0.0, 0.15)

def text(parent,tag,value):
    element = parent.find(tag)
    if element is None: element = ET.SubElement(parent,tag)
    element.text = str(value)


def prepare_robot(source,destination):
    tree = ET.parse(source); model = tree.getroot().find('model')
    drive = model.find("plugin[@name='gz::sim::systems::DiffDrive']")
    if drive is None: raise ValueError('expected A DiffDrive plugin')
    # Keep wheel actuation. Its built-in odometry must never enter runtime TF/odom.
    text(drive,'odom_topic','/sim_internal/odom')
    text(drive,'tf_topic','/sim_internal/tf')
    camera = model.find("link[@name='camera_link']")
    sensor = camera.find("sensor[@type='camera']")
    if sensor is None: raise ValueError('expected A RGB camera')
    text(camera,'pose','0.064 -0.047 0.107 0 0 0')
    text(sensor,'pose','0 0 0 0 0 0')
    text(sensor,'topic','/inspection_camera/image')
    text(sensor,'gz_frame_id','inspection_camera_optical_frame')
    text(sensor.find('camera'),'camera_info_topic','/inspection_camera/camera_info')
    text(sensor.find('camera'),'optical_frame_id','inspection_camera_optical_frame')
    ET.register_namespace('xacro','http://www.ros.org/wiki/xacro')
    ET.indent(tree,space='  '); tree.write(destination,encoding='utf-8',xml_declaration=True)


def robot_description():
    # B's minimal TF description matches SDF link/sensor poses. No default TB3 RSP.
    # Joint <pose> in SDF is not a URDF child origin: use actual link + sensor poses.
    robot = ET.Element('robot',name='g13_tb3')
    for name in ('base_footprint','base_link','base_scan','inspection_camera_link',
                 'inspection_camera_optical_frame','wheel_left_link','wheel_right_link'):
        ET.SubElement(robot,'link',name=name)
    def joint(name,parent,child,xyz,rpy='0 0 0',kind='fixed'):
        j=ET.SubElement(robot,'joint',name=name,type=kind)
        ET.SubElement(j,'parent',link=parent); ET.SubElement(j,'child',link=child)
        ET.SubElement(j,'origin',xyz=xyz,rpy=rpy)
        if kind=='continuous': ET.SubElement(j,'axis',xyz='0 1 0')
    joint('base_joint','base_footprint','base_link','0 0 0')
    joint('scan_joint','base_link','base_scan','-0.064 0 0.15')
    joint('camera_mount','base_link','inspection_camera_link','0.064 -0.047 0.107')
    joint('camera_optical','inspection_camera_link','inspection_camera_optical_frame','0 0 0',
          '-1.5707963267948966 0 -1.5707963267948966')
    joint('wheel_left_joint','base_link','wheel_left_link','0 0.144 0.023',kind='continuous')
    joint('wheel_right_joint','base_link','wheel_right_link','0 -0.144 0.023',kind='continuous')
    # A simple RViz visual; physical collision model remains A's SDF.
    visual=ET.SubElement(robot.find("link[@name='base_link']"),'visual')
    ET.SubElement(visual,'origin',xyz='-0.064 0 0.048')
    ET.SubElement(ET.SubElement(visual,'geometry'),'box',size='0.265 0.265 0.089')
    return ET.tostring(robot,encoding='unicode')


def prepare_nav_params(source,destination):
    data=yaml.safe_load(Path(source).read_text())
    # Jazzy bridge consumes Twist; retain A's planners/controllers/costmaps.
    for name in ('controller_server','behavior_server','velocity_smoother','collision_monitor'):
        data.setdefault(name,{}).setdefault('ros__parameters',{})['enable_stamped_cmd_vel']=False
    Path(destination).write_text(yaml.safe_dump(data,sort_keys=False))
