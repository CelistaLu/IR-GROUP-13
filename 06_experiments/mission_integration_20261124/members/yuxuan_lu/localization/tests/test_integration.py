from pathlib import Path
import ast, tempfile, unittest, xml.etree.ElementTree as ET
import yaml
from g13_localization.integration import prepare_robot,prepare_nav_params,robot_description
ROOT=Path(__file__).resolve().parents[1]
A=ROOT.parents[1]/'sheng_lin/simulation'

class IntegrationTests(unittest.TestCase):
    def test_generated_robot_isolated_odom_and_camera(self):
        source=A/'config/tb3_rgb.sdf.xacro';before=source.read_bytes()
        with tempfile.TemporaryDirectory() as d:
            out=Path(d)/'robot.xacro';prepare_robot(source,out);m=ET.parse(out).getroot().find('model')
            drive=m.find("plugin[@name='gz::sim::systems::DiffDrive']")
            self.assertEqual(drive.findtext('odom_topic'),'/sim_internal/odom')
            self.assertEqual(drive.findtext('tf_topic'),'/sim_internal/tf')
            camera=m.find("link[@name='camera_link']")
            self.assertEqual(camera.findtext('pose'),'0.064 -0.047 0.107 0 0 0')
            self.assertEqual(camera.findtext('sensor/pose'),'0 0 0 0 0 0')
            self.assertEqual(camera.findtext('sensor/gz_frame_id'),'inspection_camera_optical_frame')
            self.assertEqual(camera.findtext('sensor/camera/optical_frame_id'),'inspection_camera_optical_frame')
        self.assertEqual(source.read_bytes(),before)
    def test_no_truth_or_gazebo_odom_bridge(self):
        rows=yaml.safe_load((ROOT/'src/g13_localization/config/bridge.yaml').read_text())
        topics={r['ros_topic_name'] for r in rows}
        self.assertNotIn('/odom',topics);self.assertNotIn('/tf',topics)
        self.assertTrue({'/clock','/joint_states','/scan','/inspection_camera/image','/inspection_camera/camera_info'} <= topics)
        self.assertEqual(sum(r['direction']=='ROS_TO_GZ' for r in rows),1)
    def test_tf_tree_has_unique_parents(self):
        r=ET.fromstring(robot_description());children=[j.find('child').attrib['link'] for j in r.findall('joint')]
        self.assertEqual(len(children),len(set(children)))
        self.assertNotIn('odom',children);self.assertNotIn('map',children)
        self.assertIn('inspection_camera_optical_frame',children)
    def test_nav_copy_keeps_planner(self):
        with tempfile.TemporaryDirectory() as d:
            out=Path(d)/'nav.yaml';prepare_nav_params(A/'config/tb3_demo.yaml',out)
            original=yaml.safe_load((A/'config/tb3_demo.yaml').read_text());modified=yaml.safe_load(out.read_text())
            self.assertEqual(original['planner_server'],modified['planner_server'])
            self.assertFalse(modified['controller_server']['ros__parameters']['enable_stamped_cmd_vel'])
    def test_all_python_syntax(self):
        for p in ROOT.rglob('*.py'):
            if not any(x in p.parts for x in ('build','install')):
                with self.subTest(path=str(p)):ast.parse(p.read_text())
    def test_all_xml_and_yaml_syntax(self):
        for p in ROOT.rglob('package.xml'):ET.parse(p)
        for p in (ROOT/'src/g13_localization/config').glob('*.yaml'):yaml.safe_load(p.read_text())
    def test_original_sdf_geometry_matches_odom_parameters(self):
        r=ET.parse(A/'config/tb3_rgb.sdf.xacro')
        drive=r.find(".//plugin[@name='gz::sim::systems::DiffDrive']")
        c=yaml.safe_load((ROOT/'src/g13_localization/config/localization.yaml').read_text())['wheel_odometry']['ros__parameters']
        self.assertEqual(float(drive.findtext('wheel_radius')),c['wheel_radius'])
        self.assertEqual(float(drive.findtext('wheel_separation')),c['wheel_separation'])

if __name__=='__main__':unittest.main()
