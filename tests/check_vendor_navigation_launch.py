"""Check the installed HT launch file and resolved argv without starting any process.

Source ROS 2 Humble and the workspace containing the manufacturer-provided
ht_can_ros2 driver first, then run this file with Python 3.
"""
import unittest
from pathlib import Path
from unittest.mock import patch

from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.utilities import perform_substitutions


LAUNCH_FILE = Path(__file__).resolve().parents[1] / "launch" / "ht_navigation.launch.xml"


class NavigationLaunchTest(unittest.TestCase):
    def test_resolved_vendor_command(self):
        for topic in (None, "/navigation/robot/cmd_vel"):
            with self.subTest(topic=topic):
                captured = []

                def capture_command(process, context):
                    captured.append([perform_substitutions(context, token) for token in process.cmd])
                    # Skip ExecuteProcess.execute, including creation of the driver process.
                    return None

                arguments = {} if topic is None else {"cmd_vel_topic": topic}
                include = IncludeLaunchDescription(
                    AnyLaunchDescriptionSource(str(LAUNCH_FILE)),
                    launch_arguments=arguments.items(),
                )
                service = LaunchService()
                service.include_launch_description(LaunchDescription([include]))
                with patch.object(ExecuteProcess, "execute", capture_command):
                    self.assertEqual(service.run(), 0)

                self.assertEqual(len(captured), 1)
                argv = captured[0]
                self.assertEqual(Path(argv[0]).name, "ht_can_ros2_node")
                remaps = [value for flag, value in zip(argv, argv[1:]) if flag == "-r"]
                self.assertEqual(
                    [rule for rule in remaps if rule.startswith("/ht/ftfd_ctrl:=")],
                    [f"/ht/ftfd_ctrl:={topic or '/cmd_vel'}"],
                )
                self.assertIn("--params-file", argv)


if __name__ == "__main__":
    unittest.main()
