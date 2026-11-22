"""Process selection must include project descendants and exclude other apps."""

import unittest
from stop_project import Process, ROOT, select_processes


def proc(pid, parent, args, comm="python3", **kw):
    return Process(pid, parent, "123", args, comm, **kw)


class StopSelectionTest(unittest.TestCase):
    def test_launch_children_and_gazebo_shell_descendants(self):
        items = [
            proc(10, 1, ["python3", "ros2", "launch", ROOT + "/robots/src/mini_car/launch/mini_car.launch.py"]),
            proc(11, 10, ["/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher"]),
            proc(12, 10, ["/bin/sh", "-c", "gz sim"], comm="sh"),
            proc(13, 12, ["gz sim server"], comm="gz sim"),
        ]
        self.assertEqual(set(select_processes({p.pid: p for p in items}, set())), {10, 11, 13})

    def test_unrelated_ros_editor_shell_and_daemon_survive(self):
        items = [
            proc(10, 1, ["python3", "/other/controller.py"]),
            proc(11, 1, ["code", ROOT + "/README.md"], comm="code"),
            proc(12, 1, ["bash", "-c", "echo " + ROOT + "/x"], comm="bash"),
            proc(13, 1, ["python3", "-c", "ros2cli.daemon"], tagged=True),
        ]
        self.assertEqual(select_processes({p.pid: p for p in items}, set()), {})

    def test_orphan_tagged_ros_and_project_parameters(self):
        items = [
            proc(10, 1, ["gz sim server"], comm="gz sim", tagged=True),
            proc(
                11,
                1,
                ["/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher"],
                comm="robot_state_pub",
                params='robot_description: <robot name="mini_car">',
            ),
        ]
        self.assertEqual(set(select_processes({p.pid: p for p in items}, set())), {10, 11})

    def test_self_and_calling_process_are_protected(self):
        p = proc(10, 1, ["python3", ROOT + "/tools/stop_project.py"])
        self.assertEqual(select_processes({10: p}, {10}), {})

    def test_similarly_named_other_checkout_does_not_match(self):
        p = proc(10, 1, ["python3", ROOT + "_other/tools/run.py"])
        self.assertEqual(select_processes({10: p}, set()), {})


if __name__ == "__main__":
    unittest.main()
