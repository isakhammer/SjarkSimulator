import os
import unittest

import launch
import launch.actions
import launch_ros.actions
import launch_testing
import launch_testing.asserts
import pytest


@pytest.mark.launch_test
def generate_test_description():
    code_export_dir = os.path.join(
        "/tmp",
        "sj_acados_smoke_node_test",
    )

    keepalive = launch.actions.ExecuteProcess(
        cmd=["/bin/bash", "-lc", "sleep 5"],
        name="acados_smoke_keepalive",
        output="screen",
    )

    acados_node = launch_ros.actions.Node(
        package="sj_controller",
        executable="acados_smoke_node",
        name="acados_smoke_node",
        output="screen",
        parameters=[
            {
                "code_export_dir": code_export_dir,
                "horizon_steps": 10,
                "tf": 1.0,
            }
        ],
    )

    return (
        launch.LaunchDescription(
            [
                acados_node,
                keepalive,
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {"acados_node": acados_node},
    )


class TestAcadosSmokeNode(unittest.TestCase):
    def test_acados_node_exits_cleanly(self, proc_info, acados_node):
        proc_info.assertWaitForShutdown(process=acados_node, timeout=60)
        launch_testing.asserts.assertExitCodes(
            proc_info, process=acados_node, allowable_exit_codes=[0]
        )
