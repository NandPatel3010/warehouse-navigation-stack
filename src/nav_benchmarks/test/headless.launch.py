"""launch_testing entry point. C++ probes perform the behavioral assertions."""

import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import unittest
from uuid import uuid4

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import AnyLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import launch_testing.asserts


def generate_test_description():
    work = TemporaryDirectory(prefix="warehouse-headless-")
    root = Path(work.name)
    bringup = Path(get_package_share_directory("nav_bringup"))
    binaries = Path(get_package_prefix("nav_benchmarks")) / "lib" / "nav_benchmarks"
    scenario = os.environ.get("WAREHOUSE_TEST_SCENARIO", "navigation")
    if scenario == "sensors":
        launch_file = "simulation.launch.xml"
        args = {"dynamic": "true", "dynamic_autostart": "false", "seed": "1729"}
        command = [str(binaries / "simulation_probe")]
    else:
        subprocess.run(
            [str(binaries / "generate_fixtures"), str(root / "maps"), str(root / "routes.csv")],
            check=True,
        )
        launch_file = "navigation.launch.xml"
        dynamic = scenario == "detour"
        start = ("0.0", "-4.2", "1.57079632679") if dynamic else ("-4.9", "-3.2", "0.0")
        goal = ("0.0", "3.8", "1.57079632679") if dynamic else ("-3.85", "-3.2", "0.0")
        args = {
            "map": str(root / "maps" / "warehouse_geometry.yaml"),
            "map_x_m": start[0],
            "map_y_m": start[1],
            "map_yaw_rad": start[2],
            "spawn_x_m": start[0],
            "spawn_y_m": start[1],
            "spawn_yaw_rad": start[2],
            "profile": "warehouse_pp",
            "dynamic": str(dynamic).lower(),
            "dynamic_autostart": "false",
            "seed": "1729",
        }
        tree = bringup / "behavior_trees" / "warehouse_pp.xml"
        command = [
            str(binaries / "route_runner"), str(root / "smoke.csv"),
            "dynamic_smoke" if dynamic else "smoke", "warehouse_pp", str(dynamic).lower(), "1729",
            *start, *goal, "0", "0", "0", str(tree), "150" if dynamic else "25",
        ]
    args.update({"headless": "true", "rviz": "false"})
    sim = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(str(bringup / "launch" / launch_file)),
        launch_arguments=args.items(),
    )
    runner = ExecuteProcess(
        cmd=command,
        output="screen",
        additional_env={
            "WAREHOUSE_GIT_COMMIT": "integration-test",
            "WAREHOUSE_HARDWARE": "integration-test",
            "WAREHOUSE_BENCH_MAP_HASH": "generated-geometry-fixture",
        },
    )
    return LaunchDescription([
        SetEnvironmentVariable("GZ_PARTITION", f"warehouse-headless-{uuid4().hex}"),
        SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", "1"),
        sim,
        runner,
        launch_testing.actions.ReadyToTest(),
    ]), {"runner": runner, "temporary": work, "scenario": scenario}


class TestBehavior(unittest.TestCase):
    def test_runner_finishes(self, proc_info, runner, scenario):
        proc_info.assertWaitForShutdown(process=runner, timeout=460 if scenario == "detour" else 185)


@launch_testing.post_shutdown_test()
class TestExitCode(unittest.TestCase):
    def test_runner_passes(self, proc_info, runner, temporary):
        try:
            launch_testing.asserts.assertExitCodes(proc_info, process=runner)
        finally:
            temporary.cleanup()
