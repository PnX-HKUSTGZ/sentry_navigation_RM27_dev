"""Check the RViz inputs without opening a GUI or starting Gazebo."""
import math
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np
import yaml
from geometry_msgs.msg import PointStamped, PoseStamped

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"evaluation/navigation"))
import demo
import circuit
import recording
import fleet
import fleet_score


class ScriptedTraffic(unittest.TestCase):
    def test_traffic_course_keeps_standard_goals_and_frozen_physics(self):
        from scripted_traffic import course, vehicle_sdf
        from actors import vehicle
        import xml.etree.ElementTree as ET
        original = [list(p) for p in circuit.FLOW]
        route = course(circuit.FLOW)
        self.assertEqual(circuit.FLOW, original)
        self.assertEqual(route[:3] + route[5:], original)
        self.assertEqual(route[0][1:], route[-1][1:])
        stock = ET.fromstring(vehicle(1., 2., "/example"))
        shown = ET.fromstring(vehicle_sdf((1., 2.), "/example"))
        for name in ("collision", "inertial", "joint", "plugin"):
            self.assertEqual([ET.tostring(e) for e in stock.iter(name)],
                             [ET.tostring(e) for e in shown.iter(name)])

    def test_grouped_readers_only_change_odometry_scheduling(self):
        import xml.etree.ElementTree as ET
        from scripted_traffic import vehicle_sdf, MEDIUM, HIGHLAND, SWEEPS
        dispatchers = 0
        for index, lane in enumerate(MEDIUM):
            args = (lane[0], f"/shuttle_{index+1:02d}", .30 if lane in HIGHLAND else 0., lane in SWEEPS)
            stock = ET.fromstring(vehicle_sdf(*args)).find("model")
            fast = ET.fromstring(vehicle_sdf(*args, ("wrapper.so", "original.so"), index == 0)).find("model")
            for entry in fast.findall("plugin[@name='rm27_demo::Dispatcher']"):
                self.assertEqual(index, 0)
                dispatchers += 1
                fast.remove(entry)
            reader = fast.find("plugin[@name='rm27_demo::Reader']")
            self.assertEqual(reader.findtext("observer_library"), "original.so")
            reader.remove(reader.find("observer_library"))
            reader.attrib = stock.find("plugin[@name='rm_27_stimulation::GroundTruthOdometrySystem']").attrib
            self.assertEqual(ET.tostring(fast), ET.tostring(stock))
        self.assertEqual(dispatchers, 1)

    def test_no_display_still_dispatches(self):
        bridge = Mock(display=None, patrols=[], was_ready=True)
        bridge.get_clock().now().nanoseconds = 40000000
        with patch.object(demo.telemetry, "dashboard") as dashboard:
            demo.Console.draw(bridge)
            dashboard.assert_not_called()
            bridge.dispatch.assert_called_once()

    def test_medium_keeps_both_flanks_highland_and_blockers(self):
        from scripted_traffic import MEDIUM, HIGHLAND, SWEEPS
        self.assertEqual(len(MEDIUM), 14)
        self.assertEqual(sum(lane in HIGHLAND for lane in MEDIUM), 4)
        self.assertEqual(MEDIUM[-2:], SWEEPS)
        flat = [lane for lane in MEDIUM if lane not in HIGHLAND + SWEEPS]
        self.assertEqual(sum(a[0] < 0 for a, _, _ in flat), 4)
        self.assertEqual(sum(a[0] > 0 for a, _, _ in flat), 4)

    def test_highland_and_gate_occupancy(self):
        from scripted_traffic import HIGHLAND, BLOCKERS, SWEEPS, DENSE, blocker_speed, vehicle_sdf
        import xml.etree.ElementTree as ET
        self.assertEqual(len(DENSE), 24)
        self.assertEqual(len(HIGHLAND), 8)
        pose = ET.fromstring(vehicle_sdf(HIGHLAND[0][0], "/high", .3)).findtext("model/pose")
        self.assertAlmostEqual(float(pose.split()[2]), .46)
        for lane in BLOCKERS + SWEEPS:
            t = np.linspace(0., lane[2], int(lane[2]*100)+1)
            v = np.array([blocker_speed(lane,x) for x in t])
            np.testing.assert_allclose(np.trapz(v[:301], t[:301], axis=0),
                                       np.subtract(lane[1], lane[0]), atol=.001)
            self.assertEqual(blocker_speed(lane, 4.), (0.,0.))
            self.assertEqual(blocker_speed(lane, 6.) == (0.,0.), lane in BLOCKERS)
            np.testing.assert_allclose(np.trapz(v, t, axis=0), 0., atol=.001)

    def test_fixed_lanes_and_speed(self):
        from scripted_traffic import LANES, DENSE, speed
        self.assertEqual(len(LANES), 10)
        for i, lane in enumerate(DENSE):
            a, b, period = lane
            self.assertLess(math.hypot(*speed(lane, period/4)), .9)
            times = np.linspace(0, period, 501)
            v = np.array([speed(lane, t) for t in times])
            np.testing.assert_allclose(np.trapz(v[:251], times[:251], axis=0),
                                       np.subtract(b, a), atol=.001)
            np.testing.assert_allclose(np.trapz(v, times, axis=0), 0., atol=1e-6)
            # Check all combinations of positions, including arbitrary phase shifts.
            for c, d, _ in DENSE[:i]:
                dist = np.linspace(a, b, 101)[:, None] - np.linspace(c, d, 101)
                self.assertGreater(np.linalg.norm(dist, axis=2).min(), .85)

    def test_shuttle_scoring_counts_body_overlap_without_peer_navigation(self):
        import json
        from scripted_traffic import LANES
        rows = []
        for t in [0., .02, .04]:
            rows.extend([[0,t,0.,0.,0.], [0,t,True,"DRIVE",None,[],"DRIVE"]])
            rows.extend([i,t,float((i-1)*4),0.,0.] for i in range(1,len(LANES)+1))
        with tempfile.TemporaryDirectory() as folder:
            log = Path(folder)/"samples.jsonl"
            log.write_text("\n".join(json.dumps(r) for r in rows))
            poly = np.array([[-.3,-.3],[.3,-.3],[.3,.3],[-.3,.3]])
            report = fleet_score.score(log, poly, shuttles=True)
            self.assertEqual(len(report["pairs"]), 55)
            self.assertGreater(report["pairs"][0]["overlap_samples"], 0)
            self.assertEqual(report["pairs"][1]["overlap_samples"], 0)


class GateCircuit(unittest.TestCase):
    route = demo.run.COURSES["six_gate"]

    def test_laps_are_closed_and_joined_without_duplicate_stop(self):
        expanded = circuit.repeat_laps(self.route, 2)
        self.assertEqual(expanded[:len(self.route)], self.route)
        self.assertEqual(expanded[len(self.route)][1:], self.route[1][1:])
        self.assertEqual(expanded[-1][1:], self.route[0][1:])
        self.assertEqual(len(set(r[0] for r in expanded)), len(expanded))
        with self.assertRaises(ValueError):
            circuit.repeat_laps(self.route[:-1], 2)

    def test_gate_score_does_not_pool_laps_or_count_failed_interlocks(self):
        def leg(g, ok=True):
            return dict(passed=True, passages=[dict(gate=g, received_fold=True,
                        locked_in_motion=ok, raised=True, through=True)])
        legs = [leg(5)] + [leg(g) for g in range(6)] + [leg(g, g!=5) for g in range(6)]
        first,second = circuit.summarize(legs,6)
        self.assertTrue(first["passed"])
        self.assertFalse(second["passed"])
        self.assertEqual(second["missing"],[5])

    def test_demo_advances_immediately_and_confirms_both_directions(self):
        loop = circuit.Loop(self.route, [dict(length=.4)]*6)
        for i in range(len(self.route)):
            self.assertEqual(loop.next_goal(i), self.route[i])
            self.assertIsNone(loop.next_goal(i+3))
            if 1<=i<=6:
                for along in (-.8,.8):
                    loop.observe(dict(gate=i-1,phase="CROSS",locked=True,gate_along=(-1)**i*along))
                loop.observe(dict(gate=i-1,phase="RAISE",upright=True,ack_up=True))
            self.assertEqual(loop.arrived(i), [])
            self.assertEqual(loop.due,i)
        self.assertEqual(loop.lap,2)
        self.assertEqual(loop.next_goal(len(self.route)),self.route[1])
        self.assertFalse(loop.visited)

    def test_flat_loop_has_no_flying_handoff_or_gate_credit(self):
        loop = circuit.Loop(circuit.FLAT_STOPS, [], flat_stops=True)
        for i, goal in enumerate(circuit.FLAT_STOPS):
            self.assertEqual(loop.next_goal(i), goal)
            self.assertFalse(loop.passing(dict(gate=-1, phase="DRIVE", trusted=True,
                                               left=0., pose=goal[1:])))
            self.assertEqual(loop.arrived(i), [])
        self.assertFalse(loop.visited)
        self.assertEqual(loop.lap, 2)

    def test_folded_exit_requires_trusted_locked_crossing(self):
        for fault in ({}, dict(locked=False), dict(trusted=False)):
            loop = circuit.Loop(self.route, [dict(length=.4)]*6)
            state = dict(fixed_fold=True, gate=2, phase="CROSS", trusted=True, locked=True)
            loop.observe(dict(state, gate_along=-.8))
            loop.observe(dict(state, gate_along=0., **fault))
            loop.observe(dict(state, gate_along=.8))
            self.assertFalse(loop.visited)
            loop.observe(dict(state, gate=-1, phase="PLAN", why="FOLDED_EXIT"))
            self.assertEqual(loop.visited, set() if fault else {2})

    def test_rolling_handoff_only_on_final_open_approach(self):
        loop = circuit.Loop(circuit.FLOW,[dict(length=.4)]*6)
        waypoint = loop.next_goal(0)
        near = dict(pose=[waypoint[1]+1.,waypoint[2]], left=1.2, phase="DRIVE", gate=-1, trusted=True)
        self.assertTrue(loop.passing(near))
        for changed in (dict(gate=3),dict(phase="RAISE"),dict(left=5.),dict(trusted=False),dict(pose=[0.,0.])):
            self.assertFalse(loop.passing({**near,**changed}))
        self.assertEqual(loop.arrived(1.1), [])
        self.assertEqual(loop.next_goal(1.1), circuit.FLOW[1])

    def test_demo_stops_if_vehicle_reverses_before_beam(self):
        loop = circuit.Loop(self.route,[dict(length=.4)]*6)
        loop.index = len(self.route)-1
        loop.next_goal(0)
        for along in (-.8, .05, -.8):
            loop.observe(dict(gate=1,phase="CROSS",locked=True,gate_along=along))
        loop.observe(dict(gate=1,phase="RAISE",upright=True,ack_up=True))
        self.assertEqual(loop.arrived(1),list(range(6)))
        self.assertIsNone(loop.next_goal(8))


class FleetTest(unittest.TestCase):
    def test_hysteresis_does_not_double_count_a_long_close_pass(self):
        d = [3., 1.9, 1., 2.2, 1.99, 2.51, 2., 1.95, 1.4]
        self.assertEqual(list(fleet_score.encounters(d)), [(1, 5), (7, 9)])
        self.assertEqual(list(fleet_score.encounters([3., 2., 2.1])), [])

    def test_only_patrols_read_team_estimates(self):
        self.assertNotIn("sentry/team_motion", fleet.CHANNELS)
        self.assertNotIn("ground_truth/odometry", fleet.CHANNELS)
        self.assertEqual(len(fleet.ROUTES), 4)
        root = Path("/test")
        config = {}
        with patch.object(Path, "write_text", lambda path, data: config.update({path.name: yaml.safe_load(data)})):
            fleet.start_nav(root, [(name, []) for name in fleet.ROUTES], Mock(), "node", root, demo.run)
        for name in fleet.ROUTES:
            options = config[name+"-nav.yaml"]["/"+name+"/sentry_navigation"]["ros__parameters"]
            self.assertCountEqual(options["peer_namespaces"], ["/"+n if n else "" for n in fleet.NAMES if n!=name])
            self.assertTrue(options["share_estimate"])
            self.assertTrue(options["cuda_search"])
            self.assertLessEqual(options["slope_speed"], options["max_speed"])


    @patch.dict(os.environ, {"CUDA_VISIBLE_DEVICES": "0"})
    def test_only_patrol_search_can_use_cuda(self):
        launch = Mock()
        with tempfile.TemporaryDirectory() as temp:
            for cuda in (False, True):
                fleet.start_nav(Path(temp), [("west", [])], launch, "node", Path(temp), demo.run, cuda)
                config = yaml.safe_load((Path(temp)/"west-nav.yaml").read_text())
                self.assertEqual(config["/west/sentry_navigation"]["ros__parameters"]["cuda_search"], cuda)
                self.assertEqual(launch.call_args.kwargs["env"]["CUDA_VISIBLE_DEVICES"], "0" if cuda else "")
                self.assertEqual(demo.run.cpu_navigation_env()["CUDA_VISIBLE_DEVICES"], "")


class Recording(unittest.TestCase):
    def test_windows_belong_to_this_run(self):
        tree = """
         0xc0 "Gazebo Sim": ("ruby" "Gazebo Sim")  1280x800+0+0  +0+0
         0xc1 "Gazebo Sim": ("ruby" "Gazebo Sim")  1280x800-21+0  -21+0
         0xc2 "navigation.rviz - RViz": ("rviz2" "rviz2")  1300x800+0+0
         0xc3 "navigation.rviz - RViz": ("rviz2" "rviz2")  1300x800+0+0
         0xc4 "Gazebo Sim": ("ruby" "Gazebo Sim")  32x32+0+0
        """
        with (patch.object(recording.subprocess, "check_output", return_value=tree),
              patch.object(recording.psutil, "Process") as proc,
              patch.object(recording.subprocess, "run") as prop):
            proc.return_value.children.return_value = [Mock(pid=42)]
            prop.side_effect = [Mock(stdout=f"_NET_WM_PID(CARDINAL) = {i}") for i in (12,42,43,44)]
            self.assertEqual(recording.windows(Mock(pid=41), Mock(pid=43)), dict(gazebo="0xc1", rviz="0xc2"))


class RVizDemo(unittest.TestCase):
    @patch.dict(os.environ, {"DISPLAY": ":0", "LIBGL_ALWAYS_SOFTWARE": "1",
                             "CUDA_VISIBLE_DEVICES": "0", "ROS_DOMAIN_ID": "55"}, clear=True)
    def test_wslg_server_and_gui_are_isolated_from_navigation(self):
        with patch.object(Path, "exists", return_value=True), patch.object(Path, "is_file", return_value=True):
            server, env = demo.run.simulation_launch()
            gui, gui_env = demo.run.simulation_launch(gui=True)
        self.assertEqual(env, gui_env)
        self.assertEqual(env["DISPLAY"], ":0")
        self.assertNotIn("LIBGL_ALWAYS_SOFTWARE", env)
        self.assertEqual(env["GALLIUM_DRIVER"], "d3d12")
        self.assertEqual(env["MESA_D3D12_DEFAULT_ADAPTER_NAME"], "NVIDIA")
        self.assertIn("gui:=false", server)
        self.assertIn("hardware_acceleration:=false", server)
        self.assertIn("gui:=true", gui)
        self.assertIn("hardware_acceleration:=true", gui)
        for command in (server, gui):
            self.assertIn("use_ground_truth_odom:=false", command)
            self.assertIn("gimbal_panel:=false", command)
        nav = demo.run.cpu_navigation_env()
        self.assertEqual(nav["CUDA_VISIBLE_DEVICES"], "")
        self.assertEqual(nav["OPENCV_OPENCL_RUNTIME"], "disabled")
        self.assertEqual(nav["ROS_DOMAIN_ID"], env["ROS_DOMAIN_ID"])
        self.assertNotIn("DISPLAY", nav)
        self.assertNotIn("GALLIUM_DRIVER", nav)
        self.assertEqual(os.environ["CUDA_VISIBLE_DEVICES"], "0")
        self.assertEqual(os.environ["LIBGL_ALWAYS_SOFTWARE"], "1")

    @patch.dict(os.environ, {"WAYLAND_DISPLAY": "wayland-0"}, clear=True)
    def test_server_without_wslg_display_keeps_egl(self):
        server, env = demo.run.simulation_launch()
        self.assertEqual(server, demo.run.SIM)
        self.assertIn("hardware_acceleration:=true", server)
        self.assertNotIn("WAYLAND_DISPLAY", env)
        self.assertNotIn("GALLIUM_DRIVER", env)

    def test_map_matches_prior_grid_without_flipping_rows(self):
        data = [[0., 5., 0., 0.], [.2, 5., .1, 0.], [0., .25, 0., 0.], [0., .1, 0., 1.]]
        with tempfile.TemporaryDirectory() as temp:
            np.array(data, dtype="<f4").tofile(Path(temp)/"terrain.bin")
            grid = demo.display_map(Path(temp), dict(width=2, height=2, origin=[-2, -1], resolution=.05))
        self.assertEqual(grid.header.frame_id, "map")
        self.assertEqual(grid.info.origin.position.x, -2)
        self.assertEqual(grid.info.origin.position.y, -1)
        self.assertEqual(list(grid.data), [0, 45, 60, 100])

    def test_dashboard_expires_commands_and_tracks(self):
        from visualization_msgs.msg import Marker
        markers = {}
        def add(idx, kind, color):
            markers[idx] = Marker(id=idx, type=kind)
            return markers[idx]
        sample = dict(t=4., loc="TRACKING", velocity=[3.,4.,0.], pose=[0.,0.,0.,0.],
                      cmd=[1.,2.,0.], tracks=[[1,2.,3.,1.,0.,.3,4.,5]])
        demo.telemetry.dashboard(add, sample, True, [], 4.1)
        self.assertEqual(markers[45].text, "5.00 m/s")
        self.assertEqual(markers[63].points[-1].y, 1.)
        self.assertEqual(markers[62].points[-1].x, 2.5)
        demo.telemetry.dashboard(add, sample, False, [], 5.)
        self.assertEqual(markers[45].text, "-- m/s")
        self.assertEqual(markers[63].action, Marker.DELETE)
        self.assertEqual(markers[62].action, Marker.DELETE)

    def test_clicked_point_uses_estimated_heading_and_ignores_surface_height(self):
        msg = PointStamped()
        msg.header.frame_id = "map"
        msg.point.x, msg.point.y, msg.point.z = -9.5, 3.1, .35
        p = demo.target(msg, math.pi/2).pose
        self.assertEqual(p.header.frame_id, "map")
        self.assertEqual((p.pose.position.x, p.pose.position.y, p.pose.position.z), (-9.5, 3.1, 0.))
        self.assertAlmostEqual(p.pose.orientation.z, math.sqrt(.5))
        self.assertAlmostEqual(p.pose.orientation.w, math.sqrt(.5))

    def test_drag_uses_rviz_heading_and_rejects_a_different_frame(self):
        msg = PoseStamped()
        msg.header.frame_id = "odom"
        with self.assertRaises(ValueError):
            demo.target(msg, 0.)
        msg.header.frame_id = "map"
        msg.pose.orientation.w, msg.pose.orientation.z = .6, -.8
        self.assertEqual(demo.target(msg, 0.).pose.pose.orientation, msg.pose.orientation)

    def test_rviz_uses_map_and_standard_goal_tools(self):
        panel = yaml.safe_load((ROOT/"config/navigation.rviz").read_text())["Visualization Manager"]
        self.assertEqual(panel["Global Options"]["Fixed Frame"], "map")
        tools = {t["Class"]: t.get("Topic") for t in panel["Tools"]}
        self.assertEqual(tools["rviz_default_plugins/PublishPoint"], "/clicked_point")
        self.assertEqual(tools["rviz_default_plugins/SetGoal"], "/goal_pose")
        self.assertNotIn("rviz_default_plugins/SetInitialPose", tools)
        self.assertIn("use_ground_truth_odom:=false", demo.run.SIM)
        self.assertIn("navigation_mode:=minco", demo.run.SIM)


if __name__ == "__main__":
    unittest.main()
