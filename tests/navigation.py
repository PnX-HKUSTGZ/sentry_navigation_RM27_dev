#!/usr/bin/env python3
"""Independent tests for survey evidence, input validation and passage scoring."""
from argparse import Namespace
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as xml

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "evaluation/navigation")]
from adapt import wall_gradients
from adapt import fit_passages, multiview, passage_edges, passage_views, free_obstacles
from adapt import boundary_rays, bounded_interior, new_structures, ground_updates, visible_exterior
from background import low_foreground
from observations import observations
from registration import linearize, symmetry, wall_directions, yaw_error
from relief import relief, leg_relief
from report import wall_ends, check_crossing, check_corridor, corridor_mask, sampled_joints, braking, phase_times, fold_motion
from clearance import boundary_boxes, box, observations as cad_observations, PARTS, UPRIGHT
from clearance import perimeter_model, requested_perimeter
from envelope import certificate, moving_radius
from dropout import channels, eligible, grade, mask_lidar
from hinge import encoder_samples, inspect_interval, windows, observed_joints, upright_windows, inspect_upright
from hinge import audit as hinge_audit
from criteria import vehicle_passed, checks, hold_metrics, shadow_metrics
from challenge import VehicleScript, sample_goals
from priors import names, default_prior
from evidence import match_visits, passage_metrics, summarize
from occlusion import conditions, summarize as summarize_masks
from replay import encode, score, select, sha, validated_source
from compare_bootstrap import compare as compare_cold
from bootstrap import decode_batch, grade as boot_grade, route_halves, windows as boot_windows


class HeightProfile(unittest.TestCase):
    def test_monotone_transfers_and_same_level_returns(self):
        for heights, grade in (([.08, .16, .28], (1, 0)), ([.28, .14, .08], (0, 1))):
            result = relief(heights)
            self.assertEqual((result["climbs"], result["descents"]), grade)
            self.assertAlmostEqual(result["height_variation_m"], .20)
            self.assertAlmostEqual(result["height_excess_m"], 0.)
        result = relief([.28, .22, .08, .083, .076, .18, .28])
        self.assertEqual(result["climbs"], 1)
        self.assertEqual(result["descents"], 1)
        self.assertAlmostEqual(result["height_excess_m"], .408)

    def test_count_multiple_banks_and_ignore_centimetric_ripple(self):
        result = relief([0., .01, -.01, .12, .105, .0, .19, .10, .30])
        self.assertEqual(result["climbs"], 3)
        self.assertEqual(result["descents"], 2)
        self.assertAlmostEqual(result["height_excess_m"], .42)
        flat = relief([.2, .22, .19, .213, .185, .20])
        self.assertEqual(flat["climbs"] + flat["descents"], 0)
        self.assertAlmostEqual(flat["height_excess_m"], 0.)
        self.assertEqual(relief([.1, float("nan"), .1]), {})
        self.assertEqual(relief([.1]), {})

    def test_exclude_dwell_and_never_report_missing_observations_as_flat(self):
        trace = np.zeros((12, 4))
        trace[:, 0] = np.arange(len(trace)) / 20.
        trace[8:, 3] = .21
        result = leg_relief(trace, 0., .35)
        self.assertAlmostEqual(result["height_variation_m"], 0.)
        self.assertEqual(leg_relief(trace, 0., 1.), {})
        self.assertEqual(leg_relief(trace[[0, 1, 6, 7]], 0., .35), {})
        self.assertEqual(leg_relief(trace, .8, .9), {})


class PairedRouteProfiles(unittest.TestCase):
    def test_failed_routes_are_not_counted_as_zero_excess(self):
        from route_profiles import compare, summarize
        flat = dict(error="", length_m=5., eta_s=7., ms=.1, calls=2, gates=[5],
                    heights=[.20, .20], grade_m=0., passage_grade_m=0.)
        detour = dict(flat, heights=[.20, 0., .20], gates=[4])
        ok = compare({}, dict(level_graph=True, preferred=flat, control=detour))
        failed = compare({}, dict(level_graph=True, preferred=dict(error="NO_CONNECTION"),
                                  control=detour))
        rejected = compare({}, dict(error="TERMINAL"))
        result = summarize([ok, failed, rejected])
        self.assertEqual(result["requests"], 3)
        self.assertEqual(result["control_ok"], 2)
        self.assertEqual(result["preferred_ok"], 1)
        self.assertEqual(result["level_graph"]["count"], 1)
        self.assertEqual(result["all"]["control"]["over_10cm"], 1)
        self.assertEqual(result["all"]["preferred"]["over_10cm"], 0)
        self.assertAlmostEqual(result["all"]["control"]["height_excess_m"], .40)
        self.assertNotIn("preferred_height_excess_m", failed)
        self.assertIsNone(summarize([failed])["all"]["preferred"]["p95_ms"])

    def test_same_routes_across_versions_include_losses_and_budget_tradeoffs(self):
        from compare_profiles import compare, IDENTITY, PROTOCOL
        meta = dict.fromkeys((*PROTOCOL, "planner_sha256", "csv_sha256"), "x")

        def route(index, excess, eta, level="True"):
            return dict(dict.fromkeys(IDENTITY, str(index)), level_graph=level,
                        preferred_height_excess_m=str(excess), preferred_eta_s=str(eta),
                        preferred_length_m="9", preferred_error="" if eta else "NO_CONNECTION")

        before = [route(1, .44, 25.), route(2, 0., 27., "False"), route(3, 0., 4.),
                  route(4, None, None), route(5, None, None)]
        after = [route(1, 0., 25.1), route(2, .15, 24., "False"), route(3, None, None),
                 route(4, 0., 3.), route(5, None, None)]
        results = compare((meta, before), (meta, after))
        self.assertEqual([results[k] for k in ("lost", "gained", "both_failed")], [1, 1, 1])
        self.assertEqual(results["all"]["paired"], 2)
        self.assertEqual(results["all"]["new_over_25s"], 1)
        self.assertEqual(results["all"]["back_within_25s"], 1)
        self.assertEqual(results["all"]["increased_over_10cm"], 1)
        self.assertEqual(results["level_graph"]["paired"], 1)
        self.assertEqual(results["level_graph"]["reduced_over_10cm"], 1)
        self.assertEqual(results["level_graph"]["after"]["height_excess_m"], 0.)

    def test_reject_different_map_query_or_invalid_profile(self):
        from compare_profiles import compare, IDENTITY, PROTOCOL
        meta = dict.fromkeys((*PROTOCOL, "planner_sha256", "csv_sha256"), "x")
        row = dict(dict.fromkeys(IDENTITY, "0"), level_graph="True",
                   preferred_height_excess_m="0.", preferred_eta_s="5.",
                   preferred_length_m="9", preferred_error="")
        for key in PROTOCOL:
            with self.subTest(key=key), self.assertRaises(ValueError):
                compare((meta, [row]), (dict(meta, **{key: "y"}), [row]))
        for diff in (dict(pair="1"), dict(yaw0=".2"), dict(level_graph="False"),
                     dict(preferred_height_excess_m="nan"), dict(preferred_length_m="-1")):
            with self.subTest(diff=diff), self.assertRaises(ValueError):
                compare((meta, [row]), (meta, [dict(row, **diff)]))

    def test_stationary_xy_does_not_drop_an_elevation_trace(self):
        from review import polylines
        with tempfile.TemporaryDirectory() as root:
            f = Path(root)/"points.csv"
            f.write_text("t,k,u,v,z_m\n1,a,1,0,.08\n1.02,a,1,0,.09\n1.18,a,1,0,.23\n")
            data = polylines(f, "u", "v", "t", "k", .075, True)
            self.assertEqual(data["a"], [[[1, 0, 1, .08], [1, 0, 1.18, .23]]])


class OfflineReview(unittest.TestCase):
    def test_thinning_keeps_first_last_and_gaps(self):
        from review import polylines
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as root:
            f = Path(root)/"points.csv"
            f.write_text("t,k,u,v\n1,a,1,0\n1.02,a,2,0\n1.06,a,3,0\n1.5,a,4,0\n1.55,a,5,0\n1.6,b,2,1\n")
            data = polylines(f, "u", "v", "t", "k")
            self.assertEqual(data["a"], [[[1, 0], [3, 0]], [[4, 0], [5, 0]]])
            self.assertEqual(data["b"], [[[2, 1]]])

    def test_labels_cannot_insert_html_or_damage_unicode(self):
        from review import render
        bad = "斜坡</script><b>车</b>"
        page = render({"runs": [bad], "maps": {}})
        self.assertNotIn(bad, page)
        payload = page.split('id="data">')[1].split('</script>')[0]
        self.assertEqual(json.loads(payload)["runs"], [bad])


class ControllerTiming(unittest.TestCase):
    def test_fold_motion_stops_at_first_trim_and_uses_the_wall_normal(self):
        rows = [dict(gate=2, phase=p, t=1.005+.1*i, cmd=[0., 0., 0.], lateral=.002*i)
                for i, p in enumerate(("ALIGN", "FOLD", "FOLD", "FOLD", "CROSS"))]
        rows[3]["cmd"][1] = -.08
        t = np.arange(140)/100.+.5
        x = np.interp(t, [1., 1.20, 1.3, 1.4], [0., .020, .014, .080])
        trace = np.column_stack((t, x, 5.*t))
        result = fold_motion(rows, trace, 2, np.array([-1., 0.]))
        self.assertAlmostEqual(result["align_to_fold_s"], .10)
        self.assertAlmostEqual(result["fold_to_cross_s"], .30)
        self.assertAlmostEqual(result["fold_pretrim_s"], .20)
        self.assertAlmostEqual(result["fold_pretrim_lateral_drift_m"], .0095)
        self.assertAlmostEqual(result["fold_initial_estimate_m"], .002)
        self.assertAlmostEqual(result["fold_peak_estimate_m"], .006)

    def test_fold_motion_rejects_ambiguous_visits_and_missing_evidence(self):
        rows = [dict(gate=2, phase=p, t=1.+.1*i, cmd=[0., 0., 0.])
                for i, p in enumerate(("ALIGN", "FOLD", "FOLD", "CROSS"))]
        trace = np.array([[1., 0., 0.], [1.2, .02, .01], [1.4, 0., 0.]])
        def motion(status):
            return fold_motion(status, trace, 2, np.array([0., 1.]))
        self.assertEqual(motion(rows + rows), {})
        self.assertEqual(motion(rows[:2]+rows[3:]), {})
        self.assertEqual(motion(rows[3:]), {})
        self.assertAlmostEqual(motion(rows)["fold_to_cross_s"], .20)
        self.assertNotIn("fold_pretrim_lateral_drift_m", motion(rows))
        self.assertNotIn("fold_peak_estimate_m", motion(rows))

    def test_gaps_are_unobserved_instead_of_charged_to_the_gate(self):
        rows = [dict(t=3.02, phase="LOOK"), dict(t=3.1, phase="DRIVE", why="WAIT_VIEW"),
                dict(t=3.2, phase="DRIVE"), dict(t=3.3, phase="ALIGN"),
                dict(t=3.4, phase="FOLD"), dict(t=3.6, phase="CROSS"),
                dict(t=3.7, phase="RAISE"), dict(t=3.8, phase="DRIVE", why="WAIT_ROUTE"),
                dict(t=3.9, phase="DRIVE", why="YIELD_CROSSING"),
                dict(t=4., phase="WAIT", why="YIELD"), dict(t=4.1, phase="SETTLE")]
        result = phase_times(rows, 3., 4.2)
        self.assertAlmostEqual(sum(result.values()), 1.2)
        self.assertAlmostEqual(result["time_view_s"], .18)
        self.assertAlmostEqual(result["time_wait_s"], .30)
        self.assertAlmostEqual(result["time_unknown_s"], .22)
        self.assertAlmostEqual(result["time_fold_s"], 0.)
        for phase in ("drive", "align", "cross", "raise", "settle"):
            self.assertAlmostEqual(result[f"time_{phase}_s"], .1)

    def test_missing_or_reversed_clock(self):
        self.assertEqual(phase_times([], 2., 4.)["time_unknown_s"], 2.)
        with self.assertRaises(ValueError):
            phase_times([dict(t=1.7), dict(t=1.5)], 1., 2.)
        with self.assertRaises(ValueError):
            phase_times([], 4., 2.)


class VehicleSchedule(unittest.TestCase):
    def test_stop_reverse_and_turn_use_elapsed_time_only(self):
        car = VehicleScript(1., -2., ((.5, 1., .75, 0.), (1.2, 2., -.5, 0.), (2., 3., 0., 1.)))
        for t in (-1., .499, 1., 1.1, 3.):
            self.assertEqual(car.velocity(t), (0., 0.))
        self.assertEqual(car.velocity(.5), (.75, 0.))
        self.assertEqual(car.velocity(1.2), (-.5, 0.))
        self.assertEqual(car.velocity(2.), (0., 1.))
        for row in ((.9, 1.1, .5, 0.), (2., 1., .5, 0.), (1., 2., math.nan, 0.)):
            with self.assertRaises(ValueError):
                VehicleScript(0., 0., ((0., 1., .1, 0.), row))


class ColdStartComparison(unittest.TestCase):
    @staticmethod
    def case(build, state='accurate', side=1):
        row = dict(leg='A', start=4., stop=4.8, side=side, state=state, reason='TRACKING',
                   scans=8, full_scans=8, input_points=1000, retained_points=720,
                   trusted=2, scored=2, first_s=.61, max_deg=.05, max_m=.022)
        trial = dict(run='run/01', journal='j', trace='t', actions='a', intervals=[row])
        return dict(terrain='grid', map='learned', protocol='p', cuda=True, route_margin_m=.3,
                    sides=None, executable=build, removed_deg=60., phase_deg=0., trials=[trial])

    def test_unknown_half_and_wrong_acceptance_are_separate(self):
        before = [self.case('A', 'rejected'), self.case('A', 'rejected', 0)]
        after = [self.case('B', 'incorrect', 0), self.case('B')]
        results, changes = compare_cold(before, after)
        self.assertEqual(len(changes), 2)
        by_hint = {r['hinted']: r for r in results['conditions']}
        self.assertEqual(by_hint[True]['after']['states'], {'accurate': 1})
        self.assertEqual(by_hint[False]['after']['states'], {'incorrect': 1})
        self.assertNotIn('max_m', by_hint[False]['after'])

    def test_different_source_mask_hint_or_scan_is_not_a_pair(self):
        before = self.case('A')
        for level, key in [(0,'map'), (0,'protocol'), (0,'phase_deg'), (1,'journal'), (1,'trace'),
                           (1,'actions'), (2,'side'), (2,'start'), (2,'retained_points')]:
            after = self.case('B')
            trial = after['trials'][0]
            (after, trial, trial['intervals'][0])[level][key] = 60 if key == 'phase_deg' else 0
            with self.subTest(key=key), self.assertRaises(ValueError):
                compare_cold([before], [after])

    def test_duplicate_window_and_incomplete_score_are_refused(self):
        a, b = self.case('A'), self.case('B')
        with self.assertRaises(ValueError):
            compare_cold([a, a], [b])
        b['trials'][0]['intervals'][0]['scored'] = 1
        with self.assertRaises(ValueError):
            compare_cold([a], [b])


class ColdStart(unittest.TestCase):
    def test_batched_restarts_keep_blind_and_known_sides_separate(self):
        schedule = [("a", -1, 2., 2.8), ("a", 0, 2., 2.8)]
        row = dict(t=2.3, window=0, backend="cuda", count=61, input_count=123)
        other = dict(row, window=1)

        def decode(*rows):
            return decode_batch("\n".join(map(json.dumps, rows)), schedule, True, True)

        known, unknown = decode(row, other, dict(row, t=2.5))
        self.assertEqual([r["t"] for r in known], [2.3, 2.5])
        self.assertEqual([r["t"] for r in unknown], [2.3])
        for change in (dict(window=0), dict(window=2), dict(window=True), dict(t=2.8),
                       dict(t=1.9), dict(backend="cpu"), dict(count=124)):
            with self.assertRaises(ValueError):
                decode(row, {**other, **change})
        with self.assertRaises(ValueError):
            decode(row, other, dict(other, t=2.1))

    def test_realistic_prior_selection_keeps_exact_map_explicit(self):
        with tempfile.TemporaryDirectory() as work:
            base = Path(work)
            for key in ("map","coarse","drawing","learned-one","learned-two"):
                (base/key).mkdir()
                (base/key/"terrain.json").write_text("{}")
            (base/"learned-external").symlink_to(base/"map")
            (base/"learned-unfinished").mkdir()
            self.assertNotIn("map",names(base))
            self.assertIn("map",names(base,reference=True))
            self.assertEqual(names(base)[4:],["learned-one","learned-two"])
            self.assertEqual(default_prior(False,base),"drawing")
            (base/"updated").symlink_to(base/"learned-one")
            self.assertEqual(default_prior(False,base),"updated")
            self.assertEqual(default_prior(True,base),"drawing")

    def test_startup_sector_rotates_with_encoder_and_preserves_scan_layout(self):
        fields = [Namespace(name=name,offset=i*4,datatype=7,count=1) for i,name in enumerate("xyz")]
        points = np.array([[1.,0.,0.,12.], [0.,1.,0.,34.], [0.,0.,1.,17.],
                           [0.,-1.,0.,29.], [np.nan,0.,0.,56.]], dtype="<f4")
        msg = Namespace(header=Namespace(frame_id="left_mid360"),data=bytearray(points.tobytes()),
                        fields=fields,is_bigendian=False,height=1,width=len(points),point_step=16,is_dense=False)
        self.assertEqual(mask_lidar(msg, -math.pi/2, 90., 0.),(4,2))
        result = np.frombuffer(msg.data, dtype="<f4").reshape(-1,4)
        self.assertTrue(np.isnan(result[1:3,:3]).all())
        np.testing.assert_equal(result[:,3],points[:,3])
        np.testing.assert_equal(result[[0,3,4]],points[[0,3,4]])
        msg.is_bigendian = True
        with self.assertRaises(ValueError):
            mask_lidar(msg,0.,90.,30.)

    def test_startup_must_be_scored_before_the_blocker_disappears(self):
        trial = dict(boot_shadow=[225.,60.], prestart_max_cmd_mps=0.,
                     initial=dict(t=2.22,scan=2.1,trusted=True),
                     initial_error=dict(dt_s=-.004,xy_m=.015,yaw_deg=-.9))
        rec = dict(first=1.9, width=225.,centre=60., release="trusted",
                   trusted_stamp=2.22,trusted_scan=2.1,
                   samples=[[t,.001,.2,800,450] for t in [1.9,2.,2.1]])
        self.assertTrue(shadow_metrics(rec,trial)["ok"])
        for bad in (dict(release="timeout"),dict(trusted_scan=2.2),dict(centre=0.),
                    dict(samples=rec["samples"][:-1]+[[2.1,.01,.2,800,450]])):
            self.assertFalse(shadow_metrics({**rec,**bad},trial)["ok"])
        for bad in (dict(prestart_max_cmd_mps=.1),dict(initial_error=dict(dt_s=.01,xy_m=.25,yaw_deg=.1))):
            self.assertFalse(shadow_metrics(rec,{**trial,**bad})["ok"])

    def test_restart_intervals_only_follow_the_action_schedule(self):
        legs = [
            dict(name="north_entry", status="SUCCEEDED", finish=2., passed=False),
            dict(name="different", status="SUCCEEDED", start=2.7, finish=6.),
            dict(name="east_flat", status="SUCCEEDED", start=7., finish=8.),
            dict(name="east_bend", status="ABORTED", start=10.),
        ]
        self.assertEqual(list(boot_windows(legs, .8)), [
            ("north_entry", -1, 2., 2.7), ("east_flat", 1, 8., 8.8)])
        self.assertEqual(list(boot_windows(legs, .8, None)), [
            ("north_entry", 0, 2., 2.7), ("different", 0, 6., 6.8), ("east_flat", 0, 8., 8.8)])
        legs[1]["start"] = 1.
        with self.assertRaises(ValueError):
            list(boot_windows(legs, .8))

    def test_route_half_is_fixed_before_the_run_even_for_repeated_names(self):
        route = [['repeat', -1., 2.], ['repeat', 1., 0.], ['centre', -.3, 0.],
                 ['edge', .30, 0.], ['later', 3., 2.]]
        hints = route_halves(route, .30)
        self.assertEqual([s for _, s in hints], [-1, 1, 0, 0, 1])
        legs = [dict(name=n, status="SUCCEEDED", finish=i+1., start=i+.9,
                     passed=False, final_position=[-9., 2.]) for i, (n, _) in enumerate(hints[:4])]
        self.assertEqual([w[1] for w in boot_windows(legs, .8, None, declared=hints)], [-1, 1, 0, 0])
        for wrong in [hints[:3], list(reversed(hints))]:
            with self.assertRaises(ValueError):
                list(boot_windows(legs, .8, None, declared=wrong))
        with self.assertRaises(ValueError):
            list(boot_windows(legs, .8, declared=hints))
        with self.assertRaises(ValueError):
            route_halves([['x', float('nan')]], .30)

    def test_restart_distinguishes_a_refusal_from_missing_reference(self):
        wait = dict(t=1., trusted=False, acquisitions=1, full_scan=False, reason="VERIFY_BOOT")
        self.assertEqual(boot_grade([wait], .6)["state"], "rejected")
        fix = dict(wait, t=1.1, trusted=True, pose=[0., 0., 0., 0.])
        self.assertEqual(boot_grade([wait, fix], .6)["state"], "unscored")
        fix.update(error_m=.014, yaw_error_deg=1.)
        good = boot_grade([wait, fix], .6)
        self.assertEqual(good["state"], "accurate")
        self.assertAlmostEqual(good["first_s"], .5)
        self.assertEqual(boot_grade([fix, dict(fix, error_m=.151)], .6)["state"], "incorrect")
        self.assertEqual(boot_grade([dict(fix, yaw_error_deg=-5.)], .6)["state"], "incorrect")

    def test_restart_excludes_the_exact_end_of_the_observation_window(self):
        legs = [dict(name="north_entry", status="SUCCEEDED", finish=137.4)]
        self.assertEqual(list(boot_windows(legs, .8)), [("north_entry", -1, 137.4, 138.2)])

    def test_groups_and_accounting(self):
        self.assertEqual(conditions([120, 0, 120], [80, 0, 0]), [(0, 0), (120, 0), (120, 80)])
        for widths, phases in [([360], [10]), ([20], []), ([-1], [0])]:
            with self.assertRaises(ValueError):
                conditions(widths, phases)
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/"trace.csv"
            path.write_text("ros_s,x_m,y_m,yaw\n0,1,0,3.14\n.04,1,0,-3.14\n.2,1,0,-3.14\n")
            row = dict(ok=True, pose=[1., 0., 0., -np.pi])
            results = score(np.array([0., .01, .02, .1, .3]),
                            [row, dict(row, ok=False), dict(row, pose=[0., 0., 0., 0.]), row, row],
                            path)
        groups = summarize_masks([dict(results, side=i, removed_deg=0) for i in [-1, 1, 0]])
        self.assertEqual(groups["unknown_side"]["scored"], 3)
        self.assertEqual([groups["0"][k] for k in ["queries", "scored", "accepted", "rejected",
                                                     "accurate_15cm_5deg", "incorrect_accepts"]],
                         [10, 6, 4, 2, 2, 2])
        self.assertEqual(groups["0"]["max_m"], 1.)

    def test_holdout_and_mask(self):
        with tempfile.TemporaryDirectory() as temp:
            trial = Path(temp)
            (trial/"survey").mkdir()
            path = trial/"survey/observations.bin"
            points = np.array([[1, 0, 0], [1, 2, 3], [-1, 0, 0]], dtype="<f4")
            with path.open("wb") as file:
                file.write(b"RM27SV01")
                for t in range(5):
                    file.write(struct.pack("<12d", t, 3, 15, 88, 1, 0, 0, 1, 0, .8, 0, 0))
                    file.write(points.tobytes())
            digest = sha(path)
            meta = trial/"terrain.json"
            meta.write_text(json.dumps(dict(assets={}, observations=digest)))
            (trial/"trial.json").write_text(json.dumps(dict(observations=digest,
                legs=[dict(name="first", start=1, finish=4, status="SUCCEEDED")])))
            with self.assertRaisesRegex(ValueError, "Hold"):
                validated_source(trial, trial)
            meta.write_text(json.dumps(dict(assets={})))
            self.assertEqual(validated_source(trial, trial), (path, digest))
            opt = Namespace(trial=trial, legs=["first"], samples=2, begin=0, end=5, side=-1,
                            tilt=True, occlude=60, occlusion_phase=0)
            frames = select(path, opt)
            self.assertEqual([i for i, _, _ in frames], [0, 3])
            times, data = encode(frames, opt)
            np.testing.assert_array_equal(times, [1, 4])
            # The second mask uses the original index 3, rotating by 3*0.517 rad.
            for offset, visible in [(0, [1, 2]), (72, [0, 2])]:
                self.assertEqual(struct.unpack_from("<6d", data, offset), (2, .8, -1, 0, 0, 1))
                self.assertEqual(data[offset+48:offset+72], points[visible].tobytes())
            path.write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "Survey digest"):
                validated_source(trial, trial)


class EvaluationChecks(unittest.TestCase):
    def test_extended_hold_is_separate_and_rejects_creep_gaps_and_heading_drift(self):
        protocol = dict(max_error_m=.30,stop_below_mps=.05)
        target = ["hill",1.,2.,-np.pi+.01]
        rows = [(i*.02,1.,2.,np.pi-.01,.002) for i in range(301)]
        grade_hold = lambda data: hold_metrics(data,target,6.,protocol)
        good = grade_hold(rows)
        self.assertTrue(good["ok"])
        self.assertAlmostEqual(good["peak_yaw_deg"],math.degrees(.02))
        for field,value in [(1,1.035),(2,1.95),(3,np.pi-.07),(4,.06),(4,np.nan)]:
            bad = [list(r) for r in rows]
            bad[44][field] = value
            self.assertFalse(grade_hold(bad)["ok"])
        self.assertFalse(grade_hold(rows[::6])["ok"])
        self.assertFalse(grade_hold(rows[:-4])["ok"])
        spec = dict(route=[target],legs=[dict(name="hill",passed=True)],hold_seconds=6.,
                    nav_exit=0,sim_exit=0)
        verdict = checks(spec,[],{"hill"})
        self.assertTrue(verdict["route_stopped"])
        self.assertFalse(verdict["evaluation_passed"])
        spec["hold_result"] = good
        self.assertTrue(checks(spec,[],{"hill"})["evaluation_passed"])

    def test_two_passages_in_one_leg_are_matched_by_gate_and_interval(self):
        legs = [dict(name="west", start=0., finish=12.), dict(name="east", start=13., finish=19.)]
        gates = [dict(name="west", gate=1), dict(name="west", gate=4), dict(name="east", gate=1)]
        first = dict(gate=4, start=2., end=5.)
        second = dict(gate=1, start=7., end=10.)
        last = dict(gate=1, start=14., end=18.)
        self.assertEqual(match_visits(legs, gates, [first, second, last]), [second, first, last])
        self.assertIsNone(match_visits(legs, gates, [first, second, second]))
        self.assertIsNone(match_visits(legs, gates, [first, second, dict(last, end=22.)]))

    def test_full_evidence_keeps_gaps_and_contacts_distinct_from_protocol_results(self):
        run = dict(evaluation_passed=True, startup_cmd=0.)
        legs = [dict(name="stop", truth_n=50)]
        sample = dict(name="stop", samples=50, body=dict(m=.007, touch_samples=0))
        mesh = dict(samples=50, missing=0, legs=[sample], closed=True)
        enc = dict(samples=1000, passages=[])
        def check(m=mesh, e=enc):
            return summarize(run, legs, [], m, e)["full_verified"]
        self.assertTrue(check())
        self.assertFalse(check(dict(mesh, missing=1)))
        self.assertFalse(check(None))
        self.assertFalse(check(e=None))
        self.assertFalse(check(dict(mesh, legs=[dict(sample, body=dict(m=0., touch_samples=1))])))
        self.assertTrue(run["evaluation_passed"])

    def test_wheel_and_roof_clearances_are_required_at_the_correct_gate(self):
        run = dict(evaluation_passed=True, startup_cmd=0.)
        legs = [dict(name="slope", truth_n=50, start=0., finish=12.)]
        gates = [dict(name="slope", gate=3)]
        enc = dict(samples=1000, passages=[dict(gate=3, start=2., end=9.,
                                               measured_envelope_verified=True)])
        body = dict(m=.006, touch_samples=0)
        passage = dict(gate=3, samples=35, missing=0, roof=body,
                       side=dict(m=.09, part="wheel_1", touch_samples=0))
        def check(record):
            leg = dict(name="slope", samples=50, body=body, passages=[record])
            return summarize(run, legs, gates, dict(samples=50, missing=0, legs=[leg], closed=True), enc)
        self.assertTrue(check(passage)["full_verified"])
        self.assertEqual(check(passage)["roof_min_m"], .006)
        self.assertEqual(passage_metrics(passage)["side_part"], "wheel_1")
        for change in [dict(gate=2), dict(missing=1), dict(roof=None), dict(side=None),
                       dict(side=dict(m=0., touch_samples=1)), dict(roof=dict(m=.006, touch_samples=1))]:
            self.assertFalse(check(dict(passage, **change))["full_verified"])

    def test_base_tilt_and_turret_angle_are_not_interchangeable(self):
        header = "leg,ros_s,x_m,y_m,z_m,yaw,qx,qy,qz,qw,speed,joint_yaw,joint_roll,joint_dt\n"
        a = math.radians(3.)
        sample = f"ramp,2,0,0,.101,0,0,{math.sin(a)},0,{math.cos(a)},.613,.009,.02,0\n"
        missing = sample.replace(".02,0\n", ".02,.040\n")
        data = cad_observations((header + sample + missing).encode(), [])[-1]
        np.testing.assert_allclose(data[0], [0., 6., .101, .613, .009, .02])
        self.assertTrue(np.isnan(data[1]).all())

    def test_random_targets_are_continuous_repeatable_and_independent_of_plans(self):
        grid = np.zeros((100, 240, 4))
        grid[:, :, 1] = 5.
        grid[45:55, :, 1] = .25
        origin, res = [-5., -2.], .05
        route = sample_goals(grid, origin, res, 19, 12)
        self.assertEqual(route, sample_goals(grid, origin, res, 19, 12))
        self.assertEqual(route[:4], sample_goals(grid, origin, res, 19, 4))
        self.assertNotEqual(route, sample_goals(grid, origin, res, 20, 12))
        across = sample_goals(grid, origin, res, 19, 12, cross_field=True)
        self.assertEqual(across[:3], sample_goals(grid, origin, res, 19, 3, cross_field=True))
        for i, (_, x, _, _) in enumerate(across):
            fraction = (x-origin[0])/(grid.shape[1]*res)
            self.assertTrue(fraction < .35 if i % 2 else fraction > .65)
        self.assertLess((route[0][1]-origin[0])/(grid.shape[1]*res), .35)
        for _, x, y, angle in route:
            v = (y-origin[1])/res
            self.assertTrue(v < 38 or v > 62)
            self.assertGreater(abs(angle), 0)
            self.assertLessEqual(abs(angle), np.pi)
            self.assertFalse(float((x-origin[0])/res).is_integer())
        with self.assertRaises(ValueError):
            sample_goals(grid, origin, res, 19, 0)

    def test_a_stopped_robot_can_still_have_collided(self):
        actor = dict(min_gap_m=.3, coverage=.99, matched=4)
        fleet = dict(vehicles=[actor, dict(actor)])
        trial = dict(legs=[dict(name="cross", passed=True, actor=fleet)], route=[[]],
                     sim_exit=0, nav_exit=0, actor="traffic")
        self.assertTrue(checks(trial, [], {"cross"})["evaluation_passed"])
        for code in (None, 1, -15):
            failed = dict(trial, helper_exits={"actor.log": code})
            self.assertFalse(checks(failed, [], {"cross"})["evaluation_passed"])
        trial["helper_exits"] = {"actor.log": 0}
        for patch in [dict(min_gap_m=-.01), dict(coverage=.94), dict(matched=0),
                      dict(overlap_samples=1), dict(min_gap_m=float("nan"))]:
            fleet["vehicles"][1] = dict(actor, **patch)
            result = checks(trial, [], {"cross"})
            self.assertTrue(result["route_stopped"])
            self.assertFalse(result["avoidance_passed"])
            self.assertFalse(result["evaluation_passed"])
        self.assertFalse(vehicle_passed({}))
        self.assertFalse(vehicle_passed({"vehicles": []}))

    def test_fleet_has_one_detection_history_across_legs(self):
        actor = dict(min_gap_m=.31, coverage=1., matched=11)
        fleet = dict(vehicles=[actor, dict(actor)])
        trial = dict(legs=[dict(name=k, passed=True) for k in ("west","east")],
                     route=[[],[]], sim_exit=0, nav_exit=0, actor="patrol", actor_result=fleet)
        self.assertTrue(checks(trial, [], {"west", "east"})["evaluation_passed"])
        fleet["vehicles"][1]["matched"]=0
        self.assertFalse(checks(trial, [], {"west", "east"})["evaluation_passed"])

    def test_missing_or_failed_passage_evidence_cannot_pass(self):
        trial = dict(legs=[dict(name="exit", passed=True, passages=[{}])], route=[[]],
                     sim_exit=0, nav_exit=0)
        good = [dict(corridor_confirmed=True)]
        self.assertTrue(checks(trial, good, {"exit"})["evaluation_passed"])
        self.assertFalse(checks(trial, [], {"exit"})["evaluation_passed"])
        self.assertFalse(checks(trial, good, set())["evaluation_passed"])
        for delta in [dict(interrupted="SIGTERM"), dict(sim_exit=-15), dict(route=[[],[]]),
                      dict(forced_shutdown=["Gazebo server"]),
                      dict(drop=["all", "DRIVE", "1.5"])]:
            self.assertFalse(checks(dict(trial, **delta), good, {"exit"})["evaluation_passed"])
        self.assertFalse(checks(trial, [dict(corridor_confirmed=False)],
                                {"exit"})["evaluation_passed"])


class EncoderHistory(unittest.TestCase):
    def test_upright_transit_covers_the_entire_hold_and_ends_at_replanning(self):
        rows = [dict(phase=p,t=i*.10) for i,p in enumerate(("ORIENT","NARROW","NARROW","PLAN"))]
        first, = upright_windows(rows)
        self.assertAlmostEqual(first[0],.10)
        self.assertAlmostEqual(first[1],.30)
        self.assertTrue(first[2])
        j = np.zeros((305,5))
        j[:,0] = np.arange(len(j))*.001
        j[:,2] = np.pi/2
        self.assertTrue(inspect_upright(j,*first)["verified"])
        self.assertFalse(inspect_upright(j[::9],*first)["verified"])
        self.assertFalse(inspect_upright(j,*next(upright_windows(rows[:-1])))["verified"])
        j[145,1] = .027
        self.assertFalse(inspect_upright(j,*first)["verified"])
        j[145,1] = 0.
        j[150,2] -= .026
        self.assertFalse(inspect_upright(j,*first)["verified"])

    def test_folded_adjustment_before_crossing_is_covered(self):
        stages = ["FOLD", "FOLD", "FOLD", "CROSS", "RAISE"]
        rows = [dict(phase=k, gate=3, t=i, cmd=(0., .12 if i == 1 else 0., 0.))
                for i, k in enumerate(stages)]
        self.assertEqual(list(windows(rows)), [(3, 1, 4, True)])
        self.assertEqual(list(windows(rows[:3])), [(3, 1, 2, False)])
        rows[-1]["gate"] = 2
        self.assertEqual(list(windows(rows)), [(3, 1, 4, False)])

    def test_separate_traversals_and_missing_exit(self):
        events = [("CROSS", 2), ("CROSS", 2), ("RAISE", 2), ("DRIVE", -1),
                  ("CROSS", 2), ("CROSS", 4), ("CROSS", 4)]
        rows = [dict(phase=p, gate=g, t=i) for i, (p, g) in enumerate(events)]
        self.assertEqual(list(windows(rows)),
                         [(2, 0, 2, True), (2, 4, 5, False), (4, 5, 6, False)])
        self.assertEqual(list(windows([])), [])

    def test_unobserved_gaps_and_sub_tick_excursions(self):
        data = np.zeros((16, 5))
        data[:, 0] = np.arange(16) / 1000
        data[:, 1] = 2 * np.pi
        data[1, 4] = -0.9
        data[5, 4] = 0.9
        def check(samples):
            return inspect_interval(samples, 1, 0., 0.016, True)
        observed = check(data)
        self.assertTrue(observed["measured_envelope_verified"])
        self.assertEqual(observed["predicted_through_stop"], 1)
        self.assertEqual(observed["opening_warnings"], 1)
        self.assertFalse(check(data[::8])["measured_envelope_verified"])
        self.assertFalse(check(data[::-1])["measured_envelope_verified"])
        self.assertFalse(check(data[:0])["measured_envelope_verified"])
        data[6, 2] = 0.018
        self.assertFalse(check(data)["measured_envelope_verified"])
        self.assertEqual(check(data)["first_violation_s"], 0.006)

    def test_encoder_threshold_and_distinct_violation_groups(self):
        data = np.zeros((13, 5))
        data[:, 0] = np.arange(13) / 1000
        data[3:6, 1] = [.025, -.025, .027]
        data[4, 2] = -.004
        data[7:10, 2] = .017
        data[10, 1] = np.nextafter(.025, 0.)
        data[11:, 1] = [-2*np.pi, 2*np.pi]
        audit = inspect_interval(data, 2, 0., .013, True)
        self.assertEqual(audit["out_of_envelope"], 6)
        self.assertEqual(audit["yaw_violations"], 3)
        self.assertEqual(audit["roll_violations"], 4)
        self.assertEqual(audit["violation_groups"], 2)
        self.assertEqual(audit["longest_violation_samples"], 3)
        self.assertEqual(audit["peak_yaw_time_s"], .005)
        data[9:, 0] += .01
        self.assertEqual(inspect_interval(data, 2, 0., .023, True)["violation_groups"], 3)

    def test_original_encoder_stream_is_separate_and_checked(self):
        with tempfile.TemporaryDirectory() as temp:
            p = Path(temp)/"observer_joints.bin"
            x = struct.pack("<5d", .2, .001, .002, .003, .004)
            y = struct.pack("<5d", .201, .002, .003, .004, .005)
            p.write_bytes(b"RM27ENC1"+x+y)
            expected = sha(p)
            self.assertEqual(observed_joints(p, expected).shape, (2, 5))
            for bad in [b"RM27IN01"+x+y, b"RM27ENC1"+x+y[:-1], b"RM27ENC1"+x+x]:
                p.write_bytes(bad)
                with self.assertRaises(ValueError):
                    observed_joints(p, expected)
                with self.assertRaises(ValueError):
                    observed_joints(p, sha(p))

    def test_compact_observer_does_not_hide_a_missing_journal(self):
        with tempfile.TemporaryDirectory() as work:
            d = Path(work)
            path = d/"observer_joints.bin"
            path.write_bytes(b"RM27ENC1"+b"".join(struct.pack("<5d",i*.001,0.,0.,0.,0.) for i in range(110)))
            status = [dict(phase="CROSS",gate=1,t=.002), dict(phase="RAISE",gate=1,t=.102)]
            (d/"status.jsonl").write_text("".join(json.dumps(s)+"\n" for s in status))
            trial = dict(cad=True,encoder_only=True,code="variant",observer_joints=sha(path))
            (d/"trial.json").write_text(json.dumps(trial))
            report = hinge_audit(d)
            self.assertEqual(report["encoder_source"],"observer")
            self.assertIsNone(report["journal"])
            self.assertTrue(report["passages"][0]["measured_envelope_verified"])
            self.assertNotIn("navigation_samples",report["passages"][0])
            for key,value in [("journal","recorded"),("cad",False),("encoder_only",False),
                              ("observer_joints",None),("observer_joints","bad")]:
                (d/"trial.json").write_text(json.dumps({**trial,key:value}))
                with self.assertRaises(ValueError):
                    hinge_audit(d)

    def test_truncated_and_malformed_journal(self):
        with tempfile.TemporaryDirectory() as work:
            path = Path(work) / "sensors.bin"
            joint = b"j" + struct.pack("<5d", 1, 2, 3, 4, 5)
            scan = b"s" + struct.pack("<2d", 1., 2.) + bytes(24)
            good = b"RM27IN01i" + bytes(56) + scan + joint
            path.write_bytes(good)
            self.assertEqual(list(encoder_samples(path)), [(1, 2, 3, 4, 5)])
            for suffix in [b"j", b"a", b"i", scan[:-1], b"x", b"s" + struct.pack("<2d",1,-1)]:
                path.write_bytes(good + suffix)
                with self.assertRaises(ValueError):
                    list(encoder_samples(path))


class TransportScoring(unittest.TestCase):
    def test_gap_requires_interruption_evidence_and_an_upright_hold(self):
        trial = dict(route=[["bay",0.,0.]], legs=[dict(name="bay",passed=True)],
                     sim_exit=0, nav_exit=0, cancel_in_gap=True)
        verdict = lambda: checks(trial, [], {"bay"})["evaluation_passed"]
        self.assertFalse(verdict())
        trial["interruption"] = dict(phase="NARROW", stop_samples=8, zero_cmd=True,
                                     stayed_upright=True, secured=True)
        self.assertTrue(verdict())
        trial["interruption"]["secured"] = False
        self.assertFalse(verdict())
        state = dict(phase="NARROW", trusted=True, cmd=[.5,.0,.0], left=.47)
        self.assertTrue(eligible(state, "NARROW"))
        self.assertFalse(eligible(dict(state, left=.12), "NARROW"))
        event = dict(start=3., count=11, resumed=4., phase="NARROW")
        rows = [dict(phase="NARROW", trusted=ok, t=t, roll=np.pi/2, spinning=False, cmd=[0.]*3)
                for t,ok in [(3.15,False),(3.65,False),(4.24,True)]]
        commands = [(3.44,0.,0.,0.)]
        self.assertTrue(grade(event,rows,commands)["ok"])
        rows[1]["roll"] = .5
        self.assertFalse(grade(event,rows,commands)["ok"])

    def test_braking_uses_motion_and_independent_encoders(self):
        a = np.zeros((31, 10))
        a[:, 0] = 1.0 + np.arange(len(a))*.02
        a[:, 1] = np.minimum(.19, a[:,0]-1.0)
        a[:10, 5] = 1.
        a[:, 7] = 2*np.pi+.02
        a[:, 8] = .004
        a[:, 9] = .001
        event = dict(start=1., held=1.06, recovered=1.6, phase="CROSS")
        stats = braking({"leg": a}, event)
        self.assertAlmostEqual(stats["brake_settled_s"],.20)
        self.assertAlmostEqual(stats["brake_peak_displacement_m"],.19)
        self.assertTrue(stats["outage_joints_confirmed"])
        a[3, 7] = .026
        self.assertFalse(braking({"leg": a}, event)["outage_joints_confirmed"])
        a[3, 7] = np.nan
        self.assertFalse(sampled_joints(a)["joints_confirmed"])
        self.assertEqual(sampled_joints(a[:, :7]), {})
        self.assertEqual(braking({"leg": a[::4]}, event), {})

    def test_actual_zero_commands_are_required_during_loss(self):
        record = dict(start=3.0, count=12, resumed=4.2, phase="CROSS")
        rows = [
            dict(t=t, trusted=trusted, phase="CROSS", locked=True, gate_along=-0.31,
                 cmd=[0.,0.,0.], spinning=False, ack_up=False)
            for t, trusted in [(2.9, True), (3.28, False), (3.6, False), (4.42, True)]
        ]
        self.assertTrue(eligible(rows[0], "CROSS"))
        self.assertFalse(eligible(rows[1], "CROSS"))
        commands = [(3.43,0.,0.,0.), (4.27,0.,0.,0.)]
        self.assertTrue(grade(record, rows, commands)["ok"])
        self.assertFalse(grade(record, rows, [])["ok"])
        self.assertFalse(grade(record, rows[:-1], commands)["ok"])
        self.assertFalse(grade(record, rows, commands+[(3.9,.05,0.,0.)])["ok"])
        links = channels("all")
        self.assertEqual({u for u, _ in links.values()}, {"/livox/imu", "/velodyne_points", "/joint_states"})
        self.assertEqual(len({v for _, v in links.values()}), 3)
        record.update(stream="all", missed=dict.fromkeys(links, 1), restored=dict.fromkeys(links, 4.2))
        self.assertTrue(grade(record, rows, commands)["ok"])
        record["missed"]["imu"] = 0
        self.assertFalse(grade(record, rows, commands)["ok"])
        record["missed"]["imu"] = 31
        del record["restored"]["joints"]
        self.assertFalse(grade(record, rows, commands)["ok"])
        record["restored"]["joints"] = 4.2
        rows[2]["spinning"] = True
        self.assertFalse(grade(record, rows, commands)["ok"])


class PlanarEnvelope(unittest.TestCase):
    def test_joint_extremum_can_be_interior_with_both_pivot_signs(self):
        for sign in (-1, 1):
            pivot = [.05, sign*.02, .3]
            link = [[.15, sign*.12, sign*.16]]
            self.assertAlmostEqual(moving_radius(link, pivot), math.hypot(.20, .22))
            self.assertAlmostEqual(moving_radius(link, pivot, 0., 0.), math.hypot(.20, .14))
            self.assertAlmostEqual(moving_radius(link, pivot, 0., math.pi/6),
                                   math.hypot(.20, .1+.12*math.cos(math.pi/6)))
        with self.assertRaises(ValueError):
            moving_radius(link, pivot, 1., 0.)

    def test_every_knot_and_radius_require_padding(self):
        pivot = np.zeros(3)
        meshes = [np.zeros((1, 3)) for _ in PARTS]
        meshes[PARTS.index("wheel_1")][0] = [-.15, .20, .04]
        meshes[PARTS.index("roll_body")][0] = [.0, -.12, -.16]
        model = dict(radius=.253, knots=[[0., .203], [.5, .279], [1., .354]])
        self.assertTrue(certificate(model, pivot, meshes)["verified"])
        self.assertFalse(certificate(dict(model, radius=.251), pivot, meshes)["verified"])
        model["knots"][1][1] = .276
        self.assertFalse(certificate(model, pivot, meshes)["verified"])
        meshes[PARTS.index("yaw_sensors")][0] = [.26, 0., 0.]
        self.assertAlmostEqual(certificate(model, pivot, meshes)["moving_radius_m"], .26)
        for knots in ([], [[0., .20], [0., .26], [1., .35]], [[0., .2], [.9, .35]],
                      [[0., .2], [1., float("nan")]]):
            with self.assertRaises(ValueError):
                certificate(dict(model, knots=knots), pivot, meshes)
        with self.assertRaises(ValueError):
            certificate(model, pivot, meshes[1:])
        meshes[-1][0, 2] = float("nan")
        with self.assertRaises(ValueError):
            certificate(model, pivot, meshes)


class MeshScoring(unittest.TestCase):
    def test_outer_boundaries_are_separate_world_models(self):
        models = "".join(
            f"<model name='boundary_{name}'><static>1</static><link>"
            f"<pose>{i} -2 1 0 0 0</pose><collision><geometry>"
            "<box><size>.2 8 2</size></box></geometry></collision></link></model>"
            for i,name in enumerate(("front","back","left","right")))
        doc = xml.fromstring(f"<sdf><world>{models}</world></sdf>")
        result = dict(boundary_boxes(doc))
        self.assertEqual(len(result),4)
        np.testing.assert_allclose(result["boundary_back"].min(axis=0), [.9,-6,0])
        np.testing.assert_allclose(result["boundary_back"].max(axis=0), [1.1,2,2])
        link = doc.find(".//link")
        link.find("pose").text="0 0 0 0 0 .12"
        with self.assertRaises(ValueError):
            list(boundary_boxes(doc))
        with self.assertRaises(ValueError):
            list(boundary_boxes(xml.fromstring("<sdf><world/></sdf>")))

    def test_requested_perimeter_is_signed_at_the_requested_yaw(self):
        walls = {str((a, s)): box([.2, 3., 4.] if a == 0 else [3., .2, 4.])
                 + 1.1*s*np.eye(3)[a] for a in (0, 1) for s in (-1, 1)}
        parts = [box([.6, .2, .1]) if p.startswith("chassis_") else box([.1]*3)
                 for p in PARTS]
        # The moving turret has its own independent sampled CAD checks.
        parts[PARTS.index("yaw_body")] = box([2.]*3)
        model = perimeter_model(walls, parts)
        self.assertAlmostEqual(requested_perimeter(model, ["x", .8, 0.])["margin_m"], -.1)
        turned = requested_perimeter(model, ["x", .8, 0., np.pi/2])
        self.assertAlmostEqual(turned["margin_m"], .1)
        self.assertEqual(turned["field"], "(0, 1)")
        self.assertAlmostEqual(requested_perimeter(model, ["y", 0., -.8, np.pi/2])["margin_m"], -.1)
        with self.assertRaises(ValueError):
            perimeter_model({}, parts)

    def test_level_diagnostic_keeps_gate_identity_and_skips_inclines(self):
        header = "leg,ros_s,x_m,y_m,z_m,yaw,qx,qy,qz,qw,speed,joint_yaw,joint_roll,joint_dt\n"
        rows = []
        for t, x, pitch in [(1., 0., 0.), (2., 3., 0.), (3., 3., .03), (4., 3., 0.)]:
            rows.append(f"r,{t},{x},0,.08,0,0,{math.sin(pitch/2)},0,{math.cos(pitch/2)},0,0,1.57,0\n")
        opening = (np.zeros(2), np.array([1.,0.]), np.array([0.,1.]), .4, .8, .4, .5)
        _, _, ids, valid, payload, _ = cad_observations(
            (header + "".join(rows)).encode(), [opening], [(4., 4.1, True)])
        self.assertTrue(valid.all())
        np.testing.assert_array_equal(ids, [1,0,0,UPRIGHT])
        self.assertEqual([flags for *_, flags in struct.iter_unpack("<9dI",payload)],
                         [1,UPRIGHT,0,UPRIGHT])

    def test_upright_gap_checks_wheels_against_walls_but_allows_ground_contact(self):
        payload = bytearray(struct.pack("<III3d",0x52323743,2,2,0.,0.,0.))
        def add(center, size):
            vertices = box(size) + center
            payload.extend(struct.pack("<III",len(vertices)//3,0,0))
            payload.extend(vertices.astype("<f8").tobytes())
        add([0,0,-.03],[2,2,.06])
        add([0,.29,.1],[1,.02,.2])
        for i in range(9):
            add([0,0,0] if i<5 else [0,.24,-.07],[.02]*3)
        for y in (0.,.04):
            payload.extend(struct.pack("<9dI",0.,y,.08,0.,0.,0.,1.,0.,np.pi/2,UPRIGHT))
        out = subprocess.check_output([ROOT/".work/clearance"],input=payload)
        samples = np.frombuffer(out,dtype="<f8").reshape(-1,3,3)
        self.assertAlmostEqual(samples[0,2,0],.03)
        self.assertGreaterEqual(samples[0,2,2],5.)
        self.assertEqual(samples[1,2,0],0.)

    def test_known_distances_including_rotation_and_wheel_contact(self):
        kernel = ROOT/".work/clearance"
        data = bytearray(struct.pack("<III3d", 0x52323743, 3, 4, 0., 0., 0.))

        def add(center, size, top=0, rail=0):
            vertices = box(size) + center
            data.extend(struct.pack("<III", len(vertices)//3, top, rail))
            data.extend(vertices.astype("<f8").tobytes())

        add([0,0,-.05], [1,1,.1])
        add([0,0,.31], [1,1,.02], top=1)
        add([0,.26,.15], [1,.02,.30], rail=1)
        add([0,0,0], [.2,.2,.2])
        for i in range(1,9):
            # A protruding scanner and wheels touching the floor. The
            # wheels count against the jamb but not against the floor.
            p = [.18,0,0] if i==3 else ([0,.14,-.13] if i>=5 else [0,0,0])
            add(p, [.02,.02,.02])
        for z,yaw in [(.14,0.),(.14,math.pi/2),(.205,0.),(.14,0.)]:
            data.extend(struct.pack("<9dI",0.,0.,z,0.,0.,0.,1.,yaw,0.,1))
        result = subprocess.run([kernel],input=data,stdout=subprocess.PIPE,check=True)
        values = np.frombuffer(result.stdout,dtype="<f8").reshape(-1,3,3)
        np.testing.assert_allclose(values[0,:,0], [.04,.06,.10], atol=1.e-7)
        self.assertGreaterEqual(values[0,2,2], 5)
        self.assertAlmostEqual(values[1,2,0], .06)
        self.assertEqual(values[1,2,2], 3)
        self.assertEqual(values[2,1,0], 0.)
        np.testing.assert_array_equal(values[3], values[0])
        truncated = subprocess.run([kernel],input=data[:-1],capture_output=True)
        self.assertNotEqual(truncated.returncode,0)


class CorridorScoring(unittest.TestCase):
    def setUp(self):
        self.axis = np.array([1.0, 0.0])
        self.center = np.zeros(2)
        self.opening = (self.center, self.axis, np.array([0.0, 1.0]), 0.30, 0.80, 1.55, 0.70)

    def test_reference_follows_paired_walls_over_a_grade(self):
        points = []
        for i in range(-44, 44):
            x = 0.05 * (i + 0.5)
            z = 0.14 * np.clip(x + 0.4, 0.0, 1.0)
            points.append((x, 0.0, z))
            for side in (-1, 1):
                if side == 1 and (i < -31 or i >= 14):
                    continue
                points.extend((x, 0.4 * side, h + z) for h in (0.075, 0.16, 0.20))
        ends = wall_ends(np.asarray(points), self.center, self.axis, 0.8, 0.3)
        np.testing.assert_allclose(ends, (1.55, 0.7))

    def sample(self, direction, fold=0.12, up=4.84):
        t = np.arange(0.0, 5.0, 0.02)
        trace = np.zeros((len(t), 7))
        trace[:, 0] = t
        trace[:, 1] = direction * (t - 2.5)
        trace[:, 4] = 0.0 if direction > 0.0 else math.pi
        trace[:, 5] = 1.0
        rows = []
        for time in t[::4]:
            phase = "FOLD" if time < 0.32 else ("CROSS" if time < up else "RAISE")
            raised = phase == "RAISE"
            rows.append(
                dict(
                    gate=0,
                    phase=phase,
                    t=time,
                    ack_up=raised,
                    ack=up if raised else fold,
                    spinning=False,
                    locked=not raised,
                    cmd=(1.0 if phase == "CROSS" else 0.0, 0.0, 0.0),
                )
            )
        return rows, trace

    def evaluate(self, rows, trace):
        g = dict(
            gate=0, axis_fallback=False, received_fold=True, locked_in_motion=True, raised=True
        )
        g.update(check_crossing(rows, trace, [self.opening], g))
        return {**g, **check_corridor(rows, trace, self.opening, g)}

    def test_adjustments_need_the_current_fold_and_measured_clearance(self):
        rows, trace = self.sample(1)
        item = rows[3]
        item.update(cmd=[0., -.11, 0.], folded=True, trusted=True)
        result = self.evaluate(rows, trace)
        self.assertTrue(result["corridor_confirmed"])
        self.assertEqual(result["trim_samples"], 1)
        self.assertGreater(result["trim_front_gap_m"], .3)
        for key, bad in [("ack", -.20), ("ack", .30), ("locked", False), ("trusted", False),
                         ("folded", False), ("spinning", True), ("cmd", [.8, 0., 0.])]:
            saved, item[key] = item[key], bad
            self.assertFalse(self.evaluate(rows, trace)["corridor_confirmed"])
            item[key] = saved

    def test_exit_shift_needs_room_for_the_turning_disk_and_independent_joint_lock(self):
        for direction in (1, -1):
            rows, trace = self.sample(direction)
            trace = np.column_stack((trace,np.zeros((len(trace),3))))
            item = next(x for x in rows if x["t"] >= 4.65)
            item.update(cmd=(0.,.18,0.), why="EXIT_CENTRE", trusted=True,
                        encoder_stamp=item["t"]-.002)
            result = self.evaluate(rows,trace)
            self.assertTrue(result["corridor_confirmed"])
            self.assertEqual(result["exit_shift_samples"],1)
            self.assertGreater(result["exit_shift_disk_gap_m"],.15)
            for key, bad in [("cmd",(.23,0.,0.)),("ack_up",True),("ack",-.1),
                             ("encoder_stamp",4.),("locked",False),("trusted",False)]:
                saved, item[key] = item[key], bad
                self.assertFalse(self.evaluate(rows,trace)["corridor_confirmed"])
                item[key] = saved
            self.assertFalse(self.evaluate(rows,trace[:,:7])["corridor_confirmed"])
            k = np.searchsorted(trace[:,0],item["t"])
            trace[k,8] = .04
            self.assertFalse(self.evaluate(rows,trace)["corridor_confirmed"])
            trace[k,8] = 0.
            trace[k,1] = direction*((.70 if direction>0 else 1.55)+.35)
            result = self.evaluate(rows,trace)
            self.assertFalse(result["corridor_confirmed"])
            self.assertLess(result["exit_shift_disk_gap_m"],0.)

    def test_exit_view_rejects_a_stale_lift_or_any_translation(self):
        rows, trace = self.sample(-1)
        item = rows[-1]
        self.assertEqual(item["phase"],"RAISE")
        item.update(cmd=(0.,0.,-1.7), roll=.7, trusted=True, encoder_stamp=item["t"]-.004)
        trace = np.column_stack((trace,np.zeros((len(trace),3))))
        trace[-8:,8] = .68
        result = self.evaluate(rows,trace)
        self.assertTrue(result["corridor_confirmed"])
        self.assertEqual(result["exit_turn_samples"],1)
        self.assertGreater(result["exit_turn_min_gap_m"],.2)
        for key,value in [("ack",.2),("ack_up",False),("trusted",False),
                          ("roll",.05),("cmd",(.01,0.,1.)),("encoder_stamp",4.5)]:
            saved, item[key] = item[key],value
            self.assertFalse(self.evaluate(rows,trace)["corridor_confirmed"])
            item[key] = saved
        trace[-8:,8] = .1
        self.assertFalse(self.evaluate(rows,trace)["corridor_confirmed"])

    def test_forward_and_reverse_include_front_and_rear(self):
        for direction in (1, -1):
            rows, trace = self.sample(direction)
            result = self.evaluate(rows, trace)
            self.assertTrue(result["corridor_confirmed"])
            self.assertGreater(result["wall_samples"], 2 * result["beam_samples"])
            self.assertGreater(result["fold_front_gap_m"], 0.4)
            self.assertGreater(result["raise_rear_gap_m"], 0.4)
            self.assertGreater(result["wall_min_margin_m"], 0.08)
            self.assertFalse(
                self.evaluate(*self.sample(direction, fold=1.58))["corridor_confirmed"]
            )
            self.assertFalse(self.evaluate(*self.sample(direction, up=3.44))["corridor_confirmed"])

    def test_beam_success_does_not_mask_wall_violation(self):
        for fault in ("autospin", "sweep", "idle", "lock", "yaw", "overlap", "missing"):
            rows, trace = self.sample(1)
            r = next(x for x in rows if x["t"] >= 1.2)
            if fault == "autospin":
                r["cmd"] = (1.0, 0.0, 2.4)
            elif fault == "sweep":
                r["spinning"] = True
            elif fault == "idle":
                r["phase"] = "DRIVE"
            elif fault == "lock":
                r["locked"] = False
            elif fault == "yaw":
                trace[60, 4] = 0.15
            elif fault == "overlap":
                trace[60, 2] = 0.093
            else:
                rows = [x for x in rows if not 1.0 < x["t"] < 1.5]
            grade = self.evaluate(rows, trace)
            self.assertTrue(grade["front_confirmed"], fault)
            self.assertFalse(grade["corridor_confirmed"], fault)

    def test_driving_beside_a_corridor_is_not_entry(self):
        _, trace = self.sample(1)
        trace[:, 2] = 0.85
        self.assertFalse(corridor_mask(trace, self.opening)[0].any())


class Registration(unittest.TestCase):
    def test_symmetry_estimates_translation_only_for_area_spanning_observations(self):
        rng = np.random.default_rng(63)
        primary = []
        for axis in (0, 1):
            for sign in (-1, 1):
                p = rng.uniform([.6, .6, .1], [4., 4., 1.8], size=(180, 3))
                p[:, axis] = sign * 4.5
                normal = np.zeros_like(p)
                normal[:, axis] = sign
                primary.append(np.column_stack((p, normal, np.ones(len(p)))))
        points = np.vstack(primary)
        mirror = points * [-1, -1, 1, -1, -1, 1, 1]
        center = np.array([.015, -.024])
        cloud = np.vstack((points, mirror))
        cloud[:, :2] += center
        recovered = symmetry(cloud, np.zeros(2), .018)
        np.testing.assert_allclose(recovered, center, atol=1e-6)
        self.assertIsNone(symmetry(cloud[cloud[:, 0] > 0], np.zeros(2), .018))
        self.assertIsNone(symmetry(cloud[np.abs(cloud[:, 3]) > .9], np.zeros(2), .018))

    def test_only_continuous_walls_on_both_axes_can_rotate_the_datum(self):
        rows = []
        angle = .002
        for axis in (0, 1):
            for offset in (-3., -1., 1., 3.):
                for x in np.linspace(-.9, .9, 41):
                    row = np.zeros(7)
                    row[axis] = offset + angle * x * (1 if axis else -1)
                    row[1-axis] = x
                    row[axis+3] = row[6] = 1.
                    rows.append(row)
        lines = wall_directions(np.array(rows))
        self.assertEqual(len(lines), 8)
        self.assertAlmostEqual(yaw_error(lines), angle)
        self.assertEqual(yaw_error(lines[lines[:, 1] == 0]), 0.)
        broken = np.array(rows)
        broken = broken[(np.abs(broken[:, 0]) > .3) & (np.abs(broken[:, 1]) > .3)]
        self.assertEqual(len(wall_directions(broken)), 0)

    def test_sparse_pose_constraints_cannot_pair_a_frame_with_itself(self):
        x, y = np.meshgrid(np.arange(35)*.07, np.arange(35)*.07)
        one = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
        xyz = np.vstack((one, one + [0., 0., .01]))
        frames = np.repeat([0, 1], len(one))
        stamps, origins = np.arange(2), np.zeros((2, 3))
        self.assertIsNone(linearize(xyz, frames*0, stamps, origins, 0))
        jac, residual = linearize(xyz, frames, stamps, origins, 0)
        self.assertGreater(len(residual), 1000)
        self.assertGreater(np.linalg.norm(residual), .01)
        # Moving both frames together leaves all pair factors unchanged.
        np.testing.assert_allclose(jac @ np.tile([0., 0., .1, 0., 0., 0.], 2), 0., atol=1e-8)


class Training(unittest.TestCase):
    def test_derivative_ignores_wall_heights_on_supported_level_floor(self):
        prior = np.zeros((15, 15, 4), np.float32)
        prior[..., 1:3] = (2., .14)
        prior[:, :5, :] = (.19, .02, .5, 1.)
        grid = prior.copy()
        grid[:, :5, 0] = -.08
        seen = np.zeros(prior.shape[:2], bool)
        seen[6:9, 7] = True
        slope, corrected = wall_gradients(prior, grid, seen, .05)
        self.assertTrue(corrected[7, 6])
        self.assertAlmostEqual(slope[7, 6], 0., places=6)
        self.assertFalse(np.any(corrected[:, :5]))
        self.assertFalse(np.any(corrected[:, 7:]))
        np.testing.assert_array_equal(slope[~corrected], grid[..., 2][~corrected])
        transposed, mask = wall_gradients(prior.swapaxes(0, 1), grid.swapaxes(0, 1), seen.T, .05)
        np.testing.assert_array_equal(mask, corrected.T)
        np.testing.assert_allclose(transposed, slope.T, atol=1.e-6)
        seen[6, 7] = False
        self.assertFalse(wall_gradients(prior, grid, seen, .05)[1].any())

    def test_wall_derivative_requires_open_floor_and_agreement_across_maps(self):
        flat = np.zeros((15, 15, 4), np.float32)
        flat[..., 1:3] = (2., .13)
        flat[:, :5, :] = (.22, .02, .3, 1.)
        seen = np.ones(flat.shape[:2], bool)
        def allowed(before, grid):
            return wall_gradients(before, grid, seen, .05)[1][7, 6]
        self.assertTrue(allowed(flat, flat))
        for field, value in [(0, .020), (0, np.nan), (1, .24), (3, 1.)]:
            altered = flat.copy()
            altered[7, 6, field] = value
            self.assertFalse(allowed(altered, flat))
            self.assertFalse(allowed(flat, altered))
        for value in [.081, .19]:
            steep = flat.copy()
            steep[7, 6, 2] = value
            self.assertFalse(allowed(flat, steep))
        ramp = flat.copy()
        ramp[:, 5:, 0] = (np.arange(len(ramp))[:, None] - 7) * .005
        self.assertFalse(allowed(ramp, ramp))
        self.assertFalse(allowed(flat, ramp))
        self.assertFalse(allowed(ramp, flat))

    def test_a_single_height_sample_cannot_extrapolate_a_large_step(self):
        flat = np.zeros((11, 11), np.float32)
        support = np.full_like(flat, np.inf)
        with self.assertRaises(ValueError):
            ground_updates(flat,flat,support)
        support[2,2] = .067
        support[7,7] = .018
        support[8,2] = .004
        _, seen, near, update = ground_updates(flat,flat,support)
        self.assertTrue(near[2,3] and not seen[2,3])
        self.assertFalse(update[2,3])
        self.assertTrue(update[2,2])
        self.assertTrue(update[7,6])
        self.assertFalse(update[7,5])
        self.assertFalse(update[8,2])
        self.assertTrue(ground_updates(flat,flat+.14,support)[3][8,2])

    def test_stationary_foreground_is_not_a_permanent_landmark(self):
        grid = np.zeros((80, 100, 4))
        grid[:, :, 1] = 5.0
        grid[10, :, 3] = 1.
        grid[60:, :, 2] = .18
        grid[30:32, 75:86, 1] = .26
        # Low returns on open ground, a plinth with a tall column, and a
        # complete low rail. Only the unanchored compact cluster is uncertain.
        car = [[1 + .05*i, .95 + .05*j, .1 + .03*j] for i in range(11) for j in range(4)]
        base = [[x + 1.4, y, z] for x, y, z in car]
        tall = [[2.6 + .05*i, 1.1, .7] for i in range(5)]
        rail = [[.6 + .05*i, 2.3, .14] for i in range(31)]
        protected = [[.2, .55, .1], [1.1, 3.2, .13], [4., 1.5, .14], [1.2, .95, .02],
                     [-1., 0., .1], [2.1, 1.7, .055]]
        points = np.asarray(car + base + tall + rail + protected)
        keep = grid.copy()
        excluded, cells = low_foreground(points, grid, np.zeros(2), .05)
        self.assertTrue(excluded[:len(car)].all())
        self.assertFalse(excluded[len(car):].any())
        self.assertGreater(cells.sum(), 0)
        np.testing.assert_array_equal(grid, keep)

    def test_empty_foreground_preserves_floor_and_out_of_bounds(self):
        grid = np.zeros((64, 64, 4))
        grid[:, :, 1] = 5.
        points = np.array([[.4, .6, .01], [3., 1., -.03], [10., 2., .18]])
        for p in (points, points[:0]):
            excluded, cells = low_foreground(p, grid, np.zeros(2), .05)
            self.assertFalse(excluded.any() or cells.any())

    def test_neighbouring_cars_are_not_a_long_low_wall(self):
        grid = np.zeros((80, 80, 4))
        grid[:, :, 1] = 5.
        car = np.array([[1.0 + .05*i, 1.0 + .05*j, .14]
                        for i in range(12) for j in range(9)
                        if i in (0, 11) or j in (0, 8)])
        points = np.vstack((car, car + [.65, .23, 0.]))
        excluded, _ = low_foreground(points, grid, np.zeros(2), .05)
        self.assertTrue(excluded.all())

    def test_only_independent_frames_can_create_a_voxel(self):
        points = np.tile([[0.0, 0.0, 0.1]], (150, 1))
        frames = [points, points, points]
        pts, n, _, _ = multiview(frames, np.array([0.0, 0.1, 0.3]))
        self.assertEqual(len(pts), 0)
        pts, n, _, _ = multiview(frames, np.array([0.0, 0.2, 0.8]))
        self.assertEqual(len(pts), 1)
        self.assertEqual(n[0], 3)

    def test_malformed_survey_does_not_produce_a_map(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "observations.bin"
            header = np.array([0.4, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0.8, 0.1], "<f8")
            point = np.array([0.3, 0.7, 0.11], "<f4")
            sample = header.tobytes() + point.tobytes()
            for data in (
                b"foreign",
                b"RM27SV01" + sample[:-1],
                b"RM27SV01" + sample * 2,
                b"RM27SV01" + header[:10].tobytes(),
                b"RM27SV01" + sample + b"other",
            ):
                path.write_bytes(data)
                with self.assertRaises(ValueError):
                    list(observations(path))

    def test_shifted_faces_and_landing(self):
        gate = dict(
            axis=[1, 0], center=[0.0, 0.0], width=0.70, floor=0.0, length=0.30, clearance=0.25
        )
        z = np.zeros((100, 100))
        z[:, 50:] = 0.12
        origin = np.array([-2.5, -2.5])
        cloud = []
        for s in np.arange(-0.145, 0.15, 0.03):
            h = 0.12 if s > 0 else 0.0
            for k in range(20):
                cloud.append((s, 0.28 + 0.002 * k, h + 0.08))
            for y in [-0.35, 0.45]:
                cloud.extend((s, y, h + rise) for rise in [0.07, 0.115, 0.19])
        pts = np.array(cloud)
        one = fit_passages([gate], pts[pts[:, 1] > 0.0], z, origin, 0.05)[0]
        self.assertNotIn("width_m", one)
        self.assertEqual(gate["center"], [0.0, 0.0])
        pair = fit_passages([gate], pts, z, origin, 0.05)[0]
        self.assertAlmostEqual(pair["width_m"], 0.8)
        self.assertAlmostEqual(gate["center"][1], 0.05)
        self.assertAlmostEqual(gate["width"], 0.70)

    def test_a_ray_ending_on_the_wall_cannot_clear_it(self):
        sensor = np.array([0.0, 0.0, 0.08])
        centers = np.array([[1.0, 0.0]])
        for height in (0.09, 0.265):
            ray = np.tile([[1.02, 0.0, height]], (50, 1))
            votes = passage_views([ray] * 10, [sensor] * 10, centers, [0.0], 0.05)
            self.assertFalse(votes.any())
        ray = np.tile([[2.0, 0.0, 0.09], [2.0, 0.0, 0.265]], (250, 1))
        votes = passage_views([ray], [sensor], centers, [0.0], 0.05)
        np.testing.assert_equal(votes, [[1, 1]])

    def test_free_strip_needs_both_heights_multiple_frames_and_a_visible_exterior(self):
        inferred = np.zeros((11, 40), bool)
        inferred[3:8, 20:26] = True
        measured = np.zeros_like(inferred)
        measured[7, 20:26] = True
        origins = np.array([-.025, -.025])
        sensor = np.array([0., .20, .08])
        rays = np.array([[2.1, .20, .08], [2.1, .20, .26]])

        def review(mask, cloud, n):
            return visible_exterior(mask, measured, [cloud] * n, [sensor] * n,
                                    origins, .05, np.zeros(mask.shape))

        free, views = review(inferred, rays, 5)
        np.testing.assert_array_equal(free[4], inferred[4])
        self.assertEqual(free.sum(), 6)
        self.assertFalse(views[6:].any())
        self.assertFalse(review(inferred, rays, 4)[0].any())
        self.assertFalse(review(inferred, rays[:1], 8)[0].any())
        self.assertFalse(review(inferred, np.repeat(rays, 50, axis=0), 1)[0].any())
        self.assertFalse(review(inferred, rays + [0., .4, 0.], 8)[0].any())
        # Unsupported regions may have many rays but they need their own
        # independent spatial evidence, never another component's votes.
        strip = inferred.copy()
        strip[4, 22:24] = False
        self.assertFalse(review(strip, rays, 5)[0].any())
        # The same clear pixels surrounded by a measured ring do not
        # license an entrance into a solid. Protect both end faces.
        measured[4, 19] = measured[4, 26] = True
        self.assertFalse(review(inferred, rays, 5)[0].any())
        measured[4] = False
        measured[4, 20:26] = True
        self.assertFalse(review(inferred, rays, 8)[0].any())

    def test_confirmed_new_return_wins_over_free_space(self):
        origin = np.array([-0.025, -0.025])
        gate = dict(axis=[1, 0], center=[1.0, 0.0], clearance=0.25, face_spacing=0.80)
        grid = np.zeros((50, 50, 4))
        grid[:, :, 1] = 5.0
        grid[6, 20, 3] = 1.0
        rays = np.array([[2.0, 0.3, 0.09], [2.0, 0.3, 0.265]])
        for number, blocked, expected in [(4, False, False), (6, True, False), (6, False, True)]:
            new = np.zeros((50, 50), bool)
            new[6, 20] = blocked
            cleared, _ = passage_edges(
                [gate],
                grid.copy(),
                origin,
                0.05,
                new,
                [rays] * number,
                [np.array([0.0, 0.30, 0.08])] * number,
            )
            self.assertEqual(bool(cleared[6, 20]), expected, (number, blocked))

    def test_isolated_patch_must_be_verified_as_a_whole(self):
        prior = np.zeros((40, 50), bool)
        prior[10:20, 10:20] = True
        mask = np.zeros_like(prior)
        mask[12:16, 12:16] = True
        self.assertFalse(free_obstacles(mask, prior, prior * 0.0).any())
        np.testing.assert_array_equal(free_obstacles(prior, prior, prior * 0.0), prior)

    def test_disputed_cell_needs_two_bands_and_its_own_floor_support(self):
        prior = np.zeros((12, 30), bool)
        prior[6:11, 20:25] = True
        ground = np.zeros_like(prior, float)
        sensor = np.array([0., .30, .08])
        rays = np.array([[2., .30, .09], [2., .30, .265]])
        for frames, beams, safe, missing, expected in [
            (5, 2, True, 1, True), (4, 2, True, 1, False),
            (6, 1, True, 1, False), (6, 2, False, 1, False),
            (10, 2, True, 7, False),
        ]:
            clear = prior.copy()
            clear[6, 20] = False
            if missing > 1:
                clear[9:, 22:] = False
            valid = prior.copy()
            valid[6, 20] = safe
            proof = boundary_rays(prior, clear, valid, [rays[:beams]] * frames,
                                  [sensor] * frames, np.array([-.025, -.025]), .05, ground)
            self.assertEqual(bool(proof[6, 20]), expected)
            self.assertEqual(proof.sum(), int(expected))

    def test_closed_shadow_does_not_join_unseen_space_to_its_neighbour(self):
        pockets = np.zeros((31, 42), np.int32)
        pockets[6:24, 3:26] = 1
        pockets[8:19, 32:39] = 2
        support = np.zeros_like(pockets, bool)
        support[10:19, 12] = True
        support[10:19, 20] = True
        support[9:19, 34] = True
        fill = bounded_interior(pockets, np.array([False, True, False]), support)
        expected = np.zeros_like(support)
        expected[10:19, 12:21] = True
        np.testing.assert_array_equal(fill, expected)

    def test_unobserved_spur_cannot_extend_a_measured_face(self):
        grid = np.zeros((30, 40, 4))
        grid[:, :, 1] = 5.
        seen = np.ones(grid.shape[:2], bool)
        seen[9:19, 11:21] = False
        seen[7:13, 15] = False
        y, x = np.where(~seen)
        measured = y >= 9
        solid = new_structures(grid, x[measured], y[measured], np.full(measured.sum(), .15),
                               seen, np.zeros((2, *seen.shape)))
        self.assertTrue(solid[9:19, 11:21].all())
        self.assertFalse(solid[7, 15])


if __name__ == "__main__":
    unittest.main()
