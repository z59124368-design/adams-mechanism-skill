#!/usr/bin/env python3
"""
Comprehensive unit & end-to-end tests for adams-mechanism-skill scripts:
- scripts/inspect_adams_cmd.py
- scripts/generate_adams_cmd.py
- scripts/validate_adams_cmd.py
- scripts/parse_adams_msg.py
- scripts/evaluate_results.py

Run with:
    python3 -m unittest discover -s tests -v
"""

import json
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))

import evaluate_results as evaluator  # noqa: E402
import generate_adams_cmd as generator  # noqa: E402
import inspect_adams_cmd as inspector  # noqa: E402
import parse_adams_msg as msg_parser  # noqa: E402
import validate_adams_cmd as validator  # noqa: E402


SAMPLE_BASE_CMD = """! Exported from Adams View after CAD import
defaults units &
   length = mm &
   mass = kg &
   force = newton &
   time = sec &
   angle = deg

model create &
   model_name = .FOLD_WING

defaults coordinate_system &
   default_coordinate_system = .FOLD_WING.ground

force create body gravitational &
   gravity_field_name = .FOLD_WING.gravity &
   x_component_gravity = 0.0 &
   y_component_gravity = -9806.65 &
   z_component_gravity = 0.0

file parasolid read &
   file_name = "fold_wing.xmt_txt" &
   model_name = .FOLD_WING

part create rigid_body name_and_position &
   part_name = .FOLD_WING.Base &
   location = 0.0, 0.0, 0.0 &
   orientation = 0.0d, 0.0d, 0.0d

part create rigid_body mass_properties &
   part_name = .FOLD_WING.Base &
   material_type = .FOLD_WING.steel

geometry attributes &
   geometry_name = .FOLD_WING.Base.SOLID1 &
   color = GRAY

marker create &
   marker_name = .FOLD_WING.Base.PSMAR1 &
   location = 1.0, 2.0, 3.0

marker create &
   marker_name = .FOLD_WING.Base.M_Hinge_1 &
   location = 100.0, 0.0, 25.0 &
   orientation = 0.0d, 90.0d, 0.0d

marker create &
   marker_name = .FOLD_WING.Base.M_Hinge_1B &
   location = 100.0, -80.0, 25.0 &
   orientation = 0.0d, 90.0d, 0.0d

marker create &
   marker_name = .FOLD_WING.ground.M_Target &
   location = 350.0, 0.0, 25.0 &
   orientation = 0.0d, 0.0d, 0.0d

part create rigid_body name_and_position &
   part_name = .FOLD_WING.Arm_1 &
   location = 100.0, 0.0, 25.0

part create rigid_body mass_properties &
   part_name = .FOLD_WING.Arm_1 &
   mass = 0.0

entity attributes &
   entity_name = .FOLD_WING.Arm_1.SOLID1 &
   visibility = on

marker create &
   marker_name = .FOLD_WING.Arm_1.M_Arm_H1 &
   location = 100.0, 0.0, 25.0 &
   orientation = 0.0d, 90.0d, 0.0d

marker create &
   marker_name = .FOLD_WING.Arm_1.M_Tip &
   location = (LOC_RELATIVE_TO({0, 250, 0}, .FOLD_WING.Base.M_Hinge_1)) &
   orientation = 90.0d, 90.0d, 0.0d

force create direct single_component_force &
   single_component_force_name = .FOLD_WING.EXISTING_SPRING &
   i_marker_name = .FOLD_WING.Arm_1.M_Tip &
   j_marker_name = .FOLD_WING.Base.M_Hinge_1 &
   function = "1000.0 - 50.0 * AZ(.FOLD_WING.Arm_1.M_Tip, .FOLD_WING.Base.M_Hinge_1)", &
              "- 10.0 * WZ(.FOLD_WING.Arm_1.M_Tip, .FOLD_WING.Base.M_Hinge_1)"
"""


class TestInspectAdamsCmd(unittest.TestCase):
    def test_parasolid_geoms_euler_spatial_hints_and_zero_mass(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "model_base.cmd"
            p.write_text(SAMPLE_BASE_CMD, encoding="utf-8")
            s = inspector.inspect_cmd_file(p)

            self.assertEqual(s["models"], [".FOLD_WING"])
            self.assertEqual(s["unit_system"], "MMKS")
            self.assertIsNone(s["blockers"]["gravity_unit_mismatch"])
            self.assertEqual(s["imported_files"][0]["file_name"], "fold_wing.xmt_txt")

            # Parasolid geometries from both geometry attributes & entity attributes
            base_geoms = [g["path"] for g in s["parts"][".FOLD_WING.Base"]["geometries"]]
            arm_geoms = [g["path"] for g in s["parts"][".FOLD_WING.Arm_1"]["geometries"]]
            self.assertIn(".FOLD_WING.Base.SOLID1", base_geoms)
            self.assertIn(".FOLD_WING.Arm_1.SOLID1", arm_geoms)

            # Nested LOC_RELATIVE_TO & 3-1-3 Euler Z-axis vector
            tip_m = [m for m in s["parts"][".FOLD_WING.Arm_1"]["markers"] if m["short_name"] == "M_Tip"][0]
            self.assertIn("LOC_RELATIVE_TO({0, 250, 0}, .FOLD_WING.Base.M_Hinge_1)", tip_m["location"])
            self.assertEqual(tip_m["z_axis"], [1.0, 0.0, 0.0])

            # Spatial hints: co-located pair (Base.M_Hinge_1 <-> Arm_1.M_Arm_H1) and coaxial bearings (M_Hinge_1 & M_Hinge_1B along -Y!)
            pairs = s["spatial_hints"]["colocated_pairs"]
            self.assertEqual(len(pairs), 1)
            self.assertTrue(pairs[0]["z_aligned"])
            coax = s["spatial_hints"]["coaxial_warnings"]
            self.assertEqual(len(coax), 1)
            self.assertAlmostEqual(coax[0]["axial_separation"], 80.0, places=2)

            # Multi-line comma-separated function string joined cleanly
            self.assertIn("WZ(.FOLD_WING.Arm_1.M_Tip", s["forces"][0]["function"])
            self.assertTrue(any(".FOLD_WING.Arm_1" in x for x in s["blockers"]["missing_or_zero_mass"]))

            # Starter spec builder produces valid dict
            spec = inspector.build_starter_spec(s)
            self.assertEqual(spec["model_name"], ".FOLD_WING")
            self.assertEqual(spec["unit_system"], "MMKS")

    def test_gravity_unit_mismatch_and_large_file_speed(self):
        # 5000 noisy display/view lines + -9.81 gravity in MMKS model
        noisy_lines = ["view management modify view_name = front render = shaded\n"] * 5000
        cmd_text = (
            "defaults units length = mm mass = kg force = newton time = sec angle = deg\n"
            "model create model_name = .BIG\n"
            "force create body gravitational gravity_field_name = .BIG.grav y_component_gravity = -9.81\n"
            + "".join(noisy_lines)
        )
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "big.cmd"
            p.write_text(cmd_text, encoding="utf-8")
            t0 = time.perf_counter()
            s = inspector.inspect_cmd_file(p)
            dt_ms = (time.perf_counter() - t0) * 1000.0
            self.assertIsNotNone(s["blockers"]["gravity_unit_mismatch"])
            self.assertEqual(s["stats"]["skipped_commands"], 5000)
            self.assertLess(dt_ms, 500.0)  # well under 500ms even on slow CI


class TestGenerateAndValidatePipeline(unittest.TestCase):
    def test_end_to_end_compile_and_validate_zero_errors(self):
        spec = {
            "model_name": ".FOLD_WING",
            "unit_system": "MMKS",
            "expected_dof": 1,
            "parts_mass": [
                {"part": "Arm_1", "material": "al7075"},
            ],
            "joints": [
                {"name": "FIX_BASE", "type": "fixed", "i_part": "Base", "j_part": "ground", "location": [0, 0, 0]},
                {"name": "REV_H1", "type": "revolute", "i_part": "Arm_1", "j_part": "Base", "ref_marker": ".FOLD_WING.Base.M_Hinge_1"},
            ],
            "torsion_springs": [
                {
                    "joint": "REV_H1",
                    "preload_nm": 3.0,
                    "stiffness_nm_per_deg": 0.01,
                    "damping_per_rad": 80.0,
                    "harness_drag_nm": 0.2,
                }
            ],
            "bistops": [
                {"joint": "REV_H1", "lower_deg": -1.0, "upper_deg": 180.0, "dmax_deg": 0.1}
            ],
            "joint_frictions": [
                {"joint": "REV_H1", "mu": 0.18, "pin_radius": 4.0, "thrust_radius": 6.0}
            ],
            "contacts": [
                {
                    "name": "STOP_1",
                    "i_geometry": ".FOLD_WING.Arm_1.SOLID1",
                    "j_geometry": ".FOLD_WING.Base.SOLID1",
                    "stiffness": 50000.0,
                    "damping": 30.0,
                }
            ],
            "measures": [
                {"name": "TIP_ERR", "kind": "distance", "i_marker": ".FOLD_WING.Arm_1.M_Tip", "j_marker": ".FOLD_WING.ground.M_Target"},
                {"name": "TIP_G", "kind": "g_load", "marker": ".FOLD_WING.Arm_1.M_Tip"},
            ],
        }
        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            base = td_path / "model_base.cmd"
            base.write_text(SAMPLE_BASE_CMD, encoding="utf-8")

            res = generator.generate_staged_scripts(spec, out_dir=td_path, base_file=base)
            self.assertEqual(res["dof_analysis"]["kinematic_dof"], 1)
            self.assertEqual(res["dof_analysis"]["warnings"], [])
            self.assertTrue(res["validation"]["passed"], msg=json.dumps(res["validation"], indent=2))
            self.assertEqual(res["validation"]["error_count"], 0)
            self.assertEqual(res["validation"]["warning_count"], 0)

            s1_text = (td_path / "01_base_kinematics.cmd").read_text(encoding="ascii")
            s2_text = (td_path / "02_physics_reliability.cmd").read_text(encoding="ascii")
            self.assertIn("2.810000e-06", s1_text)  # al7075 MMKS density kg/mm^3
            self.assertIn("3000", s2_text)  # 3.0 N*m -> 3000 N*mm
            self.assertIn("3.141593", s2_text)  # 180 deg -> pi rad in BISTOP
            self.assertIn("JOINT(.FOLD_WING.AI_JNT_REV_H1", s2_text)

    def test_gruebler_catches_4bar_and_coaxial_overconstraints(self):
        overconstrained_spec = {
            "model_name": ".M1",
            "expected_dof": 1,
            "joints": [
                {"name": "FIX", "type": "fixed", "i_part": "Base", "j_part": "ground"},
                {"name": "R1", "type": "revolute", "i_part": "Arm_1", "j_part": "Base"},
                {"name": "R2", "type": "revolute", "i_part": "Arm_1", "j_part": "Base"},
            ],
        }
        dof = generator.analyze_gruebler_dof(overconstrained_spec)
        self.assertEqual(dof["kinematic_dof"], -4)
        self.assertTrue(any("OVERCONSTRAINED PAIR" in w for w in dof["warnings"]))
        self.assertTrue(any("REDUNDANT" in w for w in dof["warnings"]))

    def test_validator_catches_common_bugs_and_pitfalls(self):
        buggy_cmd = """! 中文注释测试
part modify rigid_body mass_properties &
   part_name = .FOLD_WING.Arm_1 &
   density = 7800.0

marker create
   marker_name = .FOLD_WING.Arm_1.BAD_CONT

contact create &
   contact_name = .FOLD_WING.AI_CNT_BAD &
   type = solid_to_solid &
   i_geometry_name = .FOLD_WING.Arm_1.SOLID1 &
   j_geometry_name = .FOLD_WING.Arm_1.SOLID99 &
   stiffness = -10.0 &
   dmax = 0.0

force create direct single_component_force &
   single_component_force_name = .FOLD_WING.AI_BAD_FRIC &
   type_of_freedom = rotational &
   i_marker_name = .FOLD_WING.Arm_1.M_Tip &
   j_marker_name = .FOLD_WING.Base.M_Hinge_1 &
   function = "-0.2 * 5.0 * FM(.FOLD_WING.Arm_1.M_Tip, .FOLD_WING.Base.MISSING_M)"
"""
        with tempfile.TemporaryDirectory() as td:
            base = Path(td) / "model_base.cmd"
            bad = Path(td) / "01_buggy.cmd"
            base.write_text(SAMPLE_BASE_CMD, encoding="utf-8")
            bad.write_text(buggy_cmd, encoding="utf-8")

            rep = validator.validate_scripts([bad], base_file=base)
            self.assertFalse(rep["passed"])
            codes = {i["code"] for i in rep["issues"]}
            for expected in (
                "non_ascii_comment",
                "mmks_density_unit_mismatch",
                "missing_continuation_ampersand",
                "unknown_geometry",
                "same_part_contact",
                "invalid_contact_param",
                "fm_used_in_torque_formula",
                "unknown_expr_reference",
                "missing_model_verify",
            ):
                self.assertIn(expected, codes)


class TestParseAdamsMsg(unittest.TestCase):
    def test_gstiff_impact_redundant_dof_table_and_patch(self):
        sample_msg = """
  MSC Adams Solver C++
  INTEGRATOR = GSTIFF, FORMULATION = I3, ERROR = 1.0E-3, HMAX = 1.0E-2
  Gruebler count = 1, Number of degrees of freedom = 1

  WARNING: Redundant constraint detected on JOINT/2 (.FOLD_WING.AI_JNT_REV_H2).
           Equation 3 has been removed from the analysis.

  0.00000E+00  1.000E-03     1    10
  0.50000E+00  1.000E-03     2    50
  WARNING: Excessive penetration depth detected on CONTACT/1 (.FOLD_WING.AI_CNT_STOP).
  ERROR:   Corrector failed to converge at Time = 0.84210E+00.
           Minimum step size HMIN reached while evaluating SFORCE/3.
           Execution terminated abnormally.
"""
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "run.msg"
            p.write_text(sample_msg, encoding="utf-8")
            res = msg_parser.parse_msg_file(p)

            self.assertEqual(res["status"], "FAILED")
            self.assertEqual(res["gruebler_dof"], 1)
            self.assertEqual(res["solver_info"]["integrator"], "GSTIFF")
            self.assertEqual(res["time_progress"][0], "0.00000E+00")
            self.assertEqual(res["time_progress"][-1], "0.84210E+00")
            self.assertIn(".FOLD_WING.AI_CNT_STOP", res["referenced_entities"])
            self.assertEqual(res["diagnostics"][0]["code"], "gstiff_for_impact")
            self.assertTrue(any("contact modify" in p for p in res["suggested_patches"]))

    def test_zero_error_line_not_counted_as_error(self):
        sample_ok = """
  Using HHT integrator (I3), ERROR = 1.0E-4
  Number of errors = 0, 0 warnings
  Simulation completed successfully at Time = 2.0
"""
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "ok.msg"
            p.write_text(sample_ok, encoding="utf-8")
            res = msg_parser.parse_msg_file(p)
            self.assertEqual(res["status"], "SUCCESS")
            self.assertEqual(res["counts"]["errors"], 0)
            self.assertEqual(res["diagnostics"], [])


class TestEvaluateResults(unittest.TestCase):
    def test_csv_scorecard_aliasing_and_fea_snapshot(self):
        # Sharp 3-sample impact spike at t=1.0 -> must trigger PEAK ALIASING alert!
        rows = ["Adams PostProcessor Export", "Title: Folding Arm Run 1", ""]
        rows.append("Time,AI_MEA_DEPLOY_DEG,AI_MEA_CNT_FORCE,AI_MEA_LATCH_DISP,AI_MEA_TIP_ERR,AI_MEA_TIP_G,AI_MEA_JNT_FORCE")
        for i in range(21):
            t = i * 0.1
            angle = min(180.0, t * 180.0) if t < 1.0 else (181.5 if i == 10 else (178.0 if i == 11 else 179.8))
            cnt_f = 150.0 if i == 9 else (1200.0 if i == 10 else (200.0 if i == 11 else 0.0))
            latch = 0.0 if t < 1.0 else 5.2
            tip_err = 250.0 * max(0.0, 1.0 - t) + (0.08 if t >= 1.2 else 0.0)
            g_load = 18.5 if i == 10 else 0.5
            jnt_f = 950.0 if i == 10 else 40.0
            rows.append(f"{t:.2f},{angle:.2f},{cnt_f:.1f},{latch:.2f},{tip_err:.3f},{g_load:.2f},{jnt_f:.1f}")

        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "results.csv"
            p.write_text("\n".join(rows), encoding="utf-8")
            res = evaluator.evaluate_results(
                p,
                target_deg=180.0,
                max_deploy_time=1.5,
                max_impact_force=1500.0,
                latch_lock_threshold=5.0,
                max_tip_err=0.2,
                max_g_load=25.0,
            )
            self.assertEqual(res["samples"], 21)
            self.assertAlmostEqual(res["metrics"]["deployment"]["t_deploy_s"], 1.0, places=3)
            self.assertAlmostEqual(res["metrics"]["deployment"]["rebound_deg"], 3.5, places=2)
            self.assertEqual(res["metrics"]["impact"]["peak_force"], 1200.0)
            self.assertEqual(res["metrics"]["impact"]["pulse_samples"], 3)
            self.assertTrue(any("ALIASING" in a for a in res["sanity_alerts"]))

            sc_map = {x["dimension"]: x["status"] for x in res["scorecard"]}
            self.assertEqual(sc_map["Deployment / Anti-Jamming"], "PASS")
            self.assertEqual(sc_map["Latching Impact Force"], "MARGINAL (ALIASING)")
            self.assertEqual(sc_map["Latch Engagement"], "PASS")
            self.assertEqual(sc_map["Positioning Accuracy"], "PASS")
            self.assertEqual(sc_map["Payload / Tip Shock G-Load"], "PASS")

            # Simultaneous FEA snapshot at peak impact captures JNT_FORCE = 950.0
            jnt_row = [x for x in res["fea_peak_loads"] if x["channel"] == "AI_MEA_JNT_FORCE"][0]
            self.assertEqual(jnt_row["at_peak_impact"], 950.0)

    def test_whitespace_tab_format_and_latch_bounce_out(self):
        tab_text = """Time AI_MEA_LATCH_DISP AI_MEA_JNT_FORCE
0.0 0.0 10.0
0.5 6.0 120.0
1.0 1.2 15.0
1.5 1.0 12.0
"""
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "run.tab"
            p.write_text(tab_text, encoding="utf-8")
            res = evaluator.evaluate_results(p, latch_lock_threshold=5.0)
            sc = res["scorecard"][0]
            self.assertEqual(sc["status"], "FAIL")
            self.assertIn("BOUNCED OUT", sc["measured"])


if __name__ == "__main__":
    unittest.main()
