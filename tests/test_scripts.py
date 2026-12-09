#!/usr/bin/env python3
"""
Unit tests for Adams mechanism setup skill scripts:
- scripts/inspect_adams_cmd.py
- scripts/parse_adams_msg.py
- scripts/validate_adams_cmd.py

Run with:
    python3 -m unittest discover -s tests -v
"""

import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))

import inspect_adams_cmd as inspector  # noqa: E402
import parse_adams_msg as msg_parser  # noqa: E402
import validate_adams_cmd as validator  # noqa: E402


SAMPLE_BASE_CMD = """! Exported from Adams View after CATIA STEP AP214 import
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


SAMPLE_STAGE1_VALID = """! Stage 1: Base kinematics
part modify rigid_body mass_properties &
   part_name = .FOLD_WING.Arm_1 &
   material_type = .FOLD_WING.aluminum

marker create &
   marker_name = .FOLD_WING.Base.AI_MAR_BASE_I &
   location = 0.0, 0.0, 0.0 &
   orientation = 0.0d, 0.0d, 0.0d

marker create &
   marker_name = .FOLD_WING.ground.AI_MAR_BASE_J &
   location = 0.0, 0.0, 0.0 &
   orientation = 0.0d, 0.0d, 0.0d

constraint create joint fixed &
   joint_name = .FOLD_WING.AI_JNT_FIX_BASE &
   i_marker_name = .FOLD_WING.Base.AI_MAR_BASE_I &
   j_marker_name = .FOLD_WING.ground.AI_MAR_BASE_J

marker create &
   marker_name = .FOLD_WING.Arm_1.AI_MAR_H1_I &
   location = 0.0, 0.0, 0.0 &
   orientation = 0.0d, 0.0d, 0.0d &
   relative_to = .FOLD_WING.Base.M_Hinge_1

marker create &
   marker_name = .FOLD_WING.Base.AI_MAR_H1_J &
   location = 0.0, 0.0, 0.0 &
   orientation = 0.0d, 0.0d, 0.0d &
   relative_to = .FOLD_WING.Base.M_Hinge_1

constraint create joint revolute &
   joint_name = .FOLD_WING.AI_JNT_REV_H1 &
   i_marker_name = .FOLD_WING.Arm_1.AI_MAR_H1_I &
   j_marker_name = .FOLD_WING.Base.AI_MAR_H1_J

constraint create motion_generator &
   motion_name = .FOLD_WING.AI_MOT_H1 &
   joint_name = .FOLD_WING.AI_JNT_REV_H1 &
   type_of_freedom = rotational &
   time_derivative = displacement &
   function = "STEP5(time, 0.0, 0.0d, 2.0, 180.0d)"

measure create function &
   measure_name = .FOLD_WING.AI_MEA_ANGLE &
   function = "AZ(.FOLD_WING.Arm_1.AI_MAR_H1_I, .FOLD_WING.Base.AI_MAR_H1_J) * RTOD" &
   units = angle

model verify &
   model_name = .FOLD_WING
"""


SAMPLE_STAGE2_VALID = """! Stage 2: Contact and spring
contact create &
   contact_name = .FOLD_WING.AI_CNT_STOP &
   type = solid_to_solid &
   i_geometry_name = .FOLD_WING.Arm_1.SOLID1 &
   j_geometry_name = .FOLD_WING.Base.SOLID1 &
   stiffness = 5.0e4 &
   damping = 30.0 &
   exponent = 1.5 &
   dmax = 0.05 &
   coulomb_friction = on &
   mu_static = 0.2 &
   mu_dynamic = 0.15
"""


class TestInspectAdamsCmd(unittest.TestCase):
    def test_parasolid_geoms_multiline_fn_euler_and_zero_mass(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "model_base.cmd"
            p.write_text(SAMPLE_BASE_CMD, encoding="utf-8")
            s = inspector.inspect_cmd_file(p)

            self.assertEqual(s["models"], [".FOLD_WING"])
            self.assertEqual(s["units"]["length"], "mm")
            self.assertEqual(len(s["imported_files"]), 1)
            self.assertEqual(s["imported_files"][0]["file_name"], "fold_wing.xmt_txt")

            # Parasolid geometries detected from both geometry attributes and entity attributes
            base_geoms = [g["path"] for g in s["parts"][".FOLD_WING.Base"]["geometries"]]
            arm_geoms = [g["path"] for g in s["parts"][".FOLD_WING.Arm_1"]["geometries"]]
            self.assertIn(".FOLD_WING.Base.SOLID1", base_geoms)
            self.assertIn(".FOLD_WING.Arm_1.SOLID1", arm_geoms)

            # Nested LOC_RELATIVE_TO preserved intact
            tip_m = [m for m in s["parts"][".FOLD_WING.Arm_1"]["markers"] if m["short_name"] == "M_Tip"][0]
            self.assertIn("LOC_RELATIVE_TO({0, 250, 0}, .FOLD_WING.Base.M_Hinge_1)", tip_m["location"])
            # 3-1-3 Euler (90d, 90d, 0d) -> Z-axis = [+1, 0, 0]
            self.assertEqual(tip_m["z_axis"], [1.0, 0.0, 0.0])

            # 3-1-3 Euler (0d, 90d, 0d) -> Z-axis = [0, -1, 0]
            h1_m = [m for m in s["parts"][".FOLD_WING.Base"]["markers"] if m["short_name"] == "M_Hinge_1"][0]
            self.assertEqual(h1_m["z_axis"], [0.0, -1.0, 0.0])

            # Multi-line comma-separated function string joined cleanly
            self.assertEqual(len(s["forces"]), 1)
            self.assertIn("WZ(.FOLD_WING.Arm_1.M_Tip", s["forces"][0]["function"])

            # Zero mass flagged as blocker!
            self.assertTrue(any(".FOLD_WING.Arm_1" in x for x in s["blockers"]["missing_or_zero_mass"]))

            md = inspector.format_markdown(s, show_all_markers=False, max_markers=20)
            self.assertIn("Pre-Flight Checks & Blockers", md)
            self.assertIn("ZERO/INVALID", md)


class TestParseAdamsMsg(unittest.TestCase):
    def test_gstiff_impact_redundant_and_entities(self):
        sample_msg = """
  MSC Adams Solver C++
  INTEGRATOR = GSTIFF, FORMULATION = I3, ERROR = 1.0E-3, HMAX = 1.0E-2
  Gruebler count = 1, Number of degrees of freedom = 1

  WARNING: Redundant constraint detected on JOINT/2 (.FOLD_WING.AI_JNT_REV_H2).
           Equation 3 has been removed from the analysis.

  At time 0.00000E+00
  Time = 0.50000E+00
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
            self.assertEqual(res["solver_info"]["integrator"], "GSTIFF")
            self.assertEqual(res["solver_info"]["formulation"], "I3")
            self.assertEqual(res["time_progress"][0], "0.00000E+00")
            self.assertEqual(res["time_progress"][-1], "0.84210E+00")
            self.assertIn("JOINT/2", res["referenced_entities"])
            self.assertIn("CONTACT/1", res["referenced_entities"])
            self.assertIn(".FOLD_WING.AI_CNT_STOP", res["referenced_entities"])

            codes = [d["code"] for d in res["diagnostics"]]
            self.assertEqual(codes[0], "gstiff_for_impact")
            self.assertIn("redundant_constraints", codes)
            self.assertIn("initial_penetration_or_contact", codes)
            self.assertIn("corrector_or_integrator_failure", codes)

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

    def test_aview_log_and_ic_static_failures(self):
        sample = """
  ERROR: Unknown command or invalid parameter 'r_stiffness' on .FOLD_WING.AI_RSPR_1
  ERROR: Static equilibrium analysis failed to converge.
  ERROR: Initial conditions analysis failed for JOINT/1.
"""
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "aview.log"
            p.write_text(sample, encoding="utf-8")
            res = msg_parser.parse_msg_file(p)
            codes = {d["code"] for d in res["diagnostics"]}
            self.assertIn("cmd_syntax_error", codes)
            self.assertIn("static_equilibrium_failure", codes)
            self.assertIn("initial_conditions_failure", codes)
            self.assertIn("JOINT/1", res["referenced_entities"])


class TestValidateAdamsCmd(unittest.TestCase):
    def test_valid_staged_scripts_pass(self):
        with tempfile.TemporaryDirectory() as td:
            base = Path(td) / "model_base.cmd"
            s1 = Path(td) / "01_base_kinematics.cmd"
            s2 = Path(td) / "02_physics_reliability.cmd"
            base.write_text(SAMPLE_BASE_CMD, encoding="utf-8")
            s1.write_text(SAMPLE_STAGE1_VALID, encoding="utf-8")
            s2.write_text(SAMPLE_STAGE2_VALID, encoding="utf-8")

            rep = validator.validate_scripts([s1, s2], base_file=base)
            self.assertTrue(rep["passed"], msg=validator.format_markdown(rep))
            self.assertEqual(rep["error_count"], 0)
            self.assertEqual(rep["warning_count"], 0)

    def test_catches_common_bugs_and_pitfalls(self):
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
            self.assertIn("non_ascii_comment", codes)
            self.assertIn("mmks_density_unit_mismatch", codes)
            self.assertIn("missing_continuation_ampersand", codes)
            self.assertIn("unknown_geometry", codes)
            self.assertIn("same_part_contact", codes)
            self.assertIn("invalid_contact_param", codes)
            self.assertIn("fm_used_in_torque_formula", codes)
            self.assertIn("unknown_expr_reference", codes)
            self.assertIn("missing_model_verify", codes)

    def test_catches_duplicates_same_part_joint_unbalanced_and_non_ascii_code(self):
        bad_cmd = """marker create &
   marker_name = .FOLD_WING.Base.M_Hinge_1 &
   location = 0, 0, 0

constraint create joint revolute &
   joint_name = .FOLD_WING.AI_JNT_SELF &
   i_marker_name = .FOLD_WING.Base.M_Hinge_1 &
   j_marker_name = .FOLD_WING.Base.cm

constraint create motion_generator &
   motion_name = .FOLD_WING.AI_MOT_BAD &
   joint_name = .FOLD_WING.AI_JNT_SELF &
   type_of_freedom = rotational &
   time_derivative = displacement &
   function = "STEP5(time, 0, 0d, 2, 180d"

marker create &
   marker_name = .FOLD_WING.Arm_1.铰链1 &
   location = 0, 0, 0
"""
        with tempfile.TemporaryDirectory() as td:
            base = Path(td) / "model_base.cmd"
            bad = Path(td) / "02_bad.cmd"
            base.write_text(SAMPLE_BASE_CMD, encoding="utf-8")
            bad.write_text(bad_cmd, encoding="utf-8")

            rep = validator.validate_scripts([bad], base_file=base)
            self.assertFalse(rep["passed"])
            codes = {i["code"] for i in rep["issues"]}
            self.assertIn("duplicate_entity", codes)
            self.assertIn("same_part_joint", codes)
            self.assertIn("unbalanced_function_expr", codes)
            self.assertIn("non_ascii_code", codes)


if __name__ == "__main__":
    unittest.main()
