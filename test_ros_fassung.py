#!/usr/bin/env python3
"""Tests fuer ros_fassung.py und die Humble-Form in moveit_konfig.py.

    python3 test_ros_fassung.py

Ohne ROS, ohne Tk. Die Umgebung wird als Woerterbuch hineingereicht,
moveit_core als package.xml in einem Zeitordner nachgestellt. Was PyYAML
braucht, laeuft nur, wenn es da ist -- auf jedem ROS-Rechner.
"""

import os
import tempfile
import unittest
import xml.etree.ElementTree as ET
from unittest import mock

import moveit_konfig as M
import ros_fassung as F

try:
    import yaml
except ImportError:                                  # ohne ROS-Umgebung
    yaml = None

URDF = ('<robot name="r"><link name="a"/><link name="b"/><link name="c"/>'
        '<joint name="j1" type="revolute"><parent link="a"/><child link="b"/>'
        '<limit lower="-1" upper="1" effort="1" velocity="1"/></joint>'
        '<joint name="j2" type="revolute"><parent link="b"/><child link="c"/>'
        '<limit lower="-1" upper="1" effort="1" velocity="1"/></joint>'
        '</robot>')
SRDF = ('<?xml version="1.0"?>\n<robot name="r">\n'
        '  <group name="manipulator">\n'
        '    <chain base_link="a" tip_link="c"/>\n  </group>\n'
        '  <disable_collisions link1="a" link2="b" reason="Adjacent"/>\n'
        '  <disable_collisions link1="b" link2="c" reason="Adjacent"/>\n'
        '</robot>\n')


def moveit_core(ordner, fassung):
    """share/moveit_core/package.xml mit dieser Fassung anlegen."""
    pfad = os.path.join(ordner, "share", "moveit_core")
    os.makedirs(pfad, exist_ok=True)
    with open(os.path.join(pfad, "package.xml"), "w", encoding="utf-8") as d:
        d.write(f'<?xml version="1.0"?><package format="3">'
                f'<name>moveit_core</name><version>{fassung}</version>'
                f'</package>')
    return ordner


class Erkennen(unittest.TestCase):

    def test_ros_distro(self):
        humble = F.erkennen({"ROS_DISTRO": "humble"})
        self.assertEqual((humble.distro, humble.quelle, humble.stil),
                         ("humble", "ROS_DISTRO", F.STIL_HUMBLE))
        self.assertTrue(humble.humble)
        self.assertEqual(humble.text(), "ROS 2 Humble")
        jazzy = F.erkennen({"ROS_DISTRO": "jazzy"})
        self.assertEqual(jazzy.stil, F.STIL_JAZZY)
        self.assertFalse(jazzy.humble)
        self.assertEqual(jazzy.text(), "ROS 2 Jazzy")

    def test_aus_dem_praefix(self):
        f = F.erkennen({"AMENT_PREFIX_PATH": "/home/x/ws/install/a"
                        + os.pathsep + "/opt/ros/humble"})
        self.assertEqual((f.distro, f.quelle), ("humble", "AMENT_PREFIX_PATH"))
        self.assertEqual(f.stil, F.STIL_HUMBLE)

    def test_ohne_ros(self):
        f = F.erkennen({})
        self.assertEqual(f.distro, "")
        self.assertEqual(f.text(), "ROS 2 unbekannt")
        # Unbekannt heisst neuere Form -- so verhielt sich die GUI bisher.
        self.assertEqual(f.stil, F.STIL_JAZZY)
        self.assertIn("<distro>", f.apt_paket("moveit-py"))

    def test_moveit_core_entscheidet(self):
        with tempfile.TemporaryDirectory() as ordner:
            alt = moveit_core(os.path.join(ordner, "alt"), "2.5.10")
            neu = moveit_core(os.path.join(ordner, "neu"), "2.12.4")
            # Das erste Praefix mit moveit_core gewinnt, wie beim Laden.
            f = F.erkennen({"ROS_DISTRO": "jazzy",
                            "AMENT_PREFIX_PATH": alt + os.pathsep + neu})
            self.assertEqual((f.moveit, f.stil), ("2.5.10", F.STIL_HUMBLE))
            f = F.erkennen({"ROS_DISTRO": "humble",
                            "AMENT_PREFIX_PATH": neu + os.pathsep + alt})
            self.assertEqual((f.moveit, f.stil), ("2.12.4", F.STIL_JAZZY))
            self.assertEqual(f.distro, "humble")      # angezeigt wird ROS
            f = F.erkennen({"AMENT_PREFIX_PATH":
                            moveit_core(os.path.join(ordner, "n"), "2.9.0")})
            self.assertEqual(f.stil, F.STIL_JAZZY)
            f = F.erkennen({"AMENT_PREFIX_PATH":
                            moveit_core(os.path.join(ordner, "i"), "2.8.0")})
            self.assertEqual(f.stil, F.STIL_HUMBLE)

    def test_zahlen(self):
        self.assertEqual(F.fassung_zahlen("2.5.10"), (2, 5, 10))
        self.assertEqual(F.fassung_zahlen("2.12.4-1jammy"), (2, 12, 4))
        self.assertEqual(F.fassung_zahlen(""), ())

    def test_beschreibung(self):
        text = F.erkennen({"ROS_DISTRO": "humble"}).beschreibung()
        self.assertIn("ROS 2 Humble", text)
        self.assertIn("Humble-Form", text)


class HumbleForm(unittest.TestCase):
    """Parameterdatei von move_group in der Form von MoveIt 2.5."""

    def setUp(self):
        self.config = M.MoveItConfig()
        self.config.limits = {"j1": {"velocity": 1.0, "acceleration": 2.0,
                                     "deceleration": -2.0, "jerk": None}}

    def text(self, stil=F.STIL_HUMBLE):
        return self.config.params_yaml(URDF, SRDF, stil=stil)

    def test_pipeline(self):
        text = self.text()
        self.assertIn("\n      planning_plugin: pilz_industrial_motion_"
                      "planner/CommandPlanner\n", text)
        self.assertIn('\n      request_adapters: "default_planner_request_'
                      'adapters/AddRuckigTrajectorySmoothing default_planner_'
                      'request_adapters/ResolveConstraintFrames default_planner'
                      '_request_adapters/FixWorkspaceBounds default_planner_'
                      'request_adapters/FixStartStateBounds"\n', text)
        self.assertIn("\n      start_state_max_bounds_error: 0.0\n", text)
        for jazzy in ("planning_plugins", "response_adapters",
                      "default_planning_request_adapters",
                      "FixStartStateCollision"):
            self.assertNotIn(jazzy, text)
        # Was beide gleich lesen, steht auch hier.
        for gleich in ('planning_pipelines: ["pilz_industrial_motion_planner"]',
                       "default_planning_pipeline: pilz_industrial_motion_"
                       "planner", "      sampling_time: 0.1\n",
                       "MoveGroupSequenceService", "cartesian_limits:",
                       "has_velocity_limits: true", "max_acceleration: 2.0"):
            self.assertIn(gleich, text)

    def test_ohne_ruckig(self):
        self.config.use_ruckig = False
        text = self.text()
        self.assertNotIn("Ruckig", text)
        self.assertIn('request_adapters: "default_planner_request_adapters/'
                      'ResolveConstraintFrames ', text)

    def test_keine_verzoegerung(self):
        self.assertNotIn("deceleration", self.text())
        self.assertIn("max_deceleration: -2.0", self.text(F.STIL_JAZZY))

    def test_kollision_aus_heisst_alle_paare_frei(self):
        self.config.check_collisions = False
        wurzel = ET.fromstring(self.config.srdf_wirksam(URDF, SRDF,
                                                        F.STIL_HUMBLE))
        paare = {frozenset((d.get("link1"), d.get("link2")))
                 for d in wurzel.findall("disable_collisions")}
        self.assertEqual(paare, {frozenset("ab"), frozenset("bc"),
                                 frozenset("ac")})
        self.assertIn('link1="a" link2="c" reason="User"', self.text())
        # In der Jazzy-Form und mit Pruefung bleibt die SRDF, wie sie ist.
        self.assertEqual(self.config.srdf_wirksam(URDF, SRDF, F.STIL_JAZZY),
                         SRDF)
        self.config.check_collisions = True
        self.assertEqual(self.config.srdf_wirksam(URDF, SRDF, F.STIL_HUMBLE),
                         SRDF)

    def test_hinweise(self):
        self.assertEqual(self.config.hinweise_fassung(F.STIL_HUMBLE), [])
        self.config.limits["j1"]["deceleration"] = -5.0
        self.config.check_collisions = False
        hinweise = self.config.hinweise_fassung(F.STIL_HUMBLE)
        self.assertEqual(len(hinweise), 2)
        self.assertIn("j1", hinweise[0])
        self.assertEqual(self.config.hinweise_fassung(F.STIL_JAZZY), [])

    def test_trac_ik_unter_humble(self):
        self.config.solver = M.KINEMATICS_SOLVERS[1]
        with mock.patch.object(F, "paket_vorhanden", return_value=False):
            self.assertTrue(any("TRAC-IK" in h for h in
                                self.config.hinweise_fassung(F.STIL_HUMBLE)))
            self.assertEqual(self.config.hinweise_fassung(F.STIL_JAZZY), [])
        with mock.patch.object(F, "paket_vorhanden", return_value=True):
            self.assertEqual(self.config.hinweise_fassung(F.STIL_HUMBLE), [])

    def test_paket_vorhanden(self):
        with tempfile.TemporaryDirectory() as ordner:
            moveit_core(ordner, "2.5.10")
            self.assertTrue(F.paket_vorhanden(
                "moveit_core", {"AMENT_PREFIX_PATH": ordner}))
            self.assertFalse(F.paket_vorhanden(
                "trac_ik_kinematics_plugin", {"AMENT_PREFIX_PATH": ordner}))
            self.assertFalse(F.paket_vorhanden("moveit_core", {}))

    @unittest.skipIf(yaml is None, "PyYAML fehlt")
    def test_yaml_typen(self):
        werte = yaml.safe_load(self.text())["/**"]["ros__parameters"]
        pipeline = werte["pilz_industrial_motion_planner"]
        self.assertIsInstance(pipeline["planning_plugin"], str)
        self.assertIsInstance(pipeline["request_adapters"], str)
        self.assertEqual(len(pipeline["request_adapters"].split()), 4)
        self.assertIs(type(pipeline["start_state_max_bounds_error"]), float)
        self.assertIs(type(pipeline["sampling_time"]), float)

    @unittest.skipIf(yaml is None, "PyYAML fehlt")
    def test_abschrift_fuer_moveitpy(self):
        # MoveItCpp liest unter Humble wie unter Jazzy
        # planning_pipelines.pipeline_names und darunter planning_plugin.
        import totg_rechner
        werte = yaml.safe_load(totg_rechner.params_fuer_moveitpy(
            self.text()))["/**"]["ros__parameters"]
        self.assertEqual(werte["planning_pipelines"],
                         {"pipeline_names": ["pilz_industrial_motion_planner"]})
        self.assertEqual(
            werte["pilz_industrial_motion_planner"]["planning_plugin"],
            "pilz_industrial_motion_planner/CommandPlanner")


if __name__ == "__main__":
    unittest.main(verbosity=1)
