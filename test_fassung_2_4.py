#!/usr/bin/env python3
"""Tests fuer urdf_gui 2.4: Humble und Jazzy. Ohne ROS, ohne Tk.

    python3 test_fassung_2_4.py

Geprueft wird:

    - MODUL_STAENDE fuehrt ros_fassung (1) und moveit_konfig (3),
    - die Fusszeile zeigt die Distribution, das Protokoll nennt sie,
    - _moveit_start schreibt die Hinweise der Fassung ins Protokoll,
    - totg_rechner nimmt MoveIt, wo moveit_py TOTG anbietet, sonst unter
      Humble den Nachbau, und meldet unter Jazzy ein fehlendes moveit_py,
    - totg_rechner rechnet mit dem Nachbau eine ganze Folge bis zur
      Antwort, die totg_folge.antwort_lesen annimmt.

urdf_gui.py wird nicht importiert, sondern als Quelltext gelesen -- wie in
test_fassung_2_3.py. moveit_py wird durch Attrappen in sys.modules
ersetzt; so laeuft der Test mit und ohne ROS gleich.
"""

import ast
import json
import os
import sys
import tempfile
import types
import unittest
from unittest import mock

import moveit_konfig
import ros_fassung
import totg_folge
import totg_rechner

try:
    import yaml
except ImportError:                                  # ohne ROS-Umgebung
    yaml = None

HIER = os.path.dirname(os.path.abspath(__file__))
GUI = os.path.join(HIER, "urdf_gui.py")

KEIN_MOVEIT_PY = {"moveit": None, "moveit.core": None,
                  "moveit.core.robot_trajectory": None}

URDF = ('<robot name="r"><link name="base"/><link name="l1"/><link name="l2"/>'
        '<link name="tcp"/>'
        '<joint name="j1" type="revolute"><parent link="base"/>'
        '<child link="l1"/><axis xyz="0 0 1"/>'
        '<limit lower="-3" upper="3" effort="1" velocity="1"/></joint>'
        '<joint name="j2" type="revolute"><parent link="l1"/>'
        '<child link="l2"/><axis xyz="0 1 0"/>'
        '<limit lower="-3" upper="3" effort="1" velocity="1"/></joint>'
        '<joint name="flansch" type="fixed"><parent link="l2"/>'
        '<child link="tcp"/></joint></robot>')
SRDF = ('<?xml version="1.0"?>\n<robot name="r">\n  <group name="manipulator">'
        '\n    <chain base_link="base" tip_link="tcp"/>\n  </group>\n</robot>\n')


def gui_baum():
    with open(GUI, encoding="utf-8") as datei:
        return ast.parse(datei.read())


def methode(name):
    klasse = next(k for k in gui_baum().body
                  if isinstance(k, ast.ClassDef) and k.name == "UrdfViewer")
    knoten = next(f for f in klasse.body
                  if isinstance(f, ast.FunctionDef) and f.name == name)
    return ast.unparse(knoten)


def fassung(stil):
    distro = "humble" if stil == ros_fassung.STIL_HUMBLE else "jazzy"
    return ros_fassung.Fassung(distro, "ROS_DISTRO", "", "", stil)


def moveit_py_attrappe(mit_totg):
    """moveit.core.robot_trajectory mit oder ohne die TOTG-Methode."""
    modul = types.ModuleType("moveit.core.robot_trajectory")

    class RobotTrajectory:
        pass

    if mit_totg:
        RobotTrajectory.apply_totg_time_parameterization = lambda *a, **k: True
    modul.RobotTrajectory = RobotTrajectory
    return {"moveit": types.ModuleType("moveit"),
            "moveit.core": types.ModuleType("moveit.core"),
            "moveit.core.robot_trajectory": modul}


class MitFassung(unittest.TestCase):
    """Setzt die erkannte Fassung fuer einen Test und stellt sie zurueck."""

    def setUp(self):
        self._vorher = ros_fassung._AKTUELL

    def tearDown(self):
        ros_fassung._AKTUELL = self._vorher

    def setze(self, stil):
        ros_fassung._AKTUELL = fassung(stil)


# ----------------------------------------------------------------------------
# Oberflaeche
# ----------------------------------------------------------------------------

class Oberflaeche(unittest.TestCase):

    def test_modul_staende(self):
        for knoten in gui_baum().body:
            if (isinstance(knoten, ast.Assign)
                    and getattr(knoten.targets[0], "id", "") == "MODUL_STAENDE"):
                staende = {k.id: v.value for k, v
                           in zip(knoten.value.keys, knoten.value.values)}
                break
        else:
            self.fail("MODUL_STAENDE nicht gefunden")
        self.assertEqual(staende["ros_fassung"], 1)
        self.assertEqual(staende["moveit_konfig"], 3)
        self.assertEqual(ros_fassung.STAND, 1)
        self.assertEqual(moveit_konfig.STAND, 3)

    def test_fassung_einmal_erkannt(self):
        with open(GUI, encoding="utf-8") as datei:
            self.assertIn("\nFASSUNG = ros_fassung.aktuell()\n", datei.read())

    def test_fusszeile_zeigt_die_distribution(self):
        self.assertIn("FASSUNG.text()", methode("_build_foot"))

    def test_protokoll_beim_start(self):
        self.assertIn("FASSUNG.beschreibung()", methode("__init__"))

    def test_hinweise_beim_start_von_move_group(self):
        rumpf = methode("_moveit_start")
        self.assertIn("hinweise_fassung()", rumpf)
        # Erst nach dem gelungenen Start, nicht davor.
        self.assertLess(rumpf.index("self.moveit.start("),
                        rumpf.index("hinweise_fassung()"))


# ----------------------------------------------------------------------------
# Wer TOTG rechnet
# ----------------------------------------------------------------------------

class TotgQuelle(MitFassung):

    def test_humble_ohne_moveit_py(self):
        self.setze(ros_fassung.STIL_HUMBLE)
        with mock.patch.dict(sys.modules, KEIN_MOVEIT_PY):
            self.assertEqual(totg_rechner.totg_quelle(),
                             totg_rechner.QUELLE_NACHBAU)

    def test_humble_moveit_py_ohne_totg(self):
        # So ist moveit_py 2.5.10.
        self.setze(ros_fassung.STIL_HUMBLE)
        with mock.patch.dict(sys.modules, moveit_py_attrappe(False)):
            self.assertEqual(totg_rechner.totg_quelle(),
                             totg_rechner.QUELLE_NACHBAU)

    def test_moveit_geht_vor(self):
        for stil in (ros_fassung.STIL_HUMBLE, ros_fassung.STIL_JAZZY):
            self.setze(stil)
            with mock.patch.dict(sys.modules, moveit_py_attrappe(True)):
                self.assertEqual(totg_rechner.totg_quelle(),
                                 totg_rechner.QUELLE_MOVEIT, stil)

    def test_jazzy_ohne_moveit_py_ist_ein_fehler(self):
        self.setze(ros_fassung.STIL_JAZZY)
        with mock.patch.dict(sys.modules, KEIN_MOVEIT_PY):
            self.assertIsNone(totg_rechner.totg_quelle())
            with self.assertRaises(RuntimeError) as fall:
                totg_rechner.rechne({"stand": 2}, tempfile.gettempdir())
        self.assertIn("ros-jazzy-moveit-py", str(fall.exception))


# ----------------------------------------------------------------------------
# Eine ganze Folge mit dem Nachbau
# ----------------------------------------------------------------------------

def konfiguration():
    config = moveit_konfig.MoveItConfig()
    config.limits = {"j1": {"velocity": 1.0, "acceleration": 2.0,
                            "deceleration": -2.0, "jerk": None},
                     "j2": {"velocity": 0.5, "acceleration": 1.0,
                            "deceleration": -1.0, "jerk": None}}
    return config


def auftrag(params_datei):
    """Wie totg_folge.anfrage ihn baut: Start, drei Punkte, ein Halt."""
    return {"params_datei": params_datei, "gruppe": "manipulator",
            "gelenke": ["j1", "j2"], "start": {"j1": 0.0, "j2": 0.0},
            "namen": ["Start", "A", "B", "C"],
            "wegpunkte": [[0.0, 0.0], [1.0, 0.0], [1.0, 0.5], [0.2, 0.9]],
            "velocity_scaling": 1.0, "acceleration_scaling": 1.0,
            "path_tolerance": 0.1, "resample_dt": 0.01,
            "min_angle_change": 0.001, "abschnitte": [[0, 2], [2, 3]],
            "umkehr": [], "stand": totg_folge.STAND}


class NachbauImRechner(MitFassung):

    def pruefe_antwort(self, antwort):
        self.assertTrue(antwort["ok"])
        self.assertEqual(antwort["totg_quelle"], totg_rechner.QUELLE_NACHBAU)
        self.assertIn("nachgebaut", antwort["moveit_version"])
        self.assertEqual(len(antwort["teilbahnen"]), 2)
        gelesen = totg_folge.antwort_lesen(json.dumps(antwort), ["j1", "j2"])
        punkte = gelesen["points"]
        self.assertGreater(len(punkte), 100)
        zeiten = [p[0] for p in punkte]
        self.assertEqual(zeiten, sorted(zeiten))
        # Am Halt (B) steht die Bahn still, am Ende ebenso.
        ende_a = antwort["teilbahnen"][0] - 1
        self.assertAlmostEqual(punkte[ende_a][1]["j2"], 0.5, places=9)
        self.assertEqual(punkte[ende_a][2], {"j1": 0.0, "j2": 0.0})
        self.assertAlmostEqual(punkte[-1][1]["j1"], 0.2, places=9)
        # Grenzen: j2 hoechstens 0.5 rad/s.
        self.assertLessEqual(max(abs(p[2]["j2"]) for p in punkte),
                             0.5 * (1.0 + 1e-6))

    def test_ohne_yaml_mit_derselben_rechnung(self):
        # Der Rechner liest die Parameterdatei mit PyYAML. Ohne PyYAML
        # (hier: Windows ohne ROS) bekommt er dieselben Werte direkt.
        self.setze(ros_fassung.STIL_HUMBLE)
        config = konfiguration()
        params = {"robot_description": URDF,
                  "robot_description_semantic": SRDF,
                  "robot_description_planning": {"joint_limits": {
                      name: {"has_velocity_limits": True,
                             "max_velocity": werte["velocity"],
                             "has_acceleration_limits": True,
                             "max_acceleration": werte["acceleration"]}
                      for name, werte in config.limits.items()}}}
        with mock.patch.dict(sys.modules, KEIN_MOVEIT_PY), \
                mock.patch.object(totg_rechner, "parameter_lesen",
                                  return_value=params):
            antwort = totg_rechner.rechne(auftrag("egal.yaml"),
                                          tempfile.gettempdir())
        self.pruefe_antwort(antwort)

    @unittest.skipIf(yaml is None, "PyYAML fehlt")
    def test_mit_der_parameterdatei_der_humble_form(self):
        self.setze(ros_fassung.STIL_HUMBLE)
        with tempfile.TemporaryDirectory() as ordner:
            pfad = os.path.join(ordner, "move_group.yaml")
            with open(pfad, "w", encoding="utf-8") as datei:
                datei.write(konfiguration().params_yaml(
                    URDF, SRDF, stil=ros_fassung.STIL_HUMBLE))
            with mock.patch.dict(sys.modules, KEIN_MOVEIT_PY):
                antwort = totg_rechner.rechne(auftrag(pfad), ordner)
        self.pruefe_antwort(antwort)


if __name__ == "__main__":
    unittest.main(verbosity=1)
