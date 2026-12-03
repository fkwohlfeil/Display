#!/usr/bin/env python3
"""Fassung 2.5: COPP als viertes Verfahren, An ROS 2. Ohne ROS, ohne Tk.

    python3 test_fassung_2_5.py

Was sich in 2.5 an Staenden, Verdrahtung und Dateien aendert -- als
Anker, damit eine spaetere Fassung es bewusst aendert und nicht nebenbei:

    - copp_folge Stand 1, bahn_uebergabe Stand 1, ros_bruecke Stand 3;
      MODUL_STAENDE fuehrt bahn_uebergabe und ros_bruecke 3
    - copp_wrapper: Crate copp auf genau 0.2.2 festgelegt, die Antwort
      nennt dieselbe Fassung; Stand des Wrappers = WRAPPER_STAND des Rechners
    - display_launch4.py reicht copp_wrapper als COPP_WRAPPER weiter
    - display2.rviz traegt die Anzeige Trajectory, ausgeschaltet
    - .gitattributes/.gitignore kennen bin/ und target/ des Wrappers
"""

import ast
import os
import re
import unittest

import bahn_uebergabe
import copp_folge
import copp_rechner
import ros_bruecke

HIER = os.path.dirname(os.path.abspath(__file__))


def lesen(*teile):
    with open(os.path.join(HIER, *teile), encoding="utf-8") as datei:
        return datei.read()


class Staende(unittest.TestCase):

    def test_module(self):
        self.assertEqual(copp_folge.STAND, 1)
        self.assertEqual(copp_folge.AUFTRAG_STAND, copp_rechner.STAND)
        self.assertEqual(bahn_uebergabe.STAND, 1)
        self.assertEqual(ros_bruecke.STAND, 3)

    def test_modul_staende(self):
        baum = ast.parse(lesen("urdf_gui.py"))
        for knoten in baum.body:
            if (isinstance(knoten, ast.Assign)
                    and getattr(knoten.targets[0], "id", "") == "MODUL_STAENDE"):
                staende = {k.id: v.value for k, v
                           in zip(knoten.value.keys, knoten.value.values)}
                break
        else:
            self.fail("MODUL_STAENDE nicht gefunden")
        self.assertEqual(staende["bahn_uebergabe"], 1)
        self.assertEqual(staende["ros_bruecke"], 3)
        # bahn_uebergabe vor ros_bruecke: die Module haengen nur nach vorn ab.
        namen = list(staende)
        self.assertLess(namen.index("bahn_uebergabe"),
                        namen.index("ros_bruecke"))

    def test_kopf_nennt_2_5(self):
        quelle = lesen("urdf_gui.py")
        self.assertIn("2.5 stellt der Punktfolge COPP als viertes Verfahren",
                      quelle)
        self.assertIn('if getattr(copp_folge, "STAND", 0) != 1:', quelle)


class Wrapper(unittest.TestCase):

    def test_fassung_festgelegt(self):
        cargo = lesen("copp_wrapper", "Cargo.toml")
        self.assertRegex(cargo, r'(?m)^copp = "=0\.2\.2"$')
        haupt = lesen("copp_wrapper", "src", "main.rs")
        self.assertIn('pub const COPP_VERSION: &str = "0.2.2";', haupt)
        sperre = lesen("copp_wrapper", "Cargo.lock")
        self.assertRegex(sperre, r'name = "copp"\nversion = "0\.2\.2"')

    def test_stand_passt_zum_rechner(self):
        auftrag = lesen("copp_wrapper", "src", "auftrag.rs")
        stand = int(re.search(r"pub const STAND: i64 = (\d+);",
                              auftrag).group(1))
        self.assertEqual(stand, copp_rechner.WRAPPER_STAND)

    def test_programm_liegt_bereit(self):
        programm = copp_folge.WRAPPER_STANDARD
        self.assertTrue(os.path.isfile(programm), programm)
        self.assertTrue(os.access(programm, os.X_OK), "chmod +x fehlt")


class Dateien(unittest.TestCase):

    def test_launch(self):
        launch = lesen("display_launch4.py")
        self.assertIn('"copp_wrapper"', launch)
        self.assertIn('SetEnvironmentVariable("COPP_WRAPPER", copp_wrapper)',
                      launch)
        self.assertIn('os.path.join(HERE, "copp_wrapper", "bin",', launch)

    def test_rviz(self):
        try:
            import yaml
        except ImportError:
            self.skipTest("PyYAML fehlt")
        rviz = yaml.safe_load(lesen("display2.rviz"))
        anzeigen = rviz["Visualization Manager"]["Displays"]
        bahn = [a for a in anzeigen
                if a.get("Class") == "moveit_rviz_plugin/Trajectory"]
        self.assertEqual(len(bahn), 1)
        self.assertFalse(bahn[0]["Enabled"])
        self.assertEqual(bahn[0]["Trajectory Topic"],
                         bahn_uebergabe.ANZEIGE_THEMA)

    def test_git(self):
        self.assertIn("copp_wrapper/bin/* binary", lesen(".gitattributes"))
        self.assertIn("*.rs     text eol=lf", lesen(".gitattributes"))
        self.assertIn("/copp_wrapper/target/", lesen(".gitignore"))


if __name__ == "__main__":
    unittest.main(verbosity=1)
