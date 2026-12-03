#!/usr/bin/env python3
"""copp_bahn.py: Auftrag ergaenzen, planen, CSV schreiben. Ohne ROS, ohne Tk.

    python3 test_copp_bahn.py

Die Parameterdatei entsteht wie in der Oberflaeche aus MoveItConfig und
bmKinematic.urdf. Mit dem gebauten copp_wrapper laeuft 'planen' ganz durch,
und die CSV muss bahn_viewer3.py --pruefen bestehen (braucht ein
importierbares tkinter, keinen Bildschirm). Die Weitergabe an ROS 2 prueft
test_ros_uebergabe.py.
"""

import argparse
import json
import os
import subprocess
import sys
import tempfile
import unittest

import copp_bahn
import copp_folge
import kinematik
import moveit_konfig
import urdf_modell

HIER = os.path.dirname(os.path.abspath(__file__))
ECHT = copp_folge.WRAPPER_STANDARD
HAT_ECHTEN = os.path.isfile(ECHT) and os.access(ECHT, os.X_OK)
try:
    import tkinter  # noqa: F401
    HAT_TK = True
except ImportError:
    HAT_TK = False


def optionen(**weiter):
    werte = dict(path_tolerance=None, resample_dt=None, stuetzabstand=None,
                 iterationen=None, runden=None, ziel_rel=None,
                 loeser=None, w_energie=None,
                 w_ruckvar=None, override_v=None, override_a=None,
                 wrapper=None)
    werte.update(weiter)
    return argparse.Namespace(**werte)


def totg_auftrag(ordner):
    """Eine Parameterdatei wie aus dem Parameterfenster und ein TOTG-Auftrag
    darauf, wie ihn die Oberflaeche unter /tmp/urdf_gui_totg_* ablegt."""
    _root, name, links, joints, xml = urdf_modell.parse(
        os.path.join(HIER, "bmKinematic.urdf"))
    konfig = moveit_konfig.MoveItConfig()
    aktiv = konfig.sync_joints(joints)
    wurzel = kinematik.root_links(links, joints)[0]
    tip = [n for n in kinematik.leaf_links(links, joints) if n != wurzel][0]
    srdf = moveit_konfig.build_srdf(name, links, joints, tip=tip)
    params = os.path.join(ordner, "move_group.yaml")
    with open(params, "w") as datei:
        datei.write(konfig.params_yaml(xml, srdf))
    grenzen = {j["name"]: (j["lower"], j["upper"]) for j in joints}

    def punkt(*anteile):
        return [grenzen[g][0] + a * (grenzen[g][1] - grenzen[g][0])
                for g, a in zip(aktiv, anteile)]

    n = len(aktiv)
    wegpunkte = [punkt(*[0.5] * n),
                 punkt(0.6, 0.45, 0.55, 0.5, 0.52, 0.5),
                 punkt(0.65, 0.55, 0.5, 0.45, 0.5, 0.55),
                 punkt(*[0.5] * n)]
    start = {j["name"]: 0.0 for j in joints if j["type"] != "fixed"}
    start.update(zip(aktiv, wegpunkte[0]))
    return {"params_datei": params, "gruppe": moveit_konfig.MOVEIT_GROUP,
            "gelenke": aktiv, "start": start,
            "namen": ["Start", "P1", "P2", "P3"], "wegpunkte": wegpunkte,
            "velocity_scaling": 0.5, "acceleration_scaling": 0.5,
            "path_tolerance": 0.05, "resample_dt": 0.01,
            "min_angle_change": 0.001, "abschnitte": [[0, 3]], "umkehr": [],
            "stand": 2}, tip


class Ergaenzen(unittest.TestCase):

    def setUp(self):
        self.ordner = tempfile.mkdtemp()
        self.totg, self.tip = totg_auftrag(self.ordner)

    def test_totg_auftrag(self):
        auftrag, hinweise = copp_bahn.auftrag_ergaenzen(
            self.totg, optionen(loeser="TOPP3-LP", w_energie=0.4))
        self.assertIn("TOTG- oder Hand-Auftrag, zu COPP ergaenzt", hinweise)
        self.assertEqual(auftrag["verfahren"], "COPP")
        self.assertEqual(auftrag["stand"], copp_folge.AUFTRAG_STAND)
        self.assertEqual(auftrag["totg_stand"], 2)
        self.assertEqual(auftrag["loeser"], "topp3_lp")
        self.assertEqual(auftrag["ziele"]["energie"], 0.4)
        self.assertEqual(auftrag["jerk_scaling"], 0.5)
        # Ruck aus der Parameterdatei: moveit_konfig leitet 10 x a ab.
        self.assertEqual(auftrag["grenzen"]["max_jerk"],
                         [20.0] * len(auftrag["gelenke"]))
        self.assertEqual(auftrag["path_tolerance"], 0.05)

    def test_optionen_gehen_vor(self):
        auftrag, _ = copp_bahn.auftrag_ergaenzen(
            self.totg, optionen(path_tolerance=0.02, override_v=20.0,
                                override_a=30.0))
        self.assertEqual(auftrag["path_tolerance"], 0.02)
        self.assertEqual(auftrag["velocity_scaling"], 0.2)
        self.assertEqual(auftrag["acceleration_scaling"], 0.3)
        self.assertEqual(auftrag["jerk_scaling"], 0.3)

    def test_hand_auftrag(self):
        hand = {"gelenke": ["a", "b"],
                "wegpunkte": [[0, 0], [1, 0], [0, 0], [0, 1]],
                "grenzen": {"max_velocity": [1, 1],
                            "max_acceleration": [2, 2],
                            "max_jerk": [20, 20]}}
        auftrag, hinweise = copp_bahn.auftrag_ergaenzen(hand, optionen())
        # Umkehr an P1 wird zur Abschnittsgrenze
        self.assertEqual(auftrag["abschnitte"], [[0, 1], [1, 3]])
        self.assertTrue(any("Umkehr" in h for h in hinweise))
        self.assertEqual(auftrag["grenzen"]["max_position"],
                         [copp_folge.ENDLOS] * 2)

    def test_fehler(self):
        with self.assertRaises(copp_bahn.Fehler):
            copp_bahn.auftrag_ergaenzen({"gelenke": ["a"]}, optionen())
        hand = {"gelenke": ["a"], "wegpunkte": [[0], [1]]}
        with self.assertRaises(copp_bahn.Fehler) as fall:
            copp_bahn.auftrag_ergaenzen(hand, optionen())
        self.assertIn("params_datei", str(fall.exception))
        with self.assertRaises(copp_bahn.Fehler):
            copp_bahn.auftrag_ergaenzen(self.totg, optionen(path_tolerance=0))
        hand["grenzen"] = {"max_velocity": [1], "max_acceleration": [1]}
        with self.assertRaises(copp_bahn.Fehler) as fall:
            copp_bahn.auftrag_ergaenzen(hand, optionen())
        self.assertIn("max_jerk", str(fall.exception))

    def test_tcp(self):
        with open(os.path.join(HIER, "bmKinematic.urdf")) as datei:
            _n, links, joints = urdf_modell.parse_root(
                urdf_modell.ET.fromstring(datei.read()))
        self.assertEqual(copp_bahn.tcp_waehlen(links, joints), self.tip)
        with self.assertRaises(copp_bahn.Fehler):
            copp_bahn.tcp_waehlen(links, joints, "gibt_es_nicht")


@unittest.skipUnless(HAT_ECHTEN, f"copp_wrapper fehlt: {ECHT}")
class Planen(unittest.TestCase):

    def test_ganz(self):
        ordner = tempfile.mkdtemp()
        totg, tip = totg_auftrag(ordner)
        pfad_auftrag = os.path.join(ordner, "auftrag.json")
        with open(pfad_auftrag, "w") as datei:
            json.dump(totg, datei)
        csv = os.path.join(ordner, "plan.csv")
        antwort = os.path.join(ordner, "antwort.json")
        lauf = subprocess.run(
            [sys.executable, "-B", os.path.join(HIER, "copp_bahn.py"),
             "planen", pfad_auftrag, "--loeser", "COPP3-SOCP", "--csv", csv,
             "--antwort", antwort, "--stuetzabstand", "0.01"],
            capture_output=True, text=True, timeout=300)
        self.assertEqual(lauf.returncode, 0, lauf.stdout + lauf.stderr)
        self.assertIn("COPP3-SOCP (copp 0.2.2)", lauf.stdout)
        self.assertIn(f"(TCP {tip})", lauf.stdout)
        with open(csv) as datei:
            zeilen = datei.read().splitlines()
        self.assertTrue(zeilen[0].startswith("#roboter;"))
        meta = dict(z.split(";", 1) for z in zeilen if z.startswith("#")
                    and z.count(";") == 1)
        self.assertEqual(meta["#verfahren"], "COPP")
        self.assertEqual(meta["#loeser"], "COPP3-SOCP")
        self.assertEqual(meta["#ruck_begrenzt"], "True")
        self.assertEqual(meta["#tcp"], tip)
        self.assertEqual(meta["#endabweichung"], "0.0")
        with open(antwort) as datei:
            daten = json.load(datei)
        kopf = [z for z in zeilen if z.startswith("t_s;")][0].split(";")
        daten_zeilen = [z for z in zeilen if z and not z.startswith("#")
                        and not z.startswith("t_s;")]
        # Nichts verworfen, nichts gekappt (Rekorder so gross wie die Bahn)
        self.assertEqual(len(daten_zeilen), len(daten["punkte"]))
        self.assertIn("joint6_deg", kopf)          # Mimic-Gelenk dabei
        if HAT_TK:
            pruefung = subprocess.run(
                [sys.executable, "-B", os.path.join(HIER, "bahn_viewer3.py"),
                 "--pruefen", csv], capture_output=True, text=True,
                timeout=120)
            self.assertEqual(pruefung.returncode, 0,
                             pruefung.stdout + pruefung.stderr)
            self.assertIn("Achsen         7", pruefung.stdout)

    def test_senden_ohne_weg(self):
        lauf = subprocess.run(
            [sys.executable, "-B", os.path.join(HIER, "copp_bahn.py"),
             "senden", "x.json"], capture_output=True, text=True)
        self.assertEqual(lauf.returncode, 1)
        self.assertIn("Kein Weg gewaehlt", lauf.stderr)

    def test_pruefen(self):
        lauf = subprocess.run(
            [sys.executable, "-B", os.path.join(HIER, "copp_bahn.py"),
             "--pruefen"], capture_output=True, text=True, timeout=120)
        self.assertEqual(lauf.returncode, 0, lauf.stdout + lauf.stderr)
        self.assertIn("copp_wrapper Stand 1, copp 0.2.2", lauf.stdout)


if __name__ == "__main__":
    unittest.main(verbosity=1)
