#!/usr/bin/env python3
"""copp_rechner.py: Wrapper-Auftrag, Ablauf, Antwort. Ohne ROS, ohne Tk.

    python3 test_copp_rechner.py

Die Abbildung auf den Wrapper-Auftrag und die Fehlerwege laufen mit einem
Ersatz-Wrapper (Python-Skript). Liegt der echte copp_wrapper ausfuehrbar
in copp_wrapper/bin/, rechnet ein Teil der Tests mit ihm: alle drei Loeser
gegen dieselbe Folge, Grenzen an den Stuetzstellen, exakte Endpunkte.
"""

import json
import math
import os
import stat
import subprocess
import sys
import tempfile
import unittest

import copp_folge
import copp_rechner as R

ECHT = copp_folge.WRAPPER_STANDARD
HAT_ECHTEN = os.path.isfile(ECHT) and os.access(ECHT, os.X_OK)

GRENZEN = {"min_position": [-3.0, -3.0, -3.0],
           "max_position": [3.0, 3.0, 3.0],
           "max_velocity": [1.5, 1.5, 2.0],
           "max_acceleration": [3.0, 3.0, 4.0],
           "max_jerk": [30.0, 30.0, 40.0]}

# Ersatz-Wrapper: schreibt den Auftrag zurueck und eine formale Antwort.
ERSATZ = r'''#!/usr/bin/env python3
import json, os, sys
auftrag = json.load(open(sys.argv[1]))
art = os.environ.get("ART", "gut")
if art == "abgelehnt":
    json.dump({"ok": False, "fehler": "Abschnitt P0 -> P2: Umkehr"}, open(sys.argv[2], "w"))
    sys.exit(1)
if art == "stumm":
    sys.exit(4)
teil = []
for a, b in auftrag["abschnitte"]:
    teil.append(b - a + 1 if not teil else b - a)
punkte = []
t = 0.0
for i, q in enumerate(auftrag["wegpunkte"]):
    punkte.append([t, q, [0.0] * len(q)])
    t += 0.5
json.dump({"ok": True, "stand": 1, "rechner": "copp_wrapper", "copp_version": "0.2.2",
           "loeser": auftrag["loeser"], "loeser_anzeige": "X", "gelenke": auftrag["gelenke"],
           "punkte": punkte, "beschleunigungen": [[0.0] * len(auftrag["gelenke"])] * len(punkte),
           "dauer_s": punkte[-1][0], "teilbahnen": teil, "hinweise": ["vom Wrapper"],
           "rechenzeit_s": 0.01, "echo": auftrag}, open(sys.argv[2], "w"))
'''


def auftrag(**weiter):
    a = {"stand": 1, "verfahren": "COPP", "gelenke": ["a", "b", "c"],
         "namen": ["Start", "P1", "P2", "P3", "P4", "P5"],
         "wegpunkte": [[0.0, 0.0, 0.0], [0.5, 0.2, -0.1], [1.0, 0.6, 0.3],
                       [1.0005, 0.6, 0.3], [0.2, 0.9, 0.5], [0.0, 0.0, 0.0]],
         "abschnitte": [[0, 2], [2, 5]], "umkehr": [],
         "velocity_scaling": 0.8, "acceleration_scaling": 0.5,
         "jerk_scaling": 0.5, "path_tolerance": 0.05, "resample_dt": 0.01,
         "min_angle_change": 0.001, "loeser": "topp3_socp",
         "stuetzabstand_rad": 0.01, "stuetzstellen_min": 31,
         "stuetzstellen_max": 401, "iterationen": 2,
         "ziele": {"zeit": 1.0, "energie": 0.2, "ruckvariation": 0.0},
         "grenzen": json.loads(json.dumps(GRENZEN))}
    a.update(weiter)
    return a


class WrapperAuftrag(unittest.TestCase):

    def test_abbildung(self):
        job, karte = R.wrapper_auftrag(auftrag())
        # P3 liegt innerhalb von 0.001 bei P2 und faellt weg.
        self.assertEqual(job["namen"], ["Start", "P1", "P2", "P4", "P5"])
        self.assertEqual(karte["verworfen"], ["P3"])
        self.assertEqual(job["abschnitte"], [[0, 2], [2, 4]])
        # An den Abschnittsgrenzen kein Ueberschleifen, innen die Toleranz.
        self.assertEqual(job["ueberschleifen_rad"], [0.0, 0.05, 0.0, 0.05, 0.0])
        self.assertEqual(job["stand"], R.WRAPPER_STAND)
        self.assertEqual(job["jerk_scaling"], 0.5)
        self.assertEqual(job["stuetzstellen"],
                         {"abstand_rad": 0.01, "min": 31, "max": 401})
        self.assertEqual(job["grenzen"]["max_jerk"], [30.0, 30.0, 40.0])
        self.assertEqual(karte["abschnitte"], [0, 1])
        self.assertEqual(karte["ohne_bewegung"], [])

    def test_abschnitt_ohne_bewegung(self):
        a = auftrag(namen=["Start", "P1", "P2", "P3"],
                    wegpunkte=[[0.0, 0.0, 0.0], [0.5, 0.2, 0.1],
                               [0.5, 0.2, 0.1], [0.0, 0.3, 0.0]],
                    abschnitte=[[0, 1], [1, 2], [2, 3]])
        job, karte = R.wrapper_auftrag(a)
        self.assertEqual(karte["ohne_bewegung"], ["P1 -> P2"])
        self.assertEqual(karte["abschnitte"], [0, 2])
        self.assertEqual(job["abschnitte"], [[0, 1], [1, 2]])
        self.assertEqual(job["namen"], ["Start", "P1", "P3"])

    def test_keine_bewegung_ist_fehler(self):
        a = auftrag(namen=["Start", "P1"],
                    wegpunkte=[[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
                    abschnitte=[[0, 1]])
        with self.assertRaises(R.CoppFehler):
            R.wrapper_auftrag(a)

    def test_grenzen_aus_der_datei_wenn_sie_fehlen(self):
        a = auftrag()
        del a["grenzen"]
        with self.assertRaises(R.CoppFehler):
            R.wrapper_auftrag(a)


class Ablauf(unittest.TestCase):

    def setUp(self):
        self.ordner = tempfile.mkdtemp()
        self.wrapper = os.path.join(self.ordner, "copp_wrapper")
        with open(self.wrapper, "w") as datei:
            datei.write(ERSATZ.replace("/usr/bin/env python3", sys.executable))
        os.chmod(self.wrapper, stat.S_IRWXU)
        self.alt = os.environ.get("ART")
        os.environ["ART"] = "gut"

    def tearDown(self):
        if self.alt is None:
            os.environ.pop("ART", None)
        else:
            os.environ["ART"] = self.alt

    def test_gut(self):
        a = auftrag(wrapper=self.wrapper,
                    namen=["Start", "P1", "P2", "P3"],
                    wegpunkte=[[0.0, 0.0, 0.0], [0.5, 0.2, 0.1],
                               [0.5, 0.2, 0.1], [0.0, 0.3, 0.0]],
                    abschnitte=[[0, 1], [1, 2], [2, 3]])
        antwort = R.rechne(a, self.ordner)
        self.assertEqual(antwort["teilbahnen"], [2, 0, 1])
        self.assertEqual(antwort["teilbahnen_wrapper"], [2, 1])
        self.assertEqual(antwort["ohne_bewegung"], ["P1 -> P2"])
        self.assertIn("Abschnitt(e) ohne Bewegung: P1 -> P2",
                      antwort["hinweise"])
        self.assertIn("vom Wrapper", antwort["hinweise"])
        self.assertEqual(antwort["eingang"], 4)
        self.assertEqual(antwort["rechner"], "copp_rechner")
        self.assertEqual(antwort["rechner_stand"], R.STAND)
        self.assertEqual(antwort["stand"], 1)
        self.assertTrue(os.path.isdir(antwort["arbeitsordner_wrapper"]))
        self.assertTrue(os.path.basename(
            antwort["arbeitsordner_wrapper"]).startswith("copp_lauf_"))

    def test_fehlerwege(self):
        with self.assertRaises(R.CoppFehler):
            R.rechne(auftrag(wrapper="/gibt/es/nicht"), self.ordner)
        with self.assertRaises(R.CoppFehler) as fall:
            R.rechne(auftrag(wrapper=self.wrapper, stand=R.STAND + 1),
                     self.ordner)
        self.assertIn("Stand", str(fall.exception))
        a = auftrag(wrapper=self.wrapper)
        del a["verfahren"]
        with self.assertRaises(R.CoppFehler) as fall:
            R.rechne(a, self.ordner)
        self.assertIn("copp_bahn.py", str(fall.exception))
        os.environ["ART"] = "abgelehnt"
        with self.assertRaises(R.CoppFehler) as fall:
            R.rechne(auftrag(wrapper=self.wrapper), self.ordner)
        self.assertIn("copp_wrapper: Abschnitt P0 -> P2: Umkehr",
                      str(fall.exception))
        os.environ["ART"] = "stumm"
        with self.assertRaises(R.CoppFehler) as fall:
            R.rechne(auftrag(wrapper=self.wrapper), self.ordner)
        self.assertIn("ohne lesbare Antwort, Code 4", str(fall.exception))

    def test_main_schreibt_immer_eine_antwort(self):
        pfad_a = os.path.join(self.ordner, "auftrag.json")
        pfad_w = os.path.join(self.ordner, "antwort.json")
        with open(pfad_a, "w") as datei:
            json.dump(auftrag(wrapper="/gibt/es/nicht"), datei)
        lauf = subprocess.run([sys.executable, "-B", R.__file__, pfad_a,
                               pfad_w], capture_output=True, text=True)
        self.assertEqual(lauf.returncode, 1)
        with open(pfad_w) as datei:
            antwort = json.load(datei)
        self.assertFalse(antwort["ok"])
        self.assertIn("CoppFehler: copp_wrapper nicht ausfuehrbar",
                      antwort["fehler"])
        lauf = subprocess.run([sys.executable, "-B", R.__file__],
                              capture_output=True, text=True)
        self.assertEqual(lauf.returncode, 2)


@unittest.skipUnless(HAT_ECHTEN, f"copp_wrapper fehlt: {ECHT}")
class Echt(unittest.TestCase):
    """Mit dem gebauten copp_wrapper."""

    def setUp(self):
        self.ordner = tempfile.mkdtemp()

    def test_alle_loeser(self):
        dauer = {}
        for loeser in ("topp3_socp", "topp3_lp", "copp3_socp"):
            a = auftrag(loeser=loeser, wrapper=ECHT)
            antwort = R.rechne(a, self.ordner)
            punkte = antwort["punkte"]
            # Anfang und Ende exakt, im Stillstand
            self.assertEqual(punkte[0][1], a["wegpunkte"][0])
            self.assertEqual(punkte[-1][1], a["wegpunkte"][-1])
            self.assertTrue(all(v == 0.0 for v in punkte[-1][2]))
            self.assertEqual(sum(antwort["teilbahnen"]), len(punkte))
            self.assertEqual(antwort["verworfen_punkte"], ["P3"])
            st = antwort["grenzpruefung_stuetzstellen"]
            for f in ("v_faktor_max", "a_faktor_max", "j_faktor_max"):
                self.assertLess(st[f], 1.0 + 1e-6, (loeser, f, st[f]))
                self.assertLess(antwort["grenzpruefung"][f], 1.01)
            # Override: v-Grenze 0.8 * 1.5
            self.assertAlmostEqual(antwort["vorgaben"]["max_velocity"][0], 1.2)
            for t, q, v in punkte:
                self.assertTrue(all(math.isfinite(x) for x in q + v))
            dauer[loeser] = antwort["dauer_s"]
        # COPP3 mit Energie ist langsamer als zeitoptimal; LP und SOCP
        # liegen nah beieinander.
        self.assertGreater(dauer["copp3_socp"], dauer["topp3_socp"])
        self.assertLess(abs(dauer["topp3_lp"] - dauer["topp3_socp"])
                        / dauer["topp3_socp"], 0.02)

    def test_pruefen(self):
        lauf = subprocess.run([sys.executable, "-B", R.__file__, "--pruefen",
                               ECHT], capture_output=True, text=True)
        self.assertEqual(lauf.returncode, 0, lauf.stdout + lauf.stderr)
        self.assertIn("copp_wrapper Stand 1, copp 0.2.2", lauf.stdout)
        self.assertTrue(lauf.stdout.rstrip().endswith("ok"))


if __name__ == "__main__":
    unittest.main(verbosity=1)
