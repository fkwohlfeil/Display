#!/usr/bin/env python3
"""copp_folge.py: Auftrag, Antwort, CSV-Zeilen. Ohne ROS, ohne Tk.

    python3 test_copp_folge.py

Der Wrapper ist ein leeres ausfuehrbares Skript (anfrage prueft nur, dass
er da und ausfuehrbar ist), die Grenzen kommen aus einem Stub -- wie in
test_intrinsic_folge.py.
"""

import json
import os
import stat
import tempfile
import unittest

import copp_folge
import sequenz
import totg_folge

GRENZEN = {"min_position": [-3.0, -3.0], "max_position": [3.0, 3.0],
           "max_velocity": [1.5, 2.0], "max_acceleration": [3.0, 4.0],
           "max_jerk": [30.0, 40.0]}

URDF = ('<robot name="r"><link name="a"/><link name="b"/><link name="c"/>'
        '<joint name="j1" type="revolute"><parent link="a"/><child link="b"/>'
        '<limit lower="-2" upper="2" velocity="1.1" effort="1"/></joint>'
        '<joint name="j2" type="continuous"><parent link="b"/>'
        '<child link="c"/></joint></robot>')


def posten(name, ziel, radius, fahrart="PTP", v=0.5, a=0.4):
    return {"group": "arm", "planner_id": fahrart, "velocity_scaling": v,
            "acceleration_scaling": a, "blend_radius": radius, "name": name,
            "goal": {"j1": ziel[0], "j2": ziel[1]}}


def nutzlast(*eintraege, start=(0.0, 0.0)):
    items = [dict(e) for e in eintraege]
    items[0]["start"] = {"j1": start[0], "j2": start[1]}
    return {"group": "arm", "items": items, "tag": 5}


class Aufrufe:
    """Stub fuer grenzen_lesen. Zaehlt, damit sich pruefen laesst, dass bei
    einer ungueltigen Liste nie gelesen wird."""

    def __init__(self, hinweise=(), fehler=None):
        self.zahl = 0
        self.hinweise = list(hinweise)
        self.fehler = fehler

    def __call__(self, params_datei, gelenke):
        self.zahl += 1
        if self.fehler:
            raise self.fehler
        return json.loads(json.dumps(GRENZEN)), list(self.hinweise)


class Basis(unittest.TestCase):

    def setUp(self):
        self.ordner = tempfile.mkdtemp()
        self.wrapper = os.path.join(self.ordner, "copp_wrapper")
        with open(self.wrapper, "w") as datei:
            datei.write("#!/bin/sh\n")
        os.chmod(self.wrapper, stat.S_IRWXU)
        self.lesen = Aufrufe(hinweise=["j2: continuous"])

    def anfrage(self, last, **weiter):
        weiter.setdefault("wrapper", self.wrapper)
        weiter.setdefault("grenzen_lesen", self.lesen)
        return copp_folge.anfrage(last, ["j1", "j2"], [True, True],
                                  "/x/move_group.yaml", **weiter)


class Parameter(unittest.TestCase):

    def test_gueltig(self):
        self.assertEqual(copp_folge.pruefe_parameter(
            "COPP3-SOCP", "0.05", "0.01", "0.005", "0.1", "0"), ())

    def test_fehler_benennen_feld_und_copp(self):
        for argumente, wort in (
                (("XY", 0.1, 0.01), "Loeser"),
                (("TOPP3-SOCP", 0.0, 0.01), "path_tolerance"),
                (("TOPP3-SOCP", 0.1, 5.0), "resample_dt"),
                (("TOPP3-SOCP", 0.1, 0.01, 0.0), "stuetzabstand"),
                (("TOPP3-SOCP", 0.1, 0.01, 0.005, -1), "w_energie"),
                (("TOPP3-SOCP", 0.1, 0.01, 0.005, 0, "x"), "w_ruckvar"),
                (("TOPP3-SOCP", 0.1, 0.01, 0.005, "nan"), "w_energie")):
            befunde = copp_folge.pruefe_parameter(*argumente)
            self.assertTrue(befunde, argumente)
            self.assertTrue(all(b.stufe == sequenz.FEHLER for b in befunde))
            text = " ".join(b.text for b in befunde)
            self.assertIn(wort, text)
            self.assertNotIn("TOTG", text)


class Anfrage(Basis):

    def test_auftrag(self):
        last = nutzlast(posten("P1", (0.5, 0.2), 0.05, "LIN"),
                        posten("P2", (1.0, 0.6), 0.0),
                        posten("P3", (0.2, 0.9), 0.05),
                        posten("P4", (0.0, 0.0), 0.0))
        auftrag, befunde = self.anfrage(last, loeser="COPP3-SOCP",
                                        path_tolerance=0.04, energie=0.3)
        self.assertIsNotNone(auftrag, befunde)
        self.assertEqual(auftrag["stand"], copp_folge.AUFTRAG_STAND)
        self.assertEqual(auftrag["verfahren"], "COPP")
        self.assertEqual(auftrag["loeser"], "copp3_socp")
        self.assertEqual(auftrag["wrapper"], self.wrapper)
        self.assertEqual(auftrag["namen"], ["Start", "P1", "P2", "P3", "P4"])
        self.assertEqual(auftrag["abschnitte"], [[0, 2], [2, 4]])
        self.assertEqual(auftrag["path_tolerance"], 0.04)
        self.assertEqual(auftrag["velocity_scaling"], 0.5)
        # Ruck wird mit der Beschleunigung skaliert.
        self.assertEqual(auftrag["jerk_scaling"], 0.4)
        self.assertEqual(auftrag["ziele"],
                         {"zeit": 1.0, "energie": 0.3, "ruckvariation": 0.0})
        self.assertEqual(auftrag["grenzen"]["max_jerk"], [30.0, 40.0])
        self.assertEqual(auftrag["grenzen_hinweise"], ["j2: continuous"])
        self.assertEqual(auftrag["stuetzstellen_min"],
                         copp_folge.STUETZSTELLEN_MIN)
        texte = [b.text for b in befunde]
        self.assertTrue(any("COPP verbindet die Punkte im Gelenkraum" in t
                            for t in texte), texte)
        self.assertTrue(any(t.startswith("Genauhalt (Radius 0) an P2. COPP")
                            for t in texte), texte)
        self.assertTrue(any("Ueberschliffen mit path_tolerance 0.04: P1, P3"
                            in t for t in texte), texte)
        # Ruck mal Beschleunigungs-Override 0.4: 30 -> 12, 40 -> 16.
        self.assertTrue(any("j1 12, j2 16 rad/s^3" in t for t in texte),
                        texte)
        self.assertFalse(any("TOTG" in t for t in texte), texte)
        # JSON-fest
        self.assertEqual(json.loads(copp_folge.auftrag_text(auftrag)),
                         auftrag)

    def test_umkehr_und_dichte_punkte(self):
        last = nutzlast(posten("P1", (1.0, 0.0), 0.05),
                        posten("P2", (0.0, 0.0), 0.05),
                        posten("P3", (0.0005, 0.0), 0.05),
                        posten("P4", (0.0, 1.0), 0.0))
        auftrag, befunde = self.anfrage(last)
        self.assertIsNotNone(auftrag, befunde)
        self.assertEqual(auftrag["umkehr"], [1])
        texte = [b.text for b in befunde]
        self.assertTrue(any("P1: die Bahn kehrt dort im Gelenkraum um. COPP"
                            in t for t in texte), texte)
        self.assertTrue(any("P3 liegt innerhalb von 0.001" in t
                            and "COPP verwirft ihn" in t for t in texte),
                        texte)

    def test_topp3_mit_gewichten_ist_hinweis(self):
        last = nutzlast(posten("P1", (0.5, 0.2), 0.0))
        auftrag, befunde = self.anfrage(last, loeser="TOPP3-LP", energie=0.5)
        self.assertIsNotNone(auftrag)
        self.assertEqual(auftrag["loeser"], "topp3_lp")
        self.assertTrue(any(b.stufe == sequenz.HINWEIS
                            and "wirken nur bei COPP3-SOCP" in b.text
                            for b in befunde))

    def test_gemischte_achsen_ohne_moveit_satz(self):
        last = nutzlast(posten("P1", (0.5, 0.2), 0.0))
        _auftrag, befunde = copp_folge.anfrage(
            last, ["j1", "j2"], [True, False], "/x.yaml",
            wrapper=self.wrapper, grenzen_lesen=self.lesen)
        texte = [b.text for b in befunde]
        self.assertTrue(any("Dreh- und Schubachsen gemischt" in t
                            for t in texte))
        self.assertFalse(any("MoveIt warnt" in t for t in texte), texte)

    def test_fehlerwege(self):
        gut = nutzlast(posten("P1", (0.5, 0.2), 0.0))
        auftrag, befunde = self.anfrage(gut, wrapper="/gibt/es/nicht")
        self.assertIsNone(auftrag)
        self.assertIn("copp_wrapper nicht ausfuehrbar", befunde[-1].text)
        self.assertEqual(self.lesen.zahl, 0)

        auftrag, befunde = self.anfrage(gut, path_tolerance=-1)
        self.assertIsNone(auftrag)
        self.assertEqual(self.lesen.zahl, 0)

        zwei = nutzlast(posten("P1", (0.5, 0.2), 0.0),
                        posten("P2", (0.6, 0.2), 0.0, v=0.9))
        auftrag, befunde = self.anfrage(zwei)
        self.assertIsNone(auftrag)
        self.assertTrue(any("COPP kennt einen Override" in b.text
                            for b in befunde))
        self.assertEqual(self.lesen.zahl, 0)

        auftrag, befunde = self.anfrage(
            gut, grenzen_lesen=Aufrufe(fehler=ValueError("ohne Ruckgrenze")))
        self.assertIsNone(auftrag)
        self.assertIn("Achsgrenzen nicht lesbar: ohne Ruckgrenze",
                      befunde[-1].text)


class Grenzen(unittest.TestCase):

    def params(self, **j1):
        planung = {"j1": dict({"has_velocity_limits": True,
                               "max_velocity": 1.0,
                               "has_acceleration_limits": True,
                               "max_acceleration": 2.0,
                               "has_jerk_limits": True, "max_jerk": 20.0},
                              **j1),
                   "j2": {"has_velocity_limits": True, "max_velocity": 2.0,
                          "has_acceleration_limits": True,
                          "max_acceleration": 3.0,
                          "has_jerk_limits": True, "max_jerk": 30.0}}
        return {"robot_description": URDF,
                "robot_description_planning": {"joint_limits": planung}}

    def test_lesen(self):
        grenzen, hinweise = copp_folge.grenzen_aus_parametern(
            self.params(), ["j1", "j2"])
        self.assertEqual(grenzen["max_jerk"], [20.0, 30.0])
        self.assertEqual(grenzen["min_position"], [-2.0, -copp_folge.ENDLOS])
        self.assertEqual(grenzen["max_velocity"], [1.0, 2.0])
        self.assertTrue(any("continuous" in h for h in hinweise))

    def test_ohne_v_ist_fehler(self):
        # continuous ohne <limit> und ohne Planungswert: keine v-Grenze.
        params = self.params()
        params["robot_description_planning"]["joint_limits"]["j2"][
            "has_velocity_limits"] = False
        with self.assertRaises(ValueError) as fall:
            copp_folge.grenzen_aus_parametern(params, ["j2"])
        self.assertIn("Geschwindigkeitsgrenze", str(fall.exception))

    def test_ohne_ruck_ist_fehler(self):
        with self.assertRaises(ValueError) as fall:
            copp_folge.grenzen_aus_parametern(
                self.params(has_jerk_limits=False), ["j1"])
        self.assertIn("Ruckgrenze", str(fall.exception))
        self.assertIn("jerk", str(fall.exception))

    def test_v_aus_der_urdf_wird_gemeldet(self):
        grenzen, hinweise = copp_folge.grenzen_aus_parametern(
            self.params(has_velocity_limits=False), ["j1"])
        self.assertEqual(grenzen["max_velocity"], [1.1])
        self.assertIn("j1: max_velocity aus der URDF", hinweise)

    def test_unbekanntes_gelenk(self):
        with self.assertRaises(ValueError):
            copp_folge.grenzen_aus_parametern(self.params(), ["jx"])


ANTWORT = {
    "ok": True, "rechner": "copp_rechner", "stand": 1, "rechner_stand": 1,
    "copp_version": "0.2.2", "loeser": "copp3_socp",
    "loeser_anzeige": "COPP3-SOCP", "gelenke": ["j1", "j2"],
    "punkte": [[0.0, [0.0, 0.0], [0.0, 0.0]], [0.5, [0.2, 0.1], [0.4, 0.2]],
               [1.0, [0.5, 0.2], [0.0, 0.0]]],
    "beschleunigungen": [[0, 0], [0.1, 0.1], [0, 0]],
    "rucke": [[1, 1], [0, 0], [-1, -1]],
    "dauer_s": 1.0, "teilbahnen": [3], "eingang": 2, "rechenzeit_s": 0.3,
    "abschnitte": [{"stuetzstellen": 101, "iterationen": [{}, {}],
                    "ecken": [{"name": "P1"}]}],
    "grenzpruefung": {"v_faktor_max": 0.9, "a_faktor_max": 1.0001,
                      "j_faktor_max": 0.99, "eingehalten": False},
    "grenzpruefung_stuetzstellen": {"v_faktor_max": 0.9,
                                    "a_faktor_max": 0.99999,
                                    "j_faktor_max": 0.98,
                                    "eingehalten": True},
    "kennwerte": {"dauer_s": 1.0, "energie_s": 0.4, "ruckvariation": 2.0,
                  "zielwert": 1.12},
    "hinweise": ["Beschleunigung von j1 bis 100.01 % der Grenze (A -> B)"],
    "verworfen_punkte": ["P9"], "ohne_bewegung": [],
}


class Antwort(unittest.TestCase):

    def test_lesen(self):
        gelesen = copp_folge.antwort_lesen(json.dumps(ANTWORT), ["j1", "j2"])
        self.assertEqual(gelesen["code"], 1)
        self.assertEqual(len(gelesen["points"]), 3)
        self.assertEqual(gelesen["points"][1][1], {"j1": 0.2, "j2": 0.1})
        self.assertEqual(gelesen["teilbahnen"], [3])
        self.assertNotIn("totg", gelesen)
        copp = gelesen["copp"]
        self.assertEqual(copp["loeser_anzeige"], "COPP3-SOCP")
        self.assertEqual(copp["copp_version"], "0.2.2")
        self.assertEqual(copp["stuetzstellen"], [101])
        self.assertEqual(copp["iterationen"], [2])
        self.assertEqual(copp["a_faktor_max"], 1.0001)
        self.assertTrue(copp["grenzen_stuetzstellen_eingehalten"])
        self.assertEqual(copp["zielwert"], 1.12)
        self.assertEqual(copp["verworfen_punkte"], ["P9"])
        self.assertEqual(copp["dauer_s"], 1.0)

    def test_fehler(self):
        with self.assertRaises(ValueError) as fall:
            copp_folge.antwort_lesen(json.dumps(
                {"ok": False, "fehler": "CoppFehler: copp_wrapper: X"}),
                ["j1", "j2"])
        self.assertIn("copp_wrapper: X", str(fall.exception))
        with self.assertRaises(ValueError):
            copp_folge.antwort_lesen(json.dumps(ANTWORT), ["j2", "j1"])
        with self.assertRaises(ValueError):
            copp_folge.antwort_lesen("kein json", ["j1", "j2"])


class Csv(unittest.TestCase):

    def test_herkunft_und_zeilen(self):
        gelesen = copp_folge.antwort_lesen(json.dumps(ANTWORT), ["j1", "j2"])
        gelesen["copp"]["endabweichung"] = 0.0
        auftrag = {"loeser": "copp3_socp", "path_tolerance": 0.05,
                   "resample_dt": 0.01, "min_angle_change": 0.001,
                   "stuetzabstand_rad": 0.005, "jerk_scaling": 0.4,
                   "ziele": {"zeit": 1.0, "energie": 0.3,
                             "ruckvariation": 0.0},
                   "grenzen": GRENZEN, "namen": ["Start", "P1", "P2"],
                   "umkehr": [1]}
        herkunft = {"verfahren": "COPP", "dauer_s": 1.0,
                    "punkte": [("P1", "PTP", 0.05)]}
        copp_folge.herkunft_ergaenzen(herkunft, auftrag, gelesen)
        self.assertTrue(herkunft["ruck_begrenzt"])
        self.assertEqual(herkunft["umkehr"], "P1")
        self.assertEqual(herkunft["w_energie"], 0.3)
        zeilen = copp_folge.zusatzzeilen(herkunft)
        self.assertEqual(zeilen[0], ["#verfahren", "COPP"])
        alle = {z[0]: z[1:] for z in zeilen}
        self.assertEqual(alle["#loeser"], ["COPP3-SOCP"])
        self.assertEqual(alle["#max_jerk"], ["30.0,40.0"])
        self.assertEqual(alle["#a_faktor_max"], ["1.0001"])
        self.assertEqual(alle["#stuetzstellen"], ["101"])
        self.assertEqual(alle["#punkt"], ["P1", "PTP", "0.05"])
        self.assertEqual(alle["#umkehr"], ["P1"])
        self.assertIn(["#copp_hinweis", ANTWORT["hinweise"][0]], zeilen)
        # Kein Schluessel steht doppelt.
        namen = [z[0] for z in zeilen if z[0] not in ("#punkt", "#ecke",
                                                       "#copp_hinweis")]
        self.assertEqual(len(namen), len(set(namen)))

    def test_zeitoptimal_ohne_gewichte(self):
        gelesen = copp_folge.antwort_lesen(json.dumps(ANTWORT), ["j1", "j2"])
        herkunft = {"verfahren": "COPP"}
        copp_folge.herkunft_ergaenzen(herkunft, {"loeser": "topp3_socp"},
                                      gelesen)
        self.assertNotIn("w_energie", herkunft)


class Konstanten(unittest.TestCase):

    def test_staende_und_pfade(self):
        self.assertEqual(copp_folge.STAND, 1)
        self.assertEqual(copp_folge.VERFAHREN_COPP, "COPP")
        self.assertNotIn(copp_folge.VERFAHREN_COPP, totg_folge.VERFAHREN)
        self.assertTrue(copp_folge.RECHNER.endswith("copp_rechner.py"))
        self.assertTrue(copp_folge.WRAPPER_STANDARD.endswith(
            os.path.join("copp_wrapper", "bin", "copp_wrapper")))
        alt = os.environ.pop("COPP_WRAPPER", None)
        try:
            self.assertEqual(copp_folge.wrapper_pfad(),
                             copp_folge.WRAPPER_STANDARD)
            os.environ["COPP_WRAPPER"] = "/anders"
            self.assertEqual(copp_folge.wrapper_pfad(), "/anders")
        finally:
            os.environ.pop("COPP_WRAPPER", None)
            if alt is not None:
                os.environ["COPP_WRAPPER"] = alt
        self.assertEqual(set(copp_folge.LOESER_KENNUNG), set(copp_folge.LOESER))


if __name__ == "__main__":
    unittest.main(verbosity=1)
