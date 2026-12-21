#!/usr/bin/env python3
"""Die COPP-Anbindung und 'An ROS 2' in urdf_gui.py, ohne Tk, ohne ROS.

    python3 test_gui_copp.py

Wie test_gui_intrinsic.py: die neuen Methoden werden aus der Datei
herausgeloest und an ein Ersatzobjekt gehaengt. Anders als dort ist hier
auch der Rechner echt -- copp_rechner.py braucht kein MoveIt --, und mit
dem gebauten copp_wrapper laeuft die ganze Kette: Auftrag, Kindprozess,
Wrapper, Antwort, Bericht. Fuer die Fehlerwege steht ein Ersatz-Wrapper da.
"""

import ast
import os
import stat
import sys
import tempfile
import textwrap
import time
import unittest

import bahn_uebergabe
import copp_folge
import roboter_freigabe
import sequenz
import totg_folge
from totg_prozess import TotgProzess
from urdf_modell import apply_couplings, is_rotational

HIER = os.path.dirname(os.path.abspath(__file__))
GUI = os.path.join(HIER, "urdf_gui.py")
METHODEN = ("_copp_meldung", "_copp_send", "_copp_poll", "_seq_copp_bericht",
            "_seq_copp_bereit", "_seq_totg_felder", "_uebergabe_senden",
            "_on_uebergabe_result")
ECHT = copp_folge.WRAPPER_STANDARD
HAT_ECHTEN = os.path.isfile(ECHT) and os.access(ECHT, os.X_OK)

STATE_READY, STATE_ERROR, STATE_SEQUENCE = "bereit", "Fehler", "Folge"
FOLGE_START_TOL = 1e-3

PARAMS = """/**:
  ros__parameters:
    robot_description: |-
      <robot name="r">
        <link name="base"/><link name="l1"/><link name="l2"/><link name="tcp"/>
        <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/><axis xyz="0 0 1"/><limit lower="-3" upper="3" velocity="2" effort="1"/></joint>
        <joint name="j2" type="continuous"><parent link="l1"/><child link="l2"/><axis xyz="0 1 0"/></joint>
        <joint name="j3" type="fixed"><parent link="l2"/><child link="tcp"/></joint>
      </robot>
    robot_description_planning:
      joint_limits:
        j1: {has_velocity_limits: true, max_velocity: 1.5, has_acceleration_limits: true, max_acceleration: 4.0, has_jerk_limits: true, max_jerk: 40.0}
        j2: {has_velocity_limits: true, max_velocity: 2.5, has_acceleration_limits: true, max_acceleration: 5.0, has_jerk_limits: true, max_jerk: 50.0}
"""

ABGELEHNT = """#!{python}
import json, sys
json.dump({{"ok": False, "fehler": "Abschnitt Start -> P2: kaputt"}},
          open(sys.argv[2], "w"))
sys.exit(1)
"""


def methoden_laden():
    quelle = open(GUI, encoding="utf-8").read()
    zeilen = quelle.splitlines()
    gefunden = {}
    for knoten in ast.walk(ast.parse(quelle)):
        if isinstance(knoten, ast.FunctionDef) and knoten.name in METHODEN:
            anfang = min([knoten.lineno]
                         + [d.lineno for d in knoten.decorator_list])
            gefunden[knoten.name] = "\n".join(
                zeilen[anfang - 1:knoten.end_lineno])
    fehlend = set(METHODEN) - set(gefunden)
    if fehlend:
        raise SystemExit(f"Nicht in urdf_gui.py: {sorted(fehlend)}")
    koerper = "\n\n".join(textwrap.dedent(t) for t in gefunden.values())
    text = "class Methoden:\n" + textwrap.indent(koerper, "    ")
    umgebung = {
        "copp_folge": copp_folge, "totg_folge": totg_folge,
        "sequenz": sequenz, "time": time, "os": os,
        "bahn_uebergabe": bahn_uebergabe, "apply_couplings": apply_couplings,
        "is_rotational": is_rotational,
        "STATE_READY": STATE_READY, "STATE_ERROR": STATE_ERROR,
        "STATE_SEQUENCE": STATE_SEQUENCE, "FOLGE_START_TOL": FOLGE_START_TOL,
    }
    exec(compile(text, GUI + " (Auszug)", "exec"), umgebung)
    return umgebung["Methoden"], quelle


Methoden, QUELLE = methoden_laden()


class Var:
    def __init__(self, wert):
        self.wert = wert

    def get(self):
        return self.wert


class Feld:
    def __init__(self):
        self.state = None

    def winfo_exists(self):
        return True

    def configure(self, state):
        self.state = state


class Auswahl(Feld):
    """Wie ttk.Combobox: hat current()."""

    def current(self):
        return 0


class Ros:
    def __init__(self, running=True):
        self.running = running
        self.auftraege = []

    def request_uebergabe(self, payload):
        self.auftraege.append(payload)


class Ersatz(Methoden):

    def __init__(self, params):
        self.joints = [
            {"name": "j1", "type": "revolute", "mimic": None, "axis": [0, 0, 1]},
            {"name": "j2", "type": "continuous", "mimic": None, "axis": [0, 1, 0]},
            {"name": "j3", "type": "fixed", "mimic": None, "axis": [1, 0, 0]}]
        self.seq_verfahren_geplant = copp_folge.VERFAHREN_COPP
        self.seq_verfahren_var = Var(copp_folge.VERFAHREN_COPP)
        self.seq_loeser_var = Var("COPP3-SOCP")
        self.seq_tol_var = Var("0.05")
        self.seq_dt_var = Var("0.004")
        self.seq_stuetz_var = Var("0.01")
        self.seq_energie_var = Var("0.3")
        self.seq_ruckvar_var = Var("0")
        self.seq_copp_parameter = None
        self.seq_copp_auftrag = None
        self.copp = TotgProzess(rechner=copp_folge.RECHNER)
        self.params = params
        self.state = STATE_READY
        self.besetzt = False
        self.geschrieben, self.protokoll, self.ergebnisse = [], [], []
        self.seq_started = None
        self.seq_points = []
        self.seq_ik_start = {"j1": 0.0, "j2": 0.0}
        self.seq_herkunft = None
        self.ros = Ros()
        self.robot_name = "r"
        self.robot_var = Var("r")
        self.moveit_srdf = "<robot name='r'/>"
        self.uebergabe_thema_an = Var(True)
        self.uebergabe_thema_var = Var("/urdf_gui/geplante_bahn")
        self.uebergabe_aktion_an = Var(False)
        self.uebergabe_aktion_var = Var("/c/follow_joint_trajectory")
        self.uebergabe_anzeige_an = Var(True)
        self.roboter = roboter_freigabe.Freigabe()        # Betriebsart Simulation

    def _busy(self):
        return self.besetzt

    def _seq_params_datei(self):
        return self.params

    def _seq_write(self, text, level="info", clear=False):
        self.geschrieben.append((level, text))

    def _log(self, text, level="info"):
        self.protokoll.append((level, text))

    def _job_drop(self):
        pass

    def _seq_ik_reset(self):
        pass

    def _set_state(self, state, detail=""):
        self.state = state

    def _on_sequence_result(self, ergebnis):
        self.ergebnisse.append(ergebnis)

    def warten(self, frist=60.0):
        ende = time.monotonic() + frist
        while not self.ergebnisse and time.monotonic() < ende:
            self._copp_poll()
            time.sleep(0.02)
        return self.ergebnisse[-1] if self.ergebnisse else None


def nutzlast():
    def posten(name, ziel, radius):
        return {"group": "arm", "planner_id": "PTP", "velocity_scaling": 0.5,
                "acceleration_scaling": 0.4, "blend_radius": radius,
                "name": name, "goal": {"j1": ziel[0], "j2": ziel[1]}}
    items = [posten("P1", (0.5, 0.2), 0.02), posten("P2", (0.9, 0.7), 0.02),
             posten("P3", (0.4, 1.0), 0.0)]
    items[0]["start"] = {"j1": 0.0, "j2": 0.0, "j3": 0.0}
    return {"group": "arm", "items": items, "tag": 23}


class Basis(unittest.TestCase):

    def setUp(self):
        self.ordner = tempfile.mkdtemp()
        self.params = os.path.join(self.ordner, "move_group.yaml")
        with open(self.params, "w") as datei:
            datei.write(PARAMS)
        self.alt = os.environ.get("COPP_WRAPPER")
        os.environ.pop("COPP_WRAPPER", None)
        self.gui = Ersatz(self.params)

    def tearDown(self):
        self.gui.copp.aufraeumen()
        os.environ.pop("COPP_WRAPPER", None)
        if self.alt is not None:
            os.environ["COPP_WRAPPER"] = self.alt


@unittest.skipUnless(HAT_ECHTEN, f"copp_wrapper fehlt: {ECHT}")
class Kette(Basis):

    def test_gut(self):
        self.assertTrue(self.gui._seq_copp_bereit(), self.gui.protokoll)
        self.assertEqual(self.gui.seq_copp_parameter,
                         ("COPP3-SOCP", 0.05, 0.004, 0.01, 0.3, 0.0))
        self.gui._copp_send(nutzlast())
        self.assertEqual(self.gui.state, STATE_SEQUENCE, self.gui.geschrieben)
        auftrag = self.gui.seq_copp_auftrag
        self.assertEqual(auftrag["loeser"], "copp3_socp")
        self.assertEqual(auftrag["gelenke"], ["j1", "j2"])
        self.assertEqual(auftrag["grenzen"]["max_jerk"], [40.0, 50.0])
        self.assertEqual(auftrag["wrapper"], ECHT)
        text = "\n".join(t for _, t in self.gui.geschrieben)
        self.assertIn("an copp_rechner: COPP3-SOCP", text)
        self.assertIn("Energie 0.3", text)
        ergebnis = self.gui.warten()
        self.assertIsNotNone(ergebnis, self.gui.copp.protokoll())
        self.assertNotIn("error", ergebnis, ergebnis.get("error"))
        self.assertEqual(ergebnis["tag"], 23)
        copp = ergebnis["copp"]
        self.assertEqual(copp["loeser_anzeige"], "COPP3-SOCP")
        self.assertEqual(copp["endabweichung"], 0.0)
        self.assertTrue(copp["grenzen_stuetzstellen_eingehalten"])
        self.assertEqual(ergebnis["points"][-1][1], {"j1": 0.4, "j2": 1.0})

        self.gui.geschrieben = []
        self.gui._seq_copp_bericht(ergebnis, ergebnis["teilbahnen"])
        text = "\n".join(t for _, t in self.gui.geschrieben)
        self.assertIn("COPP COPP3-SOCP (copp 0.2.2, Wrapper Stand 1)", text)
        self.assertIn("1 Abschnitt(e), angehalten an 0 Punkt(en)", text)
        # An den Stuetzstellen eingehalten; abgetastet steht dahinter
        # entweder "(eingehalten)" oder, wie weit darueber.
        self.assertIn("der Grenze (eingehalten); abgetastet", text)
        self.assertIn("Ruckgrenzen (mal Override): j1 16, j2 20.", text)
        self.assertIn("Zielwert", text)
        self.assertNotIn("VERLETZT", text)
        if os.environ.get("ZEIGEN"):
            print(text)

        # Danach an ROS 2: dieselbe Folge, nur Zahlen an die Bruecke.
        self.gui.seq_points = ergebnis["points"]
        self.gui.seq_herkunft = {"verfahren": "COPP"}
        self.gui._uebergabe_senden()
        payload = self.gui.ros.auftraege[-1]
        self.assertEqual(payload["wege"], ["thema", "anzeige"])
        self.assertEqual(payload["gelenke"], ["j1", "j2"])
        self.assertEqual(len(payload["punkte"]), len(ergebnis["points"]))
        self.assertEqual(payload["punkte"][0][0], 0.0)
        self.assertEqual(payload["model_id"], "r")
        self.assertEqual(payload["srdf"], "<robot name='r'/>")
        self.assertEqual(payload["thema"], "/urdf_gui/geplante_bahn")
        self.assertTrue(any("COPP-Folge" in t for _, t in self.gui.protokoll))


class Wege(Basis):

    def test_ohne_wrapper(self):
        os.environ["COPP_WRAPPER"] = os.path.join(self.ordner, "fehlt")
        self.assertFalse(self.gui._seq_copp_bereit())
        self.assertIn("copp_wrapper nicht ausfuehrbar",
                      self.gui.protokoll[-1][1])

    def test_ohne_parameterdatei(self):
        self.gui.params = None
        self.assertFalse(self.gui._seq_copp_bereit())
        self.assertIn("Parameterdatei", self.gui.protokoll[-1][1])

    def test_feldfehler(self):
        self.gui.seq_stuetz_var = Var("0")
        self.assertFalse(self.gui._seq_copp_bereit())
        self.assertIn("stuetzabstand", self.gui.protokoll[-1][1])

    def test_abgelehnt(self):
        wrapper = os.path.join(self.ordner, "abgelehnt")
        with open(wrapper, "w") as datei:
            datei.write(ABGELEHNT.format(python=sys.executable))
        os.chmod(wrapper, stat.S_IRWXU)
        os.environ["COPP_WRAPPER"] = wrapper
        self.assertTrue(self.gui._seq_copp_bereit(), self.gui.protokoll)
        self.gui._copp_send(nutzlast())
        ergebnis = self.gui.warten()
        self.assertIn("error", ergebnis)
        self.assertIn("COPP: CoppFehler: copp_wrapper: Abschnitt Start -> "
                      "P2: kaputt", ergebnis["error"])

    def test_meldung(self):
        self.assertEqual(Methoden._copp_meldung(
            "totg_rechner antwortet seit 3 s nicht (fuer TOTG)"),
            "copp_rechner antwortet seit 3 s nicht (fuer COPP)")

    def test_felder(self):
        felder = {"tol": Feld(), "dt": Feld(), "loeser": Auswahl(),
                  "stuetz": Feld()}
        totg, copp = totg_folge.VERFAHREN_TOTG, copp_folge.VERFAHREN_COPP
        self.gui.seq_totg_widgets = [
            (felder["tol"], (totg, copp)), (felder["dt"], (totg, copp)),
            (felder["loeser"], (copp,)), (felder["stuetz"], (copp,))]
        self.gui.seq_verfahren_var = Var(copp)
        self.gui._seq_totg_felder()
        self.assertEqual(felder["loeser"].state, "readonly")
        self.assertEqual(felder["stuetz"].state, "normal")
        self.gui.seq_verfahren_var = Var(totg)
        self.gui._seq_totg_felder()
        self.assertEqual(felder["loeser"].state, "disabled")
        self.assertEqual(felder["tol"].state, "normal")

    def test_uebergabe_ohne_folge_oder_ros(self):
        self.gui._uebergabe_senden()
        self.assertIn("Keine geplante Folge", self.gui.protokoll[-1][1])
        self.gui.seq_points = [(0.0, {"j1": 0.0, "j2": 0.0}, {}),
                               (0.5, {"j1": 0.1, "j2": 0.0}, {})]
        self.gui.ros = Ros(running=False)
        self.gui._uebergabe_senden()
        self.assertIn("ROS 2 laeuft nicht", self.gui.protokoll[-1][1])
        self.gui.ros = Ros()
        self.gui.uebergabe_thema_an = Var(False)
        self.gui.uebergabe_anzeige_an = Var(False)
        self.gui._uebergabe_senden()
        self.assertIn("kein Weg", self.gui.protokoll[-1][1])
        self.assertEqual(self.gui.ros.auftraege, [])

    def test_uebergabe_nur_gefuehrte_gelenke(self):
        # j3 ist fest; ein viertes Gelenk (Greifer) fehlt in der Folge.
        self.gui.joints.append({"name": "greifer", "type": "prismatic",
                                "mimic": None, "axis": [1, 0, 0]})
        self.gui.seq_points = [(1.0, {"j1": 0.0, "j2": 0.0}, {}),
                               (1.5, {"j1": 0.1, "j2": 0.0}, {})]
        self.gui._uebergabe_senden()
        payload = self.gui.ros.auftraege[-1]
        self.assertEqual(payload["gelenke"], ["j1", "j2"])
        self.assertEqual(payload["punkte"][1][0], 0.5)

    def test_antwort(self):
        self.gui._on_uebergabe_result({"weg": "aktion", "ok": False,
                                       "text": "/c: Ziel abgelehnt"})
        self.assertEqual(self.gui.protokoll[-1],
                         ("error", "An ROS 2: /c: Ziel abgelehnt"))


class Verdrahtung(unittest.TestCase):
    """Die Stellen ausserhalb der neuen Methoden, als Text geprueft."""

    def test_stellen(self):
        for stelle, zahl in (
                ("self.copp = TotgProzess(rechner=copp_folge.RECHNER)", 1),
                ("        self._copp_poll()\n", 1),
                ("        self.copp.aufraeumen()\n", 1),
                ("            self._copp_send(payload)\n", 1),
                ("and not self._seq_copp_bereit()", 1),
                ("zusatz = copp_folge.zusatzzeilen(herkunft)", 1),
                ("elif verfahren == copp_folge.VERFAHREN_COPP:", 1),
                ("self._seq_copp_bericht(result, teilbahnen)", 1),
                ("+ [copp_folge.VERFAHREN_COPP]", 1),
                ("self.copp.abbrechen()", 2),
                ('elif kind == "uebergabe":', 1),
                ('command=self._uebergabe_fenster', 1),
                ("bahn_uebergabe: 1,", 1),
                ("ros_bruecke: 3,", 1),
                ("copp_folge.VERFAHREN_COPP))", 2),
                ("max_points=max(einstellungen.RECORD_MAX_POINTS,", 1)):
            self.assertEqual(QUELLE.count(stelle), zahl, stelle)


if __name__ == "__main__":
    unittest.main(verbosity=1)
