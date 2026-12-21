#!/usr/bin/env python3
"""Das Fenster 'Echter Roboter' in urdf_gui.py -- die ganze Oberflaeche, echte
Knoten, eine Gegenstelle statt des Roboters.

    source /opt/ros/jazzy/setup.bash           # bzw. humble
    xvfb-run -a python3 test_gui_roboter.py    # ohne Bildschirm
    python3 test_gui_roboter.py                # auf dem Bildschirm

Gestartet wird die echte UrdfViewer mit bmKinematic.urdf. roboter_gegenstelle.py
spielt den Treiber: Aktionsserver, /joint_states und controller_manager unter
den Gelenknamen des Modells. Geprueft wird, was die GUI daraus macht:

    Betriebsart       TF-Ausgabe und Schieberegler im Echtmodus
    Verbinden         Adressen, Treiber als Kindprozess, Fehlerwege
    Vier Stufen       Pruefen, Vorschau, Bestaetigen, Fahren, Ergebnis, Export
    STOPP             im Fenster und im Hauptfenster, waehrend der Fahrt
    Verlust           der Roboter schweigt mitten in der Fahrt
    An ROS 2          der Weg 'Aktion' ist im Echtmodus zu

Alles laeuft in einer eigenen ROS_DOMAIN_ID und nur auf localhost. Ohne rclpy
oder ohne Bildschirm wird der Test uebersprungen.

Die Vorschau sendet DisplayTrajectory. Ist moveit_msgs in dieser ROS-
Installation nicht sendefaehig (siehe roboter_verbindung.vorschau_pruefen),
prueft der Test, dass die GUI das meldet und die Stufe nicht zaehlt, und
speist die Antwort dann selbst ein.
"""

import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest import mock

HIER = os.path.dirname(os.path.abspath(__file__))
os.environ["ROS_DOMAIN_ID"] = str(50 + os.getpid() % 50)
os.environ["ROS_LOCALHOST_ONLY"] = "1"

try:
    import rclpy  # noqa: F401
    from control_msgs.action import FollowJointTrajectory  # noqa: F401
    from controller_manager_msgs.srv import ListControllers  # noqa: F401
    MIT_ROS = True
except ImportError:
    MIT_ROS = False

import roboter_verbindung as rv  # noqa: E402
from test_roboter_verbindung import Tcp, warten  # noqa: E402

URDF = os.path.join(HIER, "bmKinematic.urdf")
GEGENSTELLE = os.path.join(HIER, "roboter_gegenstelle.py")
GELENKE = ["Q1", "joint2", "joint3", "joint4", "joint5", "joint7"]


def bildschirm():
    try:
        import tkinter
        wurzel = tkinter.Tk()
        wurzel.destroy()
        return True
    except Exception:
        return False


MIT_BILDSCHIRM = bildschirm()


def gegenstelle_befehl(bericht, *extra):
    return [sys.executable, "-B", GEGENSTELLE, "--bericht", bericht,
            "--gelenke", ",".join(GELENKE), *extra]


@unittest.skipUnless(MIT_ROS and MIT_BILDSCHIRM,
                     "rclpy oder Bildschirm fehlt (setup.bash sourcen, "
                     "xvfb-run -a)")
class FensterEchterRoboter(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        import urdf_gui
        cls.gui = urdf_gui
        cls.app = urdf_gui.UrdfViewer(URDF)
        cls.app.withdraw()
        cls.app.update()
        cls.app._roboter_fenster()
        cls.app.update()
        cls.ordner = tempfile.mkdtemp()
        cls.pause = os.path.join(cls.ordner, "pause")
        cls.bericht = os.path.join(cls.ordner, "bericht.json")
        cls.prozess = subprocess.Popen(
            gegenstelle_befehl(cls.bericht, "--pause-datei", cls.pause),
            env=dict(os.environ), stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL)
        time.sleep(1.5)

    @classmethod
    def tearDownClass(cls):
        cls.app._roboter_beenden()
        cls.app._sensoren_schliessen()
        cls.app.ros.shutdown()
        if cls.prozess.poll() is None:
            cls.prozess.send_signal(signal.SIGINT)
            try:
                cls.prozess.wait(timeout=15)
            except subprocess.TimeoutExpired:
                cls.prozess.kill()
        cls.app.destroy()

    # -- Hilfen ------------------------------------------------------------------

    def setUp(self):
        self.app.update()
        if os.path.exists(self.pause):
            os.remove(self.pause)
        self.fragen = []
        mit = mock.patch.object(
            self.gui.messagebox, "askyesno",
            side_effect=lambda *a, **k: self.fragen.append(a) or True)
        mit.start()
        self.addCleanup(mit.stop)
        a = self.app
        a.roboter.aufzeichnung = False                 # Reste frueherer Tests
        a.roboter.aufzeichnen = True
        a.roboter_aufz_var.set(True)
        a.roboter_leitung.soll_ist = None
        a.roboter_aktion_var.set(self.gui.roboter_freigabe.AKTION_ECHT)
        a.roboter_csv_var.set("")
        a.roboter_ip_var.set("")
        a.roboter_treiber_var.set(False)
        self.app.roboter_tol_var.set("0.01")
        self.app.roboter_bahn_var.set(self.gui.roboter_freigabe.BAHNQUELLEN[0])
        self.app.stopped = False
        self.app.seq_points = []
        self.app.roboter_modus_var.set("echt")
        self.app._roboter_modus()
        self.assertTrue(self.app.roboter.echt)

    def tearDown(self):
        a = self.app
        if a.roboter.faehrt:
            a._roboter_handlung("stopp")
            self.pumpe(lambda: not a.roboter_leitung.aktiv, 10.0)
        if a.roboter.verbunden or a.roboter.verbindet:
            a._roboter_handlung("trennen")
        a.roboter_modus_var.set("sim")
        a._roboter_modus()
        a.update()
        if os.path.exists(self.pause):
            os.remove(self.pause)

    def pumpe(self, bedingung, frist=15.0):
        ende = time.monotonic() + frist
        while time.monotonic() < ende:
            self.app.update()
            if bedingung():
                return True
            time.sleep(0.02)
        self.app.update()
        return bool(bedingung())

    def protokoll(self):
        return self.app.messages.get("1.0", "end")

    def verbinden(self):
        a = self.app
        a._roboter_handlung("verbinden")
        self.assertTrue(a.roboter.verbindet or a.roboter.verbunden)
        self.assertTrue(self.pumpe(lambda: a.roboter.verbunden, 40.0),
                        a.roboter_info_var.get() + self.protokoll()[-800:])

    def folge(self, abstand, dauer, punkte=4):
        """Eine geplante Folge vom Ist-Stand weg, wie sie 'Folge planen'
        ablegt: [(t, {gelenk: q}, {gelenk: v})]."""
        ist, _a = self.app.roboter_leitung.ist()
        folge = []
        for k in range(punkte):
            s = k / (punkte - 1)
            folge.append((dauer * s,
                          {g: ist[g] + abstand * s for g in GELENKE},
                          {g: abstand / dauer for g in GELENKE}))
        self.app.seq_points = folge
        self.app.seq_verfahren_geplant = "Test"
        return ist

    def stufen_bis_fahren(self, abstand=0.2, dauer=1.0):
        """Folge planen (wie 'Folge planen'), dann die Stufen."""
        ist = self.folge(abstand, dauer)
        self.stufen()
        return ist

    def stufen(self):
        """Pruefen, Vorschau, Bestaetigen -- bis 'Fahren' frei ist."""
        a = self.app
        a._roboter_handlung("pruefen")
        self.assertTrue(a.roboter.geprueft, self.protokoll()[-600:])
        a._roboter_handlung("vorschau")
        ok, _text = rv.vorschau_pruefen()
        if ok:
            self.assertTrue(self.pumpe(lambda: a.roboter.vorschau, 10.0),
                            self.protokoll()[-600:])
        else:
            self.assertFalse(a.roboter.vorschau)
            self.assertIn("DisplayTrajectory laesst sich nicht senden",
                          self.protokoll())
            a.roboter_leitung.vorschau_fehler = None
            a.roboter_leitung.ereignisse.append(("vorschau", {
                "nummer": a.roboter_vorschau_nr, "ok": True,
                "abonnenten": 1, "text": "eingespeist"}))
            self.assertTrue(self.pumpe(lambda: a.roboter.vorschau, 5.0))
        a._roboter_handlung("bestaetigen")
        self.assertTrue(a.roboter.bestaetigt)
        self.assertTrue(self.fragen, "keine Rueckfrage beim Bestaetigen")
        self.assertTrue(a.roboter.freigaben(a._roboter_extern())["fahren"])

    # -- Betriebsart --------------------------------------------------------------

    def test_echtmodus_haelt_tf_an_und_sperrt_schieber(self):
        a = self.app
        self.assertFalse(a.ros.enabled)
        self.assertFalse(a.send_tf.get())
        self.assertEqual(str(a.tf_check.cget("state")), "disabled")
        self.assertTrue(a.entries)
        for eintrag in a.entries.values():
            self.assertEqual(str(eintrag.cget("state")), "disabled")
        for regler in a.sliders.values():
            self.assertEqual(str(regler.cget("state")), "disabled")
        self.assertIn("ECHTER ROBOTER", a.roboter_abzeichen.cget("text"))
        # TF-Haken in der Oberflaeche: bleibt aus
        a.send_tf.set(True)
        a._toggle_tf()
        self.assertFalse(a.send_tf.get())
        self.assertFalse(a.ros.enabled)
        # zurueck in die Simulation
        a.roboter_modus_var.set("sim")
        a._roboter_modus()
        self.assertTrue(a.ros.enabled)
        self.assertTrue(a.send_tf.get())
        self.assertEqual(str(a.tf_check.cget("state")), "normal")
        for eintrag in a.entries.values():
            self.assertEqual(str(eintrag.cget("state")), "normal")
        self.assertIn("Simulation", a.roboter_abzeichen.cget("text"))

    def test_tf_haken_aus_bleibt_beim_zurueckwechseln_aus(self):
        a = self.app
        a.roboter_modus_var.set("sim")
        a._roboter_modus()
        a.send_tf.set(False)
        a._toggle_tf()
        a.roboter_modus_var.set("echt")
        a._roboter_modus()
        a.roboter_modus_var.set("sim")
        a._roboter_modus()
        self.assertFalse(a.send_tf.get())
        self.assertFalse(a.ros.enabled)
        a.send_tf.set(True)
        a._toggle_tf()
        self.assertTrue(a.ros.enabled)

    def test_modus_wechsel_nur_ohne_verbindung(self):
        a = self.app
        self.verbinden()
        a.roboter_modus_var.set("sim")
        a._roboter_modus()
        self.assertTrue(a.roboter.echt)
        self.assertEqual(a.roboter_modus_var.get(), "echt")

    def test_aktion_in_an_ros_2_ist_im_echtmodus_zu(self):
        a = self.app
        a.seq_points = [(0.0, {"Q1": 0.0}, {"Q1": 0.0}),
                        (1.0, {"Q1": 0.1}, {"Q1": 0.1})]
        a.uebergabe_thema_an.set(False)
        a.uebergabe_anzeige_an.set(False)
        a.uebergabe_aktion_an.set(True)
        vorher = len(a.ros._jobs)
        a._uebergabe_senden()
        self.assertEqual(len(a.ros._jobs), vorher)
        self.assertIn("'Aktion' ist in der Betriebsart", self.protokoll())
        a.uebergabe_aktion_an.set(False)
        a.uebergabe_thema_an.set(True)
        a.uebergabe_anzeige_an.set(True)

    # -- Verbinden ----------------------------------------------------------------

    def test_ohne_adresse_kein_treiber(self):
        a = self.app
        a.roboter_treiber_var.set(True)
        a._roboter_handlung("verbinden")
        self.assertTrue(self.pumpe(lambda: not a.roboter.verbindet, 10.0))
        self.assertFalse(a.roboter.verbunden)
        self.assertIn("Roboter-IP", a.roboter_info_var.get())
        self.assertFalse(a.roboter_treiber.alive)
        self.assertTrue(a.roboter.freigaben()["verbinden"])     # nochmal moeglich

    def test_ungueltige_adresse(self):
        a = self.app
        a.roboter_treiber_var.set(True)
        a.roboter_ip_var.set("192.168.1.999")
        a._roboter_handlung("verbinden")
        self.assertTrue(self.pumpe(lambda: not a.roboter.verbindet, 10.0))
        self.assertIn("keine IPv4-Adresse", a.roboter_info_var.get())

    def test_felder_sind_waehrend_der_verbindung_gesperrt(self):
        a = self.app
        a.roboter_ip_var.set("")
        self.assertEqual(str(a.roboter_widgets["verbindung"][0].cget("state")),
                         "normal")
        self.verbinden()
        for widget in a.roboter_widgets["verbindung"]:
            self.assertEqual(str(widget.cget("state")), "disabled")
        self.assertEqual(str(a.roboter_widgets["trennen"][0].cget("state")),
                         "normal")
        self.assertEqual(str(a.roboter_widgets["verbinden"][0].cget("state")),
                         "disabled")

    def test_verbinden_zeigt_controller_und_ist_werte(self):
        a = self.app
        self.verbinden()
        self.assertTrue(self.pumpe(
            lambda: len(a.roboter_controller_table.get_children()) >= 4, 5.0))
        zeilen = [a.roboter_controller_table.item(z, "values")
                  for z in a.roboter_controller_table.get_children()]
        ziel = [z for z in zeilen if "◀" in z[0]]
        self.assertEqual(len(ziel), 1)
        self.assertIn("scaled_joint_trajectory_controller", ziel[0][0])
        self.assertEqual(ziel[0][2], "active")
        self.assertTrue(self.pumpe(
            lambda: a.roboter_ist_table.item("Q1", "values")[1] != "-- deg",
            5.0))
        self.assertIn("deg", a.roboter_ist_table.item("Q1", "values")[1])
        self.assertIn("gegenstelle_ur", a.roboter_quelle_label.cget("text"))
        self.assertIn("verbunden", a.roboter_verbunden_label.cget("text"))

    def test_trennen(self):
        a = self.app
        self.verbinden()
        a._roboter_handlung("trennen")
        self.assertFalse(a.roboter.verbunden)
        self.assertFalse(a.roboter_leitung.running)
        self.assertTrue(a.roboter.freigaben()["verbinden"])
        self.assertIn("nicht verbunden",
                      a.roboter_verbunden_label.cget("text"))

    def test_verbinden_ohne_treiber_und_ohne_gegenstelle_scheitert(self):
        a = self.app
        # Eine Aktion, die es nicht gibt: der Aufbau meldet, was fehlt.
        a.roboter_aktion_var.set("/gibt_es_nicht/follow_joint_trajectory")
        with mock.patch.object(rv, "AUFBAU_FRIST_S", 2.0):
            a._roboter_handlung("verbinden")
            self.assertTrue(self.pumpe(lambda: not a.roboter.verbindet, 20.0))
        a.roboter_aktion_var.set(self.gui.roboter_freigabe.AKTION_ECHT)
        self.assertFalse(a.roboter.verbunden)
        self.assertIn("gibt_es_nicht", a.roboter_info_var.get())
        self.assertFalse(a.roboter_leitung.running)

    # -- Die vier Stufen ------------------------------------------------------------

    def test_pruefen_ohne_folge(self):
        a = self.app
        self.verbinden()
        a._roboter_handlung("pruefen")
        self.assertFalse(a.roboter.geprueft)
        self.assertIn("keine geplante Folge", self.protokoll())

    def test_csv_als_bahnquelle(self):
        import copp_bahn
        a = self.app
        self.verbinden()
        ist, _a = a.roboter_leitung.ist()
        with open(URDF, encoding="utf-8") as datei:
            urdf = datei.read()
        punkte = [(0.1 * k, [ist[g] + 0.1 * (0.1 * k) for g in GELENKE])
                  for k in range(11)]
        pfad = os.path.join(self.ordner, "plan_test.csv")
        copp_bahn.csv_schreiben(pfad, urdf, "link12", GELENKE, {}, punkte,
                                [["#verfahren", "Test"]])
        a.roboter_csv_var.set(pfad)
        a.roboter_bahn_var.set(self.gui.roboter_freigabe.BAHNQUELLEN[1])
        self.stufen()
        self.assertEqual(a.roboter_bahn["gelenke"], GELENKE)
        self.assertEqual(len(a.roboter_bahn["punkte"]), 11)
        self.assertIn("CSV plan_test.csv", a.roboter_bahn["quelle"])
        a._roboter_handlung("fahren")
        self.assertTrue(a.roboter.faehrt)
        self.assertTrue(self.pumpe(lambda: not a.roboter.faehrt, 20.0))
        self.assertIn("SUCCESSFUL", self.protokoll())
        ende, _a = a.roboter_leitung.ist()
        for g in GELENKE:
            self.assertAlmostEqual(ende[g], ist[g] + 0.1, places=2)

    def test_csv_aenderung_nach_dem_pruefen_zaehlt_nicht(self):
        # Was geprueft wurde, ist, was faehrt: die Datei, die nach dem
        # Pruefen ausgetauscht wird, ist ein geaenderter Auftrag.
        import copp_bahn
        a = self.app
        self.verbinden()
        ist, _a = a.roboter_leitung.ist()
        with open(URDF, encoding="utf-8") as datei:
            urdf = datei.read()
        pfad = os.path.join(self.ordner, "plan_test2.csv")
        punkte = [(0.1 * k, [ist[g] + 0.1 * (0.1 * k) for g in GELENKE])
                  for k in range(11)]
        copp_bahn.csv_schreiben(pfad, urdf, "link12", GELENKE, {}, punkte,
                                [["#verfahren", "Test"]])
        a.roboter_csv_var.set(pfad)
        a.roboter_bahn_var.set(self.gui.roboter_freigabe.BAHNQUELLEN[1])
        self.stufen()
        a.roboter_csv_var.set(os.path.join(self.ordner, "andere.csv"))
        self.assertFalse(a.roboter.geprueft or a.roboter.bestaetigt)
        self.assertIsNone(a.roboter_bahn)
        a._roboter_handlung("fahren")
        self.assertFalse(a.roboter.faehrt)

    def test_pruefen_ohne_csv(self):
        a = self.app
        self.verbinden()
        a.roboter_bahn_var.set(self.gui.roboter_freigabe.BAHNQUELLEN[1])
        a._roboter_handlung("pruefen")
        self.assertFalse(a.roboter.geprueft)
        self.assertIn("keine CSV-Datei", self.protokoll())

    def test_pruefen_start_zu_weit_weg(self):
        a = self.app
        self.verbinden()
        self.folge(0.2, 1.0)
        punkt0 = a.seq_points[0]
        a.seq_points[0] = (punkt0[0], {g: q + 0.05 for g, q in punkt0[1].items()},
                           punkt0[2])
        a._roboter_handlung("pruefen")
        self.assertFalse(a.roboter.geprueft)
        self.assertIn("Start nicht erreicht", self.protokoll())
        # Die Tabelle zeigt trotzdem, wo es hakt (beim naechsten Takt).
        self.assertTrue(self.pumpe(
            lambda: "deg" in a.roboter_ist_table.item("Q1", "values")[3],
            3.0))
        self.assertTrue(a.roboter_ist_table.item("Q1", "values")[3]
                        .startswith("-"))               # Ist liegt unter dem Start

    def test_pruefen_toleranz_zu_gross(self):
        a = self.app
        self.verbinden()
        self.folge(0.2, 1.0)
        a.roboter_tol_var.set("0.5")
        a._roboter_handlung("pruefen")
        self.assertFalse(a.roboter.geprueft)
        self.assertIn("zu gross", self.protokoll())

    def test_pruefen_ausserhalb_der_urdf_grenzen(self):
        a = self.app
        self.verbinden()
        ist = self.folge(0.2, 1.0)
        # joint2 darf nur +-1.5708: die Bahn laeuft darueber hinaus.
        a.seq_points[-1] = (a.seq_points[-1][0],
                            dict(a.seq_points[-1][1], joint2=2.0),
                            a.seq_points[-1][2])
        a._roboter_handlung("pruefen")
        self.assertFalse(a.roboter.geprueft)
        self.assertIn("ausserhalb", self.protokoll())
        self.assertTrue(ist)

    def test_pruefen_zu_schnell(self):
        a = self.app
        self.verbinden()
        self.folge(0.2, 1.0)
        a.seq_points[1] = (a.seq_points[1][0], a.seq_points[1][1],
                           {g: 3.0 for g in GELENKE})
        a._roboter_handlung("pruefen")
        self.assertFalse(a.roboter.geprueft)
        self.assertIn("rad/s", self.protokoll())

    def test_aenderung_setzt_die_stufen_zurueck(self):
        a = self.app
        self.verbinden()
        self.stufen_bis_fahren()
        a.roboter_tol_var.set("0.02")
        self.assertFalse(a.roboter.geprueft or a.roboter.vorschau
                         or a.roboter.bestaetigt)
        self.assertIsNone(a.roboter_bahn)
        self.assertFalse(a.roboter.freigaben(None)["fahren"])

    def test_fahren_und_ergebnis_und_export(self):
        a = self.app
        self.verbinden()
        ist = self.stufen_bis_fahren(0.2, 1.0)
        a._roboter_handlung("fahren")
        self.assertTrue(a.roboter.faehrt)
        self.assertEqual(a.lock_reason, a.ROBOTER_SPERRE)
        # Waehrend der Fahrt: nur STOPP
        frei = a.roboter.freigaben()
        self.assertEqual([k for k, v in frei.items() if v],
                         ["stopp", "ist_werte"])
        a._roboter_schliessen()                       # das Fenster bleibt
        self.assertTrue(a.roboter_window.winfo_exists())
        self.assertIn("erst STOPP", self.protokoll())
        self.assertTrue(self.pumpe(lambda: not a.roboter.faehrt, 20.0))
        self.assertIsNone(a.lock_reason)
        self.assertIn("SUCCESSFUL", self.protokoll())
        self.assertFalse(a.roboter.bestaetigt)        # nach der Fahrt neu pruefen
        self.assertTrue(a.roboter.freigaben()["export"])
        ende, _a = a.roboter_leitung.ist()
        for g in GELENKE:
            self.assertAlmostEqual(ende[g], ist[g] + 0.2, places=2)
        # Export
        ziel = os.path.join(self.ordner, "sollist_test.csv")
        with mock.patch.object(self.gui.filedialog, "asksaveasfilename",
                               return_value=ziel):
            a._roboter_export()
        with open(ziel, encoding="utf-8") as datei:
            zeilen = datei.read().splitlines()
        daten = [z for z in zeilen if not z.startswith("#")]
        self.assertIn("Q1_soll_deg", daten[0])
        self.assertGreater(len(daten), 10)
        self.assertIn("#aktion;/scaled_joint_trajectory_controller/"
                      "follow_joint_trajectory", zeilen)

    def test_ohne_aufzeichnung_kein_export(self):
        a = self.app
        self.verbinden()
        a.roboter_aufz_var.set(False)
        a._roboter_aufzeichnen()
        self.stufen_bis_fahren(0.1, 0.6)
        a._roboter_handlung("fahren")
        self.assertTrue(self.pumpe(lambda: not a.roboter.faehrt, 20.0))
        self.assertFalse(a.roboter.freigaben()["export"])
        a.roboter_aufz_var.set(True)
        a._roboter_aufzeichnen()

    def test_stopp_im_fenster(self):
        a = self.app
        self.verbinden()
        ist = self.stufen_bis_fahren(0.6, 6.0)
        a._roboter_handlung("fahren")
        self.assertTrue(self.pumpe(
            lambda: a.roboter_fahrt_var.get().startswith("●"), 5.0))
        time.sleep(0.5)
        a._roboter_handlung("stopp")
        self.assertFalse(a.roboter.faehrt)
        self.assertIsNone(a.lock_reason)
        self.assertFalse(a.roboter.geprueft)
        self.assertTrue(self.pumpe(lambda: not a.roboter_leitung.aktiv, 10.0))
        self.assertTrue(self.pumpe(
            lambda: "abgebrochen" in self.protokoll(), 5.0))
        gestoppt, _a = a.roboter_leitung.ist()
        for g in GELENKE:
            self.assertLess(gestoppt[g], ist[g] + 0.5)
        # Nach dem Stopp: ohne neue Pruefung kein Fahren.
        self.assertFalse(a.roboter.freigaben(None)["fahren"])

    def test_stop_im_hauptfenster_bricht_die_fahrt_ab(self):
        a = self.app
        self.verbinden()
        ist = self.stufen_bis_fahren(0.6, 6.0)
        a._roboter_handlung("fahren")
        self.assertTrue(a.roboter.faehrt)
        time.sleep(0.5)
        a._toggle_stop()                              # STOP im Hauptfenster
        try:
            self.assertFalse(a.roboter.faehrt)
            self.assertIn("STOP im Hauptfenster", self.protokoll())
            self.assertTrue(self.pumpe(lambda: not a.roboter_leitung.aktiv,
                                       10.0))
            gestoppt, _a = a.roboter_leitung.ist()
            for g in GELENKE:
                self.assertLess(gestoppt[g], ist[g] + 0.5)
        finally:
            a._toggle_stop()                          # STOP aufheben
        self.assertFalse(a.stopped)

    def test_fahren_gesperrt_solange_stop_im_hauptfenster(self):
        a = self.app
        self.verbinden()
        self.stufen_bis_fahren(0.1, 0.6)
        a._toggle_stop()
        try:
            self.assertFalse(a.roboter.freigaben(a._roboter_extern())["fahren"])
            a._roboter_handlung("fahren")
            self.assertFalse(a.roboter.faehrt)
            self.assertIn("Fahren gesperrt: STOP im Hauptfenster",
                          self.protokoll())
        finally:
            a._toggle_stop()

    def test_fahren_gesperrt_waehrend_einer_fahrt_im_hauptfenster(self):
        a = self.app
        self.verbinden()
        self.stufen_bis_fahren(0.1, 0.6)
        a._lock("Folge fahren")
        try:
            a._roboter_handlung("fahren")
            self.assertFalse(a.roboter.faehrt)
        finally:
            a._unlock()

    def test_fahren_weist_veralteten_ist_ab_und_beginnt_von_vorn(self):
        a = self.app
        self.verbinden()
        self.stufen_bis_fahren(0.1, 0.6)
        open(self.pause, "w").close()
        self.assertTrue(warten(lambda: a.roboter_leitung.ist()[1] > 0.8, 5.0))
        a._roboter_handlung("fahren")
        self.assertFalse(a.roboter.faehrt)
        self.assertIn("Fahren abgelehnt", self.protokoll())
        self.assertFalse(a.roboter.bestaetigt)       # alles noch einmal
        self.assertIsNone(a.lock_reason)

    def test_verlust_waehrend_der_fahrt(self):
        a = self.app
        self.verbinden()
        self.stufen_bis_fahren(0.6, 8.0)
        a._roboter_handlung("fahren")
        self.assertTrue(a.roboter.faehrt)
        time.sleep(0.5)
        open(self.pause, "w").close()
        self.assertTrue(self.pumpe(lambda: not a.roboter.verbunden,
                                   rv.VERLOREN_S + 8.0))
        self.assertFalse(a.roboter.faehrt)
        self.assertIsNone(a.lock_reason)
        self.assertIn("Verbindung verloren", self.protokoll())
        self.assertIn("Verbindung verloren", a.roboter_info_var.get())
        self.assertFalse(a.roboter_leitung.running)
        self.assertFalse(a.roboter.geprueft)
        self.assertTrue(a.roboter.freigaben()["verbinden"])

    # -- Controller -----------------------------------------------------------------

    def test_controller_umschalten_gleich_aktiv(self):
        a = self.app
        self.verbinden()
        self.assertTrue(self.pumpe(
            lambda: a.roboter_leitung.controller()[0] is not None, 5.0))
        a._roboter_controller_umschalten()
        self.assertIn("schon aktiv", self.protokoll())
        self.assertFalse(self.fragen)

    def test_inaktiver_controller_wird_im_fenster_aktiviert(self):
        a = self.app
        # Eine zweite Gegenstelle mit inaktivem Controller; die erste
        # schweigt solange nicht -- also in einer anderen Domain? Nein:
        # gleiche Domain, anderer Aktionsname und anderer controller_manager
        # waere noetig. Einfacher: die erste anhalten und eine zweite starten.
        self.prozess.send_signal(signal.SIGINT)
        self.prozess.wait(timeout=15)
        bericht = os.path.join(self.ordner, "zweite.json")
        zweite = subprocess.Popen(
            gegenstelle_befehl(bericht, "--inaktiv",
                               "scaled_joint_trajectory_controller"),
            env=dict(os.environ), stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL)
        self.addCleanup(self._wieder_starten, zweite)
        time.sleep(2.0)
        self.verbinden()
        self.assertIn("'inactive'", self.protokoll())
        self.folge(0.1, 0.6)
        a._roboter_handlung("pruefen")                # Controller nicht aktiv
        self.assertFalse(a.roboter.geprueft)
        self.assertIn("erst unter CONTROLLER aktivieren", self.protokoll())
        a._roboter_controller_umschalten()
        self.assertEqual(len(self.fragen), 1)
        self.assertIn("aktivieren", self.fragen[0][1])
        self.assertTrue(self.pumpe(
            lambda: (a.roboter_leitung.controller()[0] or {}).get(
                "scaled_joint_trajectory_controller", ("",))[0] == "active",
            10.0), self.protokoll()[-800:])
        a._roboter_handlung("pruefen")
        self.assertTrue(a.roboter.geprueft, self.protokoll()[-600:])

    def _wieder_starten(self, zweite):
        if self.app.roboter.verbunden or self.app.roboter.verbindet:
            self.app._roboter_handlung("trennen")
        zweite.send_signal(signal.SIGINT)
        try:
            zweite.wait(timeout=15)
        except subprocess.TimeoutExpired:
            zweite.kill()
        type(self).prozess = subprocess.Popen(
            gegenstelle_befehl(self.bericht, "--pause-datei", self.pause),
            env=dict(os.environ), stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL)
        time.sleep(2.0)

    # -- Treiber als Kindprozess ------------------------------------------------------

    def test_gui_startet_und_beendet_den_treiber(self):
        a = self.app
        # Die Gegenstelle laeuft schon -- fuer diesen Test soll sie der
        # Treiber sein, den die GUI startet. Also die laufende anhalten.
        self.prozess.send_signal(signal.SIGINT)
        self.prozess.wait(timeout=15)
        server = Tcp({"robotmode": "Robotmode: RUNNING\n",
                      "safetymode": "Safetymode: NORMAL\n"})
        bericht = os.path.join(self.ordner, "treiber.json")
        befehl = gegenstelle_befehl(bericht, "--verzoegerung", "1.5")
        self.addCleanup(self._wieder_starten_ohne_zweite)
        self.addCleanup(server.schliessen)
        a.roboter_treiber_var.set(True)
        a.roboter_ip_var.set("127.0.0.1")
        with mock.patch.object(rv, "PRUEF_PORTS", (server.port,)), \
                mock.patch.object(rv, "PORT_DASHBOARD", server.port), \
                mock.patch.object(rv, "treiber_befehl", return_value=befehl), \
                mock.patch("ros_fassung.paket_vorhanden", return_value=True):
            a._roboter_handlung("verbinden")
            self.assertTrue(self.pumpe(lambda: a.roboter.verbunden, 60.0),
                            a.roboter_info_var.get() + self.protokoll()[-800:])
        self.assertTrue(a.roboter_treiber.alive)
        self.assertIn("Treiber gestartet", self.protokoll())
        self.assertIn("Eigene IP automatisch: 127.0.0.1", self.protokoll())
        self.assertIn("RUNNING", self.protokoll())
        self.assertEqual(server.befehle, ["robotmode", "safetymode"])
        a._roboter_handlung("trennen")
        self.assertFalse(a.roboter_treiber.alive)
        self.assertIsNone(a.roboter_treiber.process)
        self.assertTrue(os.path.isfile(bericht))      # geordnet beendet

    def _wieder_starten_ohne_zweite(self):
        type(self).prozess = subprocess.Popen(
            gegenstelle_befehl(self.bericht, "--pause-datei", self.pause),
            env=dict(os.environ), stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL)
        time.sleep(2.0)

    def test_treiber_stirbt_nach_dem_verbinden(self):
        a = self.app
        self.prozess.send_signal(signal.SIGINT)
        self.prozess.wait(timeout=15)
        server = Tcp({"robotmode": "Robotmode: RUNNING\n",
                      "safetymode": "Safetymode: NORMAL\n"})
        bericht = os.path.join(self.ordner, "treiber2.json")
        befehl = gegenstelle_befehl(bericht, "--verzoegerung", "1.0")
        self.addCleanup(self._wieder_starten_ohne_zweite)
        self.addCleanup(server.schliessen)
        a.roboter_treiber_var.set(True)
        a.roboter_ip_var.set("127.0.0.1")
        with mock.patch.object(rv, "PRUEF_PORTS", (server.port,)), \
                mock.patch.object(rv, "PORT_DASHBOARD", server.port), \
                mock.patch.object(rv, "treiber_befehl", return_value=befehl), \
                mock.patch("ros_fassung.paket_vorhanden", return_value=True):
            a._roboter_handlung("verbinden")
            self.assertTrue(self.pumpe(lambda: a.roboter.verbunden, 60.0))
        # Der Treiber wird von aussen beendet: die Wache merkt es.
        os.killpg(a.roboter_treiber.pgid, signal.SIGKILL)
        self.assertTrue(self.pumpe(lambda: not a.roboter.verbunden, 15.0))
        self.assertIn("Verbindung verloren", self.protokoll())
        self.assertIn("Treiber hat sich beendet", a.roboter_info_var.get())

    def test_treiberpaket_fehlt_wird_erklaert(self):
        a = self.app
        server = Tcp({"robotmode": "Robotmode: RUNNING\n",
                      "safetymode": "Safetymode: NORMAL\n"})
        self.addCleanup(server.schliessen)
        a.roboter_treiber_var.set(True)
        a.roboter_ip_var.set("127.0.0.1")
        with mock.patch.object(rv, "PRUEF_PORTS", (server.port,)), \
                mock.patch.object(rv, "PORT_DASHBOARD", server.port), \
                mock.patch("ros_fassung.paket_vorhanden", return_value=False):
            a._roboter_handlung("verbinden")
            self.assertTrue(self.pumpe(lambda: not a.roboter.verbindet, 20.0))
        self.assertIn("apt install", a.roboter_info_var.get())
        self.assertIn("ur_robot_driver", a.roboter_info_var.get())

    def test_zweiter_treiber_wird_nicht_gestartet(self):
        a = self.app
        server = Tcp({"robotmode": "Robotmode: RUNNING\n",
                      "safetymode": "Safetymode: NORMAL\n"})
        self.addCleanup(server.schliessen)
        a.roboter_treiber_var.set(True)
        a.roboter_ip_var.set("127.0.0.1")
        with mock.patch.object(rv, "PRUEF_PORTS", (server.port,)), \
                mock.patch.object(rv, "PORT_DASHBOARD", server.port), \
                mock.patch("ros_fassung.paket_vorhanden", return_value=True):
            a._roboter_handlung("verbinden")
            self.assertTrue(self.pumpe(lambda: not a.roboter.verbindet, 30.0))
        self.assertIn("Treiber laeuft bereits", a.roboter_info_var.get())
        self.assertFalse(a.roboter_treiber.alive)

    # -- Fenster ----------------------------------------------------------------------

    def test_fenster_schliessen_und_wieder_oeffnen_behaelt_die_verbindung(self):
        a = self.app
        self.verbinden()
        a._roboter_schliessen()
        self.assertIsNone(a.roboter_window)
        a.update()
        self.assertTrue(a.roboter.verbunden)
        a._roboter_fenster()
        a.update()
        self.assertTrue(a.roboter_window.winfo_exists())
        self.assertTrue(self.pumpe(
            lambda: len(a.roboter_controller_table.get_children()) >= 4, 5.0))


if __name__ == "__main__":
    unittest.main(verbosity=1)
