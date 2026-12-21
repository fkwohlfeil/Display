#!/usr/bin/env python3
"""Die Verbindung zum echten Roboter (roboter_verbindung.py).

    python3 test_roboter_verbindung.py                   # ohne ROS: Teil 1
    source /opt/ros/jazzy/setup.bash                     # bzw. humble
    python3 test_roboter_verbindung.py                   # dazu Teil 2

Teil 1 ohne ROS: IP-Adressen, Anklopfen und Dashboard gegen einen Socket im
Test, Befehlszeile und Kindprozess des Treibers, Pruefungen gegen den
Ist-Stand, Umschaltplan, Soll-Ist-CSV.

Teil 2 mit ROS gegen roboter_gegenstelle.py, die den UR-Treiber spielt
(Aktionsserver, /joint_states, controller_manager): RoboterLeitung --
Ist-Stand, Controllerliste, Fahren, Abbruch, Verlust, Vorschau, Umschalten --
und Aufbau, auch mit der Gegenstelle als Treiber, den der Aufbau selbst
startet.

Alles laeuft in einer eigenen ROS_DOMAIN_ID und nur auf localhost, damit ein
laufendes System daneben nichts davon sieht. Ohne rclpy wird Teil 2
uebersprungen.
"""

import json
import math
import os
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

HIER = os.path.dirname(os.path.abspath(__file__))
DOMAIN = str(50 + os.getpid() % 50)
os.environ["ROS_DOMAIN_ID"] = DOMAIN
os.environ["ROS_LOCALHOST_ONLY"] = "1"

import roboter_verbindung as rv  # noqa: E402

try:
    import rclpy  # noqa: F401
    from control_msgs.action import FollowJointTrajectory  # noqa: F401
    from controller_manager_msgs.srv import ListControllers  # noqa: F401
    import moveit_msgs.msg  # noqa: F401
    MIT_ROS = True
except ImportError:
    MIT_ROS = False

GEGENSTELLE = os.path.join(HIER, "roboter_gegenstelle.py")
GELENKE = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
           "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
HOME = [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]
DEG = math.degrees(1.0)


def warten(bedingung, frist=15.0, takt=0.05):
    ende = time.monotonic() + frist
    while time.monotonic() < ende:
        wert = bedingung()
        if wert:
            return wert
        time.sleep(takt)
    return bedingung()


def lesen(pfad):
    with open(pfad, encoding="utf-8") as datei:
        return datei.read()


def freier_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Tcp:
    """Ein Socket-Server im Test: nimmt Verbindungen an, schickt eine
    Begruessung und antwortet je Zeile aus 'antworten' (UR-Dashboard)."""

    def __init__(self, antworten=None, begruessung=b"Connected: Universal "
                 b"Robots Dashboard Server\n"):
        self.antworten = antworten or {}
        self.begruessung = begruessung
        self.befehle = []
        self.verbindungen = 0
        self._s = socket.socket()
        self._s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._s.bind(("127.0.0.1", 0))
        self._s.listen(5)
        self.port = self._s.getsockname()[1]
        self._zu = False
        threading.Thread(target=self._lauf, daemon=True).start()

    def _lauf(self):
        while not self._zu:
            try:
                c, _ = self._s.accept()
            except OSError:
                return
            self.verbindungen += 1
            threading.Thread(target=self._bedienen, args=(c,),
                             daemon=True).start()

    def _bedienen(self, c):
        with c:
            try:
                if self.begruessung:
                    c.sendall(self.begruessung)
                puffer = b""
                while True:
                    daten = c.recv(1024)
                    if not daten:
                        return
                    puffer += daten
                    while b"\n" in puffer:
                        zeile, _, puffer = puffer.partition(b"\n")
                        befehl = zeile.decode().strip()
                        self.befehle.append(befehl)
                        c.sendall(self.antworten.get(
                            befehl, f"could not understand: '{befehl}'\n"
                        ).encode())
            except OSError:
                return

    def schliessen(self):
        self._zu = True
        self._s.close()


# ============================================================================
# Teil 1: ohne ROS
# ============================================================================

class Adressen(unittest.TestCase):

    def test_gueltig(self):
        self.assertEqual(rv.ip_pruefen("192.168.1.102"), "192.168.1.102")
        self.assertEqual(rv.ip_pruefen("  10.0.0.5 \n"), "10.0.0.5")
        self.assertEqual(rv.ip_pruefen("127.0.0.1"), "127.0.0.1")

    def test_ungueltig(self):
        for text in ("", "   ", None, "192.168.1", "192.168.1.256",
                     "192.168.1.1.1", "localhost", "ur5e.local",
                     "192.168.001.001", "192,168,1,1", "abc",
                     "0.0.0.0", "224.0.0.1", "255.255.255.255",
                     "::1", "192.168.1.1/24", "192.168.1.1:30002"):
            with self.assertRaises(rv.RoboterFehler, msg=repr(text)):
                rv.ip_pruefen(text)

    def test_name_steht_in_der_meldung(self):
        with self.assertRaises(rv.RoboterFehler) as f:
            rv.ip_pruefen("x", "Roboter-IP")
        self.assertIn("Roboter-IP", str(f.exception))

    def test_eigene_adresse(self):
        self.assertEqual(rv.lokale_ip_zu("127.0.0.1"), "127.0.0.1")

    def test_eigene_adresse_ohne_weg(self):
        with mock.patch("socket.socket", side_effect=OSError("kein Netz")):
            self.assertIsNone(rv.lokale_ip_zu("10.1.2.3"))


class Anklopfen(unittest.TestCase):

    def test_erreichbar(self):
        server = Tcp()
        try:
            ok, text = rv.erreichbar("127.0.0.1", (server.port,), 1.0)
        finally:
            server.schliessen()
        self.assertTrue(ok, text)
        self.assertIn(str(server.port), text)

    def test_zweiter_port_genuegt(self):
        server = Tcp()
        try:
            ok, _ = rv.erreichbar("127.0.0.1", (freier_port(), server.port),
                                  1.0)
        finally:
            server.schliessen()
        self.assertTrue(ok)

    def test_nicht_erreichbar(self):
        port = freier_port()
        ok, text = rv.erreichbar("127.0.0.1", (port,), 1.0)
        self.assertFalse(ok)
        self.assertIn(str(port), text)


class Dashboard(unittest.TestCase):

    def test_liest_nur_zwei_befehle(self):
        server = Tcp({"robotmode": "Robotmode: RUNNING\n",
                      "safetymode": "Safetymode: NORMAL\n"})
        try:
            antwort = rv.dashboard_lesen("127.0.0.1", server.port, 1.0)
        finally:
            server.schliessen()
        self.assertEqual(antwort, {"robotmode": "RUNNING",
                                   "safetymode": "NORMAL"})
        self.assertEqual(server.befehle, ["robotmode", "safetymode"])
        for befehl in server.befehle:                # nichts, was etwas stellt
            self.assertIn(befehl, rv.DASHBOARD_LESEN)

    def test_ohne_server(self):
        with self.assertRaises(rv.RoboterFehler):
            rv.dashboard_lesen("127.0.0.1", freier_port(), 0.5)

    def test_server_schweigt(self):
        server = Tcp(begruessung=b"")
        try:
            with self.assertRaises(rv.RoboterFehler):
                rv.dashboard_lesen("127.0.0.1", server.port, 0.4)
        finally:
            server.schliessen()

    def test_text(self):
        self.assertEqual(rv.dashboard_text(
            {"robotmode": "RUNNING", "safetymode": "NORMAL"})[0], "ok")
        stufe, text = rv.dashboard_text(
            {"robotmode": "POWER_OFF", "safetymode": "NORMAL"})
        self.assertEqual(stufe, "warn")
        self.assertIn("einschalten", text)
        stufe, text = rv.dashboard_text(
            {"robotmode": "RUNNING", "safetymode": "PROTECTIVE_STOP"})
        self.assertEqual(stufe, "warn")
        self.assertIn("PROTECTIVE_STOP", text)
        self.assertEqual(rv.dashboard_text(
            {"robotmode": "RUNNING", "safetymode": "REDUCED"})[0], "ok")


class Treiber(unittest.TestCase):

    def test_controller_aus_aktion(self):
        self.assertEqual(rv.controller_aus_aktion(
            "/scaled_joint_trajectory_controller/follow_joint_trajectory"),
            "scaled_joint_trajectory_controller")
        self.assertEqual(rv.controller_aus_aktion(
            "/ur/joint_trajectory_controller/follow_joint_trajectory"),
            "joint_trajectory_controller")
        self.assertEqual(rv.controller_aus_aktion("follow"), "")
        self.assertEqual(rv.controller_aus_aktion(""), "")

    def test_befehlszeile(self):
        b = rv.treiber_befehl("192.168.1.5", "ur5e", "192.168.1.2",
                              "scaled_joint_trajectory_controller")
        self.assertEqual(b[:4], ["ros2", "launch", "ur_robot_driver",
                                 "ur_control.launch.py"])
        for teil in ("ur_type:=ur5e", "robot_ip:=192.168.1.5",
                     "reverse_ip:=192.168.1.2", "launch_rviz:=false",
                     "initial_joint_controller:="
                     "scaled_joint_trajectory_controller"):
            self.assertIn(teil, b)

    def test_befehlszeile_ohne_rueckadresse(self):
        b = rv.treiber_befehl("10.0.0.2", "ur10e")
        self.assertFalse([t for t in b if t.startswith("reverse_ip")])
        self.assertFalse([t for t in b if t.startswith("initial_joint")])

    def test_typen(self):
        self.assertIn(rv.UR_TYP_STANDARD, rv.UR_TYPEN)

    def test_start_und_ende_der_ganzen_gruppe(self):
        # Ein Wrapper mit Enkel, wie 'ros2 launch': das Beenden muss beide
        # treffen, nicht nur den Wrapper.
        p = rv.TreiberProzess()
        self.assertIsNone(p.start(
            ["sh", "-c", "echo hallo; sleep 60 & wait"]))
        try:
            self.assertTrue(p.alive)
            self.assertTrue(warten(lambda: "hallo" in p.log_tail(), 5.0))
            pgid = p.pgid
        finally:
            p.stop(aufraeumen=True)
        self.assertFalse(p.alive)
        with self.assertRaises(OSError):             # Gruppe ist leer
            os.killpg(pgid, 0)
        self.assertIsNone(p.workdir)

    def test_fehlstart_bleibt_lesbar(self):
        p = rv.TreiberProzess()
        self.assertIsNone(p.start([sys.executable, "-c",
                                   "import sys; print('boom'); sys.exit(3)"]))
        try:
            self.assertTrue(warten(lambda: not p.alive, 5.0))
            self.assertEqual(p.returncode(), 3)
            self.assertIn("boom", p.log_tail())
        finally:
            p.stop(aufraeumen=True)

    def test_programm_fehlt(self):
        p = rv.TreiberProzess()
        text = p.start(["gibt_es_nicht_ros2_xyz", "launch"])
        self.assertIsNotNone(text)
        self.assertIn("gibt_es_nicht_ros2_xyz", text)
        self.assertFalse(p.alive)
        p.stop(aufraeumen=True)

    def test_neustart_beendet_den_alten(self):
        p = rv.TreiberProzess()
        p.start(["sleep", "60"])
        erster = p.process.pid
        pgid = p.pgid
        p.start(["sleep", "60"])
        try:
            self.assertNotEqual(erster, p.process.pid)
            with self.assertRaises(OSError):
                os.killpg(pgid, 0)
        finally:
            p.stop(aufraeumen=True)


class Toleranz(unittest.TestCase):

    def test_gueltig(self):
        self.assertEqual(rv.toleranz_lesen("0.01"), 0.01)
        self.assertEqual(rv.toleranz_lesen(" 0,02 "), 0.02)
        self.assertEqual(rv.toleranz_lesen(str(rv.TOLERANZ_MAX_RAD)),
                         rv.TOLERANZ_MAX_RAD)

    def test_ungueltig(self):
        for text in ("", "abc", "0", "-0.01", "nan", "inf", "0.5", "1",
                     str(rv.TOLERANZ_MAX_RAD * 1.01)):
            with self.assertRaises(rv.RoboterFehler, msg=text):
                rv.toleranz_lesen(text)


PUNKTE = [(0.0, [0.0, 1.0], [0.0, 0.0], None),
          (1.0, [0.5, 1.0], [0.5, 0.0], None),
          (2.0, [0.5, 0.2], [0.0, 0.0], None)]


class StartPruefen(unittest.TestCase):

    def test_passt(self):
        ok, zeilen, text = rv.start_pruefen(
            ["a", "b"], {"a": 0.004, "b": 1.0, "c": 7.0}, PUNKTE, 0.01)
        self.assertTrue(ok, text)
        self.assertEqual([z[0] for z in zeilen], ["a", "b"])
        self.assertAlmostEqual(zeilen[0][3], 0.004)

    def test_zu_weit(self):
        ok, zeilen, text = rv.start_pruefen(
            ["a", "b"], {"a": 0.0, "b": 1.05}, PUNKTE, 0.01)
        self.assertFalse(ok)
        self.assertEqual(len(zeilen), 2)               # Tabelle trotzdem fuellbar
        self.assertIn("b", text)
        self.assertIn("Start nicht erreicht", text)

    def test_genau_auf_der_grenze(self):
        ok, _z, _t = rv.start_pruefen(["a", "b"], {"a": 0.01, "b": 1.0},
                                      PUNKTE, 0.01)
        self.assertTrue(ok)

    def test_negative_abweichung(self):
        ok, _z, _t = rv.start_pruefen(["a", "b"], {"a": -0.02, "b": 1.0},
                                      PUNKTE, 0.01)
        self.assertFalse(ok)

    def test_namen_passen_nicht(self):
        ok, zeilen, text = rv.start_pruefen(
            ["Q1", "Q2"], {"a": 0.0, "b": 1.0}, PUNKTE, 0.01)
        self.assertFalse(ok)
        self.assertEqual(zeilen, [])
        self.assertIn("Q1", text)
        self.assertIn("passen nicht", text)


class Grenzen(unittest.TestCase):
    G = {"a": {"lower": -1.0, "upper": 1.0, "velocity": 1.0},
         "b": {"lower": -3.0, "upper": 3.0, "velocity": 1.0,
               "kontinuierlich": True}}

    def test_innerhalb(self):
        ok, m = rv.grenzen_pruefen(["a", "b"], PUNKTE, self.G)
        self.assertTrue(ok, m)

    def test_position_ausserhalb(self):
        punkte = [(0.0, [0.0, 0.0], [0.0, 0.0], None),
                  (10.0, [1.2, 0.0], [0.0, 0.0], None)]
        ok, m = rv.grenzen_pruefen(["a", "b"], punkte, self.G)
        self.assertFalse(ok)
        self.assertIn("Punkt 1", m[0])
        self.assertIn("ausserhalb", m[0])

    def test_kontinuierlich_hat_keine_positionsgrenze(self):
        punkte = [(0.0, [0.0, 10.0], [0.0, 0.0], None),
                  (20.0, [0.0, 10.5], [0.0, 0.0], None)]
        ok, m = rv.grenzen_pruefen(["a", "b"], punkte, self.G)
        self.assertTrue(ok, m)

    def test_tempo_aus_dem_punkt(self):
        punkte = [(0.0, [0.0, 0.0], [1.5, 0.0], None),
                  (10.0, [0.1, 0.0], [0.0, 0.0], None)]
        ok, m = rv.grenzen_pruefen(["a", "b"], punkte, self.G)
        self.assertFalse(ok)
        self.assertIn("rad/s", m[0])

    def test_tempo_aus_dem_weg(self):
        # Die Tempi sagen null, der Weg zwischen den Punkten sagt 2 rad/s.
        punkte = [(0.0, [0.0, 0.0], [0.0, 0.0], None),
                  (0.5, [1.0, 0.0], [0.0, 0.0], None)]
        ok, m = rv.grenzen_pruefen(["a", "b"], punkte, self.G)
        self.assertFalse(ok)

    def test_ohne_tempi(self):
        punkte = [(0.0, [0.0, 0.0], None, None),
                  (0.5, [0.2, 0.0], None, None)]
        ok, m = rv.grenzen_pruefen(["a", "b"], punkte, self.G)
        self.assertTrue(ok, m)

    def test_ohne_grenzen_nichts_zu_pruefen(self):
        punkte = [(0.0, [0.0, 0.0], [9.0, 0.0], None),
                  (0.5, [9.0, 0.0], [9.0, 0.0], None)]
        ok, _m = rv.grenzen_pruefen(["a", "b"], punkte, {})
        self.assertTrue(ok)

    def test_nicht_mehr_als_fuenf_zeilen(self):
        punkte = [(0.1 * k, [5.0, 0.0], None, None) for k in range(20)]
        ok, m = rv.grenzen_pruefen(["a", "b"], punkte, self.G)
        self.assertFalse(ok)
        self.assertEqual(len(m), 6)
        self.assertIn("weitere", m[-1])


class Umschalten(unittest.TestCase):
    L = {"joint_state_broadcaster": ("active",
                                     "joint_state_broadcaster/"
                                     "JointStateBroadcaster"),
         "scaled_joint_trajectory_controller": (
             "active", "ur_controllers/ScaledJointTrajectoryController"),
         "joint_trajectory_controller": (
             "inactive", "joint_trajectory_controller/"
                         "JointTrajectoryController"),
         "forward_position_controller": (
             "inactive", "forward_command_controller/ForwardCommandController"),
         "kaputt": ("unconfigured", "x/Y")}

    def test_umschalten_nimmt_den_anderen_heraus(self):
        ein, aus, text = rv.umschalt_plan(self.L, "joint_trajectory_controller")
        self.assertEqual(ein, ["joint_trajectory_controller"])
        self.assertEqual(aus, ["scaled_joint_trajectory_controller"])
        self.assertIn("deaktivieren", text)

    def test_broadcaster_bleiben(self):
        _ein, aus, _t = rv.umschalt_plan(self.L, "forward_position_controller")
        self.assertNotIn("joint_state_broadcaster", aus)

    def test_schon_aktiv(self):
        ein, aus, text = rv.umschalt_plan(
            self.L, "scaled_joint_trajectory_controller")
        self.assertEqual((ein, aus), ([], []))
        self.assertIn("schon aktiv", text)

    def test_unbekannt(self):
        with self.assertRaises(rv.RoboterFehler) as f:
            rv.umschalt_plan(self.L, "gibt_es_nicht")
        self.assertIn("gibt_es_nicht", str(f.exception))

    def test_nicht_konfiguriert(self):
        with self.assertRaises(rv.RoboterFehler) as f:
            rv.umschalt_plan(self.L, "kaputt")
        self.assertIn("unconfigured", str(f.exception))

    def test_ohne_liste(self):
        with self.assertRaises(rv.RoboterFehler):
            rv.umschalt_plan(None, "x")


class SollIstCsv(unittest.TestCase):

    def test_schreiben(self):
        si = rv.SollIst(["a", "b"], {"a": ("deg", DEG), "b": ("mm", 1000.0)},
                        {"roboter": "ur5e"})
        si.punkt(0.0, [0.0, 0.1], [0.0, 0.1], [0.0, 0.0])
        si.punkt(0.5, [math.pi / 2, 0.2], [1.5, 0.2], [0.0708, 0.0])
        self.assertEqual(si.anzahl(), 2)
        ordner = tempfile.mkdtemp()
        pfad = os.path.join(ordner, "unterordner", "sollist_x.csv")
        self.assertEqual(si.schreiben(pfad), 2)
        zeilen = lesen(pfad).splitlines()
        meta = [z for z in zeilen if z.startswith("#")]
        daten = [z for z in zeilen if not z.startswith("#")]
        self.assertIn("#roboter;ur5e", meta)
        self.assertEqual(daten[0].split(";"),
                         ["t_s", "a_soll_deg", "b_soll_mm", "a_ist_deg",
                          "b_ist_mm", "a_fehler_deg", "b_fehler_mm"])
        zweite = daten[2].split(";")
        self.assertEqual(float(zweite[0]), 0.5)
        self.assertAlmostEqual(float(zweite[1]), 90.0, places=3)     # soll a
        self.assertAlmostEqual(float(zweite[2]), 200.0, places=3)    # soll b
        self.assertAlmostEqual(float(zweite[3]), 1.5 * DEG, places=3)
        self.assertAlmostEqual(float(zweite[5]), 0.0708 * DEG, places=3)

    def test_unbekannte_einheit_bleibt_si(self):
        si = rv.SollIst(["x"])
        si.punkt(0.0, [1.0], [1.0], [0.0])
        pfad = os.path.join(tempfile.mkdtemp(), "s.csv")
        si.schreiben(pfad)
        kopf = [z for z in lesen(pfad).splitlines()
                if not z.startswith("#")][0]
        self.assertEqual(kopf.split(";")[1], "x_soll_si")

    def test_deckel(self):
        with mock.patch.object(rv, "SOLLIST_MAX", 3):
            si = rv.SollIst(["x"])
            for k in range(10):
                si.punkt(k, [0.0], [0.0], [0.0])
            self.assertEqual(si.anzahl(), 3)
            self.assertTrue(si.voll)
            pfad = os.path.join(tempfile.mkdtemp(), "s.csv")
            si.schreiben(pfad)
        self.assertIn("#abgeschnitten", lesen(pfad))

    def test_leer(self):
        si = rv.SollIst(["x"])
        pfad = os.path.join(tempfile.mkdtemp(), "s.csv")
        self.assertEqual(si.schreiben(pfad), 0)

    def test_aus_mehreren_threads(self):
        si = rv.SollIst(["x"])

        def fuellen():
            for k in range(500):
                si.punkt(k, [0.0], [0.0], [0.0])
        threads = [threading.Thread(target=fuellen) for _ in range(4)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        self.assertEqual(si.anzahl(), 2000)


class AufbauOhneRos(unittest.TestCase):
    """Die Fehler, die vor dem ersten ROS-Aufruf auftreten."""

    def _lauf(self, **angaben):
        a = {"roboter_ip": "", "eigene_ip": "", "ur_typ": "ur5e",
             "treiber_starten": True,
             "aktion": "/scaled_joint_trajectory_controller/"
                       "follow_joint_trajectory",
             "ist": "/joint_states", "controller_manager":
             "/controller_manager"}
        a.update(angaben)
        leitung, treiber = rv.RoboterLeitung(), rv.TreiberProzess()
        # Wie die GUI nach jedem Aufbau, auch nach einem gescheiterten:
        # Knoten und Treiber beenden.
        self.addCleanup(treiber.stop, True)
        self.addCleanup(leitung.stop)
        aufbau = rv.Aufbau(leitung, treiber, a, paket_pruefen=False)
        aufbau.start()
        self.assertTrue(aufbau.warten(10.0))
        return aufbau

    def test_ohne_adresse(self):
        a = self._lauf()
        self.assertEqual(a.zustand, "fehler")
        self.assertIn("Roboter-IP", a.text)

    def test_ungueltige_adresse(self):
        a = self._lauf(roboter_ip="192.168.1.300")
        self.assertEqual(a.zustand, "fehler")
        self.assertIn("keine IPv4-Adresse", a.text)

    def test_ungueltige_eigene_adresse(self):
        a = self._lauf(roboter_ip="127.0.0.1", eigene_ip="kein-ip")
        self.assertEqual(a.zustand, "fehler")
        self.assertIn("Eigene IP", a.text)

    def test_roboter_nicht_erreichbar(self):
        a = self._lauf(roboter_ip="127.0.0.1", ports=(freier_port(),))
        self.assertEqual(a.zustand, "fehler")
        self.assertIn("nicht erreichbar", a.text)
        self.assertFalse(a.treiber_gestartet)
        self.assertFalse(a.treiber.alive)
        self.assertTrue(any(s == "error" for _t, s in a.meldungen))

    def test_adresse_ohne_treiber_ist_nur_ein_hinweis(self):
        # Treiber laeuft woanders: eine Adresse, die nicht antwortet, bricht
        # nichts ab. Hier scheitert es erst an ROS (nicht vorhanden oder
        # nicht gestartet) -- jedenfalls nicht an der Adresse.
        a = self._lauf(roboter_ip="127.0.0.1", treiber_starten=False,
                       ports=(freier_port(),), frist_s=0.5)
        self.assertNotIn("nicht erreichbar", a.text)
        self.assertTrue(any("antwortet nicht" in t for t, _s in a.meldungen))

    def test_treiberpaket_fehlt(self):
        with mock.patch("ros_fassung.paket_vorhanden", return_value=False):
            server = Tcp({"robotmode": "Robotmode: RUNNING\n",
                          "safetymode": "Safetymode: NORMAL\n"})
            try:
                aufbau = rv.Aufbau(
                    _KnotenAttrappe(), rv.TreiberProzess(),
                    {"roboter_ip": "127.0.0.1", "treiber_starten": True,
                     "ports": (server.port,), "dashboard_port": server.port},
                    paket_pruefen=True)
                aufbau.start()
                self.assertTrue(aufbau.warten(10.0))
            finally:
                server.schliessen()
        self.assertEqual(aufbau.zustand, "fehler")
        self.assertIn("ur_robot_driver", aufbau.text)
        self.assertIn("apt install", aufbau.text)
        self.assertFalse(aufbau.treiber_gestartet)

    def test_dashboard_wird_gemeldet(self):
        with mock.patch("ros_fassung.paket_vorhanden", return_value=False):
            server = Tcp({"robotmode": "Robotmode: POWER_OFF\n",
                          "safetymode": "Safetymode: NORMAL\n"})
            try:
                aufbau = rv.Aufbau(
                    _KnotenAttrappe(), rv.TreiberProzess(),
                    {"roboter_ip": "127.0.0.1", "treiber_starten": True,
                     "ports": (server.port,), "dashboard_port": server.port},
                    paket_pruefen=True)
                aufbau.start()
                aufbau.warten(10.0)
            finally:
                server.schliessen()
        texte = [t for t, _s in aufbau.meldungen]
        self.assertTrue(any("POWER_OFF" in t and "einschalten" in t
                            for t in texte), texte)
        self.assertEqual(aufbau.dashboard["robotmode"], "POWER_OFF")
        self.assertIn("Eigene IP automatisch: 127.0.0.1", " ".join(texte))
        self.assertEqual(server.befehle, ["robotmode", "safetymode"])


class _KnotenAttrappe:
    """Ersatz fuer RoboterLeitung, wo ROS nicht gebraucht wird."""
    themen = {"aktion": rv.AKTION_STANDARD, "ist": rv.IST_STANDARD,
              "controller_manager": rv.CONTROLLER_MANAGER}

    def start(self, *_a):
        return None

    def stop(self):
        pass

    def stand(self):
        return {"server": False, "ist_alter_s": None, "liste": None,
                "liste_fehler": "attrappe"}


# ============================================================================
# Teil 2: mit ROS gegen die Gegenstelle
# ============================================================================

def setUpModule():
    if MIT_ROS:
        rclpy.init()


def tearDownModule():
    if MIT_ROS and rclpy.ok():
        rclpy.shutdown()


def gegenstelle_befehl(bericht, *extra):
    return [sys.executable, "-B", GEGENSTELLE, "--bericht", bericht, *extra]


def gegenstelle_starten(*extra):
    ordner = tempfile.mkdtemp()
    bericht = os.path.join(ordner, "bericht.json")
    prozess = subprocess.Popen(gegenstelle_befehl(bericht, *extra),
                               env=dict(os.environ),
                               stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL)
    return prozess, bericht


def gegenstelle_beenden(prozess, bericht):
    if prozess.poll() is None:
        prozess.send_signal(signal.SIGINT)
        try:
            prozess.wait(timeout=15)
        except subprocess.TimeoutExpired:
            prozess.kill()
            prozess.wait()
    try:
        with open(bericht, encoding="utf-8") as datei:
            return json.load(datei)
    except (OSError, ValueError):
        return {}


def strecke(ist, ziel_abstand, dauer, punkte=4):
    """Eine Bahn vom Ist-Stand weg: alle Gelenke um ziel_abstand rad."""
    namen = list(ist)
    q0 = [ist[n] for n in namen]
    bahn = []
    for k in range(punkte):
        s = k / (punkte - 1)
        bahn.append((dauer * s, [q + ziel_abstand * s for q in q0],
                     [0.0] * len(namen), None))
    return namen, bahn


@unittest.skipUnless(MIT_ROS, "rclpy fehlt (setup.bash sourcen)")
class Leitung(unittest.TestCase):
    """RoboterLeitung gegen eine Gegenstelle, die den Treiber spielt."""

    @classmethod
    def setUpClass(cls):
        cls.pause = os.path.join(tempfile.mkdtemp(), "pause")
        cls.prozess, cls.bericht = gegenstelle_starten(
            "--pause-datei", cls.pause)

    @classmethod
    def tearDownClass(cls):
        cls.daten = gegenstelle_beenden(cls.prozess, cls.bericht)

    def setUp(self):
        if os.path.exists(self.pause):
            os.remove(self.pause)
        self.l = rv.RoboterLeitung()
        self.assertIsNone(self.l.start())
        self.assertTrue(warten(self._bereit, 20.0),
                        f"nicht bereit: {self.l.stand()}")

    def tearDown(self):
        if os.path.exists(self.pause):
            os.remove(self.pause)
        self.l.stop()

    def _bereit(self):
        st = self.l.stand()
        return (st["server"] and st["liste"] is not None
                and st["ist_alter_s"] is not None and st["ist_alter_s"] < 0.5)

    def _ereignis(self, art, frist=15.0):
        gefunden = []

        def suchen():
            while self.l.ereignisse:
                e = self.l.ereignisse.popleft()
                if e[0] == art:
                    gefunden.append(e[1])
                    return True
            return False
        self.assertTrue(warten(suchen, frist), f"kein Ereignis '{art}'")
        return gefunden[0]

    # -- Lesen -----------------------------------------------------------------

    def test_ist_controller_und_sender(self):
        ist, alter = self.l.ist()
        self.assertEqual(sorted(ist), sorted(GELENKE))
        self.assertLess(alter, 0.5)
        liste, fehler, _a = self.l.controller()
        self.assertIsNone(fehler)
        self.assertEqual(liste["scaled_joint_trajectory_controller"][0],
                         "active")
        self.assertEqual(liste["joint_trajectory_controller"][0], "inactive")
        self.assertTrue(warten(lambda: self.l.sender() == ["gegenstelle_ur"],
                               5.0), self.l.sender())

    def test_namen_mit_und_ohne_strich(self):
        self.l.stop()
        self.assertIsNone(self.l.start(
            "scaled_joint_trajectory_controller/follow_joint_trajectory",
            "joint_states", "controller_manager"))
        self.assertEqual(self.l.themen["aktion"],
                         "/scaled_joint_trajectory_controller/"
                         "follow_joint_trajectory")
        self.assertEqual(self.l.themen["controller_manager"],
                         "/controller_manager")
        self.assertTrue(warten(self._bereit, 20.0))

    def test_falscher_aktionsname(self):
        self.l.stop()
        self.assertIsNone(self.l.start("/gibt_es_nicht/follow_joint_"
                                       "trajectory"))
        time.sleep(1.2)
        self.assertFalse(self.l.stand()["server"])
        text = self.l.fahren(GELENKE, [(0.0, HOME, None, None),
                                       (1.0, HOME, None, None)], 0.01)
        self.assertIn("nicht bereit", text)

    # -- Fahren ------------------------------------------------------------------

    def test_fahren_und_ergebnis(self):
        ist, _a = self.l.ist()
        namen, bahn = strecke(ist, 0.2, 0.8)
        si = rv.SollIst(namen, {n: ("deg", DEG) for n in namen})
        self.assertIsNone(self.l.fahren(namen, bahn, 0.01, si))
        self.assertTrue(self.l.aktiv)
        self.assertEqual(self._ereignis("angenommen")["text"].split(":")[-1],
                         " Ziel angenommen")
        erg = self._ereignis("ergebnis")
        self.assertTrue(erg["ok"], erg)
        self.assertFalse(erg["abgebrochen"])
        self.assertEqual(erg["text"], "SUCCESSFUL")
        self.assertFalse(self.l.aktiv)
        self.assertGreater(si.anzahl(), 20)
        pfad = os.path.join(tempfile.mkdtemp(), "s.csv")
        self.assertEqual(si.schreiben(pfad), si.anzahl())
        kopf = [z for z in lesen(pfad).splitlines()
                if not z.startswith("#")][0]
        self.assertIn("shoulder_pan_joint_soll_deg", kopf)
        ist2, _a = self.l.ist()
        for n in namen:
            self.assertAlmostEqual(ist2[n], ist[n] + 0.2, places=2)
        self.assertIsNotNone(self.l.fahrt_info()["fehler_max_rad"])

    def test_start_zu_weit_weg(self):
        ist, _a = self.l.ist()
        namen, bahn = strecke(ist, 0.2, 0.8)
        bahn[0] = (0.0, [q + 0.05 for q in bahn[0][1]], [0.0] * 6, None)
        text = self.l.fahren(namen, bahn, 0.01)
        self.assertIn("Start nicht erreicht", text)
        self.assertFalse(self.l.aktiv)
        self.assertEqual(len(self.l.ereignisse), 0)

    def test_falsche_namen(self):
        text = self.l.fahren(["Q1", "Q2"], [(0.0, [0.0, 0.0], None, None),
                                            (1.0, [0.1, 0.0], None, None)],
                             0.01)
        self.assertIn("passen nicht", text)
        self.assertFalse(self.l.aktiv)

    def test_kaputte_bahn(self):
        ist, _a = self.l.ist()
        namen, bahn = strecke(ist, 0.2, 0.8)
        bahn[2] = (bahn[1][0], *bahn[2][1:])           # Zeit steigt nicht
        self.assertIn("Bahn fehlerhaft", self.l.fahren(namen, bahn, 0.01))

    def test_ohne_knoten(self):
        self.l.stop()
        self.assertIn("Keine Verbindung", self.l.fahren(
            GELENKE, [(0.0, HOME, None, None), (1.0, HOME, None, None)],
            0.01))

    def test_veralteter_ist(self):
        ist, _a = self.l.ist()
        namen, bahn = strecke(ist, 0.2, 0.8)
        open(self.pause, "w").close()
        self.assertTrue(warten(lambda: self.l.ist()[1] > 1.0, 5.0))
        text = self.l.fahren(namen, bahn, 0.01)
        self.assertIn("alt", text)
        self.assertFalse(self.l.aktiv)

    def test_nur_ein_ziel(self):
        ist, _a = self.l.ist()
        namen, bahn = strecke(ist, 0.1, 2.0)
        self.assertIsNone(self.l.fahren(namen, bahn, 0.01))
        self.assertIn("noch ein Ziel", self.l.fahren(namen, bahn, 0.01))
        self.l.stoppen()
        self._ereignis("ergebnis")

    def test_stoppen(self):
        ist, _a = self.l.ist()
        namen, bahn = strecke(ist, 0.6, 6.0)
        si = rv.SollIst(namen)
        self.assertIsNone(self.l.fahren(namen, bahn, 0.01, si))
        self._ereignis("angenommen")
        time.sleep(0.6)
        self.assertTrue(self.l.stoppen())
        erg = self._ereignis("ergebnis", 5.0)
        self.assertTrue(erg["abgebrochen"], erg)
        self.assertFalse(erg["ok"])
        self.assertFalse(self.l.aktiv)
        gestoppt, _a = self.l.ist()
        for n in namen:                                # nicht am Ziel
            self.assertLess(gestoppt[n], ist[n] + 0.3)
            self.assertGreater(gestoppt[n], ist[n])
        self.assertGreater(si.anzahl(), 5)

    def test_stoppen_ohne_ziel(self):
        self.assertFalse(self.l.stoppen())
        time.sleep(0.2)
        self.assertEqual(len(self.l.ereignisse), 0)

    def test_stopp_vor_der_annahme_gilt(self):
        # fahren() und stoppen() unmittelbar hintereinander: das Ziel darf
        # den Roboter nicht mehr in Bewegung setzen.
        ist, _a = self.l.ist()
        namen, bahn = strecke(ist, 0.6, 6.0)
        self.assertIsNone(self.l.fahren(namen, bahn, 0.01))
        self.l.stoppen()
        erg = self._ereignis("ergebnis", 8.0)
        self.assertTrue(erg["abgebrochen"], erg)
        time.sleep(0.3)
        nach, _a = self.l.ist()
        for n in namen:
            self.assertLess(nach[n] - ist[n], 0.2)

    def test_verlust_waehrend_der_fahrt(self):
        ist, _a = self.l.ist()
        namen, bahn = strecke(ist, 0.3, 8.0)
        self.assertIsNone(self.l.fahren(namen, bahn, 0.01))
        self._ereignis("angenommen")
        open(self.pause, "w").close()
        verloren = self._ereignis("verloren", rv.VERLOREN_S + 6.0)
        self.assertIn("Ist-Werte", verloren["text"])
        self.l.stoppen()
        self._ereignis("ergebnis", 8.0)

    # -- Vorschau ------------------------------------------------------------------

    def test_vorschau_zaehlt_abonnenten(self):
        import bahn_uebergabe
        ok, text = rv.vorschau_pruefen()
        if not ok:
            self.skipTest(text)
        ist, _a = self.l.ist()
        namen, bahn = strecke(ist, 0.2, 0.8)
        start = dict(ist)
        self.assertIsNone(self.l.vorschau(
            namen, bahn, "ur5e", start, "<robot name='ur5e'/>", nummer=7))
        erg = self._ereignis("vorschau")
        self.assertEqual(erg["nummer"], 7)
        self.assertTrue(erg["ok"], erg)
        self.assertGreaterEqual(erg["abonnenten"], 1)
        self.assertIn(bahn_uebergabe.ANZEIGE_THEMA, erg["text"])

    def test_vorschau_kaputte_nachrichten_stuerzen_nicht_ab(self):
        # Eine moveit_msgs-Bibliothek, die nicht zur Fast-CDR passt, beendet
        # beim Senden den ganzen Prozess. Der Aufbau merkt es vorher; die
        # Vorschau meldet dann einen Fehler und sendet nichts.
        self.l.vorschau_fehler = "kaputt (apt upgrade)"
        text = self.l.vorschau(GELENKE, [(0.0, HOME, None, None),
                                         (1.0, HOME, None, None)],
                               "ur5e", {})
        self.assertIn("kaputt", text)
        time.sleep(0.3)
        self.assertEqual(len(self.l.ereignisse), 0)

    # -- Controller --------------------------------------------------------------------

    def test_umschalten_und_zurueck(self):
        liste, _f, _a = self.l.controller()
        ein, aus, _t = rv.umschalt_plan(liste, "joint_trajectory_controller")
        self.assertIsNone(self.l.controller_umschalten(ein, aus))
        erg = self._ereignis("umschalten")
        self.assertTrue(erg["ok"], erg)

        def umgeschaltet():
            l, _f, _a = self.l.controller()
            return (l and l["joint_trajectory_controller"][0] == "active"
                    and l["scaled_joint_trajectory_controller"][0]
                    == "inactive")
        self.assertTrue(warten(umgeschaltet, 5.0), self.l.controller())
        liste, _f, _a = self.l.controller()
        ein, aus, _t = rv.umschalt_plan(
            liste, "scaled_joint_trajectory_controller")
        self.assertIsNone(self.l.controller_umschalten(ein, aus))
        self.assertTrue(self._ereignis("umschalten")["ok"])

    def test_umschalten_ohne_den_anderen_abzuschalten_scheitert(self):
        self.assertIsNone(self.l.controller_umschalten(
            ["joint_trajectory_controller"], []))
        erg = self._ereignis("umschalten")
        self.assertFalse(erg["ok"])
        self.assertIn("lehnt ab", erg["text"])

    def test_umschalten_waehrend_der_fahrt_nicht(self):
        ist, _a = self.l.ist()
        namen, bahn = strecke(ist, 0.1, 3.0)
        self.assertIsNone(self.l.fahren(namen, bahn, 0.01))
        self.assertIn("Fahrt", self.l.controller_umschalten(
            ["joint_trajectory_controller"],
            ["scaled_joint_trajectory_controller"]))
        self.l.stoppen()
        self._ereignis("ergebnis")


@unittest.skipUnless(MIT_ROS, "rclpy fehlt (setup.bash sourcen)")
class AufbauMitRos(unittest.TestCase):

    def setUp(self):
        self.leitung = rv.RoboterLeitung()
        self.treiber = rv.TreiberProzess()
        self.extern = None
        self.aufraeumen = []

    def tearDown(self):
        self.leitung.stop()
        self.treiber.stop(aufraeumen=True)
        for prozess, bericht in self.aufraeumen:
            gegenstelle_beenden(prozess, bericht)

    def _angaben(self, **a):
        d = {"roboter_ip": "127.0.0.1", "eigene_ip": "", "ur_typ": "ur5e",
             "treiber_starten": False,
             "aktion": rv.AKTION_STANDARD, "ist": rv.IST_STANDARD,
             "controller_manager": rv.CONTROLLER_MANAGER}
        d.update(a)
        return d

    def _aufbau(self, angaben, **kw):
        aufbau = rv.Aufbau(self.leitung, self.treiber, angaben,
                           paket_pruefen=False, **kw)
        aufbau.start()
        return aufbau

    def test_treiber_laeuft_schon_woanders(self):
        self.aufraeumen.append(gegenstelle_starten())
        time.sleep(1.5)
        aufbau = self._aufbau(self._angaben(frist_s=30.0,
                                            ports=(freier_port(),)))
        self.assertTrue(aufbau.warten(40.0))
        self.assertEqual(aufbau.zustand, "bereit", aufbau.text)
        self.assertFalse(aufbau.treiber_gestartet)
        self.assertEqual(aufbau.text, "verbunden")

    def test_ohne_gegenstelle_laeuft_die_frist_ab(self):
        aufbau = self._aufbau(self._angaben(frist_s=2.0,
                                            ports=(freier_port(),)))
        self.assertTrue(aufbau.warten(20.0))
        self.assertEqual(aufbau.zustand, "fehler")
        self.assertIn("nicht bereit", aufbau.text)
        self.assertIn("Aktion", aufbau.text)

    def test_abbrechen(self):
        aufbau = self._aufbau(self._angaben(frist_s=60.0,
                                            ports=(freier_port(),)))
        time.sleep(0.8)
        self.assertEqual(aufbau.zustand, "laeuft")
        aufbau.abbrechen()
        self.assertTrue(aufbau.warten(5.0))
        self.assertEqual(aufbau.zustand, "abgebrochen")

    def test_zweiter_treiber_wird_verweigert(self):
        self.aufraeumen.append(gegenstelle_starten())
        time.sleep(1.5)
        server = Tcp({"robotmode": "Robotmode: RUNNING\n",
                      "safetymode": "Safetymode: NORMAL\n"})
        try:
            aufbau = self._aufbau(
                self._angaben(treiber_starten=True, ports=(server.port,),
                              dashboard_port=server.port, frist_s=30.0),
                befehl=["sleep", "60"])
            self.assertTrue(aufbau.warten(30.0))
        finally:
            server.schliessen()
        self.assertEqual(aufbau.zustand, "fehler")
        self.assertIn("Treiber laeuft bereits", aufbau.text)
        self.assertFalse(aufbau.treiber_gestartet)
        self.assertFalse(self.treiber.alive)

    def test_aufbau_startet_den_treiber(self):
        server = Tcp({"robotmode": "Robotmode: RUNNING\n",
                      "safetymode": "Safetymode: NORMAL\n"})
        bericht = os.path.join(tempfile.mkdtemp(), "treiber.json")
        try:
            aufbau = self._aufbau(
                self._angaben(treiber_starten=True, ports=(server.port,),
                              dashboard_port=server.port, frist_s=60.0),
                befehl=gegenstelle_befehl(bericht, "--verzoegerung", "1.5"))
            self.assertTrue(aufbau.warten(60.0), aufbau.text)
        finally:
            server.schliessen()
        self.assertEqual(aufbau.zustand, "bereit", aufbau.text)
        self.assertTrue(aufbau.treiber_gestartet)
        self.assertTrue(self.treiber.alive)
        texte = " ".join(t for t, _s in aufbau.meldungen)
        self.assertIn("Treiber gestartet", texte)
        self.assertIn("RUNNING", texte)
        self.assertEqual(aufbau.dashboard["safetymode"], "NORMAL")
        # Aufraeumen wie die GUI: Knoten, dann Treiber -- der Treiber geht
        # geordnet (SIGINT), die Gegenstelle schreibt dabei ihren Bericht.
        self.leitung.stop()
        self.treiber.stop()
        self.assertFalse(self.treiber.alive)
        self.assertTrue(os.path.isfile(bericht))

    def test_treiber_beendet_sich_gleich(self):
        server = Tcp({"robotmode": "Robotmode: RUNNING\n",
                      "safetymode": "Safetymode: NORMAL\n"})
        try:
            aufbau = self._aufbau(
                self._angaben(treiber_starten=True, ports=(server.port,),
                              dashboard_port=server.port, frist_s=60.0),
                befehl=[sys.executable, "-c",
                        "import sys; print('boom'); sys.exit(3)"])
            self.assertTrue(aufbau.warten(30.0))
        finally:
            server.schliessen()
        self.assertEqual(aufbau.zustand, "fehler")
        self.assertIn("Code 3", aufbau.text)
        self.assertIn("boom", aufbau.text)


if __name__ == "__main__":
    unittest.main(verbosity=1)
