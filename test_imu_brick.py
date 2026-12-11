#!/usr/bin/env python3
"""imu_brick_knoten.py: Tinkerforge IMU Brick 2.0 (BNO055) an ROS 2 (seit 2.6).

    python3 test_imu_brick.py

Ohne Hardware: das Brick ist die Simulation aus imu_brick_knoten, mit
derselben Schnittstelle wie die Tinkerforge-Bindings (BrickIMUV2,
IPConnection). Umrechnung und Verbindungslogik laufen ohne ROS. Mit
gesourctem ROS 2 dazu der ganze Weg: Knoten -> SensorLeser der GUI ->
Aufzeichnung als CSV, in einer eigenen ROS_DOMAIN_ID und nur auf localhost.
"""

import csv
import math
import os
import random
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest

DOMAIN = str(50 + (os.getpid() + 23) % 50)
os.environ["ROS_DOMAIN_ID"] = DOMAIN
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import imu_brick_knoten as ib
import sensoren

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    MIT_ROS = True
except ImportError:
    MIT_ROS = False


def roh(acc=(0, 0, 981), mag=(0, 320, -704), gyr=(0, 0, 0), euler=(0, 0, 0),
        quat=(16384, 0, 0, 0), lin=(0, 0, 0), grav=(0, 0, 981), temp=30,
        kalib=0xFF):
    return (acc, mag, gyr, euler, quat, lin, grav, temp, kalib)


class Umrechnung(unittest.TestCase):

    def test_kalibrierung(self):
        self.assertEqual(ib.kalibrierung(0b11100100),
                         {"system": 3, "gyroskop": 2, "beschleunigung": 1,
                          "magnetometer": 0})
        self.assertEqual(set(ib.kalibrierung(0)),
                         {name for name, _k in sensoren.KALIBRIERUNG})

    def test_skalen(self):
        w = ib.brick_werte(*roh(acc=(981, -50, 100), mag=(16, 32, -160),
                                gyr=(16, -32, 160), lin=(10, 0, -5),
                                grav=(0, 0, 981), temp=-3))
        self.assertEqual(w["a"], (9.81, -0.5, 1.0))           # 1/100 m/s2
        for ist, soll in zip(w["mag"], (1e-6, 2e-6, -10e-6)):  # 1/16 uT -> T
            self.assertAlmostEqual(ist, soll, places=15)
        for ist, soll in zip(w["w"], (1.0, -2.0, 10.0)):       # 1/16 deg/s
            self.assertAlmostEqual(ist, math.radians(soll), places=12)
        self.assertEqual(w["lin"], (0.1, 0.0, -0.05))
        self.assertEqual(w["temperatur"], -3.0)

    def test_quaternion_reihenfolge_und_norm(self):
        # Brick: (w, x, y, z), 2^14 je Einheit; ROS: (x, y, z, w), normiert.
        halb = int(round(16384 * math.sqrt(0.5)))
        w = ib.brick_werte(*roh(quat=(halb, 0, 0, halb)))
        self.assertTrue(w["hat_q"])
        x, y, z, qw = w["q"]
        self.assertAlmostEqual(z, math.sqrt(0.5), places=4)
        self.assertAlmostEqual(qw, math.sqrt(0.5), places=4)
        self.assertAlmostEqual(math.sqrt(x * x + y * y + z * z + qw * qw), 1.0)
        # Mit 16383 statt 16384 (so schreibt es Tinkerforge) dasselbe.
        w2 = ib.brick_werte(*roh(quat=(16383, 0, 0, 0)))
        self.assertEqual(w2["q"], (0.0, 0.0, 0.0, 1.0))

    def test_ohne_fusion_keine_lage(self):
        w = ib.brick_werte(*roh(quat=(0, 0, 0, 0)))
        self.assertFalse(w["hat_q"])
        self.assertEqual(w["q"], (0.0, 0.0, 0.0, 1.0))

    def test_magnetometer_aus(self):
        # Fusion ohne Magnetometer: das echte Brick liefert genau (0, 0, 0).
        self.assertFalse(ib.brick_werte(*roh(mag=(0, 0, 0)))["hat_mag"])
        self.assertTrue(ib.brick_werte(*roh(mag=(0, 0, 5)))["hat_mag"])
        self.assertTrue(ib.brick_werte(*roh())["hat_mag"])

    def test_periode(self):
        self.assertEqual(ib.periode_ms(100), 10)
        self.assertEqual(ib.periode_ms(30), 33)
        self.assertEqual(ib.periode_ms(5000), 1)

    def test_endungen_wie_in_der_gui(self):
        """Der Knoten sendet, was die GUI abonniert: dieselben Endungen."""
        self.assertEqual(sensoren.zusatz_thema("/imu/data", "mag"), "/imu/mag")
        self.assertEqual([e for _s, e, _t in sensoren.ZUSATZ],
                         ["mag", "temperature", "linear_acceleration",
                          "gravity", "status"])

    def test_falsche_fusion(self):
        with self.assertRaises(ValueError):
            ib.BrickLeser(ib.simulation(), fusion="halb")


class Simulation(unittest.TestCase):
    """Die simulierten Rohwerte sind in sich stimmig und haben die Typen
    der echten Bindings (Tupel ganzer Zahlen)."""

    def test_rohwerte(self):
        tf = ib.simulation(zufall=random.Random(1))
        brick = tf.BrickIMUV2("SimIMU", tf.IPConnection())
        for t in (0.0, 1.7, 4.2):
            werte = brick.rohwerte(t)
            self.assertEqual(len(werte), 9)
            for feld in werte[:7]:
                self.assertIsInstance(feld, tuple)
                self.assertTrue(all(isinstance(c, int) for c in feld))
            w = ib.brick_werte(*werte)
            self.assertAlmostEqual(sensoren.betrag(w["g"]), 9.81, delta=0.02)
            self.assertAlmostEqual(sensoren.betrag(w["a"]), 9.81, delta=0.15)
            self.assertAlmostEqual(sensoren.betrag(w["mag"]) * 1e6,
                                   math.hypot(20.0, 44.0), delta=0.2)
            # Schwere im Sensorsystem = dritte Zeile der Lage mal g.
            r = sensoren.quaternion_matrix(w["q"])
            for i in range(3):
                self.assertAlmostEqual(w["g"][i], r[2][i] * 9.80665,
                                       delta=0.02)


def warte(bedingung, sekunden=3.0):
    ende = time.monotonic() + sekunden
    while time.monotonic() < ende:
        if bedingung():
            return True
        time.sleep(0.01)
    return bedingung()


class Verbindung(unittest.TestCase):
    """BrickLeser gegen das simulierte Brick, ohne ROS. takt() bekommt die
    Zeit von aussen, damit Wartezeiten nicht wirklich vergehen muessen."""

    def setUp(self):
        self.daten = []
        self.meldungen = []
        self.leser = None

    def tearDown(self):
        if self.leser is not None:
            self.leser.beenden()

    def baue(self, tf=None, **art):
        self.leser = ib.BrickLeser(
            tf or ib.simulation(), bei_daten=self.daten.append,
            melden=lambda text, stufe: self.meldungen.append((stufe, text)),
            **art)
        return self.leser

    def test_suchen_einstellen_lesen(self):
        leser = self.baue(rate_hz=200)
        leser.takt(jetzt=0.0)                    # verbinden, Suche starten
        self.assertEqual(leser.zustand, "suche")
        leser.takt(jetzt=1.0)                    # gefunden, eingestellt
        self.assertEqual(leser.uid, "SimIMU")
        self.assertEqual(leser.zustand, "liest")
        self.assertEqual(leser.identitaet["firmware"], "2.0.15")
        self.assertTrue(warte(lambda: len(self.daten) >= 20))
        stufe, meldung, werte = leser.status()
        self.assertEqual(stufe, 0)
        self.assertIn("alle 5 ms", meldung)
        self.assertIn(("kalibrierung_system", "3"), werte)
        # Fusion mit Magnetometer (Vorgabe des Bricks): Hinweis, kein Fehler.
        self.assertIn("ohne_magnetometer", leser.hinweis)

    def test_fusion_setzen(self):
        leser = self.baue(uid="SimIMU", fusion="ohne_magnetometer")
        leser.takt(jetzt=0.0)
        self.assertEqual(leser.zustand, "liest")
        self.assertEqual(leser.fusion_ist, 2)
        self.assertEqual(leser.hinweis, "")
        # Wie am echten Brick: Lage ja, Magnetometer aus.
        self.assertTrue(warte(lambda: len(self.daten) >= 3))
        self.assertTrue(self.daten[-1]["hat_q"])
        self.assertFalse(self.daten[-1]["hat_mag"])
        self.assertIn(("kalibrierung_magnetometer", "0"), leser.status()[2])

    def test_fusion_aus_keine_lage(self):
        leser = self.baue(uid="SimIMU", fusion="aus")
        leser.takt(jetzt=0.0)
        self.assertTrue(warte(lambda: len(self.daten) >= 3))
        self.assertFalse(self.daten[-1]["hat_q"])
        # Ohne Fusion kommen die Rohwerte des Magnetometers weiter.
        self.assertTrue(self.daten[-1]["hat_mag"])

    def test_fehler_im_rueckruf_haelt_die_daten_nicht_an(self):
        """Tinkerforge faengt keine Ausnahmen im Rueckruf-Thread: eine
        einzige beendete ihn. BrickLeser faengt sie und meldet einmal."""
        def kaputt(_werte):
            raise RuntimeError("Failed to publish: publisher's context is "
                               "invalid")
        leser = self.baue(uid="SimIMU")
        leser.bei_daten = kaputt
        leser.takt(jetzt=0.0)
        self.assertTrue(warte(lambda: leser.anzahl >= 20),
                        "Rueckruf-Thread nach der ersten Ausnahme beendet")
        fehler = [text for stufe, text in self.meldungen if stufe == "error"]
        self.assertEqual(len(fehler), 1)
        self.assertIn("context is invalid", fehler[0])

    def test_brickd_fehlt(self):
        leser = self.baue(tf=ib.simulation(erreichbar=False))
        leser.takt(jetzt=0.0)
        self.assertEqual(leser.zustand, "getrennt")
        self.assertIn("brickd nicht erreichbar", leser.meldung)
        self.assertEqual(leser.status()[0], 2)
        leser.takt(jetzt=1.0)                    # weiter versuchen, nicht abbrechen
        self.assertEqual(len([m for m in self.meldungen
                              if "brickd" in m[1]]), 1)   # einmal gemeldet

    def test_kein_imu_brick(self):
        leser = self.baue(tf=ib.simulation(mit_imu=False))
        for jetzt in (0.0, 1.0, 2.0, 3.0):
            leser.takt(jetzt=jetzt)
        self.assertEqual(leser.zustand, "suche")
        self.assertIn("kein IMU Brick 2.0", leser.meldung)
        self.assertIn("SimMst", leser.meldung)   # was stattdessen da ist

    def test_falsche_uid(self):
        leser = self.baue(uid="XyZ123")
        leser.takt(jetzt=0.0)
        self.assertNotEqual(leser.zustand, "liest")
        self.assertIn("XyZ123 antwortet nicht", leser.meldung)

    def test_abziehen_und_einstecken(self):
        leser = self.baue(uid="SimIMU")
        leser.takt(jetzt=0.0)
        ip = ib.simulation().IPConnection
        leser._bei_aufzaehlung("SimIMU", "0", "0", (2, 1, 0), (2, 0, 15),
                               ib.IMU_V2, ip.ENUMERATION_TYPE_DISCONNECTED)
        self.assertIn("abgezogen", leser.meldung)
        self.assertEqual(leser.status()[0], 2)
        leser._bei_aufzaehlung("SimIMU", "0", "0", (2, 1, 0), (2, 0, 15),
                               ib.IMU_V2, ip.ENUMERATION_TYPE_CONNECTED)
        leser.takt(jetzt=5.0)                    # stellt neu ein
        self.assertEqual(leser.zustand, "liest")

    def test_datenausfall(self):
        leser = self.baue(uid="SimIMU")
        leser.takt(jetzt=0.0)
        self.assertTrue(warte(lambda: len(self.daten) >= 2))
        leser._brick.set_all_data_period(0)      # Brick schweigt
        anzahl = leser.anzahl
        basis = time.monotonic()
        leser.takt(jetzt=basis + 2.0)
        self.assertIn("keine Daten", leser.meldung)
        leser.takt(jetzt=basis + 4.0)            # nach 3 s: neu einstellen
        self.assertTrue(warte(lambda: leser.anzahl > anzahl))
        self.assertIn("liest", leser.meldung)

    def test_beenden_stoppt_daten(self):
        leser = self.baue(uid="SimIMU")
        leser.takt(jetzt=0.0)
        self.assertTrue(warte(lambda: len(self.daten) >= 2))
        leser.beenden()
        time.sleep(0.05)
        anzahl = len(self.daten)
        time.sleep(0.1)
        self.assertEqual(len(self.daten), anzahl)
        self.leser = None


@unittest.skipUnless(MIT_ROS, "rclpy fehlt (setup.bash sourcen)")
class MitRos(unittest.TestCase):
    """Knoten (simuliertes Brick) -> SensorLeser -> Aufzeichnung."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_ganzer_weg(self):
        knoten = ib.baue_knoten(ib.simulation(zufall=random.Random(3)),
                                {"rate_hz": 100.0, "frame_id": "imu_test"})
        executor = SingleThreadedExecutor()
        executor.add_node(knoten)
        halt = threading.Event()

        def drehen():
            while not halt.is_set():
                executor.spin_once(timeout_sec=0.05)

        faden = threading.Thread(target=drehen, daemon=True)
        faden.start()
        leser = sensoren.SensorLeser()
        ordner = tempfile.mkdtemp(prefix="imu_brick_test_")
        try:
            self.assertIsNone(leser.start("/imu/data", "/keine_gelenke"))
            self.assertTrue(warte(
                lambda: (leser.zusatz["status"].lesen() is not None
                         and leser.zusatz["status"].lesen()["werte"]["stufe"]
                         == 0), 8.0), "kein Status OK vom Knoten")
            aufzeichnung = sensoren.Aufzeichnung(
                ordner, {"imu": {"thema": "/imu/data"}})
            leser.aufzeichnung_starten(aufzeichnung)
            time.sleep(1.5)
            leser.aufzeichnung_loesen()
            ergebnis = aufzeichnung.beenden()

            imu = leser.imu.lesen()
            self.assertEqual(imu["werte"]["frame"], "imu_test")
            self.assertGreater(imu["rate_hz"], 80.0)
            self.assertAlmostEqual(sensoren.betrag(imu["werte"]["a"]), 9.81,
                                   delta=0.15)
            mag = leser.zusatz["mag"].lesen()["werte"]["v"]
            self.assertAlmostEqual(sensoren.betrag(mag) * 1e6, 48.3,
                                   delta=0.3)                   # Tesla
            status = leser.zusatz["status"].lesen()["werte"]
            self.assertEqual(status["werte"]["uid"], "SimIMU")
            self.assertIn(("imu_brick"), leser.quellen()["imu"]["sender"])

            self.assertIsNone(ergebnis["fehler"])
            pfad, zeilen = ergebnis["imu"]
            self.assertGreater(zeilen, 100)
            with open(pfad, encoding="utf-8") as datei:
                kopf = [z for z in datei if z.startswith("#")]
            self.assertIn("#frame;imu_test\n", kopf)
            with open(pfad, encoding="utf-8") as datei:
                zeilen_csv = list(csv.DictReader(
                    (z for z in datei if not z.startswith("#")),
                    delimiter=";"))
            self.assertEqual(len(zeilen_csv), zeilen)
            # Zusatzwerte ueber den Zeitstempel in dieselbe Zeile gefuehrt.
            voll = [z for z in zeilen_csv if z["mag_x_uT"] and z["g_z_m_s2"]
                    and z["temp_degC"]]
            self.assertGreater(len(voll), 0.95 * len(zeilen_csv))
            for zeile in voll[:20]:
                b = math.sqrt(sum(float(zeile[f"mag_{a}_uT"]) ** 2
                                  for a in "xyz"))
                self.assertAlmostEqual(b, 48.3, delta=0.3)
                self.assertEqual(zeile["temp_degC"], "31.00")
            zeiten = [float(z["t_s"]) for z in zeilen_csv]
            self.assertEqual(zeiten, sorted(zeiten))
            self.assertEqual(zeiten[0], 0.0)
            self.assertTrue(any(z["kalib_sys"] == "3" for z in zeilen_csv))
            # Keine Achsen gesendet: keine Achsendatei.
            self.assertFalse(os.path.exists(ergebnis["achsen"][0]))
        finally:
            leser.stop()
            halt.set()
            faden.join(timeout=2.0)
            knoten.beenden()
            executor.remove_node(knoten)
            knoten.destroy_node()

    def test_ohne_magnetometer_kein_magnetfeld(self):
        """Fusion ohne Magnetometer: imu/mag bleibt still, statt ein Feld von
        null zu melden. Lage und Schwere kommen weiter."""
        from geometry_msgs.msg import Vector3Stamped
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu, MagneticField
        knoten = ib.baue_knoten(ib.simulation(zufall=random.Random(4)),
                                {"rate_hz": 100.0,
                                 "fusion": "ohne_magnetometer"})
        zaehler = rclpy.create_node("imu_test_zaehler")
        anzahl = {"data": 0, "mag": 0, "gravity": 0}
        for typ, endung in ((Imu, "data"), (MagneticField, "mag"),
                            (Vector3Stamped, "gravity")):
            zaehler.create_subscription(
                typ, f"/imu/{endung}",
                lambda _msg, e=endung: anzahl.__setitem__(e, anzahl[e] + 1),
                qos_profile_sensor_data)
        executor = SingleThreadedExecutor()
        executor.add_node(knoten)
        executor.add_node(zaehler)
        try:
            ende = time.monotonic() + 6.0
            while time.monotonic() < ende and anzahl["data"] < 60:
                executor.spin_once(timeout_sec=0.05)
            self.assertEqual(knoten.leser.fusion_ist, 2)
            self.assertGreaterEqual(anzahl["data"], 60)
            self.assertGreater(anzahl["gravity"], 30)
            self.assertEqual(anzahl["mag"], 0)
        finally:
            knoten.beenden()
            for n in (knoten, zaehler):
                executor.remove_node(n)
                n.destroy_node()


@unittest.skipUnless(MIT_ROS, "rclpy fehlt (setup.bash sourcen)")
class Beenden(unittest.TestCase):
    """Der Knoten als Prozess: SIGINT und SIGTERM beenden ihn sauber, auch
    waehrend Daten kommen. 1000 Hz, damit der Wettlauf zwischen Senden und
    Herunterfahren des Kontexts oft genug eintritt (unter Humble wirft dann
    publish oder spin RCLError)."""

    def test_signal_beendet_sauber(self):
        skript = os.path.join(os.path.dirname(os.path.abspath(ib.__file__)),
                              "imu_brick_knoten.py")
        signale = (signal.SIGTERM, signal.SIGTERM, signal.SIGTERM,
                   signal.SIGINT)
        knoten = [subprocess.Popen(
            [sys.executable, skript, "--simulieren", "--hz", "1000"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            for _s in signale]
        try:
            time.sleep(2.5)                      # gefunden, Daten laufen
            for k, s in zip(knoten, signale):
                k.send_signal(s)
            for k, s in zip(knoten, signale):
                ausgabe, _ = k.communicate(timeout=10)
                with self.subTest(signal=s.name):
                    self.assertIn("liest IMU Brick 2.0 SimIMU", ausgabe)
                    self.assertNotIn("Traceback", ausgabe)
                    self.assertEqual(k.returncode, 0, ausgabe[-800:])
        finally:
            for k in knoten:
                if k.poll() is None:
                    k.kill()
                    k.wait()


if __name__ == "__main__":
    unittest.main()
