#!/usr/bin/env python3
"""sensoren.py und imu_testsender.py (seit 2.6).

    python3 test_sensoren.py

Umrechnung, Messung und Quellenzeile ohne ROS. Mit gesourctem ROS 2 dazu
der ganze Weg: Sender -> SensorLeser, in einer eigenen ROS_DOMAIN_ID und
nur auf localhost, damit kein laufendes System mithoert oder mitsendet.
"""

import math
import os
import tempfile
import time
import unittest
from types import SimpleNamespace as NS

DOMAIN = str(50 + (os.getpid() + 7) % 50)
os.environ["ROS_DOMAIN_ID"] = DOMAIN
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import imu_testsender
import matrix
import sensoren

try:
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, JointState
    MIT_ROS = True
except ImportError:
    MIT_ROS = False


def kopf(sec=12, nanosec=500_000_000, frame="imu_link"):
    return NS(stamp=NS(sec=sec, nanosec=nanosec), frame_id=frame)


def imu_nachricht(q=(0.0, 0.0, 0.0, 1.0), cov_q=0.0):
    return NS(header=kopf(), orientation=NS(x=q[0], y=q[1], z=q[2], w=q[3]),
              orientation_covariance=[cov_q] + [0.0] * 8,
              angular_velocity=NS(x=0.1, y=0.0, z=-0.2),
              angular_velocity_covariance=[0.0] * 9,
              linear_acceleration=NS(x=0.0, y=0.0, z=9.81),
              linear_acceleration_covariance=[-1.0] + [0.0] * 8)


class Umrechnung(unittest.TestCase):

    def test_imu(self):
        w = sensoren.imu_werte(imu_nachricht())
        self.assertEqual(w["frame"], "imu_link")
        self.assertAlmostEqual(w["stempel"], 12.5)
        self.assertEqual(w["q"], (0.0, 0.0, 0.0, 1.0))
        self.assertTrue(w["hat_q"] and w["hat_w"])
        self.assertFalse(w["hat_a"])                  # covariance[0] == -1
        self.assertEqual(w["w"], (0.1, 0.0, -0.2))

    def test_imu_ohne_lage(self):
        self.assertFalse(sensoren.imu_werte(
            imu_nachricht(cov_q=-1.0))["hat_q"])

    def test_gelenke_mit_leeren_feldern(self):
        msg = NS(header=kopf(), name=["a", "b"], position=[0.5, -1.0],
                 velocity=[], effort=[2.0])
        w = sensoren.gelenk_werte(msg)
        self.assertEqual(w["gelenke"]["a"], (0.5, None, 2.0))
        self.assertEqual(w["gelenke"]["b"], (-1.0, None, None))

    def test_quaternion_matrix_hin_und_zurueck(self):
        for q in ((0.0, 0.0, math.sin(0.4), math.cos(0.4)),
                  (0.2, -0.4, 0.1, 0.88),
                  (1.0, 0.0, 0.0, 0.0)):
            n = math.sqrt(sum(c * c for c in q))
            soll = [c / n for c in q]
            ist = matrix.to_quaternion(sensoren.quaternion_matrix(q))
            if ist[3] * soll[3] < 0 or (soll[3] == 0 and ist[0] * soll[0] < 0):
                ist = [-c for c in ist]
            for a, b in zip(ist, soll):
                self.assertAlmostEqual(a, b, places=9)

    def test_null_quaternion(self):
        self.assertEqual(sensoren.quaternion_matrix((0, 0, 0, 0)),
                         matrix.identity())

    def test_betrag(self):
        self.assertAlmostEqual(sensoren.betrag((3.0, 4.0, 12.0)), 13.0)


class Messen(unittest.TestCase):

    def test_leer(self):
        self.assertIsNone(sensoren.Messung().lesen())

    def test_rate_und_alter(self):
        m = sensoren.Messung(fenster_s=2.0)
        for i in range(101):                           # 100 Hz ueber 1 s
            m.eintragen({"i": i}, jetzt=10.0 + i * 0.01)
        r = m.lesen(jetzt=11.05)
        self.assertEqual(r["werte"], {"i": 100})
        self.assertEqual(r["anzahl"], 101)
        self.assertAlmostEqual(r["rate_hz"], 100.0, places=6)
        self.assertAlmostEqual(r["alter_s"], 0.05, places=9)

    def test_einzelne_nachricht_keine_rate(self):
        m = sensoren.Messung()
        m.eintragen({}, jetzt=1.0)
        self.assertIsNone(m.lesen(jetzt=1.1)["rate_hz"])

    def test_alte_zeiten_fallen_heraus(self):
        m = sensoren.Messung(fenster_s=1.0)
        m.eintragen({}, jetzt=0.0)
        m.eintragen({}, jetzt=0.5)
        r = m.lesen(jetzt=5.0)
        self.assertIsNone(r["rate_hz"])                # Sender steht
        self.assertAlmostEqual(r["alter_s"], 4.5)

    def test_leeren(self):
        m = sensoren.Messung()
        m.eintragen({}, jetzt=0.0)
        m.leeren()
        self.assertIsNone(m.lesen())


class Quellen(unittest.TestCase):

    def test_texte(self):
        typ = sensoren.IMU_TYP
        self.assertEqual(sensoren.quellen_text(None, typ)[1], "warn")
        self.assertEqual(sensoren.quellen_text(
            {"sender": [], "typen": []}, typ)[1], "warn")
        text, stufe = sensoren.quellen_text(
            {"sender": ["x"], "typen": ["std_msgs/msg/String"]}, typ)
        self.assertEqual(stufe, "error")
        self.assertIn("std_msgs/msg/String", text)
        text, stufe = sensoren.quellen_text(
            {"sender": [sensoren.EIGENER_KNOTEN, "imu_treiber"],
             "typen": [typ]}, typ)
        self.assertEqual(stufe, "ok")
        self.assertIn("(diese GUI)", text)
        self.assertIn("imu_treiber", text)


class Zusatz(unittest.TestCase):

    def test_namensraum(self):
        self.assertEqual(sensoren.namensraum("/imu/data"), "/imu")
        self.assertEqual(sensoren.namensraum("/flansch/imu/data/"),
                         "/flansch/imu")
        self.assertEqual(sensoren.namensraum("/imu"), "/imu")
        self.assertEqual(sensoren.zusatz_thema("/a/imu/data", "gravity"),
                         "/a/imu/gravity")

    def test_status_mit_byte(self):
        msg = NS(level=b"\x01", name="imu_brick: IMU Brick 2.0",
                 message="liest", hardware_id="6wVE2A",
                 values=[NS(key="kalibrierung_system", value="3"),
                         NS(key="kalibrierung_gyroskop", value="x")])
        w = sensoren.status_werte(msg)
        self.assertEqual(w["stufe"], 1)
        kalib = sensoren.kalibrierung_aus(w)
        self.assertEqual(kalib["system"], 3)
        self.assertIsNone(kalib["gyroskop"])        # kein Zahlwert
        self.assertIsNone(kalib["magnetometer"])    # fehlt
        self.assertEqual(sensoren.stufe_lesen(2), 2)

    def test_vektor_und_temperatur(self):
        v = sensoren.vektor_werte(NS(header=kopf(), vector=NS(x=1, y=2, z=3)))
        self.assertEqual(v["v"], (1.0, 2.0, 3.0))
        self.assertEqual(v["stempel_ns"], 12_500_000_000)
        t = sensoren.temperatur_werte(NS(header=kopf(), temperature=31.0))
        self.assertEqual(t["c"], 31.0)


def lies_csv(pfad):
    with open(pfad, encoding="utf-8") as datei:
        zeilen = datei.read().splitlines()
    kopf_ = [z for z in zeilen if z.startswith("#")]
    daten = [z.split(";") for z in zeilen if not z.startswith("#")]
    return kopf_, daten[0], [dict(zip(daten[0], z)) for z in daten[1:]]


def imu_w(sec, nanosec=0, hat_q=True):
    return {"frame": "imu_link", "stempel": sec + nanosec * 1e-9,
            "stempel_ns": sec * 1_000_000_000 + nanosec,
            "q": (0.0, 0.0, 0.0, 1.0), "hat_q": hat_q,
            "w": (0.0, 0.0, math.radians(10.0)), "hat_w": True,
            "a": (0.0, 0.0, 9.81), "hat_a": True}


def zusatz_w(sec, nanosec=0, v=(1e-6, 2e-6, -3e-6)):
    return {"stempel": sec + nanosec * 1e-9,
            "stempel_ns": sec * 1_000_000_000 + nanosec, "frame": "imu_link",
            "v": v}


class Aufzeichnen(unittest.TestCase):

    def setUp(self):
        self.ordner = tempfile.mkdtemp(prefix="sensoren_test_")

    def test_zusatz_kommt_nach_der_imu(self):
        """Die Zeile wartet auf die naechste IMU-Nachricht; was bis dahin
        mit demselben Stempel kam, steht darin, auch wenn es spaeter kam."""
        a = sensoren.Aufzeichnung(self.ordner, kennung="t1")
        a.imu(imu_w(100), empfang=1000.0)
        a.zusatz("mag", zusatz_w(100))          # nach der IMU-Nachricht
        a.zusatz("schwere", zusatz_w(100, v=(0.0, 0.0, 9.81)))
        a.zusatz("temperatur", {"stempel": 100.0,
                                "stempel_ns": 100_000_000_000, "c": 30.5})
        a.zusatz("status", {"werte": {"kalibrierung_system": "3",
                                      "kalibrierung_gyroskop": "2"}})
        a.imu(imu_w(100, 10_000_000), empfang=1000.01)
        a.zusatz("mag", zusatz_w(999))          # passt zu keiner Zeile
        ergebnis = a.beenden()
        self.assertEqual(ergebnis["imu"][1], 2)
        kopf_, spalten, zeilen = lies_csv(ergebnis["imu"][0])
        self.assertEqual(tuple(spalten), sensoren.IMU_SPALTEN)
        self.assertIn("#frame;imu_link", kopf_)
        erste, zweite = zeilen
        self.assertEqual(erste["t_s"], "0.000000")
        self.assertEqual(zweite["t_s"], "0.010000")
        self.assertEqual(erste["mag_x_uT"], "1.000")    # Tesla -> uT
        self.assertEqual(erste["mag_z_uT"], "-3.000")
        self.assertEqual(erste["g_z_m_s2"], "9.8100")
        self.assertEqual(erste["temp_degC"], "30.50")
        self.assertEqual(erste["wz_deg_s"], "10.0000")  # rad/s -> deg/s
        self.assertEqual(erste["lin_x_m_s2"], "")       # kam nicht
        self.assertEqual(zweite["mag_x_uT"], "")        # anderer Stempel
        self.assertEqual(erste["kalib_sys"], "3")
        self.assertEqual(erste["kalib_gyr"], "2")
        self.assertEqual(erste["kalib_mag"], "")
        self.assertFalse(os.path.exists(ergebnis["achsen"][0]))

    def test_ohne_lage_leere_zellen(self):
        a = sensoren.Aufzeichnung(self.ordner, kennung="t2")
        a.imu(imu_w(5, hat_q=False), empfang=1.0)
        _k, _s, zeilen = lies_csv(a.beenden()["imu"][0])
        self.assertEqual([zeilen[0][s] for s in ("qx", "qw")], ["", ""])
        self.assertEqual(zeilen[0]["az_m_s2"], "9.8100")

    def test_achsen(self):
        einheiten = {"j1": ("deg", math.degrees(1.0)), "s1": ("mm", 1000.0)}
        a = sensoren.Aufzeichnung(self.ordner, kennung="t3",
                                  einheiten=einheiten,
                                  kopf={"achsen": {"thema": "/js"}})
        a.gelenke({"stempel": 7.0, "gelenke": {
            "fremd": (0.5, None, None), "s1": (0.25, 0.1, 3.0),
            "j1": (math.pi / 2, None, 1.5)}}, empfang=2.0)
        a.gelenke({"stempel": 7.5, "gelenke": {"j1": (0.0, 0.0, 0.0)}},
                  empfang=2.5)
        ergebnis = a.beenden()
        self.assertEqual(ergebnis["achsen"][1], 2)
        kopf_, spalten, zeilen = lies_csv(ergebnis["achsen"][0])
        self.assertIn("#thema;/js", kopf_)
        self.assertEqual(spalten, ["t_s", "stempel_s", "empfang_s",
                                   "j1_deg", "s1_mm", "fremd_si",
                                   "j1_deg_s", "s1_mm_s", "fremd_si_s",
                                   "j1_effort", "s1_effort", "fremd_effort"])
        self.assertEqual(zeilen[0]["j1_deg"], "90.000000")
        self.assertEqual(zeilen[0]["s1_mm"], "250.000000")
        self.assertEqual(zeilen[0]["s1_mm_s"], "100.000000")
        self.assertEqual(zeilen[0]["j1_deg_s"], "")
        self.assertEqual(zeilen[0]["s1_effort"], "3.0000")   # unveraendert
        self.assertEqual(zeilen[1]["t_s"], "0.500000")
        self.assertEqual(zeilen[1]["s1_mm"], "")             # fehlt in Nachricht

    def test_nichts_gekommen_keine_dateien(self):
        a = sensoren.Aufzeichnung(self.ordner, kennung="t4")
        ergebnis = a.beenden()
        self.assertEqual(ergebnis["imu"][1], 0)
        self.assertEqual(os.listdir(self.ordner), [])
        self.assertEqual(a.beenden(), ergebnis)               # mehrfach

    def test_nach_beenden_nichts_mehr(self):
        a = sensoren.Aufzeichnung(self.ordner, kennung="t5")
        a.imu(imu_w(1), empfang=1.0)
        a.beenden()
        a.imu(imu_w(2), empfang=2.0)
        a.gelenke({"stempel": 1.0, "gelenke": {"j": (0, 0, 0)}}, 1.0)
        self.assertEqual((a.zeilen_imu, a.zeilen_achsen), (1, 0))

    def test_kein_ueberschreiben(self):
        a = sensoren.Aufzeichnung(self.ordner, kennung="gleich")
        a.imu(imu_w(1), empfang=1.0)
        a.beenden()
        b = sensoren.Aufzeichnung(self.ordner, kennung="gleich")
        self.assertNotEqual(a.pfad_imu, b.pfad_imu)
        self.assertTrue(b.pfad_imu.endswith("sensoren_gleich_2_imu.csv"))

    def test_schreibfehler(self):
        datei = os.path.join(self.ordner, "keinordner")
        with open(datei, "w") as f:
            f.write("x")
        a = sensoren.Aufzeichnung(datei, kennung="t6")   # Ordner ist Datei
        a.imu(imu_w(1), empfang=1.0)
        a.imu(imu_w(2), empfang=2.0)
        ergebnis = a.beenden()
        self.assertIsNotNone(ergebnis["fehler"])
        self.assertFalse(a.laeuft)


class Testsender(unittest.TestCase):
    """Die erfundenen Werte sind in sich stimmig."""

    def test_schwere_im_sensorsystem(self):
        for t in (0.0, 0.7, 3.3):
            q, _w, a = imu_testsender.zustand(t)
            self.assertAlmostEqual(sensoren.betrag(a), imu_testsender.G)
            # a = R^T * (0, 0, g): die dritte Zeile von R mal g.
            r = sensoren.quaternion_matrix(q)
            for i in range(3):
                self.assertAlmostEqual(a[i], r[2][i] * imu_testsender.G)

    def test_drehrate_passt_zur_lage(self):
        """Numerisch: R(t)^T * dR/dt ist die schiefe Matrix von w."""
        t, dt = 1.3, 1e-6
        q0, w, _a = imu_testsender.zustand(t)
        q1, _w, _a = imu_testsender.zustand(t + dt)
        r0 = sensoren.quaternion_matrix(q0)
        r1 = sensoren.quaternion_matrix(q1)
        dr = [[(r1[i][j] - r0[i][j]) / dt for j in range(3)] for i in range(3)]
        omega = [[sum(r0[k][i] * dr[k][j] for k in range(3))
                  for j in range(3)] for i in range(3)]
        self.assertAlmostEqual(omega[2][1], w[0], places=4)
        self.assertAlmostEqual(omega[0][2], w[1], places=4)
        self.assertAlmostEqual(omega[1][0], w[2], places=4)


@unittest.skipUnless(MIT_ROS, "rclpy fehlt (setup.bash sourcen)")
class MitRos(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_ohne_kontext(self):
        rclpy.shutdown()
        try:
            self.assertIn("Kontext", sensoren.SensorLeser().start())
        finally:
            rclpy.init()

    def test_ganzer_weg(self):
        sender = rclpy.create_node("test_sender")
        imu_pub = sender.create_publisher(Imu, "/test/imu",
                                          qos_profile_sensor_data)
        # RELIABLE wie die RosBridge: der Leser hoert auch das.
        gelenk_pub = sender.create_publisher(JointState, "/test/gelenke", 10)
        leser = sensoren.SensorLeser()
        self.assertIsNone(leser.start("/test/imu", "/test/gelenke"))
        try:
            ende = time.monotonic() + 8.0
            while time.monotonic() < ende:
                msg = Imu()
                msg.header.frame_id = "imu_link"
                msg.orientation.w = 1.0
                msg.linear_acceleration.z = 9.81
                imu_pub.publish(msg)
                js = JointState()
                js.name = ["j1", "j2"]
                js.position = [0.25, -0.5]
                gelenk_pub.publish(js)
                time.sleep(0.02)
                imu, gel = leser.imu.lesen(), leser.gelenke.lesen()
                quellen = leser.quellen()
                if (imu and gel and imu["anzahl"] > 5
                        and quellen.get("imu", {}).get("sender")):
                    break
            self.assertIsNotNone(imu, "keine IMU-Nachricht angekommen")
            self.assertIsNotNone(gel, "kein Gelenkzustand angekommen")
            self.assertEqual(imu["werte"]["frame"], "imu_link")
            self.assertAlmostEqual(imu["werte"]["a"][2], 9.81)
            self.assertEqual(gel["werte"]["gelenke"]["j2"][0], -0.5)
            self.assertIn("test_sender", quellen["imu"]["sender"])
            self.assertIn(sensoren.IMU_TYP, quellen["imu"]["typen"])
            self.assertEqual(list(leser.fehler), [])
        finally:
            leser.stop()
            sender.destroy_node()
        self.assertFalse(leser.running)


if __name__ == "__main__":
    unittest.main()
