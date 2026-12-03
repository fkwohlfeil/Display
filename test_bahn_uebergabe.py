#!/usr/bin/env python3
"""bahn_uebergabe.py: Punkte lesen, umrechnen, Nachrichten bauen.

    python3 test_bahn_uebergabe.py                 # ohne ROS: reine Teile
    source /opt/ros/humble/setup.bash && python3 test_bahn_uebergabe.py

Die reinen Teile laufen ohne ROS. Die Klasse Nachrichten braucht die
Nachrichtentypen (trajectory_msgs, moveit_msgs, control_msgs) und wird
sonst uebersprungen. Den Weg ueber echte Knoten prueft
test_ros_uebergabe.py.
"""

import math
import os
import tempfile
import unittest

import bahn_uebergabe as U

HIER = os.path.dirname(os.path.abspath(__file__))

try:
    import trajectory_msgs.msg  # noqa: F401
    import moveit_msgs.msg  # noqa: F401
    import control_msgs.action  # noqa: F401
    MIT_ROS = True
except ImportError:
    MIT_ROS = False


def punkte3():
    return [(0.0, [0.0, 1.0], [0.0, 0.0], None),
            (0.5, [0.5, 1.5], [1.0, 1.0], None),
            (1.0, [1.0, 2.0], [0.0, 0.0], None)]


class Punkte(unittest.TestCase):

    def test_pruefe(self):
        U.pruefe_punkte(["a", "b"], punkte3())
        for kaputt, wort in (
                ([], "Gelenke"),
                ([(0.0, [0.0], None, None)], "zwei"),
                ([(0.0, [0.0], None, None), (0.0, [1.0], None, None)],
                 "steigt nicht"),
                ([(0.1, [0.0], None, None), (0.2, [1.0], None, None)],
                 "nicht bei 0"),
                ([(0.0, [0.0], None, None), (0.2, [float("nan")], None, None)],
                 "nicht endlich"),
                ([(0.0, [0.0], [0.0, 1.0], None), (0.2, [1.0], None, None)],
                 "Tempi")):
            with self.assertRaises(U.UebergabeFehler) as fall:
                U.pruefe_punkte(["a"] if kaputt else [], kaputt) \
                    if wort != "Gelenke" else U.pruefe_punkte([], punkte3())
            self.assertIn(wort, str(fall.exception))

    def test_aus_folge(self):
        folge = [(2.0, {"a": 0.0, "b": 1.0, "m": 9.0}, {"a": 0.0, "b": 0.0}),
                 (2.5, {"a": 0.5, "b": 1.5}, {"a": 1.0, "b": 1.0})]
        punkte = U.aus_folge(["a", "b"], folge)
        self.assertEqual(punkte[0], (0.0, [0.0, 1.0], [0.0, 0.0], None))
        self.assertEqual(punkte[1][0], 0.5)
        with self.assertRaises(U.UebergabeFehler):
            U.aus_folge(["a", "c"], folge)
        with self.assertRaises(U.UebergabeFehler):
            U.aus_folge(["a"], [])

    def test_aus_antwort(self):
        antwort = {"ok": True, "gelenke": ["a", "b"],
                   "punkte": [[1.0, [0, 1], [0, 0]], [1.5, [1, 2], [0, 0]]],
                   "beschleunigungen": [[0, 0], [1, 1]]}
        gelenke, punkte = U.aus_antwort(antwort)
        self.assertEqual(gelenke, ["a", "b"])
        self.assertEqual(punkte[1], (0.5, [1.0, 2.0], [0.0, 0.0], [1.0, 1.0]))
        antwort["beschleunigungen"] = [[0, 0]]          # passt nicht: weg
        self.assertIsNone(U.aus_antwort(antwort)[1][0][3])
        with self.assertRaises(U.UebergabeFehler):
            U.aus_antwort({"ok": False, "fehler": "kaputt"})

    def test_zwischenwert(self):
        p = punkte3()
        self.assertEqual(U.zwischenwert(p, -1.0), [0.0, 1.0])
        self.assertEqual(U.zwischenwert(p, 2.0), [1.0, 2.0])
        self.assertEqual(U.zwischenwert(p, 0.5), [0.5, 1.5])
        # Hermite mit den Tempi: q(t) = t ist exakt darstellbar? Nein, die
        # Tempi an den Enden sind 0. Mitte des ersten Intervalls:
        # 0.5*0 + h10*0.5*0 + 0.5*0.5 + h11*0.5*1 = 0.25 - 0.0625
        self.assertAlmostEqual(U.zwischenwert(p, 0.25)[0], 0.25 - 0.0625)
        linear = [(0.0, [0.0], None, None), (1.0, [2.0], None, None)]
        self.assertEqual(U.zwischenwert(linear, 0.25), [0.5])

    def test_kopplungen_und_zeit(self):
        alle = U.mit_kopplungen(["a", "b"], [0.3, 0.4],
                                {"m": ("a", -1.0, 0.1)})
        self.assertEqual(alle, {"a": 0.3, "b": 0.4, "m": -0.3 + 0.1})
        self.assertEqual(U.zeit_teile(1.9999999999), (2, 0))
        self.assertEqual(U.zeit_teile(0.004), (0, 4_000_000))
        self.assertEqual(U.zeit_teile(3.5), (3, 500_000_000))


class Csv(unittest.TestCase):
    """aus_csv an einer Bahn, die copp_bahn.csv_schreiben schreibt -- also
    im Format des GUI-Exports, mit Mimic-Gelenk joint6 = -joint5."""

    def test_lesen(self):
        import copp_bahn
        with open(os.path.join(HIER, "bmKinematic.urdf")) as datei:
            urdf = datei.read()
        gelenke = ["Q1", "joint2", "joint3", "joint4", "joint5", "joint7"]
        punkte = []
        for k in range(21):
            t = 0.05 * k
            punkte.append((t, [0.1 * t, -0.2 * t, 0.3 * t, 0.0, 0.5 * t,
                               0.05]))
        pfad = os.path.join(tempfile.mkdtemp(), "plan.csv")
        zahl = copp_bahn.csv_schreiben(pfad, urdf, "link12", gelenke, {},
                                       punkte, [["#verfahren", "COPP"]])
        self.assertEqual(zahl, 21)
        namen, gelesen, kopplungen = U.aus_csv(pfad)
        self.assertEqual(namen, gelenke)
        self.assertEqual(kopplungen, {"joint6": ("joint5", -1.0, 0.0)})
        self.assertEqual(len(gelesen), 21)
        self.assertAlmostEqual(gelesen[-1][0], 1.0, places=4)
        # Grad -> rad, 6 Stellen in der CSV
        self.assertAlmostEqual(gelesen[10][1][4], 0.25, places=6)
        # zentrale Differenzen: konstante Geschwindigkeit 0.5 rad/s
        self.assertAlmostEqual(gelesen[10][2][4], 0.5, places=4)
        self.assertEqual(gelesen[0][2], [0.0] * 6)


@unittest.skipUnless(MIT_ROS, "ROS-Nachrichten fehlen (setup.bash sourcen)")
class Nachrichten(unittest.TestCase):

    def test_joint_trajectory(self):
        p = [(0.0, [0.0], [0.0], [0.0]), (1.25, [1.0], [0.5], [0.1])]
        msg = U.joint_trajectory(["a"], p)
        self.assertEqual(list(msg.joint_names), ["a"])
        self.assertEqual(msg.points[1].time_from_start.sec, 1)
        self.assertEqual(msg.points[1].time_from_start.nanosec, 250_000_000)
        self.assertEqual(list(msg.points[1].accelerations), [0.1])
        ohne = U.joint_trajectory(["a"], [(0.0, [0.0], None, None),
                                          (1.0, [1.0], None, None)])
        self.assertEqual(list(ohne.points[0].velocities), [])

    def test_anzeige_und_ziel(self):
        p = punkte3()
        msg = U.display_trajectory(["a", "b"], p, "robo",
                                   {"a": 0.0, "b": 1.0, "m": -0.0})
        self.assertEqual(msg.model_id, "robo")
        self.assertEqual(list(msg.trajectory_start.joint_state.name),
                         ["a", "b", "m"])
        self.assertEqual(len(msg.trajectory[0].joint_trajectory.points), 3)
        ziel = U.follow_goal(["a", "b"], p)
        self.assertEqual(len(ziel.trajectory.points), 3)
        self.assertEqual(ziel.goal_time_tolerance.nanosec, 500_000_000)

    def test_ergebnis_text(self):
        from control_msgs.action import FollowJointTrajectory
        r = FollowJointTrajectory.Result()
        r.error_code = 0
        self.assertEqual(U.aktion_ergebnis_text(r), (True, "SUCCESSFUL"))
        r.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
        r.error_string = "Achse 2"
        ok, text = U.aktion_ergebnis_text(r)
        self.assertFalse(ok)
        self.assertEqual(text, "PATH_TOLERANCE_VIOLATED (Achse 2)")


class Konstanten(unittest.TestCase):

    def test(self):
        self.assertEqual(U.STAND, 1)
        self.assertEqual(U.WEGE, ("thema", "aktion", "anzeige", "gelenke"))
        self.assertTrue(U.THEMA_STANDARD.startswith("/"))
        self.assertEqual(U.ANZEIGE_THEMA, "/display_planned_path")
        self.assertTrue(math.isfinite(U.ABSPIEL_HZ) and U.ABSPIEL_HZ > 0)


if __name__ == "__main__":
    unittest.main(verbosity=1)
