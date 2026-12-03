#!/usr/bin/env python3
"""Weitergabe an ROS 2 ueber echte Knoten. Braucht ein gesourctes ROS 2.

    source /opt/ros/humble/setup.bash   # bzw. jazzy
    python3 test_ros_uebergabe.py

Eine Gegenstelle im eigenen Prozess spielt Controller und Zuhoerer:
FollowJointTrajectory-Aktionsserver, Abonnenten auf das Thema der
JointTrajectory, /display_planned_path, /robot_description_semantic und
/joint_states. Geprueft werden beide Wege, die es gibt:

    RosBridge.request_uebergabe   -- so sendet die Oberflaeche
    copp_bahn.py senden           -- so sendet die Kommandozeile

Alles laeuft in einer eigenen ROS_DOMAIN_ID und nur auf localhost, damit
ein laufendes System daneben nichts davon sieht. Ohne rclpy wird der Test
uebersprungen.
"""

import json
import os
import subprocess
import sys
import tempfile
import time
import unittest

HIER = os.path.dirname(os.path.abspath(__file__))
DOMAIN = str(50 + os.getpid() % 50)
os.environ["ROS_DOMAIN_ID"] = DOMAIN
os.environ["ROS_LOCALHOST_ONLY"] = "1"

try:
    import rclpy  # noqa: F401
    from control_msgs.action import FollowJointTrajectory  # noqa: F401
    import moveit_msgs.msg  # noqa: F401
    MIT_ROS = True
except ImportError:
    MIT_ROS = False

GEGENSTELLE = r'''
import json, sys, time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory
from moveit_msgs.msg import DisplayTrajectory
from sensor_msgs.msg import JointState
from std_msgs.msg import String

bericht = {"thema": [], "anzeige": [], "srdf": None, "aktion": [],
           "joint_states": 0, "js_namen": None, "js_letzte": None}
rclpy.init()
n = Node("gegenstelle")
dauerhaft = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
def zeit(d):
    return d.sec + d.nanosec * 1e-9
n.create_subscription(JointTrajectory, sys.argv[2], lambda m: bericht["thema"].append(
    {"gelenke": list(m.joint_names), "punkte": len(m.points),
     "ende_s": zeit(m.points[-1].time_from_start)}), dauerhaft)
n.create_subscription(DisplayTrajectory, "/display_planned_path", lambda m: bericht["anzeige"].append(
    {"model_id": m.model_id, "punkte": len(m.trajectory[0].joint_trajectory.points),
     "start": list(m.trajectory_start.joint_state.name)}), 10)
def srdf(m):
    bericht["srdf"] = m.data
n.create_subscription(String, "/robot_description_semantic", srdf, dauerhaft)
def js(m):
    bericht["joint_states"] += 1
    bericht["js_namen"] = list(m.name)
    bericht["js_letzte"] = list(m.position)
n.create_subscription(JointState, "/joint_states", js, 50)
def ausfuehren(griff):
    tr = griff.request.trajectory
    bericht["aktion"].append({"gelenke": list(tr.joint_names), "punkte": len(tr.points)})
    time.sleep(0.2)
    griff.succeed()
    r = FollowJointTrajectory.Result()
    r.error_code = 0
    return r
ActionServer(n, FollowJointTrajectory, "/testcontroller/follow_joint_trajectory", ausfuehren)
ex = MultiThreadedExecutor()
ex.add_node(n)
ende = time.monotonic() + float(sys.argv[3])
while time.monotonic() < ende:
    ex.spin_once(timeout_sec=0.05)
    try:
        if open(sys.argv[1] + ".stop").read():
            break
    except OSError:
        pass
json.dump(bericht, open(sys.argv[1], "w"))
n.destroy_node()
rclpy.shutdown()
'''


def gegenstelle_starten(ordner, thema, dauer=40.0):
    skript = os.path.join(ordner, "gegenstelle.py")
    with open(skript, "w") as datei:
        datei.write(GEGENSTELLE)
    bericht = os.path.join(ordner, "bericht.json")
    prozess = subprocess.Popen([sys.executable, skript, bericht, thema,
                                str(dauer)], env=dict(os.environ))
    return prozess, bericht


def gegenstelle_lesen(prozess, bericht):
    with open(bericht + ".stop", "w") as datei:
        datei.write("1")
    prozess.wait(timeout=30)
    with open(bericht) as datei:
        return json.load(datei)


PUNKTE = [(0.05 * k, [0.1 * k, -0.05 * k], [0.0, 0.0], None)
          for k in range(21)]


@unittest.skipUnless(MIT_ROS, "rclpy fehlt (setup.bash sourcen)")
class Bruecke(unittest.TestCase):
    """Der Weg der Oberflaeche: RosBridge im Executor-Thread."""

    def test_drei_wege(self):
        import ros_bruecke
        ordner = tempfile.mkdtemp()
        prozess, bericht = gegenstelle_starten(ordner, "/test/bahn")
        bruecke = ros_bruecke.RosBridge()
        self.assertIsNone(bruecke.start())
        try:
            time.sleep(2.0)                       # Entdeckung
            bruecke.request_uebergabe({
                "wege": ["thema", "anzeige", "aktion"],
                "gelenke": ["a", "b"], "punkte": PUNKTE,
                "thema": "/test/bahn",
                "aktion": "/testcontroller/follow_joint_trajectory",
                "model_id": "robo", "start": {"a": 0.0, "b": 0.0, "m": 0.0},
                "srdf": "<robot name='robo'/>"})
            antworten = []
            ende = time.monotonic() + 20.0
            while time.monotonic() < ende:
                antworten += [w for k, w in bruecke.take_results()
                              if k == "uebergabe"]
                if any("SUCCESSFUL" in a["text"] for a in antworten):
                    break
                time.sleep(0.05)
            # Ziel fuer einen Server, den es nicht gibt: Fehler nach der
            # Suchfrist, ohne den Takt anzuhalten.
            bruecke.request_uebergabe({
                "wege": ["aktion"], "gelenke": ["a", "b"], "punkte": PUNKTE,
                "aktion": "/gibt_es_nicht/follow_joint_trajectory"})
            ende = time.monotonic() + ros_bruecke.AKTION_SUCHEN_S + 5.0
            fehler = []
            while time.monotonic() < ende and not fehler:
                fehler = [w for k, w in bruecke.take_results()
                          if k == "uebergabe" and not w["ok"]]
                time.sleep(0.05)
        finally:
            bruecke.shutdown()
            daten = gegenstelle_lesen(prozess, bericht)
        texte = [a["text"] for a in antworten]
        self.assertTrue(all(a["ok"] for a in antworten), texte)
        self.assertTrue(any(t.startswith("JointTrajectory auf /test/bahn: "
                                         "21 Punkte") for t in texte), texte)
        self.assertTrue(any("Ziel angenommen" in t for t in texte), texte)
        self.assertTrue(any("SUCCESSFUL" in t for t in texte), texte)
        self.assertEqual(daten["thema"][-1]["gelenke"], ["a", "b"])
        self.assertEqual(daten["thema"][-1]["punkte"], 21)
        self.assertAlmostEqual(daten["thema"][-1]["ende_s"], 1.0)
        self.assertEqual(daten["anzeige"][-1]["model_id"], "robo")
        self.assertEqual(daten["anzeige"][-1]["start"], ["a", "b", "m"])
        self.assertEqual(daten["srdf"], "<robot name='robo'/>")
        self.assertEqual(daten["aktion"][-1]["punkte"], 21)
        self.assertTrue(fehler, "keine Fehlermeldung fuer fehlenden Server")
        self.assertIn("antwortet nicht", fehler[0]["text"])


@unittest.skipUnless(MIT_ROS, "rclpy fehlt (setup.bash sourcen)")
class Kommandozeile(unittest.TestCase):
    """Der Weg ohne Oberflaeche: copp_bahn.py senden, alle vier Wege."""

    def test_senden(self):
        ordner = tempfile.mkdtemp()
        antwort = os.path.join(ordner, "antwort.json")
        with open(antwort, "w") as datei:
            json.dump({"ok": True, "gelenke": ["Q1", "joint5"],
                       "punkte": [[t, q, v] for t, q, v, _a in PUNKTE]},
                      datei)
        prozess, bericht = gegenstelle_starten(ordner, "/test/kommando")
        try:
            time.sleep(1.5)
            lauf = subprocess.run(
                [sys.executable, "-B", os.path.join(HIER, "copp_bahn.py"),
                 "senden", antwort, "--ros",
                 "thema,anzeige,aktion,gelenke", "--thema", "/test/kommando",
                 "--aktion", "/testcontroller/follow_joint_trajectory",
                 "--tempo", "4", "--urdf",
                 os.path.join(HIER, "bmKinematic.urdf")],
                capture_output=True, text=True, timeout=60)
        finally:
            daten = gegenstelle_lesen(prozess, bericht)
        self.assertEqual(lauf.returncode, 0, lauf.stdout + lauf.stderr)
        self.assertIn("SUCCESSFUL", lauf.stdout)
        self.assertEqual(daten["thema"][-1]["punkte"], 21)
        self.assertEqual(daten["anzeige"][-1]["model_id"], "my_robot")
        self.assertEqual(daten["aktion"][-1]["gelenke"], ["Q1", "joint5"])
        self.assertGreater(daten["joint_states"], 5)
        # Mimic aus der URDF: joint6 = -joint5
        namen = daten["js_namen"]
        self.assertIn("joint6", namen)
        letzte = dict(zip(namen, daten["js_letzte"]))
        self.assertAlmostEqual(letzte["joint6"], -letzte["joint5"])
        self.assertAlmostEqual(letzte["joint5"], -1.0)


if __name__ == "__main__":
    unittest.main(verbosity=1)
