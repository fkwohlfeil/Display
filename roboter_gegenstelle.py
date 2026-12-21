#!/usr/bin/env python3
"""roboter_gegenstelle -- Ersatz fuer den UR-Treiber, ohne Roboter.

    source /opt/ros/jazzy/setup.bash        # bzw. humble
    python3 roboter_gegenstelle.py

Spielt, was die GUI am echten Roboter vom Treiber (ur_robot_driver) und von
ros2_control erwartet -- und nichts darueber hinaus:

    /joint_states                      sensor_msgs/JointState mit 50 Hz
    <controller>/follow_joint_trajectory
                                       control_msgs/FollowJointTrajectory:
                                       faehrt die Bahn in Echtzeit nach
                                       (linear zwischen den Punkten),
                                       Feedback, Abbruch
    /controller_manager/list_controllers, .../switch_controller
                                       vier Controller wie am UR; zwei
                                       Bewegungs-Controller zugleich aktiv
                                       lehnt switch_controller ab (STRICT)
    /display_planned_path              zaehlt, was die Vorschau schickt

Zum Ausprobieren der GUI: im Fenster 'Echter Roboter' den Haken 'Treiber
von der GUI starten' abschalten und verbinden. Fuer die Tests
(test_roboter_verbindung.py, test_gui_roboter.py) laeuft sie als Kindprozess,
auch als 'Treiber', den die GUI selbst startet (--verzoegerung).

Es bewegt sich nichts als Zahlen. Wo ein echter Roboter steht, hat dieses
Skript nichts zu suchen -- ROS_DOMAIN_ID oder ROS_LOCALHOST_ONLY so setzen,
dass es ihn nicht erreicht.
"""

import argparse
import json
import os
import signal
import sys
import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

UR_GELENKE = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
              "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
UR_HOME = [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]

CONTROLLER = {
    "joint_state_broadcaster":
        ["active", "joint_state_broadcaster/JointStateBroadcaster"],
    "speed_scaling_state_broadcaster":
        ["active", "ur_controllers/SpeedScalingStateBroadcaster"],
    "scaled_joint_trajectory_controller":
        ["active", "ur_controllers/ScaledJointTrajectoryController"],
    "joint_trajectory_controller":
        ["inactive", "joint_trajectory_controller/JointTrajectoryController"],
    "forward_position_controller":
        ["inactive", "forward_command_controller/ForwardCommandController"],
}
BEWEGUNG = ("Trajectory", "Forward")


def zwischenwert(punkte, t):
    """Linear zwischen den Punkten [(t, [q])], ausserhalb geklemmt."""
    if t <= punkte[0][0]:
        return list(punkte[0][1])
    if t >= punkte[-1][0]:
        return list(punkte[-1][1])
    for (t0, q0), (t1, q1) in zip(punkte, punkte[1:]):
        if t0 <= t <= t1:
            s = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
            return [a + s * (b - a) for a, b in zip(q0, q1)]
    return list(punkte[-1][1])


class Gegenstelle(Node):
    def __init__(self, a):
        super().__init__(a.name)
        self.gelenke = a.gelenke.split(",") if a.gelenke else list(UR_GELENKE)
        if a.start:
            self.q = [float(x) for x in a.start.split(",")]
        else:
            self.q = (list(UR_HOME) if not a.gelenke
                      else [0.0] * len(self.gelenke))
        self.tempo = a.tempo
        self.pause_datei = a.pause_datei
        self.controller = {k: list(v) for k, v in CONTROLLER.items()}
        for name in filter(None, a.inaktiv.split(",")):
            self.controller[name][0] = "inactive"
        self.bericht = {"ziele": [], "umschalten": [], "listen": 0}
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._gruppe = ReentrantCallbackGroup()

        self._pub = self.create_publisher(JointState, "/joint_states", 10)
        self._thread = threading.Thread(target=self._senden, daemon=True)
        self._thread.start()

        cm = "/controller_manager"
        self.create_service(ListControllers, f"{cm}/list_controllers",
                            self._liste, callback_group=self._gruppe)
        self.create_service(SwitchController, f"{cm}/switch_controller",
                            self._umschalten, callback_group=self._gruppe)
        aktion = a.aktion
        self._server = ActionServer(
            self, FollowJointTrajectory, aktion,
            execute_callback=self._ausfuehren,
            goal_callback=self._ziel, cancel_callback=self._abbruch,
            callback_group=self._gruppe)
        try:
            from moveit_msgs.msg import DisplayTrajectory
            self.bericht["anzeige"] = 0
            self.create_subscription(DisplayTrajectory,
                                     "/display_planned_path",
                                     self._anzeige, 10)
        except ImportError:
            pass
        self.get_logger().info(f"Gegenstelle bereit: {aktion}, "
                               f"{len(self.gelenke)} Gelenke")

    # -- Ist-Stand -------------------------------------------------------------

    def _senden(self):
        while not self._stop.is_set():
            if not (self.pause_datei and os.path.exists(self.pause_datei)):
                msg = JointState()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.name = list(self.gelenke)
                with self._lock:
                    msg.position = list(self.q)
                msg.velocity = [0.0] * len(self.gelenke)
                msg.effort = [0.0] * len(self.gelenke)
                try:
                    self._pub.publish(msg)
                except Exception:
                    return
            time.sleep(0.02)

    # -- ros2_control ----------------------------------------------------------

    def _liste(self, _anfrage, antwort):
        self.bericht["listen"] += 1
        for name, (zustand, typ) in self.controller.items():
            antwort.controller.append(
                ControllerState(name=name, state=zustand, type=typ))
        return antwort

    def _umschalten(self, anfrage, antwort):
        ein = list(getattr(anfrage, "activate_controllers", None)
                   or getattr(anfrage, "start_controllers", []))
        aus = list(getattr(anfrage, "deactivate_controllers", None)
                   or getattr(anfrage, "stop_controllers", []))
        neu = {k: list(v) for k, v in self.controller.items()}
        for name in aus:
            if name in neu and neu[name][0] == "active":
                neu[name][0] = "inactive"
        for name in ein:
            if name not in neu or neu[name][0] != "inactive":
                antwort.ok = False
                self.bericht["umschalten"].append(
                    {"ein": ein, "aus": aus, "ok": False})
                return antwort
            neu[name][0] = "active"
        aktiv = [k for k, (z, t) in neu.items()
                 if z == "active" and any(m in t for m in BEWEGUNG)]
        antwort.ok = len(aktiv) <= 1
        if antwort.ok:
            self.controller = neu
        self.bericht["umschalten"].append(
            {"ein": ein, "aus": aus, "ok": bool(antwort.ok)})
        return antwort

    def _anzeige(self, _msg):
        self.bericht["anzeige"] += 1

    # -- Aktion ----------------------------------------------------------------

    def _ziel(self, anfrage):
        namen = list(anfrage.trajectory.joint_names)
        if sorted(namen) != sorted(self.gelenke) or \
                self.controller["scaled_joint_trajectory_controller"][0] \
                != "active":
            self.get_logger().warn(f"Ziel abgelehnt: {namen}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _abbruch(self, _griff):
        return CancelResponse.ACCEPT

    def _ausfuehren(self, griff):
        tr = griff.request.trajectory
        namen = list(tr.joint_names)
        idx = [self.gelenke.index(n) for n in namen]
        punkte = [(p.time_from_start.sec + p.time_from_start.nanosec * 1e-9,
                   list(p.positions)) for p in tr.points]
        eintrag = {"gelenke": namen, "punkte": len(punkte),
                   "abgebrochen": False, "ende": None}
        self.bericht["ziele"].append(eintrag)
        dauer = punkte[-1][0]
        beginn = time.monotonic()
        while True:
            if griff.is_cancel_requested:
                eintrag["abgebrochen"] = True
                with self._lock:
                    eintrag["ende"] = list(self.q)
                griff.canceled()
                return FollowJointTrajectory.Result()
            t = (time.monotonic() - beginn) * self.tempo
            soll = zwischenwert(punkte, min(t, dauer))
            ist = zwischenwert(punkte, max(0.0, min(t, dauer) - 0.04))
            with self._lock:
                for i, wert in zip(idx, ist):
                    self.q[i] = wert
            fb = FollowJointTrajectory.Feedback()
            fb.joint_names = namen
            fb.desired.positions = soll
            fb.actual.positions = ist
            fb.error.positions = [s - i for s, i in zip(soll, ist)]
            sek = int(min(t, dauer))
            fb.desired.time_from_start = Duration(
                sec=sek, nanosec=int((min(t, dauer) - sek) * 1e9))
            griff.publish_feedback(fb)
            if t >= dauer:
                break
            time.sleep(0.02)
        with self._lock:
            for i, wert in zip(idx, punkte[-1][1]):
                self.q[i] = wert
            eintrag["ende"] = list(self.q)
        griff.succeed()
        return FollowJointTrajectory.Result()

    def beenden(self):
        self._stop.set()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--name", default="gegenstelle_ur")
    parser.add_argument("--aktion",
                        default="/scaled_joint_trajectory_controller/"
                                "follow_joint_trajectory")
    parser.add_argument("--gelenke", default="",
                        help="Namen mit Komma; Vorgabe: die sechs des UR")
    parser.add_argument("--start", default="",
                        help="Lagen mit Komma in rad")
    parser.add_argument("--tempo", type=float, default=1.0,
                        help="Zeitfaktor der Bahn (0.5 = halb so schnell)")
    parser.add_argument("--verzoegerung", type=float, default=0.0,
                        help="Sekunden bis zum Start, wie ein Treiber, der "
                             "hochfaehrt")
    parser.add_argument("--inaktiv", default="",
                        help="Controller (mit Komma), die inactive starten, "
                             "etwa scaled_joint_trajectory_controller")
    parser.add_argument("--bericht", default="",
                        help="JSON-Datei, die beim Beenden entsteht")
    parser.add_argument("--pause-datei", default="",
                        help="Solange es diese Datei gibt, bleibt "
                             "/joint_states aus")
    a = parser.parse_args()

    signal.signal(signal.SIGTERM, lambda *_a: sys.exit(0))
    time.sleep(max(0.0, a.verzoegerung))
    rclpy.init()
    knoten = Gegenstelle(a)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(knoten)
    try:
        executor.spin()
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        knoten.beenden()
        if a.bericht:
            with open(a.bericht, "w", encoding="utf-8") as datei:
                json.dump(knoten.bericht, datei)
        try:
            executor.shutdown()
            knoten.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
