#!/usr/bin/env python3
"""ros_fassung -- welche ROS-2-Distribution laeuft und was daraus folgt.

Kein Tk, kein rclpy, kein Import von MoveIt. Gelesen wird nur, was
setup.bash in der Umgebung hinterlaesst (ROS_DISTRO, AMENT_PREFIX_PATH),
und die package.xml von moveit_core. Damit laeuft die Erkennung auch in
einer Shell ohne ROS -- sie meldet dann eben, dass sie nichts gefunden hat.

Warum es das gibt

    Die Oberflaeche ist unter Jazzy entstanden. Unter Humble aendert sich
    einiges, und alles davon haengt an der MoveIt-Fassung, nicht an der GUI:

      Parameterdatei von move_group. Bis MoveIt 2.8 (Humble 2.5, Iron 2.7)
          heisst der Planer planning_plugin und ist ein Text, request_adapters
          ist ein Text mit Leerzeichen dazwischen, die Adapter liegen unter
          default_planner_request_adapters/ und heissen Fix...; Antwort-
          Adapter gibt es nicht, Pruefen und Anzeigen der fertigen Bahn sind
          fest eingebaut. Ab 2.9 (Jazzy 2.10 und neuer) ist planning_plugins
          eine Liste, und es gibt request_adapters und response_adapters,
          ebenfalls als Listen. Geprueft an den Quellen 2.7.4, 2.8.0, 2.9.0
          und 2.10.0.

      TOTG. moveit_py 2.5.10 (Humble) bindet RobotTrajectory ohne
          apply_totg_time_parameterization. totg_rechner.py rechnet dort mit
          totg_nachbau.py.

      Pilz. Unter Humble liest Pilz keine eigene Verzoegerungsgrenze
          (siehe moveit_konfig).

Was gilt

    Die Form der Parameterdatei folgt der MoveIt-Fassung, die wirklich
    geladen wird: moveit_core aus dem ersten Eintrag von AMENT_PREFIX_PATH,
    der es fuehrt -- ein Overlay geht damit vor /opt/ros, genau wie beim
    Laden der Bibliotheken. Fehlt moveit_core, folgt sie ROS_DISTRO.
    Angezeigt wird die Distribution.

    Unbekannt heisst hier: neuere Form. So verhielt sich die GUI bis hierher
    ueberall, und eine Distribution nach Jazzy hat die neue Form.
"""

import os
import re
import xml.etree.ElementTree as ET

# Muss zu MODUL_STAENDE in urdf_gui.py passen.
STAND = 1

HUMBLE = "humble"
JAZZY = "jazzy"

# Form der Planungs-Pipeline in der Parameterdatei von move_group.
STIL_HUMBLE = "Humble"      # planning_plugin, request_adapters als Text
STIL_JAZZY = "Jazzy"        # planning_plugins, request/response_adapters

# Ab dieser Fassung von moveit_core gilt die neue Form (siehe oben).
NEUE_FORM_AB = (2, 9)

# Distributionen mit der alten Form. Nur fuer den Fall, dass moveit_core
# nicht zu finden ist; sonst entscheidet dessen Fassung.
ALTE_FORM = ("foxy", "galactic", HUMBLE, "iron")

_OPT_ROS = re.compile(r"^/opt/ros/([A-Za-z0-9_]+)/?$")


class Fassung:
    """Ergebnis der Erkennung. Reine Daten, keine Wirkung."""

    __slots__ = ("distro", "quelle", "moveit", "moveit_pfad", "stil")

    def __init__(self, distro, quelle, moveit, moveit_pfad, stil):
        self.distro = distro                # "humble", "jazzy", ... oder ""
        self.quelle = quelle                # woher distro stammt
        self.moveit = moveit                # Fassung von moveit_core oder ""
        self.moveit_pfad = moveit_pfad      # dessen share-Ordner oder ""
        self.stil = stil                    # STIL_HUMBLE oder STIL_JAZZY

    @property
    def humble(self):
        """Parameterdatei und Rechner in der Humble-Form?"""
        return self.stil == STIL_HUMBLE

    @property
    def name(self):
        return self.distro.capitalize() if self.distro else "unbekannt"

    def text(self):
        """Kurz, fuer die Fusszeile."""
        if not self.distro:
            return "ROS 2 unbekannt"
        return f"ROS 2 {self.name}"

    def beschreibung(self):
        """Eine Zeile fuer das Protokoll: was erkannt wurde und woraus."""
        herkunft = f" (aus {self.quelle})" if self.quelle else ""
        moveit = (f"moveit_core {self.moveit}" if self.moveit
                  else "moveit_core nicht gefunden")
        return (f"{self.text()}{herkunft}, {moveit}: Parameterdatei von "
                f"move_group in {self.stil}-Form")

    def apt_paket(self, paket):
        """Name des Debian-Pakets, etwa ros-humble-moveit-py."""
        return f"ros-{self.distro or '<distro>'}-{paket}"

    def setup_bash(self):
        return f"/opt/ros/{self.distro or '<distro>'}/setup.bash"

    def __repr__(self):
        return (f"Fassung(distro={self.distro!r}, quelle={self.quelle!r}, "
                f"moveit={self.moveit!r}, stil={self.stil!r})")


def fassung_zahlen(text):
    """'2.5.10' -> (2, 5, 10). Leer oder unlesbar -> ()."""
    teile = []
    for stueck in str(text or "").strip().split("."):
        treffer = re.match(r"\d+", stueck)
        if not treffer:
            break
        teile.append(int(treffer.group(0)))
    return tuple(teile)


def moveit_core_fassung(praefixe):
    """(Fassung, share-Ordner) von moveit_core, sonst ("", "").

    Gesucht wird in derselben Reihenfolge wie beim Laden: der erste
    Eintrag von AMENT_PREFIX_PATH, der das Paket fuehrt, gewinnt.
    """
    for praefix in praefixe:
        ordner = os.path.join(praefix, "share", "moveit_core")
        datei = os.path.join(ordner, "package.xml")
        if not os.path.isfile(datei):
            continue
        try:
            wurzel = ET.parse(datei).getroot()
        except (OSError, ET.ParseError):
            continue
        return (wurzel.findtext("version") or "").strip(), ordner
    return "", ""


def paket_vorhanden(name, umgebung=None):
    """Steht das Paket in einem Eintrag von AMENT_PREFIX_PATH?

    Gesucht wird share/<name>/package.xml, wie ament_index es ablegt. Ohne
    gesourcte Umgebung ist die Antwort immer False.
    """
    env = os.environ if umgebung is None else umgebung
    for praefix in (env.get("AMENT_PREFIX_PATH") or "").split(os.pathsep):
        if praefix and os.path.isfile(
                os.path.join(praefix, "share", name, "package.xml")):
            return True
    return False


def erkennen(umgebung=None):
    """Distribution und MoveIt-Form aus der Umgebung. umgebung: fuer Tests."""
    env = os.environ if umgebung is None else umgebung
    praefixe = [p for p in (env.get("AMENT_PREFIX_PATH") or "").split(os.pathsep)
                if p]

    distro, quelle = (env.get("ROS_DISTRO") or "").strip().lower(), ""
    if distro:
        quelle = "ROS_DISTRO"
    else:
        for praefix in praefixe:
            treffer = _OPT_ROS.match(praefix.replace("\\", "/"))
            if treffer:
                distro, quelle = treffer.group(1).lower(), "AMENT_PREFIX_PATH"
                break

    moveit, pfad = moveit_core_fassung(praefixe)
    zahlen = fassung_zahlen(moveit)
    if len(zahlen) >= 2:
        stil = STIL_JAZZY if zahlen[:2] >= NEUE_FORM_AB else STIL_HUMBLE
    elif distro in ALTE_FORM:
        stil = STIL_HUMBLE
    else:
        stil = STIL_JAZZY
    return Fassung(distro, quelle, moveit, pfad, stil)


_AKTUELL = None


def aktuell():
    """Die Fassung dieses Prozesses. Einmal erkannt, dann gemerkt.

    Die Umgebung eines Prozesses aendert sich nicht mehr, nachdem er
    gestartet ist -- ein zweites Hinsehen faende dasselbe.
    """
    global _AKTUELL
    if _AKTUELL is None:
        _AKTUELL = erkennen()
    return _AKTUELL


if __name__ == "__main__":
    print(aktuell().beschreibung())
