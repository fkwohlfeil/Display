#!/usr/bin/env python3
"""TOTG aus MoveIt, in Python nachgebaut. Fuer Humble. Kein ROS, kein NumPy.

Warum es das gibt

    totg_rechner.py ruft TimeOptimalTrajectoryGeneration ueber moveit_py
    auf. Unter Jazzy geht das (RobotTrajectory.apply_totg_time_
    parameterization). Unter Humble nicht: moveit_py 2.5.10 bindet
    RobotTrajectory ohne diese Methode, und einen anderen Weg von Python zu
    TOTG gibt es dort nicht -- move_group bietet keinen Dienst dafuer an.
    Statt TOTG unter Humble wegfallen zu lassen, steht der Algorithmus hier
    ein zweites Mal: Zeile fuer Zeile nach der Vorlage, nicht neu erdacht.
    Unter Jazzy bleibt es bei MoveIt selbst; dieses Modul wird dort nicht
    benutzt.

Vorlage

    moveit_core 2.12.4 (Jazzy), trajectory_processing/src/
    time_optimal_trajectory_generation.cpp, dazu was computeTimeStamps aus
    dem RobotModel liest: Grenzen aus URDF und robot_description_planning
    wie RobotModelLoader::configure, Variablen der Gruppe wie
    JointModelGroup, RobotTrajectory::unwind, die Zeitstempel wie
    Duration::from_seconds. Die Namen der Vorlage stehen in den Kommentaren,
    damit jede Stelle dort nachzuschlagen ist.

    Bewusst 2.12.4 und nicht die Humble-Fassung 2.5.10: mit 2.12.4 sind die
    bisherigen TOTG-Bahnen gerechnet, und nur so bleiben Bahnen von Humble
    und von Jazzy vergleichbar. Die beiden Fassungen rechnen nicht gleich
    (siehe gekoppelte Gelenke).

Was gleich ist

    Jede Verzweigung, jede Konstante (Zeitschritt 1e-3, EPS 1e-6, Winkel-
    toleranz 1e-5), die Reihenfolge der Rechenschritte. Auch die Eigenheiten
    der Vorlage bleiben, weil sie das Ergebnis praegen:

      getVelocity und getAcceleration werten am Ende des Integrations-
      schritts aus, in dem die gefragte Zeit liegt, nicht zur Zeit selbst.

      Gekoppelte (mimic) Gelenke. Die Bahn laeuft durch alle Variablen der
      Gruppe, die gekoppelten eingeschlossen. Grenzen gibt es nur fuer die
      aktiven, und sie gelten der Reihe nach fuer die ersten Variablen.
      Steht ein gekoppeltes Gelenk vor einem aktiven -- bei bmKinematic
      joint6 vor joint7 --, bekommt es die Grenzen des naechsten aktiven,
      und das letzte aktive Gelenk ist gar nicht begrenzt. So rechnet
      2.12.4. (2.5.10 nimmt stattdessen alle Variablen mit ihren eigenen
      Grenzen.) Der Nachbau meldet den Fall in seiner Ausgabe.

Was nicht gleich ist

    Die Rundung. Eigen summiert Normen und Skalarprodukte vektorisiert, in
    anderer Reihenfolge als die Schleifen hier. Der Unterschied liegt in der
    letzten Stelle; trifft er eine Schwelle (einen Vergleich mit EPS), kann
    sich ein Integrationsschritt verschieben. Die Bahnen stimmen dann auf
    etwa 1e-6 ueberein, nicht bitgenau.

    Summiert wird mit ausgeschriebenen Schleifen, nicht mit sum(): sum()
    rechnet seit Python 3.12 kompensiert, und dann gaebe derselbe Auftrag
    unter Humble (3.10) und Jazzy (3.12) verschiedene letzte Stellen.

    Wo die Vorlage durch null teilt, ergibt sich wie in C++ unendlich oder
    NaN (_teilen) -- Python wuerde dort abbrechen.
"""

import bisect
import math
import sys
import xml.etree.ElementTree as ET

# Stand dieses Moduls. totg_rechner.py nennt ihn in der Antwort.
STAND = 1

# Fassung der Vorlage, fuer Antwort, Bericht und CSV.
VORLAGE = "MoveIt 2.12.4"

DEFAULT_TIMESTEP = 1e-3
EPS = 1e-6
DEFAULT_SCALING_FACTOR = 1.0
WINKEL_TOLERANZ = 1e-05             # angle_tolerance in Path::create

DBL_MAX = sys.float_info.max
DBL_EPSILON = sys.float_info.epsilon
INF = float("inf")
NAN = float("nan")


class TotgFehler(RuntimeError):
    """An dieser Stelle haette die Vorlage false zurueckgegeben."""


def _melden(stufe, text):
    """Wie RCLCPP_ERROR und RCLCPP_WARN der Vorlage: eine Zeile Ausgabe.

    Sie landet in totg.log, und die Oberflaeche zeigt deren letzte Zeilen,
    wenn eine Rechnung scheitert -- derselbe Weg wie bei MoveIt.
    """
    print(f"[{stufe}] [totg_nachbau]: {text}", flush=True)


# ==========================================================================
# Zahlen wie in C++
# ==========================================================================

def _teilen(a, b):
    """a / b nach IEEE 754, auch fuer b == 0 (C++ teilt dort ohne Abbruch)."""
    if b != 0.0:
        return a / b
    if a != a or a == 0.0:
        return NAN
    return math.copysign(INF, a) * math.copysign(1.0, b)


def _quadratsumme(werte):
    summe = 0.0
    for wert in werte:
        summe += wert * wert
    return summe


def _norm(werte):
    """Eigen::VectorXd::norm()."""
    return math.sqrt(_quadratsumme(werte))


def _skalar(a, b):
    """Eigen::VectorXd::dot()."""
    summe = 0.0
    for x, y in zip(a, b):
        summe += x * y
    return summe


def _differenz(a, b):
    return [x - y for x, y in zip(a, b)]


def _normiert(werte):
    """Eigen::VectorXd::normalized(): bei Norm null unveraendert."""
    quadrat = _quadratsumme(werte)
    if quadrat > 0.0:
        norm = math.sqrt(quadrat)
        return [wert / norm for wert in werte]
    return list(werte)


# ==========================================================================
# Path
# ==========================================================================

class _Gerade:
    """LinearPathSegment."""

    __slots__ = ("start", "ende", "laenge", "position")

    def __init__(self, start, ende):
        self.laenge = _norm(_differenz(ende, start))
        self.ende = list(ende)
        self.start = list(start)
        self.position = 0.0

    def lage(self, s):
        s = _teilen(s, self.laenge)
        s = max(0.0, min(1.0, s))
        return [(1.0 - s) * a + s * b for a, b in zip(self.start, self.ende)]

    def tangente(self, _s):
        return [_teilen(b - a, self.laenge)
                for a, b in zip(self.start, self.ende)]

    def kruemmung(self, _s):
        return [0.0] * len(self.start)

    def tangente_kruemmung(self, s):
        return self.tangente(s), self.kruemmung(s)

    def schaltpunkte(self):
        return []


class _Bogen:
    """CircularPathSegment: verschleift die Ecke an intersection."""

    __slots__ = ("laenge", "radius", "mitte", "x", "y", "position")

    def __init__(self, start, intersection, ende, max_abweichung):
        self.position = 0.0
        n = len(start)
        if (_norm(_differenz(intersection, start)) < 0.000001
                or _norm(_differenz(ende, intersection)) < 0.000001):
            self._entartet(intersection, n)
            return

        start_richtung = _normiert(_differenz(intersection, start))
        end_richtung = _normiert(_differenz(ende, intersection))
        start_dot_end = _skalar(start_richtung, end_richtung)

        # catch division by 0 in computations below
        if start_dot_end > 0.999999 or start_dot_end < -0.999999:
            self._entartet(intersection, n)
            return

        winkel = math.acos(start_dot_end)
        start_abstand = _norm(_differenz(start, intersection))
        end_abstand = _norm(_differenz(ende, intersection))

        # enforce max deviation
        abstand = min(start_abstand, end_abstand)
        abstand = min(abstand, max_abweichung * math.sin(0.5 * winkel)
                      / (1.0 - math.cos(0.5 * winkel)))

        self.radius = abstand / math.tan(0.5 * winkel)
        self.laenge = winkel * self.radius

        teiler = math.cos(0.5 * winkel)
        richtung = _normiert(_differenz(end_richtung, start_richtung))
        self.mitte = [p + d * self.radius / teiler
                      for p, d in zip(intersection, richtung)]
        self.x = _normiert([p - abstand * r - m for p, r, m in
                            zip(intersection, start_richtung, self.mitte)])
        self.y = start_richtung

    def _entartet(self, intersection, n):
        self.laenge = 0.0
        self.radius = 1.0
        self.mitte = list(intersection)
        self.x = [0.0] * n
        self.y = [0.0] * n

    def lage(self, s):
        winkel = s / self.radius
        c, si = math.cos(winkel), math.sin(winkel)
        return [m + self.radius * (x * c + y * si)
                for m, x, y in zip(self.mitte, self.x, self.y)]

    def tangente(self, s):
        winkel = s / self.radius
        c, si = math.cos(winkel), math.sin(winkel)
        return [-x * si + y * c for x, y in zip(self.x, self.y)]

    def kruemmung(self, s):
        winkel = s / self.radius
        c, si = math.cos(winkel), math.sin(winkel)
        faktor = -1.0 / self.radius
        return [faktor * (x * c + y * si) for x, y in zip(self.x, self.y)]

    def tangente_kruemmung(self, s):
        winkel = s / self.radius
        c, si = math.cos(winkel), math.sin(winkel)
        faktor = -1.0 / self.radius
        return ([-x * si + y * c for x, y in zip(self.x, self.y)],
                [faktor * (x * c + y * si) for x, y in zip(self.x, self.y)])

    def schaltpunkte(self):
        punkte = []
        for x, y in zip(self.x, self.y):
            winkel = math.atan2(y, x)
            if winkel < 0.0:
                winkel += math.pi
            punkt = winkel * self.radius
            if punkt < self.laenge:
                punkte.append(punkt)
        punkte.sort()
        return punkte


class _Pfad:
    """Path: Geraden zwischen den Wegpunkten, an den Ecken Kreisboegen."""

    def __init__(self, abschnitte, laenge, schaltpunkte):
        self.abschnitte = abschnitte
        self.laenge = laenge
        self.schaltpunkte = schaltpunkte          # [(s, unstetig), ...]
        # Fuer die Suche: dieselbe Antwort wie die Schleifen der Vorlage
        # (Positionen und Schaltpunkte sind aufsteigend), nur schneller.
        self._positionen = [a.position for a in abschnitte]
        self._schalt_s = [s for s, _u in schaltpunkte]

    @classmethod
    def erzeugen(cls, wegpunkte, max_abweichung):
        """Path::create."""
        if len(wegpunkte) < 2:
            raise TotgFehler("A path needs at least 2 waypoints.")
        if max_abweichung <= 0.0:
            raise TotgFehler("Path max_deviation must be greater than 0.0.")

        abschnitte = []
        start_lage = list(wegpunkte[0])
        for i2 in range(1, len(wegpunkte)):
            p1, p2 = wegpunkte[i2 - 1], wegpunkte[i2]
            p3 = wegpunkte[i2 + 1] if i2 + 1 < len(wegpunkte) else None
            if p3 is not None:
                # Check that the path is not making a 180 deg. turn
                rein = _differenz(p2, p1)
                raus = _differenz(p3, p2)
                norm_rein, norm_raus = _norm(rein), _norm(raus)
                if norm_rein > DBL_EPSILON and norm_raus > DBL_EPSILON:
                    kosinus = _skalar(rein, raus) / (norm_rein * norm_raus)
                    if kosinus <= -1.0 + WINKEL_TOLERANZ:
                        raise TotgFehler(
                            "The path requires a 180 deg. turn, which is not "
                            "supported by the current implementation.")
            if max_abweichung > 0.0 and p3 is not None:
                bogen = _Bogen([0.5 * (a + b) for a, b in zip(p1, p2)], p2,
                               [0.5 * (a + b) for a, b in zip(p2, p3)],
                               max_abweichung)
                end_lage = bogen.lage(0.0)
                if _norm(_differenz(end_lage, start_lage)) > 0.000001:
                    abschnitte.append(_Gerade(start_lage, end_lage))
                abschnitte.append(bogen)
                start_lage = bogen.lage(bogen.laenge)
            else:
                abschnitte.append(_Gerade(start_lage, p2))
                start_lage = list(p2)

        # Create list of switching point candidates, calculate total path
        # length and absolute positions of path segments
        laenge = 0.0
        schaltpunkte = []
        for abschnitt in abschnitte:
            abschnitt.position = laenge
            for punkt in abschnitt.schaltpunkte():
                schaltpunkte.append((laenge + punkt, False))
            laenge += abschnitt.laenge
            while schaltpunkte and schaltpunkte[-1][0] >= laenge:
                schaltpunkte.pop()
            schaltpunkte.append((laenge, True))
        schaltpunkte.pop()
        return cls(abschnitte, laenge, schaltpunkte)

    def _abschnitt(self, s):
        """Path::getPathSegment: Abschnitt und Ort darin."""
        if s != s:                               # NaN: wie die Schleife
            i = 0
        else:
            i = bisect.bisect_right(self._positionen, s) - 1
            if i < 0:
                i = 0
        abschnitt = self.abschnitte[i]
        return abschnitt, s - abschnitt.position

    def lage(self, s):
        abschnitt, s = self._abschnitt(s)
        return abschnitt.lage(s)

    def tangente(self, s):
        abschnitt, s = self._abschnitt(s)
        return abschnitt.tangente(s)

    def kruemmung(self, s):
        abschnitt, s = self._abschnitt(s)
        return abschnitt.kruemmung(s)

    def tangente_kruemmung(self, s):
        abschnitt, s = self._abschnitt(s)
        return abschnitt.tangente_kruemmung(s)

    def naechster_schaltpunkt(self, s):
        """Path::getNextSwitchingPoint: (Ort, unstetig)."""
        if s != s:
            i = 0
        else:
            i = bisect.bisect_right(self._schalt_s, s)
        if i >= len(self.schaltpunkte):
            return self.laenge, True
        return self.schaltpunkte[i]


# ==========================================================================
# Trajectory
# ==========================================================================

class _Schritt:
    """TrajectoryStep."""

    __slots__ = ("pos", "vel", "zeit")

    def __init__(self, pos, vel):
        self.pos = pos
        self.vel = vel
        self.zeit = 0.0


class _Bahn:
    """Trajectory: zeitoptimales Profil entlang des Pfads."""

    def __init__(self, pfad, max_v, max_a, zeitschritt):
        self.pfad = pfad
        self.max_v = list(max_v)
        self.max_a = list(max_a)
        self.zeitschritt = zeitschritt
        # joint_num_ = max_velocity.size(): die aktiven Gelenke. Der Pfad
        # kann mehr Dimensionen haben (gekoppelte Gelenke), gelesen werden
        # nur die ersten joint_num.
        self.n = len(max_v)
        self.gueltig = True
        self.schritte = []
        self._zeit_merk = DBL_MAX              # cached_time_
        self._index_merk = 0                   # cached_trajectory_segment_

    # -- create ------------------------------------------------------------

    @classmethod
    def erzeugen(cls, pfad, max_v, max_a, zeitschritt):
        """Trajectory::create."""
        if zeitschritt <= 0:
            raise TotgFehler("The trajectory is invalid because the time "
                             "step is <= 0.0.")
        bahn = cls(pfad, max_v, max_a, zeitschritt)
        bahn.schritte.append(_Schritt(0.0, 0.0))
        nach = bahn._min_max_pfadbeschleunigung(0.0, 0.0, True)
        while (bahn.gueltig and not bahn._vorwaerts(bahn.schritte, nach)
               and bahn.gueltig):
            ende, punkt, vor, nach_neu = bahn._naechster_schaltpunkt(
                bahn.schritte[-1].pos)
            if ende:
                break
            nach = nach_neu
            bahn._rueckwaerts(bahn.schritte, punkt.pos, punkt.vel, vor)

        if not bahn.gueltig:
            raise TotgFehler("Trajectory not valid after integrateForward "
                             "and integrateBackward.")

        vor = bahn._min_max_pfadbeschleunigung(pfad.laenge, 0.0, False)
        bahn._rueckwaerts(bahn.schritte, pfad.laenge, 0.0, vor)
        if not bahn.gueltig:
            raise TotgFehler("Trajectory not valid after the second "
                             "integrateBackward pass.")

        # Calculate timing.
        schritte = bahn.schritte
        schritte[0].zeit = 0.0
        for vorher, jetzt in zip(schritte, schritte[1:]):
            jetzt.zeit = vorher.zeit + _teilen(
                jetzt.pos - vorher.pos, (jetzt.vel + vorher.vel) / 2.0)
        return bahn

    # -- Schaltpunkte ------------------------------------------------------

    def _naechster_schaltpunkt(self, pos):
        """getNextSwitchingPoint. (Ende erreicht, Punkt, vorher, nachher)."""
        b_punkt = _Schritt(pos, 0.0)
        b_vor = b_nach = 0.0
        while True:
            b_ende, gefunden, vor, nach = \
                self._naechster_beschleunigungspunkt(b_punkt.pos)
            if not b_ende:
                b_punkt, b_vor, b_nach = gefunden, vor, nach
            if b_ende or not (b_punkt.vel
                              > self._v_max_pfad(b_punkt.pos)):
                break

        g_punkt = _Schritt(pos, 0.0)
        g_vor = g_nach = 0.0
        while True:
            g_ende, gefunden, vor, nach = \
                self._naechster_geschwindigkeitspunkt(g_punkt.pos)
            if not g_ende:
                g_punkt, g_vor, g_nach = gefunden, vor, nach
            if (g_ende or not (g_punkt.pos <= b_punkt.pos and (
                    g_punkt.vel > self._a_max_pfad(g_punkt.pos - EPS)
                    or g_punkt.vel > self._a_max_pfad(g_punkt.pos + EPS)))):
                break

        if b_ende and g_ende:
            return True, None, 0.0, 0.0
        if not b_ende and (g_ende or b_punkt.pos <= g_punkt.pos):
            return False, b_punkt, b_vor, b_nach
        return False, g_punkt, g_vor, g_nach

    def _naechster_beschleunigungspunkt(self, pos):
        """getNextAccelerationSwitchingPoint."""
        s = pos
        vor = nach = 0.0
        while True:
            s, unstetig = self.pfad.naechster_schaltpunkt(s)
            if s > self.pfad.laenge - EPS:
                return True, None, vor, nach
            if unstetig:
                v_vor = self._a_max_pfad(s - EPS)
                v_nach = self._a_max_pfad(s + EPS)
                v = min(v_vor, v_nach)
                vor = self._min_max_pfadbeschleunigung(s - EPS, v, False)
                nach = self._min_max_pfadbeschleunigung(s + EPS, v, True)
                if ((v_vor > v_nach
                     or self._phasensteigung(s - EPS, v, False)
                     > self._a_max_pfad_ableitung(s - 2.0 * EPS))
                        and (v_vor < v_nach
                             or self._phasensteigung(s + EPS, v, True)
                             < self._a_max_pfad_ableitung(s + 2.0 * EPS))):
                    break
            else:
                v = self._a_max_pfad(s)
                vor = 0.0
                nach = 0.0
                if (self._a_max_pfad_ableitung(s - EPS) < 0.0
                        and self._a_max_pfad_ableitung(s + EPS) > 0.0):
                    break
        return False, _Schritt(s, v), vor, nach

    def _naechster_geschwindigkeitspunkt(self, pos):
        """getNextVelocitySwitchingPoint.

        Die Bedingung im Kopf der Schleife und die im Rumpf sind in der
        Vorlage derselbe Aufruf zweimal; hier einmal gerechnet und zweimal
        gelesen. Die Werte sind dieselben, die Rechnung reine Funktion.
        """
        gestartet = False
        pos -= DEFAULT_TIMESTEP
        while True:
            pos += DEFAULT_TIMESTEP
            steigung = self._phasensteigung(pos, self._v_max_pfad(pos), False)
            ableitung = self._v_max_pfad_ableitung(pos)
            if steigung >= ableitung:
                gestartet = True
            if not ((not gestartet or steigung > ableitung)
                    and pos < self.pfad.laenge):
                break

        if pos >= self.pfad.laenge:
            return True, None, 0.0, 0.0          # end of trajectory reached

        vor_pos = pos - DEFAULT_TIMESTEP
        nach_pos = pos
        while nach_pos - vor_pos > EPS:
            pos = (vor_pos + nach_pos) / 2.0
            if (self._phasensteigung(pos, self._v_max_pfad(pos), False)
                    > self._v_max_pfad_ableitung(pos)):
                vor_pos = pos
            else:
                nach_pos = pos

        vor = self._min_max_pfadbeschleunigung(
            vor_pos, self._v_max_pfad(vor_pos), False)
        nach = self._min_max_pfadbeschleunigung(
            nach_pos, self._v_max_pfad(nach_pos), True)
        return False, _Schritt(nach_pos, self._v_max_pfad(nach_pos)), vor, nach

    # -- Integration -------------------------------------------------------

    def _vorwaerts(self, bahn, beschleunigung):
        """integrateForward. True, wenn das Pfadende erreicht ist."""
        pos = bahn[-1].pos
        vel = bahn[-1].vel
        schalt = self.pfad.schaltpunkte
        k = 0                                      # next_discontinuity
        dt = self.zeitschritt
        laenge = self.pfad.laenge

        while True:
            while k < len(schalt) and (schalt[k][0] <= pos or not schalt[k][1]):
                k += 1

            alt_pos = pos
            alt_vel = vel

            vel += dt * beschleunigung
            pos += dt * 0.5 * (alt_vel + vel)

            if k < len(schalt) and pos > schalt[k][0]:
                # Avoid having a TrajectoryStep with path_pos near a
                # switching point (moveit/moveit#1665)
                if pos - schalt[k][0] < EPS:
                    continue
                vel = alt_vel + ((schalt[k][0] - alt_pos) * (vel - alt_vel)
                                 / (pos - alt_pos))
                pos = schalt[k][0]

            if pos > laenge:
                bahn.append(_Schritt(pos, vel))
                return True
            elif vel < 0.0:
                self.gueltig = False
                _melden("ERROR", "Error while integrating forward: Negative "
                                 "path velocity")
                return True

            if (vel > self._v_max_pfad(pos)
                    and self._phasensteigung(alt_pos, self._v_max_pfad(alt_pos),
                                             False)
                    <= self._v_max_pfad_ableitung(alt_pos)):
                vel = self._v_max_pfad(pos)

            bahn.append(_Schritt(pos, vel))
            beschleunigung = self._min_max_pfadbeschleunigung(pos, vel, True)

            if vel == 0 and beschleunigung == 0:
                self.gueltig = False
                _melden("ERROR", "Error while integrating forward: zero "
                                 "acceleration and velocity. Are any relevant "
                                 "acceleration components limited to zero?")
                return True

            if vel > self._a_max_pfad(pos) or vel > self._v_max_pfad(pos):
                # Find more accurate intersection with max-velocity curve
                # using bisection
                ueber = bahn.pop()
                vor = bahn[-1].pos
                vor_vel = bahn[-1].vel
                nach = ueber.pos
                nach_vel = ueber.vel
                while nach - vor > EPS:
                    mitte = 0.5 * (vor + nach)
                    mitte_vel = 0.5 * (vor_vel + nach_vel)

                    if (mitte_vel > self._v_max_pfad(mitte)
                            and self._phasensteigung(vor, self._v_max_pfad(vor),
                                                     False)
                            <= self._v_max_pfad_ableitung(vor)):
                        mitte_vel = self._v_max_pfad(mitte)

                    if (mitte_vel > self._a_max_pfad(mitte)
                            or mitte_vel > self._v_max_pfad(mitte)):
                        nach = mitte
                        nach_vel = mitte_vel
                    else:
                        vor = mitte
                        vor_vel = mitte_vel
                bahn.append(_Schritt(vor, vor_vel))

                if self._a_max_pfad(nach) < self._v_max_pfad(nach):
                    # Die Vorlage liest hier next_discontinuity ohne zu
                    # pruefen, ob es noch einen gibt. Ohne: wie "nicht
                    # dahinter".
                    if k < len(schalt) and nach > schalt[k][0]:
                        return False
                    elif (self._phasensteigung(bahn[-1].pos, bahn[-1].vel, True)
                          > self._a_max_pfad_ableitung(bahn[-1].pos)):
                        return False
                else:
                    if (self._phasensteigung(bahn[-1].pos, bahn[-1].vel, False)
                            > self._v_max_pfad_ableitung(bahn[-1].pos)):
                        return False

    def _rueckwaerts(self, start_bahn, pos, vel, beschleunigung):
        """integrateBackward."""
        start2 = len(start_bahn) - 1
        start1 = start2 - 1
        bahn = []                    # umgekehrt gesammelt: bahn[-1] ist front()
        steigung = 0.0
        dt = self.zeitschritt

        while start1 != 0 or pos >= 0.0:
            if start_bahn[start1].pos <= pos:
                bahn.append(_Schritt(pos, vel))
                vorn = bahn[-1]
                vel -= dt * beschleunigung
                pos -= dt * 0.5 * (vel + vorn.vel)
                beschleunigung = self._min_max_pfadbeschleunigung(pos, vel,
                                                                  False)
                steigung = _teilen(vorn.vel - vel, vorn.pos - pos)

                if vel < 0.0:
                    self.gueltig = False
                    _melden("ERROR", "Error while integrating backward: "
                                     "Negative path velocity")
                    return
            else:
                start1 -= 1
                start2 -= 1

            # Check for intersection between current start trajectory and
            # backward trajectory segments
            s1, s2 = start_bahn[start1], start_bahn[start2]
            start_steigung = _teilen(s2.vel - s1.vel, s2.pos - s1.pos)
            schnitt = _teilen(s1.vel - vel + steigung * pos
                              - start_steigung * s1.pos,
                              steigung - start_steigung)
            vorn_pos = bahn[-1].pos if bahn else pos
            if (max(s1.pos, pos) - EPS <= schnitt
                    and schnitt <= EPS + min(s2.pos, vorn_pos)):
                schnitt_vel = s1.vel + start_steigung * (schnitt - s1.pos)
                del start_bahn[start2:]
                start_bahn.append(_Schritt(schnitt, schnitt_vel))
                start_bahn.extend(reversed(bahn))
                return

        self.gueltig = False
        _melden("ERROR", "Error while integrating backward: Did not hit start "
                         "trajectory")

    # -- Grenzkurven -------------------------------------------------------

    def _min_max_pfadbeschleunigung(self, pos, vel, maximum):
        """getMinMaxPathAcceleration."""
        tangente, kruemmung = self.pfad.tangente_kruemmung(pos)
        faktor = 1.0 if maximum else -1.0
        grenze = DBL_MAX
        for i in range(self.n):
            t = tangente[i]
            if t != 0.0:
                grenze = min(grenze, self.max_a[i] / abs(t)
                             - faktor * kruemmung[i] * vel * vel / t)
        return faktor * grenze

    def _phasensteigung(self, pos, vel, maximum):
        """getMinMaxPhaseSlope."""
        return _teilen(self._min_max_pfadbeschleunigung(pos, vel, maximum),
                       vel)

    def _a_max_pfad(self, pos):
        """getAccelerationMaxPathVelocity."""
        grenze = INF
        tangente, kruemmung = self.pfad.tangente_kruemmung(pos)
        n = self.n
        for i in range(n):
            ti = tangente[i]
            if ti != 0.0:
                for j in range(i + 1, n):
                    tj = tangente[j]
                    if tj != 0.0:
                        a_ij = kruemmung[i] / ti - kruemmung[j] / tj
                        if a_ij != 0.0:
                            grenze = min(grenze, math.sqrt(
                                (self.max_a[i] / abs(ti)
                                 + self.max_a[j] / abs(tj)) / abs(a_ij)))
            elif kruemmung[i] != 0.0:
                grenze = min(grenze, math.sqrt(
                    self.max_a[i] / abs(kruemmung[i])))
        return grenze

    def _v_max_pfad(self, pos):
        """getVelocityMaxPathVelocity."""
        tangente = self.pfad.tangente(pos)
        grenze = DBL_MAX
        for i in range(self.n):
            grenze = min(grenze, _teilen(self.max_v[i], abs(tangente[i])))
        return grenze

    def _a_max_pfad_ableitung(self, pos):
        """getAccelerationMaxPathVelocityDeriv."""
        return ((self._a_max_pfad(pos + EPS) - self._a_max_pfad(pos - EPS))
                / (2.0 * EPS))

    def _v_max_pfad_ableitung(self, pos):
        """getVelocityMaxPathVelocityDeriv."""
        tangente = self.pfad.tangente(pos)
        grenze = DBL_MAX
        aktiv = 0
        for i in range(self.n):
            diese = _teilen(self.max_v[i], abs(tangente[i]))
            if diese < grenze:
                grenze = diese
                aktiv = i
        t = tangente[aktiv]
        return _teilen(-(self.max_v[aktiv] * self.pfad.kruemmung(pos)[aktiv]),
                       t * abs(t))

    # -- Auswerten ---------------------------------------------------------

    def dauer(self):
        return self.schritte[-1].zeit

    def _segment(self, zeit):
        """getTrajectorySegment: Index des Schritts, der zeit abschliesst."""
        schritte = self.schritte
        if zeit >= schritte[-1].zeit:
            return len(schritte) - 1
        if zeit < self._zeit_merk:
            self._index_merk = 0
        while zeit >= schritte[self._index_merk].zeit:
            self._index_merk += 1
        self._zeit_merk = zeit
        return self._index_merk

    def _schritt_werte(self, zeit):
        i = self._segment(zeit)
        jetzt, vorher = self.schritte[i], self.schritte[i - 1]
        dt = jetzt.zeit - vorher.zeit
        beschleunigung = _teilen(
            2.0 * (jetzt.pos - vorher.pos - dt * vorher.vel), dt * dt)
        return vorher, dt, beschleunigung

    def lage(self, zeit):
        """getPosition."""
        vorher, dt, beschleunigung = self._schritt_werte(zeit)
        dt = zeit - vorher.zeit
        pos = (vorher.pos + dt * vorher.vel
               + 0.5 * dt * dt * beschleunigung)
        return self.pfad.lage(pos)

    def geschwindigkeit(self, zeit):
        """getVelocity -- am Ende des Schritts, wie in der Vorlage."""
        vorher, dt, beschleunigung = self._schritt_werte(zeit)
        pos = (vorher.pos + dt * vorher.vel
               + 0.5 * dt * dt * beschleunigung)
        vel = vorher.vel + dt * beschleunigung
        return [t * vel for t in self.pfad.tangente(pos)]

    def beschleunigung(self, zeit):
        """getAcceleration -- ebenso am Ende des Schritts."""
        vorher, dt, beschleunigung = self._schritt_werte(zeit)
        pos = (vorher.pos + dt * vorher.vel
               + 0.5 * dt * dt * beschleunigung)
        vel = vorher.vel + dt * beschleunigung
        jetzt = self.pfad.tangente(pos)
        davor = self.pfad.tangente(vorher.pos)
        werte = [a * vel - b * vorher.vel for a, b in zip(jetzt, davor)]
        if dt > 0.0:
            werte = [w / dt for w in werte]
        return werte


# ==========================================================================
# Was computeTimeStamps aus dem RobotModel liest
# ==========================================================================

def _wahr(wert):
    if isinstance(wert, str):
        return wert.strip().lower() in ("true", "1", "yes", "on")
    return bool(wert)


class Grenzen:
    """VariableBounds, soweit TOTG sie liest."""

    __slots__ = ("v_begrenzt", "max_v", "min_v", "a_begrenzt", "max_a",
                 "min_a")

    def __init__(self):
        self.v_begrenzt = False
        self.max_v = 0.0
        self.min_v = 0.0
        self.a_begrenzt = False
        self.max_a = 0.0
        self.min_a = 0.0


def gelenkgrenzen(gelenk_xml, eintrag):
    """Grenzen eines Gelenks wie im RobotModel.

    Erst die URDF (jointBoundsFromURDF: Geschwindigkeit begrenzt, wenn
    |velocity| > DBL_EPSILON; Beschleunigung kennt die URDF nicht), dann
    robot_description_planning.joint_limits (RobotModelLoader::configure):
    has_velocity_limits und has_acceleration_limits ersetzen den Zustand,
    max_velocity und max_acceleration den Wert -- fehlt der Wert, bleibt
    der aus der URDF stehen, wie dort.
    """
    g = Grenzen()
    limit = gelenk_xml.find("limit")
    if limit is not None:
        v = abs(float(limit.get("velocity") or 0.0))
        g.max_v, g.min_v = v, -v
        g.v_begrenzt = g.max_v > DBL_EPSILON
    eintrag = eintrag or {}
    if "has_velocity_limits" in eintrag:
        hat = _wahr(eintrag["has_velocity_limits"])
        if hat:
            if eintrag.get("max_velocity") is not None:
                g.max_v = float(eintrag["max_velocity"])
            g.min_v, g.max_v = -g.max_v, g.max_v
        g.v_begrenzt = hat
    if "has_acceleration_limits" in eintrag:
        hat = _wahr(eintrag["has_acceleration_limits"])
        if hat:
            if eintrag.get("max_acceleration") is not None:
                g.max_a = float(eintrag["max_acceleration"])
            g.min_a, g.max_a = -g.max_a, g.max_a
        g.a_begrenzt = hat
    return g


def _tiefensuche(urdf, gelenke_xml):
    """Gelenknamen in der Reihenfolge der Gelenkindizes von MoveIt.

    Tiefensuche ab der Wurzel, jedes Gelenk vor den Gelenken unter ihm; die
    Kinder eines Links in der Reihenfolge, in der urdfdom sie anlegt -- nach
    Gelenkname sortiert, weil initTree ueber eine std::map laeuft. Fuer eine
    Kette heisst das schlicht: von der Basis zum Tip.
    """
    kinder = {}
    kind_links = set()
    for name, gelenk in gelenke_xml.items():
        kinder.setdefault(gelenk.find("parent").get("link"), []).append(name)
        kind_links.add(gelenk.find("child").get("link"))
    reihe = []

    def besuche(link):
        for name in sorted(kinder.get(link, ())):
            reihe.append(name)
            besuche(gelenke_xml[name].find("child").get("link"))

    for link in urdf.findall("link"):
        if link.get("name") not in kind_links:
            besuche(link.get("name"))
    return reihe


class Modell:
    """Was TOTG aus dem RobotModel braucht, gelesen wie MoveIt es liest.

    params: der ros__parameters-Block der Parameterdatei von move_group.
    Gelesen werden robot_description, robot_description_semantic und
    robot_description_planning.joint_limits -- dieselben Werte, mit denen
    move_group und MoveIt rechnen.
    """

    def __init__(self, params, gruppe):
        try:
            urdf = ET.fromstring(params["robot_description"])
            srdf = ET.fromstring(params["robot_description_semantic"])
        except KeyError as fehler:
            raise TotgFehler(f"Parameterdatei ohne {fehler}") from None
        except ET.ParseError as fehler:
            raise TotgFehler(f"URDF oder SRDF nicht lesbar: {fehler}") from None

        self.gruppe = gruppe
        gelenke_xml = {g.get("name"): g for g in urdf.findall("joint")}
        self.typ = {name: g.get("type") for name, g in gelenke_xml.items()}

        # Alle gekoppelten Gelenke des Modells: (Leitgelenk, Faktor, Versatz)
        self.mimic = {}
        for name, gelenk in gelenke_xml.items():
            m = gelenk.find("mimic")
            if m is not None and self.typ[name] != "fixed":
                self.mimic[name] = (m.get("joint"),
                                    float(m.get("multiplier") or 1.0),
                                    float(m.get("offset") or 0.0))

        mitglieder = self._gruppe_lesen(srdf, gelenke_xml, gruppe)
        reihe = _tiefensuche(urdf, gelenke_xml)
        rang = {name: i for i, name in enumerate(reihe)}
        geordnet = sorted(mitglieder, key=lambda n: rang.get(n, len(rang)))

        for name in geordnet:
            if self.typ[name] in ("floating", "planar"):
                raise TotgFehler(f"Gelenk {name} ({self.typ[name]}) hat mehr "
                                 f"als eine Variable; das kennt der Nachbau "
                                 f"nicht")
        # getVariableNames(): alle Gelenke mit Variable, gekoppelte auch.
        self.variablen = [n for n in geordnet if self.typ[n] != "fixed"]
        # getActiveJointModelNames(): ohne die gekoppelten.
        self.aktive = [n for n in self.variablen if n not in self.mimic]
        # getContinuousJointModels(): gekoppelte eingeschlossen.
        self.endlos = [n for n in self.variablen
                       if self.typ[n] == "continuous"]

        planung = ((params.get("robot_description_planning") or {})
                   .get("joint_limits") or {})
        self.grenzen = {n: gelenkgrenzen(gelenke_xml[n], planung.get(n))
                        for n in self.variablen}

    @staticmethod
    def _gruppe_lesen(srdf, gelenke_xml, gruppe):
        """Gelenke der Gruppe aus der SRDF: Ketten und Gelenklisten."""
        kind_zu_gelenk = {g.find("child").get("link"): name
                          for name, g in gelenke_xml.items()}
        for g in srdf.findall("group"):
            if g.get("name") != gruppe:
                continue
            if g.findall("link") or g.findall("group"):
                raise TotgFehler(f"Gruppe {gruppe} fuehrt link- oder group-"
                                 f"Eintraege; der Nachbau kennt nur chain und "
                                 f"joint")
            namen = []
            for kette in g.findall("chain"):
                basis, tip = kette.get("base_link"), kette.get("tip_link")
                pfad, link = [], tip
                while link != basis:
                    name = kind_zu_gelenk.get(link)
                    if name is None:
                        raise TotgFehler(f"{basis} ist kein Vorfahr von {tip}")
                    pfad.append(name)
                    link = gelenke_xml[name].find("parent").get("link")
                namen.extend(reversed(pfad))
            for eintrag in g.findall("joint"):
                if eintrag.get("name") not in gelenke_xml:
                    raise TotgFehler(f"Gelenk {eintrag.get('name')} der Gruppe "
                                     f"steht nicht in der URDF")
                namen.append(eintrag.get("name"))
            return list(dict.fromkeys(namen))
        raise TotgFehler(f"Gruppe {gruppe} gibt es im Modell nicht")

    def gemischt(self):
        """hasMixedJointTypes: Dreh- und Schubgelenke unter den aktiven."""
        arten = {self.typ[n] for n in self.aktive}
        return "prismatic" in arten and bool(arten & {"revolute", "continuous"})

    def zustand(self, referenz, gelenke, lagen):
        """Werte aller Variablen der Gruppe fuer einen Wegpunkt.

        Wie setRobotTrajectoryMsg: eine Kopie des Bezugszustands, darin die
        Gelenke der Nachricht der Reihe nach gesetzt, und mit jedem
        Leitgelenk seine gekoppelten (updateMimicJoint).
        """
        werte = {str(k): float(v) for k, v in referenz.items()}
        for name, wert in zip(gelenke, lagen):
            werte[name] = float(wert)
            for folger, (leit, faktor, versatz) in self.mimic.items():
                if leit == name:
                    werte[folger] = faktor * werte[name] + versatz
        return {n: werte.get(n, 0.0) for n in self.variablen}


# ==========================================================================
# computeTimeStamps und doTimeParameterizationCalculations
# ==========================================================================

def _skalierung(wunsch, art):
    """verifyScalingFactor."""
    if 0.0 < wunsch <= 1.0:
        return wunsch
    _melden("WARN", f"Invalid max_{art}_scaling_factor {wunsch:f} specified, "
                    f"defaulting to {DEFAULT_SCALING_FACTOR:f} instead.")
    return DEFAULT_SCALING_FACTOR


def _normieren_endlos(wert):
    """RevoluteJointModel::enforcePositionBounds fuer continuous."""
    if wert <= -math.pi or wert > math.pi:
        wert = math.fmod(wert, 2.0 * math.pi)
        if wert <= -math.pi:
            wert += 2.0 * math.pi
        elif wert > math.pi:
            wert -= 2.0 * math.pi
    return wert


def _abwickeln(zustaende, endlos):
    """RobotTrajectory::unwind."""
    if not zustaende:
        return
    for name in endlos:
        versatz = 0.0
        letzter = _normieren_endlos(zustaende[0][name])
        zustaende[0][name] = letzter
        for zustand in zustaende[1:]:
            jetzt = _normieren_endlos(zustand[name])
            if letzter > jetzt + math.pi:
                versatz += 2.0 * math.pi
            elif jetzt > letzter + math.pi:
                versatz -= 2.0 * math.pi
            letzter = jetzt
            zustand[name] = jetzt + versatz


def _sekunden(gesamt):
    """Duration::from_seconds und zurueck, wie totg_rechner es liest.

    rclcpp schneidet auf ganze Nanosekunden ab (static_cast<int64_t>), die
    Nachricht traegt sec und nanosec, und gelesen wird sec + nanosec * 1e-9.
    """
    ns = int(gesamt * 1000000000)
    sec, nanosec = ns // 1000000000, ns % 1000000000
    return sec + nanosec * 1e-9


def zeitparametrieren(modell, referenz, gelenke, lagen, velocity_scaling,
                      acceleration_scaling, path_tolerance=0.1,
                      resample_dt=0.1, min_angle_change=0.001):
    """applyTOTGTimeParameterization fuer eine Folge von Wegpunkten.

    referenz: Werte aller Gelenke im Bezugszustand (Start des Abschnitts).
    gelenke, lagen: die Gelenke der Nachricht und je Wegpunkt ihre Werte.
    Liefert die Punkte wie totg_rechner sie aus der Antwortnachricht liest:
    [[zeit, lagen, tempi], ...] mit lagen und tempi in der Reihenfolge von
    gelenke. Wirft TotgFehler, wo die Vorlage false liefert.
    """
    if not lagen:
        return []
    gelenke = [str(n) for n in gelenke]
    fremd = [n for n in gelenke if n not in modell.aktive]
    if fremd:
        raise TotgFehler(f"Gelenke {fremd} sind nicht aktiv in der Gruppe "
                         f"{modell.gruppe}")

    v_faktor = _skalierung(float(velocity_scaling), "velocity")
    a_faktor = _skalierung(float(acceleration_scaling), "acceleration")

    # Grenzen der aktiven Gelenke, in deren Reihenfolge (computeTimeStamps).
    max_v, max_a = [], []
    for name in modell.aktive:
        g = modell.grenzen[name]
        if g.v_begrenzt:
            if g.max_v <= 0.0:
                raise TotgFehler(f"Invalid max_velocity {g.max_v:f} specified "
                                 f"for '{name}', must be greater than 0.0")
            max_v.append(min(abs(g.max_v), abs(g.min_v)) * v_faktor)
        else:
            raise TotgFehler(f"No velocity limit was defined for joint {name}! "
                             f"You have to define velocity limits in the URDF "
                             f"or joint_limits.yaml")
        if g.a_begrenzt:
            if g.max_a < 0.0:
                raise TotgFehler(f"Invalid max_acceleration {g.max_a:f} "
                                 f"specified for '{name}', must be greater "
                                 f"than 0.0")
            max_a.append(min(abs(g.max_a), abs(g.min_a)) * a_faktor)
        else:
            raise TotgFehler(f"No acceleration limit was defined for joint "
                             f"{name}! You have to define acceleration limits "
                             f"in the URDF or joint_limits.yaml")

    # doTimeParameterizationCalculations
    zustaende = [modell.zustand(referenz, gelenke, lage) for lage in lagen]
    _abwickeln(zustaende, modell.endlos)

    if modell.gemischt():
        _melden("WARN", "There is a combination of revolute and prismatic "
                        "joints in the robot model. TOTG's `path_tolerance` "
                        "will not function correctly.")

    variablen = modell.variablen
    punkte = []
    for nummer, zustand in enumerate(zustaende):
        neu = [zustand[n] for n in variablen]
        verschieden = nummer == 0
        if nummer > 0:
            for wert, alt in zip(neu, punkte[-1]):
                if abs(wert - alt) > min_angle_change:
                    verschieden = True
        if verschieden:
            punkte.append(neu)
        elif nummer == len(zustaende) - 1:
            punkte[-1] = neu

    index = {n: i for i, n in enumerate(variablen)}
    spalten = [index[n] for n in gelenke]

    if len(punkte) == 1:
        # Return trajectory with only the first waypoint
        erster = [zustaende[0][n] for n in gelenke]
        return [[0.0, erster, [0.0] * len(gelenke)]]

    try:
        pfad = _Pfad.erzeugen(punkte, path_tolerance)
    except TotgFehler as fehler:
        _melden("ERROR", str(fehler))
        raise TotgFehler(f"{fehler} Invalid path.") from None

    bahn = _Bahn.erzeugen(pfad, max_v, max_a, DEFAULT_TIMESTEP)

    # Compute sample count, resample
    dauer = bahn.dauer()
    anzahl = math.ceil(dauer / resample_dt)
    ergebnis = []
    gesamt = 0.0
    letzte = 0.0
    for nummer in range(anzahl + 1):
        zeit = min(dauer, nummer * resample_dt)
        lage = bahn.lage(zeit)
        tempo = bahn.geschwindigkeit(zeit)
        gesamt += zeit - letzte
        letzte = zeit
        ergebnis.append([_sekunden(gesamt),
                         [lage[i] for i in spalten],
                         [tempo[i] for i in spalten]])
    return ergebnis


def kopplungs_hinweis(modell):
    """Text, wenn die Eigenheit der Vorlage mit gekoppelten Gelenken greift.

    Grenzen gelten der Reihe nach fuer die ersten len(aktive) Variablen.
    Leer, wenn jede aktive Variable ihre eigene Grenze bekommt.
    """
    n = len(modell.aktive)
    paare = list(zip(modell.variablen[:n], modell.aktive))
    falsch = [(v, a) for v, a in paare if v != a]
    frei = [v for v in modell.variablen[n:] if v in modell.aktive]
    if not falsch and not frei:
        return ""
    teile = [f"{v} mit den Grenzen von {a}" for v, a in falsch]
    text = ("Gekoppelte Gelenke in der Gruppe: wie MoveIt 2.12.4 gelten die "
            "Grenzen der aktiven Gelenke der Reihe nach fuer die ersten "
            "Variablen -- " + ", ".join(teile))
    if frei:
        text += "; ohne Grenze: " + ", ".join(frei)
    return text + "."
