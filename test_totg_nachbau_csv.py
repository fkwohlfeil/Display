#!/usr/bin/env python3
"""totg_nachbau gegen Bahnen, die MoveIt 2.12.4 selbst gerechnet hat.

    python3 test_totg_nachbau_csv.py

Ohne ROS, ohne Tk, ohne NumPy. Gelesen werden TOTG-Bahnen aus
TCP_Fahrten/, gerechnet unter Jazzy mit moveit_py (Kopfzeile
#moveit_version 2.12.4). Der Nachbau rechnet dieselben Abschnitte noch
einmal und muss Punkt fuer Punkt dasselbe liefern: gleiche Zahl von
Stuetzpunkten je Abschnitt, gleiche Lagen, gleiche Zeiten.

Woher die Eingabe kommt

    Die CSV traegt die Ausgabe, nicht die Eingabe. Die Wegpunkte stehen
    aber in plan_totg_iso_r_0.csv: dort ist jeder Radius 0, jeder Punkt
    ein Genauhalt, und das Ende jedes Abschnitts ist der Wegpunkt selbst.
    Die anderen Dateien fahren dieselbe Liste (gleiche Punktnamen) mit
    anderen Radien, Toleranzen, Takten oder einem anderen Start; ihr Start
    ist ihre erste Zeile. Die Abschnitte entstehen wie in der GUI mit
    totg_folge.abschnitte aus den Radien der #punkt-Zeilen.

    Jeder Lauf hat seine Achsziele neu per IK aufgeloest, und das ergibt
    nicht bis in die letzte Stelle dieselben Werte (bei N7 bis 3e-4 Grad).
    Wo ein Abschnitt in einem Wegpunkt endet, steht dieser deshalb aus der
    Datei selbst; nur die verschliffenen Punkte im Inneren kommen aus der
    Genauhalt-Datei. Den ersten Punkt eines weiteren Abschnitts fuehrt die
    CSV nicht (verketten laesst ihn weg), er wird nicht verglichen.

    Die Achsgrenzen stehen nicht in der Datei. Gemessen an den Bahnen sind
    es die Vorgaben der GUI fuer dieses Modell: 1 rad/s und 2 rad/s^2 je
    Achse. joint6 ist an joint5 gekoppelt (Faktor -1) und liegt vor joint7
    -- genau der Fall, in dem MoveIt 2.12.4 die Grenzen verschiebt.

Wie genau

    Die CSV fuehrt Grad mit sechs Nachkommastellen und Sekunden mit vier.
    Die Wegpunkte sind damit selbst um bis zu 5e-7 Grad gerundet. Erlaubt
    sind deshalb 2e-5 Grad in der Lage und 1.5e-4 s in der Zeit (Differenz
    zweier auf 1e-4 gerundeter Zeiten); tatsaechlich liegen die Bahnen bei
    etwa 1e-6 Grad.
"""

import csv
import math
import os
import unittest

import totg_folge
import totg_nachbau as N
from test_totg_nachbau import params

HIER = os.path.dirname(os.path.abspath(__file__))
ORDNER = os.path.join(HIER, "TCP_Fahrten")
GENAUHALT = "plan_totg_iso_r_0.csv"
VERSCHLIFFEN = ("plan_totg_iso_angepasste_r.csv",
                "plan_totg_iso_r_0_tolerance_0.01.csv",
                "plan_totg_iso_r_0_tolerance_0.001.csv",
                "plan_totg_radius_0.05.csv",
                "plan_totg_angepasste_r_dt_1ms.csv")

GRAD_TOLERANZ = 2e-5
ZEIT_TOLERANZ = 1.5e-4


def lesen(name):
    with open(os.path.join(ORDNER, name), encoding="utf-8") as datei:
        zeilen = list(csv.reader(datei, delimiter=";"))
    meta = {z[0]: z[1:] for z in zeilen if z and z[0].startswith("#")}
    punkte = [(z[1], float(z[3])) for z in zeilen if z and z[0] == "#punkt"]
    daten = [z for z in zeilen if z and not z[0].startswith("#")]
    kopf = daten[0]
    werte = [[float(x) for x in z] for z in daten[1:] if z]
    spalten = [i for i, h in enumerate(kopf)
               if h.startswith("joint") and h.endswith("_deg")]
    namen = [kopf[i][:-4] for i in spalten]
    zeiten = [w[0] for w in werte]
    lagen = [[math.radians(w[i]) for i in spalten] for w in werte]
    return meta, punkte, namen, zeiten, lagen


def abschnitte_der_datei(meta):
    """(erste, letzte Zeile) je Abschnitt, aus #teilbahnen wie verketten."""
    grenzen, i = [], 0
    for k, n in enumerate(int(x) for x in meta["#teilbahnen"][0].split(",")):
        a, e = (0, n - 1) if k == 0 else (i - 1, i - 1 + n)
        grenzen.append((a, e))
        i = e + 1
    return grenzen


@unittest.skipUnless(os.path.isfile(os.path.join(ORDNER, GENAUHALT)),
                     f"{GENAUHALT} fehlt")
class GegenMoveIt(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        meta, punkte, namen, _t, lagen = lesen(GENAUHALT)
        enden = [e for _a, e in abschnitte_der_datei(meta)]
        cls.namen = namen
        cls.wegpunkte = [lagen[e] for e in enden]
        cls.punktnamen = [n for n, _r in punkte]
        assert len(cls.wegpunkte) == len(cls.punktnamen)
        p = params(namen, {n: 1.0 for n in namen}, {n: 2.0 for n in namen},
                   mimic={"joint6": ("joint5", -1.0)})
        cls.modell = N.Modell(p, "g")

    def vergleichen(self, name):
        meta, punkte, namen, zeiten, lagen = lesen(name)
        self.assertEqual(meta["#moveit_version"][0], "2.12.4")
        self.assertEqual(namen, self.namen)
        self.assertEqual([n for n, _r in punkte], self.punktnamen)
        wegpunkte = [lagen[0]] + [list(w) for w in self.wegpunkte]
        radien = [r for _n, r in punkte]
        halte = [i + 1 for i, r in enumerate(radien[:-1]) if r == 0.0]
        grenzen, _umkehr = totg_folge.abschnitte(wegpunkte, halte)
        soll = abschnitte_der_datei(meta)
        self.assertEqual(len(grenzen) - 1, len(soll))
        # Wegpunkte an Abschnittsenden aus dieser Datei (eigene IK-Loesung).
        for (_a, e), (sa, se) in zip(zip(grenzen, grenzen[1:]), soll):
            if se > sa:
                wegpunkte[e] = lagen[se]

        modell = self.modell
        spalten = [namen.index(n) for n in modell.aktive]
        toleranz = float(meta["#path_tolerance"][0])
        takt = float(meta["#resample_dt"][0])
        min_winkel = float(meta["#min_angle_change"][0])
        vs = float(meta["#override_v"][0]) / 100.0
        as_ = float(meta["#override_a"][0]) / 100.0
        dauer = 0.0
        for nummer, ((a, e), (sa, se)) in enumerate(
                zip(zip(grenzen, grenzen[1:]), soll)):
            start = dict(zip(namen, wegpunkte[a]))
            abschnitt = [[w[i] for i in spalten] for w in wegpunkte[a:e + 1]]
            ergebnis = N.zeitparametrieren(modell, start, modell.aktive,
                                           abschnitt, vs, as_, toleranz,
                                           takt, min_winkel)
            self.assertEqual(len(ergebnis), se - sa + 1,
                             f"{name}: Abschnitt bis Wegpunkt {e}")
            paare = list(zip(ergebnis, range(sa, se + 1)))
            if nummer > 0:
                paare = paare[1:]           # steht nicht in der CSV
            for (zeit, lage, _v), zeile in paare:
                self.assertLessEqual(abs(zeit - (zeiten[zeile] - zeiten[sa])),
                                     ZEIT_TOLERANZ)
                for wert, i in zip(lage, spalten):
                    self.assertLessEqual(
                        abs(math.degrees(wert - lagen[zeile][i])),
                        GRAD_TOLERANZ, f"{name}, Zeile {zeile}")
            dauer += ergebnis[-1][0]
        self.assertAlmostEqual(dauer, float(meta["#dauer_s"][0]), delta=1e-5)

    def test_genauhalt(self):
        self.vergleichen(GENAUHALT)

    def test_verschliffen(self):
        for name in VERSCHLIFFEN:
            if os.path.isfile(os.path.join(ORDNER, name)):
                with self.subTest(datei=name):
                    self.vergleichen(name)


if __name__ == "__main__":
    unittest.main(verbosity=2)
