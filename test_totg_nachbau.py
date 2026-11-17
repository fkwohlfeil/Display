#!/usr/bin/env python3
"""Tests fuer totg_nachbau.py. Ohne ROS, ohne Tk, ohne NumPy.

    python3 test_totg_nachbau.py

Was TOTG rechnet, laesst sich an einer Geraden von Hand nachrechnen:
Trapezprofil mit der Grenze der langsamsten Achse. Das prueft der erste
Block. Die Faelle mit Ecken pruefen, was immer gelten muss -- Grenzen
eingehalten, Anfang und Ende getroffen, Abweichung an der Ecke hoechstens
path_tolerance. Der Abgleich mit Bahnen, die MoveIt selbst gerechnet hat,
steht in test_totg_nachbau_csv.py.
"""

import math
import unittest

import totg_nachbau as N


def urdf(gelenke, mimic=None, limits=None, typen=None):
    """Kette base - l1 - l2 ... mit einem Gelenk je Glied."""
    mimic = mimic or {}
    limits = limits or {}
    typen = typen or {}
    teile = ['<robot name="r">', '<link name="base"/>']
    eltern = "base"
    for nummer, name in enumerate(gelenke, start=1):
        kind = f"l{nummer}"
        teile.append(f'<link name="{kind}"/>')
        typ = typen.get(name, "revolute")
        teile.append(f'<joint name="{name}" type="{typ}">')
        teile.append(f'<parent link="{eltern}"/><child link="{kind}"/>')
        teile.append('<axis xyz="0 0 1"/>')
        if typ != "fixed":
            v = limits.get(name, 1.0)
            teile.append(f'<limit lower="-3" upper="3" effort="1" '
                         f'velocity="{v}"/>')
        if name in mimic:
            leit, faktor = mimic[name]
            teile.append(f'<mimic joint="{leit}" multiplier="{faktor}" '
                         f'offset="0"/>')
        teile.append('</joint>')
        eltern = kind
    teile.append('</robot>')
    return "".join(teile), eltern


def params(gelenke, v=None, a=None, mimic=None, typen=None, urdf_v=None):
    text, tip = urdf(gelenke, mimic, urdf_v, typen)
    srdf = (f'<robot name="r"><group name="g"><chain base_link="base" '
            f'tip_link="{tip}"/></group></robot>')
    grenzen = {}
    for name in gelenke:
        if (mimic and name in mimic) or (typen and typen.get(name) == "fixed"):
            continue
        grenzen[name] = {"has_velocity_limits": True,
                         "max_velocity": (v or {}).get(name, 1.0),
                         "has_acceleration_limits": True,
                         "max_acceleration": (a or {}).get(name, 2.0)}
    return {"robot_description": text, "robot_description_semantic": srdf,
            "robot_description_planning": {"joint_limits": grenzen}}


def rechnen(p, aktive, lagen, vs=1.0, as_=1.0, tol=0.1, dt=0.01):
    modell = N.Modell(p, "g")
    referenz = {n: 0.0 for n in modell.variablen}
    return modell, N.zeitparametrieren(modell, referenz, aktive, lagen, vs,
                                       as_, path_tolerance=tol,
                                       resample_dt=dt)


def trapez_dauer(weg, v, a):
    if weg >= v * v / a:
        return weg / v + v / a
    return 2.0 * math.sqrt(weg / a)


def gerade_dauer(start, ende, v, a):
    """Trapez entlang der Geraden im Gelenkraum.

    Die Grenzen gelten je Achse; entlang der Bahn werden sie durch den
    Anteil der Achse an der Richtung geteilt, und die strengste gewinnt --
    fuer Geschwindigkeit und Beschleunigung getrennt.
    """
    weg = [e - s for s, e in zip(start, ende)]
    laenge = math.sqrt(sum(w * w for w in weg))
    v_bahn = min(vi / abs(w / laenge) for vi, w in zip(v, weg) if w)
    a_bahn = min(ai / abs(w / laenge) for ai, w in zip(a, weg) if w)
    return trapez_dauer(laenge, v_bahn, a_bahn)


class Gerade(unittest.TestCase):
    """Eine Gerade: TOTG ist dort ein Trapezprofil, von Hand nachzurechnen."""

    def test_trapez_eine_achse(self):
        _m, punkte = rechnen(params(["j1"], {"j1": 1.0}, {"j1": 2.0}),
                             ["j1"], [[0.0], [2.0]])
        self.assertAlmostEqual(punkte[-1][0], trapez_dauer(2.0, 1.0, 2.0),
                               delta=1e-4)
        self.assertAlmostEqual(punkte[-1][1][0], 2.0, places=9)
        self.assertEqual(punkte[0][1], [0.0])

    def test_dreieck_eine_achse(self):
        # Zu kurz fuer die Hoechstgeschwindigkeit: Dreieck.
        _m, punkte = rechnen(params(["j1"], {"j1": 1.0}, {"j1": 2.0}),
                             ["j1"], [[0.0], [0.3]])
        self.assertAlmostEqual(punkte[-1][0], trapez_dauer(0.3, 1.0, 2.0),
                               delta=1e-4)

    def test_langsamste_achse_bestimmt(self):
        # j2 hat den halben Weg bei einem Zehntel der Geschwindigkeit: sie
        # bestimmt das Tempo, j1 die Beschleunigung (j2 beschleunigt dabei
        # nur mit 1 rad/s^2, die Haelfte von j1).
        _m, punkte = rechnen(params(["j1", "j2"], {"j1": 1.0, "j2": 0.1},
                                    {"j1": 2.0, "j2": 2.0}),
                             ["j1", "j2"], [[0.0, 0.0], [2.0, 1.0]])
        self.assertAlmostEqual(punkte[-1][0],
                               gerade_dauer([0, 0], [2, 1], [1.0, 0.1],
                                            [2.0, 2.0]), delta=1e-4)
        self.assertAlmostEqual(punkte[-1][0], 10.1, delta=1e-4)
        spitze = max(abs(p[2][1]) for p in punkte)
        self.assertLessEqual(spitze, 0.1 * (1.0 + 1e-6))
        self.assertGreater(spitze, 0.1 * (1.0 - 1e-3))

    def test_override_skaliert(self):
        p = params(["j1"], {"j1": 1.0}, {"j1": 2.0})
        _m, voll = rechnen(p, ["j1"], [[0.0], [2.0]])
        _m, halb = rechnen(p, ["j1"], [[0.0], [2.0]], vs=0.5, as_=0.25)
        self.assertAlmostEqual(halb[-1][0], trapez_dauer(2.0, 0.5, 0.5),
                               delta=1e-4)
        self.assertGreater(halb[-1][0], voll[-1][0])

    def test_takt_und_letzter_punkt(self):
        _m, punkte = rechnen(params(["j1"]), ["j1"], [[0.0], [2.0]], dt=0.05)
        zeiten = [p[0] for p in punkte]
        for a, b in zip(zeiten, zeiten[1:-1]):
            self.assertAlmostEqual(b - a, 0.05, places=8)
        self.assertLessEqual(zeiten[-1] - zeiten[-2], 0.05 + 1e-9)
        self.assertEqual(len(punkte), math.ceil(zeiten[-1] / 0.05) + 1)

    def test_zeit_auf_nanosekunden(self):
        # Duration::from_seconds schneidet ab, gelesen wird sec + ns * 1e-9.
        self.assertEqual(N._sekunden(1.2345678919), 1 + 234567891 * 1e-9)
        self.assertEqual(N._sekunden(0.0), 0.0)


class Ecken(unittest.TestCase):

    def setUp(self):
        self.p = params(["j1", "j2"], {"j1": 1.0, "j2": 1.0},
                        {"j1": 2.0, "j2": 2.0})
        self.lagen = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [2.0, 1.5]]

    def test_grenzen_und_enden(self):
        _m, punkte = rechnen(self.p, ["j1", "j2"], self.lagen, tol=0.05,
                             dt=0.002)
        self.assertEqual(punkte[0][1], [0.0, 0.0])
        for wert, soll in zip(punkte[-1][1], self.lagen[-1]):
            self.assertAlmostEqual(wert, soll, places=9)
        for _t, _q, tempi in punkte:
            for tempo in tempi:
                self.assertLessEqual(abs(tempo), 1.0 + 1e-6)
        # Beschleunigung aus den Lagen, zweite Differenzen: innerhalb der
        # Grenze, bis auf die Diskretisierung. Nicht aus den gemeldeten
        # Geschwindigkeiten -- die stammen wie in MoveIt vom Ende des
        # Integrationsschritts, nicht vom Abtastzeitpunkt.
        gleich = punkte[:-1]                     # der letzte Takt ist kuerzer
        for (_t0, q0, _), (_t1, q1, _), (_t2, q2, _) in zip(
                gleich, gleich[1:], gleich[2:]):
            for a, b, c in zip(q0, q1, q2):
                self.assertLessEqual(abs(a - 2.0 * b + c) / 0.002 ** 2,
                                     2.0 * 1.05)

    def test_ecke_hoechstens_um_toleranz(self):
        # Kleinster Abstand der Bahn zur Ecke (1, 0): <= path_tolerance.
        for toleranz in (0.01, 0.1, 0.3):
            _m, punkte = rechnen(self.p, ["j1", "j2"], self.lagen,
                                 tol=toleranz, dt=0.001)
            abstand = min(math.hypot(q[0] - 1.0, q[1] - 0.0)
                          for _t, q, _v in punkte)
            self.assertLessEqual(abstand, toleranz + 1e-6, toleranz)
            self.assertGreater(abstand, 0.0)

    def test_groessere_toleranz_ist_schneller(self):
        _m, eng = rechnen(self.p, ["j1", "j2"], self.lagen, tol=0.01)
        _m, weit = rechnen(self.p, ["j1", "j2"], self.lagen, tol=0.3)
        self.assertLess(weit[-1][0], eng[-1][0])

    def test_kehrtwende_ist_fehler(self):
        with self.assertRaises(N.TotgFehler) as fall:
            rechnen(self.p, ["j1", "j2"], [[0.0, 0.0], [1.0, 0.0],
                                           [0.0, 0.0]])
        self.assertIn("180 deg", str(fall.exception))

    def test_zu_dichte_punkte_fallen_weg(self):
        _m, mit = rechnen(self.p, ["j1", "j2"],
                          [[0.0, 0.0], [0.0005, 0.0], [1.0, 0.0]])
        _m, ohne = rechnen(self.p, ["j1", "j2"], [[0.0, 0.0], [1.0, 0.0]])
        self.assertEqual(mit, ohne)

    def test_ein_punkt_bleibt_einer(self):
        _m, punkte = rechnen(self.p, ["j1", "j2"],
                             [[0.5, 0.5], [0.5, 0.5005]])
        self.assertEqual(len(punkte), 1)


class Grenzen(unittest.TestCase):

    def test_fehlende_beschleunigung(self):
        p = params(["j1"])
        p["robot_description_planning"]["joint_limits"]["j1"][
            "has_acceleration_limits"] = False
        with self.assertRaises(N.TotgFehler) as fall:
            rechnen(p, ["j1"], [[0.0], [1.0]])
        self.assertIn("No acceleration limit", str(fall.exception))

    def test_geschwindigkeit_aus_urdf(self):
        # Ohne Eintrag in joint_limits gilt die URDF, wie im RobotModel.
        p = params(["j1"], urdf_v={"j1": 0.5})
        eintrag = p["robot_description_planning"]["joint_limits"]["j1"]
        del eintrag["has_velocity_limits"], eintrag["max_velocity"]
        _m, punkte = rechnen(p, ["j1"], [[0.0], [2.0]])
        self.assertAlmostEqual(punkte[-1][0], trapez_dauer(2.0, 0.5, 2.0),
                               delta=1e-4)

    def test_aus_heisst_aus(self):
        # has_velocity_limits false hebt auch die URDF-Grenze auf.
        p = params(["j1"])
        p["robot_description_planning"]["joint_limits"]["j1"][
            "has_velocity_limits"] = False
        with self.assertRaises(N.TotgFehler) as fall:
            rechnen(p, ["j1"], [[0.0], [1.0]])
        self.assertIn("No velocity limit", str(fall.exception))

    def test_ungueltiger_override_wird_eins(self):
        p = params(["j1"])
        _m, voll = rechnen(p, ["j1"], [[0.0], [2.0]])
        _m, falsch = rechnen(p, ["j1"], [[0.0], [2.0]], vs=1.5, as_=0.0)
        self.assertEqual(voll, falsch)


class Gruppe(unittest.TestCase):

    def test_kette_von_basis_zu_tip(self):
        p = params(["a", "z", "fest", "m"], typen={"fest": "fixed"},
                   mimic={"m": ("a", -1.0)})
        modell = N.Modell(p, "g")
        self.assertEqual(modell.variablen, ["a", "z", "m"])
        self.assertEqual(modell.aktive, ["a", "z"])

    def test_unbekannte_gruppe(self):
        with self.assertRaises(N.TotgFehler):
            N.Modell(params(["j1"]), "andere")

    def test_gekoppelt_folgt_dem_leitgelenk(self):
        p = params(["j1", "j2"], mimic={"j2": ("j1", -2.0)})
        modell = N.Modell(p, "g")
        zustand = modell.zustand({"j1": 0.0, "j2": 5.0}, ["j1"], [0.25])
        self.assertEqual(zustand, {"j1": 0.25, "j2": -0.5})


class Kopplung(unittest.TestCase):
    """Die Eigenheit von MoveIt 2.12.4 mit gekoppelten Gelenken.

    Kette j1, j2 (gekoppelt an j1), j3. Die Grenzen [j1, j3] gelten fuer
    die Variablen [j1, j2]; j3 ist frei. Der Nachbau rechnet so, weil MoveIt
    so rechnet -- dieser Test haelt fest, dass es so bleibt.
    """

    def setUp(self):
        self.p = params(["j1", "j2", "j3"], {"j1": 1.0, "j3": 0.1},
                        {"j1": 2.0, "j3": 2.0}, mimic={"j2": ("j1", -1.0)})

    def test_hinweis(self):
        text = N.kopplungs_hinweis(N.Modell(self.p, "g"))
        self.assertIn("j2 mit den Grenzen von j3", text)
        self.assertIn("ohne Grenze: j3", text)
        self.assertEqual(N.kopplungs_hinweis(N.Modell(params(["j1"]), "g")),
                         "")

    def test_letzte_achse_unbegrenzt(self):
        # j1 faehrt 0.1, j3 faehrt 1.0. Richtig waere j3 mit 0.1 rad/s,
        # also rund 10 s. Wie MoveIt 2.12.4: j2 traegt die 0.1 rad/s von j3,
        # und j3 laeuft mit dem Zehnfachen seiner Grenze.
        _m, punkte = rechnen(self.p, ["j1", "j3"],
                             [[0.0, 0.0], [0.1, 1.0]])
        self.assertLess(punkte[-1][0], 2.0)
        spitze_j3 = max(abs(p[2][1]) for p in punkte)
        self.assertGreater(spitze_j3, 0.5)


class Abwickeln(unittest.TestCase):

    def test_endlosgelenk_nimmt_den_kurzen_weg(self):
        p = params(["j1"], typen={"j1": "continuous"})
        modell = N.Modell(p, "g")
        zustaende = [{"j1": 3.0}, {"j1": -3.0}]
        N._abwickeln(zustaende, modell.endlos)
        self.assertAlmostEqual(zustaende[1]["j1"], -3.0 + 2.0 * math.pi)

    def test_erster_wert_normiert(self):
        zustaende = [{"j1": 4.0}]
        N._abwickeln(zustaende, ["j1"])
        self.assertAlmostEqual(zustaende[0]["j1"], 4.0 - 2.0 * math.pi)


class Teilen(unittest.TestCase):

    def test_wie_cpp(self):
        self.assertEqual(N._teilen(1.0, 0.0), math.inf)
        self.assertEqual(N._teilen(-1.0, 0.0), -math.inf)
        self.assertEqual(N._teilen(1.0, -0.0), -math.inf)
        self.assertTrue(math.isnan(N._teilen(0.0, 0.0)))
        self.assertEqual(N._teilen(3.0, 2.0), 1.5)


if __name__ == "__main__":
    unittest.main(verbosity=1)
