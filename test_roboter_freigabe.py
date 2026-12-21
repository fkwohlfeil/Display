#!/usr/bin/env python3
"""Sperrlogik des Fensters 'Echter Roboter' (seit 2.6).

    python3 test_roboter_freigabe.py

Ohne Tk und ohne ROS.
"""

import unittest

import roboter_freigabe as rf


def verbunden():
    f = rf.Freigabe()
    assert f.modus_setzen(rf.MODUS_ECHT)
    assert f.verbinden()
    return f


def bereit():
    f = verbunden()
    assert f.pruefen() and f.vorschau_zeigen() and f.bestaetigen()
    return f


class Grundstellung(unittest.TestCase):

    def test_simulation(self):
        f = rf.Freigabe()
        frei = f.freigaben()
        self.assertEqual(set(frei), set(rf.ELEMENTE))
        self.assertTrue(frei["modus"])
        for name in ("verbinden", "trennen", "verbindung", "auftrag",
                     "pruefen", "vorschau", "bestaetigen", "fahren",
                     "stopp", "aufzeichnen", "export", "ist_werte",
                     "controller"):
            self.assertFalse(frei[name], name)
        for weg, *_ in rf.SIM_WEGE:
            self.assertTrue(f.sim_weg_frei(weg))

    def test_echt_unverbunden(self):
        f = rf.Freigabe()
        self.assertTrue(f.modus_setzen(rf.MODUS_ECHT))
        frei = f.freigaben()
        self.assertTrue(frei["verbinden"] and frei["verbindung"])
        self.assertTrue(frei["auftrag"] and frei["aufzeichnen"])
        self.assertFalse(frei["pruefen"] or frei["ist_werte"])
        for weg, *_ in rf.SIM_WEGE:
            self.assertFalse(f.sim_weg_frei(weg))

    def test_unbekannter_modus(self):
        self.assertFalse(rf.Freigabe().modus_setzen("irgendwas"))


class Ablauf(unittest.TestCase):

    def test_stufen_der_reihe_nach(self):
        f = verbunden()
        self.assertFalse(f.vorschau_zeigen())
        self.assertFalse(f.bestaetigen())
        self.assertFalse(f.fahren())
        self.assertTrue(f.pruefen())
        self.assertFalse(f.bestaetigen())
        self.assertTrue(f.vorschau_zeigen())
        self.assertFalse(f.fahren())
        self.assertTrue(f.bestaetigen())
        self.assertTrue(f.fahren())

    def test_waehrend_der_fahrt_nur_stopp(self):
        f = bereit()
        f.fahren()
        frei = f.freigaben()
        self.assertEqual([k for k, v in frei.items() if v],
                         ["stopp", "ist_werte"])
        self.assertFalse(f.trennen())
        self.assertFalse(f.modus_setzen(rf.MODUS_SIM))

    def test_stopp_setzt_auftrag_zurueck(self):
        f = bereit()
        f.fahren()
        self.assertTrue(f.stoppen())
        self.assertFalse(f.faehrt)
        self.assertFalse(f.geprueft or f.vorschau or f.bestaetigt)
        self.assertTrue(f.aufzeichnung)
        self.assertTrue(f.freigaben()["export"])
        self.assertTrue(f.freigaben()["pruefen"])

    def test_ohne_aufzeichnen_kein_export(self):
        f = bereit()
        self.assertTrue(f.aufzeichnen_setzen(False))
        f.fahren()
        f.stoppen()
        self.assertFalse(f.freigaben()["export"])

    def test_auftrag_geaendert(self):
        f = bereit()
        self.assertTrue(f.auftrag_geaendert())
        self.assertFalse(f.freigaben()["fahren"])
        self.assertFalse(f.freigaben()["vorschau"])

    def test_trennen(self):
        f = bereit()
        self.assertFalse(f.freigaben()["modus"])
        self.assertFalse(f.freigaben()["verbindung"])
        self.assertTrue(f.trennen())
        self.assertFalse(f.bestaetigt)
        self.assertTrue(f.freigaben()["modus"])
        self.assertTrue(f.modus_setzen(rf.MODUS_SIM))

    def test_extern_sperrt_nur_fahren(self):
        f = bereit()
        frei = f.freigaben("STOP im Hauptfenster")
        self.assertFalse(frei["fahren"])
        self.assertTrue(frei["pruefen"] and frei["trennen"])
        self.assertFalse(f.fahren("STOP im Hauptfenster"))
        self.assertIn("STOP", f.hinweis("STOP im Hauptfenster"))
        self.assertTrue(f.fahren())

    def test_stopp_ohne_fahrt(self):
        self.assertFalse(verbunden().stoppen())


class Verbindungsaufbau(unittest.TestCase):
    """Zwischen 'nicht verbunden' und 'verbunden' liegt 'verbindet'."""

    def test_aufbau_sperrt_wie_verbunden(self):
        f = rf.Freigabe()
        f.modus_setzen(rf.MODUS_ECHT)
        self.assertTrue(f.verbindung_beginnen())
        frei = f.freigaben()
        self.assertTrue(f.verbindet and not f.verbunden)
        self.assertFalse(frei["modus"] or frei["verbinden"]
                         or frei["verbindung"])
        self.assertTrue(frei["trennen"])
        # Noch nichts vom Auftrag: der Roboter ist nicht da.
        self.assertFalse(frei["pruefen"] or frei["fahren"]
                         or frei["controller"] or frei["ist_werte"])
        self.assertFalse(f.verbindung_beginnen())
        self.assertFalse(f.modus_setzen(rf.MODUS_SIM))

    def test_aufbau_fertig(self):
        f = rf.Freigabe()
        f.modus_setzen(rf.MODUS_ECHT)
        f.verbindung_beginnen()
        self.assertTrue(f.verbinden())
        self.assertTrue(f.verbunden and not f.verbindet)
        self.assertTrue(f.freigaben()["pruefen"])
        self.assertTrue(f.freigaben()["controller"])

    def test_aufbau_scheitert_oder_wird_abgebrochen(self):
        f = rf.Freigabe()
        f.modus_setzen(rf.MODUS_ECHT)
        f.verbindung_beginnen()
        self.assertTrue(f.trennen())
        self.assertFalse(f.verbindet or f.verbunden)
        self.assertTrue(f.freigaben()["verbinden"])
        self.assertTrue(f.modus_setzen(rf.MODUS_SIM))

    def test_beginnen_nur_im_echten_modus(self):
        self.assertFalse(rf.Freigabe().verbindung_beginnen())

    def test_verbinden_ohne_beginnen_bleibt_moeglich(self):
        self.assertTrue(verbunden().verbunden)
        self.assertFalse(verbunden().verbinden())

    def test_controller_nur_im_stand(self):
        f = bereit()
        self.assertTrue(f.freigaben()["controller"])
        f.fahren()
        self.assertFalse(f.freigaben()["controller"])

    def test_aufbau_setzt_auftrag_zurueck(self):
        f = bereit()
        f.trennen()
        f.verbindung_beginnen()
        self.assertFalse(f.geprueft or f.vorschau or f.bestaetigt)


class Verlust(unittest.TestCase):
    """Reisst die Verbindung ab, ist alles zurueck -- auch mitten in der
    Fahrt."""

    def test_verloren_im_stand(self):
        f = bereit()
        self.assertTrue(f.verbindung_verloren())
        self.assertFalse(f.verbunden or f.geprueft or f.bestaetigt)
        self.assertTrue(f.freigaben()["verbinden"])
        self.assertTrue(f.freigaben()["modus"])

    def test_verloren_waehrend_der_fahrt(self):
        f = bereit()
        f.fahren()
        self.assertTrue(f.verbindung_verloren())
        self.assertFalse(f.faehrt or f.verbunden)
        self.assertTrue(f.aufzeichnung)            # was kam, bleibt exportierbar
        self.assertTrue(f.freigaben()["export"])
        self.assertFalse(f.freigaben()["stopp"])

    def test_verloren_ohne_aufzeichnen(self):
        f = bereit()
        f.aufzeichnen_setzen(False)
        f.fahren()
        f.verbindung_verloren()
        self.assertFalse(f.aufzeichnung)

    def test_verloren_im_aufbau(self):
        f = rf.Freigabe()
        f.modus_setzen(rf.MODUS_ECHT)
        f.verbindung_beginnen()
        self.assertTrue(f.verbindung_verloren())
        self.assertFalse(f.verbindet)

    def test_verloren_ohne_verbindung(self):
        self.assertFalse(rf.Freigabe().verbindung_verloren())


class Texte(unittest.TestCase):

    def test_aufbau_hat_eigenen_text(self):
        f = rf.Freigabe()
        f.modus_setzen(rf.MODUS_ECHT)
        vorher = (f.zustand_text(), f.hinweis())
        f.verbindung_beginnen()
        self.assertNotEqual((f.zustand_text(), f.hinweis()), vorher)
        self.assertIn("verbindet", f.zustand_text())

    def test_hinweis_je_stufe(self):
        f = rf.Freigabe()
        texte = [f.hinweis()]
        f.modus_setzen(rf.MODUS_ECHT)
        texte.append(f.hinweis())
        f.verbinden()
        for schritt in (f.pruefen, f.vorschau_zeigen, f.bestaetigen,
                        f.fahren):
            texte.append(f.hinweis())
            schritt()
        texte.append(f.hinweis())
        self.assertEqual(len(set(texte)), len(texte))

    def test_schritte(self):
        self.assertEqual([k for k, _ in rf.SCHRITTE],
                         ["pruefen", "vorschau", "bestaetigen", "fahren"])
        f = bereit()
        self.assertTrue(all(f.erledigt(k) for k, _ in rf.SCHRITTE[:3]))
        self.assertFalse(f.erledigt("fahren"))


if __name__ == "__main__":
    unittest.main()
