//! Geometrischer Pfad q(s) eines Abschnitts im Gelenkraum. [EIGEN]
//!
//! Zwischen zwei Wegpunkten liegt eine Gerade. An jedem inneren Wegpunkt
//! wird mit einem Bogen ueberschliffen: einer Bezier-Kurve 7. Grades, deren
//! Kontrollpunkte auf den beiden Nachbargeraden liegen,
//!
//!     B_k = P - (3-k) r/3 d1   (k = 0..3),
//!     B_k = P + (k-4) r/3 d2   (k = 4..7),
//!
//! mit den Einheitsrichtungen d1 (herein) und d2 (heraus) und der Laenge r
//! auf jeder Geraden. Der Bogen bekommt den Bahnparameter-Abschnitt 7r/3.
//! Dann gilt an beiden Enden dq/ds = d, d2q/ds2 = 0 und d3q/ds3 = 0 -- genau
//! die Werte der Geraden. Der Pfad ist damit C3-stetig: der Ruck einer
//! Bahn q(s(t)) bleibt beschraenkt, was TOPP3 und COPP3 voraussetzen. Ein
//! Kreisbogen wie bei TOTG genuegt dafuer nicht (Kruemmungssprung, also ein
//! Sprung in d2q/ds2 am Uebergang).
//!
//! Wie bei TOTG ist die Toleranz eine Laenge im Gelenkraum: die groesste
//! Abweichung des Bogens vom Wegpunkt. Sie liegt in der Bogenmitte,
//!
//!     |B(1/2) - P| = 38/384 * r * |d2 - d1|,
//!
//! daraus folgt r. Ist r laenger als die halbe kuerzere Nachbarstrecke, wird
//! gekappt (sonst ueberlappten sich zwei Boegen); die Antwort nennt dann die
//! tatsaechliche Abweichung. Der Bogen liegt in der konvexen Huelle seiner
//! Kontrollpunkte, also auf der Innenseite der Ecke und -- wenn die
//! Wegpunkte in den Positionsgrenzen liegen -- ebenfalls darin.
//!
//! Der Bahnparameter s ist auf den Geraden die Bogenlaenge im Gelenkraum
//! (rad bzw. m, gemischt wie bei TOTG), im Bogen nur naeherungsweise.

/// Abweichung der Bogenmitte vom Wegpunkt je r und |d2 - d1|.
pub const MITTE_FAKTOR: f64 = 38.0 / 384.0;

/// Kuerzeste zulaessige Strecke zwischen zwei Wegpunkten (Euklid-Norm).
pub const MIN_STRECKE: f64 = 1e-9;

/// Unter diesem |d1 + d2| gilt eine Ecke als Umkehr (Wendung um 180 Grad).
/// Dort ist kein Bogen moeglich; der Abschnitt muss dort enden.
pub const UMKEHR_SCHWELLE: f64 = 1e-6;

/// Angaben zu einer ueberschliffenen Ecke, fuer die Antwort.
pub struct Ecke {
    /// Index des Wegpunkts im Abschnitt.
    pub index: usize,
    /// Verlangte groesste Abweichung (rad).
    pub toleranz: f64,
    /// Tatsaechliche Abweichung der Bogenmitte vom Wegpunkt (rad).
    pub abweichung: f64,
    /// Laenge r auf jeder Nachbargeraden.
    pub r: f64,
    /// Knickwinkel der Polylinie am Wegpunkt (rad, 0 = gerade weiter).
    pub knick: f64,
    /// r wurde auf die halbe kuerzere Nachbarstrecke begrenzt.
    pub gekappt: bool,
}

enum Stueck {
    Gerade { p0: Vec<f64>, d: Vec<f64> },
    Bogen { k: [Vec<f64>; 8] },
}

/// Pfad eines Abschnitts. s laeuft von 0 bis `laenge`.
pub struct Bahn {
    pub dim: usize,
    /// (Anfang in s, Laenge in s, Stueck)
    stuecke: Vec<(f64, f64, Stueck)>,
    pub laenge: f64,
    pub ecken: Vec<Ecke>,
    anfang: Vec<f64>,
    ende: Vec<f64>,
}

fn differenz(a: &[f64], b: &[f64]) -> Vec<f64> {
    a.iter().zip(b).map(|(x, y)| x - y).collect()
}

fn summe(a: &[f64], b: &[f64]) -> Vec<f64> {
    a.iter().zip(b).map(|(x, y)| x + y).collect()
}

fn betrag(a: &[f64]) -> f64 {
    a.iter().map(|x| x * x).sum::<f64>().sqrt()
}

fn plus_vielfaches(p: &[f64], f: f64, d: &[f64]) -> Vec<f64> {
    p.iter().zip(d).map(|(x, y)| x + f * y).collect()
}

fn binomial(n: usize, k: usize) -> f64 {
    let mut c = 1.0;
    for i in 0..k {
        c = c * (n - i) as f64 / (i + 1) as f64;
    }
    c
}

impl Bahn {
    /// Pfad durch `punkte` (mindestens zwei, alle gleich lang). An jedem
    /// inneren Punkt i wird mit `toleranz[i]` (> 0) ueberschliffen; erster
    /// und letzter Wert werden nicht gelesen. `namen` dienen nur den
    /// Meldungen.
    pub fn neu(punkte: &[Vec<f64>], toleranz: &[f64], namen: &[String]) -> Result<Bahn, String> {
        let m = punkte.len();
        if m < 2 {
            return Err("ein Abschnitt braucht mindestens zwei Wegpunkte".into());
        }
        if toleranz.len() != m || namen.len() != m {
            return Err("Toleranzen und Namen passen nicht zu den Wegpunkten".into());
        }
        let dim = punkte[0].len();
        if dim == 0 || punkte.iter().any(|p| p.len() != dim) {
            return Err("Wegpunkte haben verschiedene Laengen".into());
        }

        let mut richtung = Vec::with_capacity(m - 1);
        let mut strecke = Vec::with_capacity(m - 1);
        for i in 0..m - 1 {
            let v = differenz(&punkte[i + 1], &punkte[i]);
            let l = betrag(&v);
            if !(l > MIN_STRECKE) {
                return Err(format!(
                    "Wegpunkte {} und {} fallen zusammen (Abstand {:.3e}); doppelte Punkte vorher entfernen",
                    namen[i],
                    namen[i + 1],
                    l
                ));
            }
            richtung.push(v.iter().map(|x| x / l).collect::<Vec<f64>>());
            strecke.push(l);
        }

        let mut r = vec![0.0; m];
        let mut ecken = Vec::new();
        for i in 1..m - 1 {
            let (d1, d2) = (&richtung[i - 1], &richtung[i]);
            if betrag(&summe(d1, d2)) < UMKEHR_SCHWELLE {
                return Err(format!(
                    "Umkehr am Wegpunkt {}: dort ist kein Ueberschleifen moeglich, der Abschnitt muss dort enden",
                    namen[i]
                ));
            }
            let tol = toleranz[i];
            if !(tol > 0.0) || !tol.is_finite() {
                return Err(format!(
                    "Wegpunkt {} liegt innerhalb eines Abschnitts, hat aber kein Ueberschleifen (Toleranz {tol}); \
                     mit Genauhalt muss dort ein Abschnitt enden",
                    namen[i]
                ));
            }
            let sprung = betrag(&differenz(d2, d1)); // = 2 sin(knick/2)
            let knick = 2.0 * (0.5 * sprung).min(1.0).asin();
            let r_wunsch = if sprung > 1e-15 { tol / (MITTE_FAKTOR * sprung) } else { f64::INFINITY };
            let r_grenze = 0.5 * strecke[i - 1].min(strecke[i]);
            let gekappt = r_wunsch > r_grenze;
            r[i] = r_wunsch.min(r_grenze);
            ecken.push(Ecke {
                index: i,
                toleranz: tol,
                abweichung: MITTE_FAKTOR * r[i] * sprung,
                r: r[i],
                knick,
                gekappt,
            });
        }

        let mut stuecke = Vec::new();
        let mut s = 0.0;
        for i in 0..m - 1 {
            let gerade = strecke[i] - r[i] - r[i + 1];
            if gerade > 0.0 {
                let p0 = plus_vielfaches(&punkte[i], r[i], &richtung[i]);
                stuecke.push((s, gerade, Stueck::Gerade { p0, d: richtung[i].clone() }));
                s += gerade;
            }
            if i + 1 < m - 1 {
                let p = &punkte[i + 1];
                let ri = r[i + 1];
                let (d1, d2) = (&richtung[i], &richtung[i + 1]);
                let k: [Vec<f64>; 8] = std::array::from_fn(|j| {
                    if j <= 3 {
                        plus_vielfaches(p, -((3 - j) as f64) * ri / 3.0, d1)
                    } else {
                        plus_vielfaches(p, ((j - 4) as f64) * ri / 3.0, d2)
                    }
                });
                let laenge = 7.0 * ri / 3.0;
                stuecke.push((s, laenge, Stueck::Bogen { k }));
                s += laenge;
            }
        }
        Ok(Bahn {
            dim,
            stuecke,
            laenge: s,
            ecken,
            anfang: punkte[0].clone(),
            ende: punkte[m - 1].clone(),
        })
    }

    /// Lage der Boegen im Bahnparameter: (Anfang, Laenge) je Bogen.
    pub fn boegen(&self) -> Vec<(f64, f64)> {
        self.stuecke
            .iter()
            .filter(|(_, _, st)| matches!(st, Stueck::Bogen { .. }))
            .map(|(s0, l, _)| (*s0, *l))
            .collect()
    }

    /// q, dq/ds, d2q/ds2 und d3q/ds3 an der Stelle s. Ausserhalb von
    /// [0, laenge] wird auf den Rand geklemmt. An den Raendern kommen die
    /// Wegpunkte exakt heraus (nicht nur bis auf Rundung).
    pub fn werte(&self, s: f64, q: &mut [f64], dq: &mut [f64], ddq: &mut [f64], dddq: &mut [f64]) {
        let s = s.clamp(0.0, self.laenge);
        let nr = match self
            .stuecke
            .binary_search_by(|(a, _, _)| a.partial_cmp(&s).unwrap_or(std::cmp::Ordering::Less))
        {
            Ok(i) => i,
            Err(0) => 0,
            Err(i) => i - 1,
        };
        let (s0, laenge, _) = &self.stuecke[nr];
        let sigma = (s - s0).clamp(0.0, *laenge);
        self.im_stueck(nr, sigma, q, dq, ddq, dddq);
        if s <= 0.0 {
            q.copy_from_slice(&self.anfang);
        } else if s >= self.laenge {
            q.copy_from_slice(&self.ende);
        }
    }

    /// Werte im Stueck `nr` an der lokalen Stelle sigma in [0, Laenge].
    fn im_stueck(&self, nr: usize, sigma: f64, q: &mut [f64], dq: &mut [f64], ddq: &mut [f64], dddq: &mut [f64]) {
        let (_, laenge, stueck) = &self.stuecke[nr];
        match stueck {
            Stueck::Gerade { p0, d } => {
                for j in 0..self.dim {
                    q[j] = p0[j] + sigma * d[j];
                    dq[j] = d[j];
                    ddq[j] = 0.0;
                    dddq[j] = 0.0;
                }
            }
            Stueck::Bogen { k } => {
                let u = sigma / laenge;
                let v = 1.0 - u;
                let bern = |n: usize, i: usize| binomial(n, i) * u.powi(i as i32) * v.powi((n - i) as i32);
                let b7: [f64; 8] = std::array::from_fn(|i| bern(7, i));
                let b6: [f64; 7] = std::array::from_fn(|i| bern(6, i));
                let b5: [f64; 6] = std::array::from_fn(|i| bern(5, i));
                let b4: [f64; 5] = std::array::from_fn(|i| bern(4, i));
                let (l1, l2, l3) = (*laenge, laenge * laenge, laenge * laenge * laenge);
                for j in 0..self.dim {
                    let p: [f64; 8] = std::array::from_fn(|i| k[i][j]);
                    let e1: [f64; 7] = std::array::from_fn(|i| p[i + 1] - p[i]);
                    let e2: [f64; 6] = std::array::from_fn(|i| e1[i + 1] - e1[i]);
                    let e3: [f64; 5] = std::array::from_fn(|i| e2[i + 1] - e2[i]);
                    q[j] = (0..8).map(|i| b7[i] * p[i]).sum();
                    dq[j] = 7.0 * (0..7).map(|i| b6[i] * e1[i]).sum::<f64>() / l1;
                    ddq[j] = 42.0 * (0..6).map(|i| b5[i] * e2[i]).sum::<f64>() / l2;
                    dddq[j] = 210.0 * (0..5).map(|i| b4[i] * e3[i]).sum::<f64>() / l3;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn namen(n: usize) -> Vec<String> {
        (0..n).map(|i| format!("P{i}")).collect()
    }

    fn auswerten(b: &Bahn, s: f64) -> [Vec<f64>; 4] {
        let mut w: [Vec<f64>; 4] = std::array::from_fn(|_| vec![0.0; b.dim]);
        let [q, dq, ddq, dddq] = &mut w;
        b.werte(s, q, dq, ddq, dddq);
        w
    }

    fn beispiel() -> Bahn {
        let p = vec![
            vec![0.0, -1.2, 1.4],
            vec![0.6, -1.0, 1.2],
            vec![1.1, -1.3, 1.6],
            vec![1.1, -0.8, 1.0],
        ];
        Bahn::neu(&p, &[0.0, 0.05, 0.02, 0.0], &namen(4)).unwrap()
    }

    /// Jedes Stueck an seinem Ende gegen das naechste an seinem Anfang:
    /// q bis d3q/ds3 muessen bis auf Rundung gleich sein (C3).
    #[test]
    fn stetig_bis_zur_dritten_ableitung() {
        let b = beispiel();
        assert!(b.stuecke.len() >= 5);
        let mut links: [Vec<f64>; 4] = std::array::from_fn(|_| vec![0.0; b.dim]);
        let mut rechts: [Vec<f64>; 4] = std::array::from_fn(|_| vec![0.0; b.dim]);
        for nr in 0..b.stuecke.len() - 1 {
            let laenge = b.stuecke[nr].1;
            {
                let [q, dq, ddq, dddq] = &mut links;
                b.im_stueck(nr, laenge, q, dq, ddq, dddq);
            }
            {
                let [q, dq, ddq, dddq] = &mut rechts;
                b.im_stueck(nr + 1, 0.0, q, dq, ddq, dddq);
            }
            for ordnung in 0..4 {
                for j in 0..b.dim {
                    let sprung = (links[ordnung][j] - rechts[ordnung][j]).abs();
                    assert!(sprung < 1e-9, "Sprung {sprung} in Ableitung {ordnung} nach Stueck {nr}");
                }
            }
        }
    }

    /// Die vierte Ableitung springt (C3, nicht C4): sonst waere der Bogen
    /// eine Gerade. Das ist gewollt und hier nur festgehalten.
    #[test]
    fn dritte_ableitung_ist_im_bogen_nicht_null() {
        let b = beispiel();
        let w = auswerten(&b, b.stuecke[1].0 + 0.5 * b.stuecke[1].1);
        assert!(w[3].iter().any(|x| x.abs() > 1e-3));
    }

    #[test]
    fn ableitungen_passen_zu_differenzen() {
        let b = beispiel();
        let h = 1e-5;
        for k in 1..200 {
            let s = b.laenge * k as f64 / 200.0;
            let m = auswerten(&b, s);
            let l = auswerten(&b, s - h);
            let r = auswerten(&b, s + h);
            for ordnung in 0..3 {
                for j in 0..b.dim {
                    let fd = (r[ordnung][j] - l[ordnung][j]) / (2.0 * h);
                    assert!((fd - m[ordnung + 1][j]).abs() < 1e-4 * (1.0 + m[ordnung + 1][j].abs()));
                }
            }
        }
    }

    #[test]
    fn abweichung_ist_die_toleranz() {
        let b = beispiel();
        for e in &b.ecken {
            if !e.gekappt {
                assert!((e.abweichung - e.toleranz).abs() < 1e-12);
            }
            assert!(e.abweichung <= e.toleranz * (1.0 + 1e-12));
        }
        // Bogenmitte ausmessen: kleinster Abstand zur Ecke = abweichung
        let p = [0.6, -1.0, 1.2];
        let e = &b.ecken[0];
        let mut kleinst = f64::INFINITY;
        for k in 0..=20000 {
            let w = auswerten(&b, b.laenge * k as f64 / 20000.0);
            kleinst = kleinst.min(betrag(&differenz(&w[0], &p)));
        }
        assert!((kleinst - e.abweichung).abs() < 1e-6, "{kleinst} {}", e.abweichung);
    }

    #[test]
    fn raender_sind_exakt_die_wegpunkte() {
        let b = beispiel();
        assert_eq!(auswerten(&b, 0.0)[0], vec![0.0, -1.2, 1.4]);
        assert_eq!(auswerten(&b, b.laenge)[0], vec![1.1, -0.8, 1.0]);
        assert_eq!(auswerten(&b, -1.0)[0], vec![0.0, -1.2, 1.4]);
    }

    #[test]
    fn umkehr_und_genauhalt_werden_abgelehnt() {
        let p = vec![vec![0.0, 0.0], vec![1.0, 0.0], vec![0.0, 0.0]];
        assert!(Bahn::neu(&p, &[0.0, 0.1, 0.0], &namen(3)).err().unwrap().contains("Umkehr"));
        let p = vec![vec![0.0, 0.0], vec![1.0, 0.0], vec![1.0, 1.0]];
        assert!(Bahn::neu(&p, &[0.0, 0.0, 0.0], &namen(3)).err().unwrap().contains("Genauhalt"));
        let p = vec![vec![0.0, 0.0], vec![0.0, 0.0]];
        assert!(Bahn::neu(&p, &[0.0, 0.0], &namen(2)).err().unwrap().contains("fallen zusammen"));
    }

    #[test]
    fn gerade_weiter_wird_gekappt_und_bleibt_gerade() {
        let p = vec![vec![0.0], vec![1.0], vec![3.0]];
        let b = Bahn::neu(&p, &[0.0, 0.1, 0.0], &namen(3)).unwrap();
        assert!(b.ecken[0].gekappt);
        assert!((b.ecken[0].r - 0.5).abs() < 1e-15);
        for k in 0..=100 {
            let w = auswerten(&b, b.laenge * k as f64 / 100.0);
            assert!(w[0][0] >= -1e-15 && w[0][0] <= 3.0 + 1e-15);
            assert!(w[1][0] > 0.0);
        }
    }
}
