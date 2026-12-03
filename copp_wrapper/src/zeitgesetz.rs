//! Zeitgesetz s(t) aus einem TOPP3/COPP3-Profil. [EIGEN]
//!
//! Die Loeser liefern an den Stuetzstellen s_i die Werte a_i = (ds/dt)^2
//! und b_i = d2s/dt2. Zwischen den Stuetzstellen gilt das Modell der Crate
//! (copp/src/copp/copp3/interpolation.rs), mit x = s - s_i:
//!
//!     b(x) = b_i + c2 x,     c2 = (b_i+1 - b_i) / (s_i+1 - s_i),
//!     a(x) = a_i + 2 b_i x + c2 x^2.
//!
//! Wegen d2s/dt2 = b(s) ist das die lineare Differentialgleichung
//! x'' = b_i + c2 x mit x(0) = 0, x'(0) = sqrt(a_i). Sie hat eine
//! geschlossene Loesung (sinh/cosh fuer c2 > 0, sin/cos fuer c2 < 0, Reihe
//! fuer c2 -> 0). Damit kommen s, ds/dt, d2s/dt2 und d3s/dt3 = c2 ds/dt zu
//! jeder Zeit direkt heraus, ohne eine Umkehrfunktion.
//!
//! Warum nicht t_to_s_topp3 der Crate: Deren Umkehrung s(t) und auch
//! s_to_t_topp3 rechnen mit einer Log-Formel, die bei kleinem c2 (aber
//! ueber f64::EPSILON) ausloescht. Gemessen an einer TOPP3-LP-Loesung mit
//! 401 Stuetzstellen lag die Zeit der gelieferten s(t) bis 1,8e-4 s neben
//! dem Raster, die Gesamtdauer um 1e-4 s; Geschwindigkeiten aus dem Modell
//! passten dann nicht mehr zu den Lagen. Hier wird die Dauer jedes
//! Intervalls mit Newton auf x(tau) = s_i+1 - s_i bestimmt; bei COPP3-SOCP
//! stimmt das mit der Crate auf 2e-10 s ueberein.
//!
//! Stillstandsintervalle an Anfang und Ende (num_stationary der Crate):
//!
//!     s = s_0 + C tau^3,   C = a_h^(3/2) / (27 (s_h - s_0)^2),
//!
//! am Ende gespiegelt. Das ist dieselbe Form wie in der Crate.

pub struct Zeitgesetz {
    s: Vec<f64>,
    a: Vec<f64>,
    b: Vec<f64>,
    kopf: usize,
    ende: usize,
    /// Zeit an jeder Stuetzstelle, t[0] = 0.
    pub t: Vec<f64>,
}

/// (S1, S2, C) mit S1 = sinh(w tau)/w, S2 = 2 sinh^2(w tau/2)/w^2 und
/// C = cosh(w tau) fuer c2 = w^2 > 0, trigonometrisch fuer c2 < 0. Es gilt
/// S2' = S1 und S1' = C. Fuer |c2 tau^2| < 1e-6 die Reihe bis zur 4. Potenz.
fn basis(c2: f64, tau: f64) -> (f64, f64, f64) {
    let y2 = c2 * tau * tau;
    if y2.abs() < 1e-6 {
        let s1 = tau * (1.0 + y2 / 6.0 + y2 * y2 / 120.0);
        let s2 = 0.5 * tau * tau * (1.0 + y2 / 12.0 + y2 * y2 / 360.0);
        let c = 1.0 + y2 / 2.0 + y2 * y2 / 24.0;
        (s1, s2, c)
    } else if c2 > 0.0 {
        let w = c2.sqrt();
        let h = (0.5 * w * tau).sinh();
        ((w * tau).sinh() / w, 2.0 * h * h / c2, (w * tau).cosh())
    } else {
        let w = (-c2).sqrt();
        let h = (0.5 * w * tau).sin();
        ((w * tau).sin() / w, -2.0 * h * h / c2, (w * tau).cos())
    }
}

impl Zeitgesetz {
    pub fn neu(s: &[f64], a: &[f64], b: &[f64], stillstand: (usize, usize)) -> Result<Zeitgesetz, String> {
        let n = s.len();
        let (kopf, ende) = stillstand;
        if a.len() != n || b.len() != n || n < 2 + kopf + ende {
            return Err(format!(
                "Profil passt nicht zu den Stuetzstellen (s {}, a {}, b {}, Stillstand {:?})",
                n,
                a.len(),
                b.len(),
                stillstand
            ));
        }
        if s.iter().chain(a).chain(b).any(|x| !x.is_finite()) {
            return Err("Profil enthaelt NaN oder unendlich".into());
        }
        let mut z = Zeitgesetz { s: s.to_vec(), a: a.to_vec(), b: b.to_vec(), kopf, ende, t: Vec::new() };
        let mut t = vec![0.0; n];
        for k in 1..=kopf {
            t[k] = 3.0 * (s[k] - s[0]) / a[k].max(0.0).sqrt();
        }
        for i in kopf..n - 1 - ende {
            t[i + 1] = t[i] + z.intervalldauer(i)?;
        }
        if ende > 0 {
            let m = n - 1 - ende;
            let tf = t[m] + 3.0 * (s[n - 1] - s[m]) / a[m].max(0.0).sqrt();
            for k in m + 1..n - 1 {
                t[k] = tf - 3.0 * (s[n - 1] - s[k]) / a[k].max(0.0).sqrt();
            }
            t[n - 1] = tf;
        }
        if t.iter().any(|x| !x.is_finite()) || t.windows(2).any(|w| !(w[1] > w[0])) {
            return Err("Zeitgesetz nicht streng steigend (Stillstand mitten in der Bahn?)".into());
        }
        z.t = t;
        Ok(z)
    }

    /// Gesamtdauer.
    pub fn dauer(&self) -> f64 {
        *self.t.last().unwrap()
    }

    /// Zustand im regulaeren Intervall i nach der Zeit tau:
    /// (x, ds/dt, d2s/dt2, d3s/dt3).
    fn im_intervall(&self, i: usize, tau: f64) -> (f64, f64, f64, f64) {
        let ds = self.s[i + 1] - self.s[i];
        let c2 = (self.b[i + 1] - self.b[i]) / ds;
        let v0 = self.a[i].max(0.0).sqrt();
        let (s1, s2, c) = basis(c2, tau);
        let x = v0 * s1 + self.b[i] * s2;
        let sd = v0 * c + self.b[i] * s1;
        let sdd = self.b[i] + c2 * x;
        (x, sd, sdd, c2 * sd)
    }

    /// Dauer des regulaeren Intervalls i, mit Pruefung: am Ende muss
    /// (ds/dt)^2 dem Modellwert a(ds) entsprechen. Nahe ds/dt = 0 mit grossem
    /// c2 loeschen sich in der geschlossenen Loesung grosse Exponentialterme
    /// aus; was dann herauskaeme, waere keine Bahn.
    fn intervalldauer(&self, i: usize) -> Result<f64, String> {
        let tau = self.intervalldauer_roh(i)?;
        let ds = self.s[i + 1] - self.s[i];
        let c2 = (self.b[i + 1] - self.b[i]) / ds;
        let a_ende = self.a[i] + 2.0 * self.b[i] * ds + c2 * ds * ds;
        let (_, sd, _, _) = self.im_intervall(i, tau);
        let massstab = a_ende.abs().max(self.a[i].abs()).max(1e-12);
        if !(sd.is_finite() && (sd * sd - a_ende).abs() <= 1e-6 * massstab + 1e-12) {
            return Err(format!(
                "Zeitgesetz zwischen den Stuetzstellen {i} und {} numerisch instabil \
                 ((ds/dt)^2 am Ende {:.3e} statt {a_ende:.3e})",
                i + 1,
                sd * sd
            ));
        }
        Ok(tau)
    }

    /// Newton auf x(tau) = ds, Start bei der Trapezschaetzung, abgesichert
    /// durch eine Klammer [lo, hi].
    fn intervalldauer_roh(&self, i: usize) -> Result<f64, String> {
        let ds = self.s[i + 1] - self.s[i];
        let v0 = self.a[i].max(0.0).sqrt();
        let v1 = self.a[i + 1].max(0.0).sqrt();
        if !(v0 + v1 > 0.0) {
            return Err(format!("Stillstand mitten in der Bahn (Stuetzstelle {i})"));
        }
        // a(x) ist eine Parabel. Liegt ihr Scheitel im Intervall unter null,
        // verlangt das Profil dort (ds/dt)^2 < 0 -- kein Zeitgesetz moeglich.
        // Die Loeser halten a >= 0 nur an den Stuetzstellen.
        let c2 = (self.b[i + 1] - self.b[i]) / ds;
        if c2 > 0.0 {
            let scheitel = -self.b[i] / c2;
            if scheitel > 0.0 && scheitel < ds {
                let a_min = self.a[i] - self.b[i] * self.b[i] / c2;
                if a_min <= 0.0 {
                    return Err(format!(
                        "Profil verlangt zwischen den Stuetzstellen {i} und {} (ds/dt)^2 < 0 \
                         (Minimum {a_min:.3e}); anderen Loeser oder kleineren Stuetzabstand versuchen",
                        i + 1
                    ));
                }
            }
        }
        let mut tau = 2.0 * ds / (v0 + v1);
        let (mut lo, mut hi) = (0.0f64, f64::INFINITY);
        for _ in 0..200 {
            let (x, sd, _, _) = self.im_intervall(i, tau);
            let f = x - ds;
            // Ueberlauf von sinh/cosh (NaN, unendlich) heisst: zu weit.
            if !f.is_finite() {
                hi = hi.min(tau);
                tau = 0.5 * (lo + hi);
                continue;
            }
            if f > 0.0 {
                hi = hi.min(tau);
            } else {
                lo = lo.max(tau);
            }
            if f.abs() <= 1e-15 * ds {
                return Ok(tau);
            }
            let mut neu = if sd > 0.0 && sd.is_finite() { tau - f / sd } else { f64::NAN };
            if !(neu > lo && neu < hi) {
                neu = if hi.is_finite() { 0.5 * (lo + hi) } else { 2.0 * tau.max(lo) };
            }
            if (neu - tau).abs() <= 4.0 * f64::EPSILON * tau {
                return Ok(neu);
            }
            tau = neu;
        }
        if hi.is_finite() {
            Ok(0.5 * (lo + hi))
        } else {
            Err(format!("Intervalldauer nicht bestimmbar (Stuetzstelle {i})"))
        }
    }

    /// Zahl der Intervalle (Stuetzstellen - 1).
    pub fn intervalle(&self) -> usize {
        self.s.len() - 1
    }

    /// Zustand im Intervall i (Stuetzstelle i bis i+1) beim Anteil `anteil`
    /// in (0, 1] seiner Dauer, nach dem Modell gerade dieses Intervalls.
    /// Bei anteil = 1 ist das der linke Grenzwert an der Stuetzstelle i+1 --
    /// dort gilt sonst schon das naechste Intervall, und eine Pruefung nur an
    /// den Stuetzstellen saehe ihn nie.
    pub fn zustand_im(&self, i: usize, anteil: f64) -> (f64, f64, f64, f64) {
        let n = self.s.len();
        let m = n - 1 - self.ende;
        let t = self.t[i] + anteil * (self.t[i + 1] - self.t[i]);
        if i < self.kopf || i >= m {
            return self.zustand(t);
        }
        let (x, sd, sdd, sddd) = self.im_intervall(i, t - self.t[i]);
        let x = x.clamp(0.0, self.s[i + 1] - self.s[i]);
        (self.s[i] + x, sd, sdd, sddd)
    }

    /// (s, ds/dt, d2s/dt2, d3s/dt3) zur Zeit t, geklemmt auf [0, dauer].
    pub fn zustand(&self, t: f64) -> (f64, f64, f64, f64) {
        let n = self.s.len();
        let t = t.clamp(0.0, self.dauer());
        if self.kopf > 0 && t <= self.t[self.kopf] {
            let h = self.kopf;
            let c = self.a[h].sqrt() * self.a[h] / (27.0 * (self.s[h] - self.s[0]).powi(2));
            return (self.s[0] + c * t * t * t, 3.0 * c * t * t, 6.0 * c * t, 6.0 * c);
        }
        let m = n - 1 - self.ende;
        if self.ende > 0 && t >= self.t[m] {
            let c = self.a[m].sqrt() * self.a[m] / (27.0 * (self.s[n - 1] - self.s[m]).powi(2));
            let tau = t - self.dauer();
            return (self.s[n - 1] + c * tau * tau * tau, 3.0 * c * tau * tau, 6.0 * c * tau, 6.0 * c);
        }
        let i = match self
            .t
            .binary_search_by(|x| x.partial_cmp(&t).unwrap_or(std::cmp::Ordering::Less))
        {
            Ok(i) => i,
            Err(0) => 0,
            Err(i) => i - 1,
        };
        let i = i.clamp(self.kopf, m - 1);
        let (x, sd, sdd, sddd) = self.im_intervall(i, t - self.t[i]);
        let x = x.clamp(0.0, self.s[i + 1] - self.s[i]);
        (self.s[i] + x, sd, sdd, sddd)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use copp::solver::topp3_socp::{Topp3Profile, s_to_t_topp3};

    /// Konsistentes Profil mit Stillstand (1, 1): b glatt vorgegeben, a aus
    /// a_i+1 = a_i + (b_i + b_i+1) ds, an den Raendern b = +-2a/(3 ds) wie
    /// in den Loesungen der Crate.
    fn profil(n: usize) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
        let s: Vec<f64> = (0..n).map(|k| 2.0 * k as f64 / (n - 1) as f64).collect();
        let ds = s[1] - s[0];
        let mut a = vec![0.0; n];
        let mut b = vec![0.0; n];
        a[1] = 0.05;
        b[1] = 2.0 * a[1] / (3.0 * ds);
        let m = n - 2;
        for i in 1..m - 1 {
            let x = s[i + 1];
            b[i + 1] = 0.8 * (3.0 * x).sin() + 0.05;
            a[i + 1] = a[i] + (b[i] + b[i + 1]) * ds;
            assert!(a[i + 1] > 0.0);
        }
        // a[m] = a[m-1] + (b[m-1] + b[m]) ds mit b[m] = -2 a[m] / (3 ds)
        a[m] = 0.6 * (a[m - 1] + b[m - 1] * ds);
        b[m] = -2.0 * a[m] / (3.0 * ds);
        assert!(a[m] > 0.0);
        (s, a, b)
    }

    #[test]
    fn negatives_a_zwischen_stuetzstellen_wird_benannt() {
        // a_i = a_i+1 = 0.01, b_i = -1, b_i+1 = +1: a(x) = 0.01 - 2x + 20x^2
        // bei ds = 0.1 -- Scheitel bei x = 0.05 mit a = -0.04.
        let s = [0.0, 0.1];
        let a = [0.01, 0.01];
        let b = [-1.0, 1.0];
        let fehler = Zeitgesetz::neu(&s, &a, &b, (0, 0)).err().unwrap();
        assert!(fehler.contains("(ds/dt)^2 < 0"), "{fehler}");
    }

    #[test]
    fn stimmt_mit_der_crate_ueberein() {
        let (s, a, b) = profil(201);
        let z = Zeitgesetz::neu(&s, &a, &b, (1, 1)).unwrap();
        let p = Topp3Profile::new(a.clone(), b.clone(), (1, 1));
        let (tf, t_s) = s_to_t_topp3(&s, p.as_parts(), 0.0).unwrap();
        assert!((z.dauer() - tf).abs() < 1e-8 * tf, "{} {}", z.dauer(), tf);
        for (x, y) in z.t.iter().zip(&t_s) {
            assert!((x - y).abs() < 1e-8, "{x} {y}");
        }
    }

    #[test]
    fn ableitungen_sind_stetig_und_passen() {
        let (s, a, b) = profil(301);
        let z = Zeitgesetz::neu(&s, &a, &b, (1, 1)).unwrap();
        let tf = z.dauer();
        let h = 1e-6;
        for k in 1..1000 {
            let t = tf * k as f64 / 1000.0;
            let (s0, v0, a0, _) = z.zustand(t);
            let (sl, vl, _, _) = z.zustand(t - h);
            let (sr, vr, _, _) = z.zustand(t + h);
            assert!(((sr - sl) / (2.0 * h) - v0).abs() < 1e-5, "v bei t={t}");
            assert!(((vr - vl) / (2.0 * h) - a0).abs() < 1e-3, "a bei t={t}");
            assert!(sl <= s0 && s0 <= sr);
        }
        // Stuetzstellen werden zu ihren Zeiten erreicht, Raender exakt
        for (i, &ti) in z.t.iter().enumerate() {
            assert!((z.zustand(ti).0 - s[i]).abs() < 1e-10, "s an Stuetzstelle {i}");
        }
        let (s_ende, v_ende, a_ende, _) = z.zustand(tf);
        assert_eq!(s_ende, *s.last().unwrap());
        assert!(v_ende.abs() < 1e-14 && a_ende.abs() < 1e-12);
        assert_eq!(z.zustand(0.0).1, 0.0);
        // d2s/dt2 ist an den Stuetzstellen b_i
        for i in 1..s.len() - 1 {
            assert!((z.zustand(z.t[i]).2 - b[i]).abs() < 1e-8 * (1.0 + b[i].abs()), "b an {i}");
        }
    }
}
