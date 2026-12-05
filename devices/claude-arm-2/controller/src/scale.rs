//! Статические весы ATI. Все векторы тарировки заданы в осях датчика.

use crate::geometry::{V3, add, cross, dot, norm, scale, sub};
use crate::G;

const FORCE_STEP: f64 = 0.02;

#[derive(Clone, Copy)]
pub struct Wrench {
    pub force: V3,
    pub torque: V3,
}

#[derive(Clone, Copy)]
pub struct Sample {
    pub up: V3,
    pub force: V3,
    pub torque: V3,
}

#[derive(Default)]
pub struct Window {
    n: usize,
    first_q: Option<[f64; 6]>,
    moving: bool,
    sum_up: V3,
    sum_force: V3,
    sum_torque: V3,
    // Две половины окна позволяют заметить дрейф, который среднее скрыло бы.
    mass: [(f64, usize); 2],
}

impl Window {
    pub fn add(&mut self, q: [f64; 6], up: V3, wrench: Wrench, mass: Option<f64>, second_half: bool) {
        let first = self.first_q.get_or_insert(q);
        self.moving |= q.iter().zip(first).any(|(a, b)| (a - *b).abs() > 0.003);
        self.n += 1;
        self.sum_up = add(self.sum_up, up);
        self.sum_force = add(self.sum_force, wrench.force);
        self.sum_torque = add(self.sum_torque, wrench.torque);
        if let Some(mass) = mass {
            let (sum, n) = &mut self.mass[usize::from(second_half)];
            *sum += mass;
            *n += 1;
        }
    }

    pub fn sample(&self) -> Option<Sample> {
        if self.moving || self.n < 40 {
            return None;
        }
        let inv = 1.0 / self.n as f64;
        Some(Sample {
            up: scale(self.sum_up, inv),
            force: scale(self.sum_force, inv),
            torque: scale(self.sum_torque, inv),
        })
    }

    pub fn weighing(&self) -> Option<Weighing> {
        let up = self.sample()?.up;
        let [(a, na), (b, nb)] = self.mass;
        if na < 20 || nb < 20 {
            return None;
        }
        let drift = (a / na as f64 - b / nb as f64).abs();
        Some(Weighing {
            kg: (a + b) / (na + nb) as f64,
            up,
            uncertainty: 0.5 * (FORCE_STEP / G * up.iter().map(|v| v.abs()).sum::<f64>() + drift),
            drift,
        })
    }
}

#[derive(Clone, Copy)]
pub struct Weighing {
    pub kg: f64,
    pub up: V3,
    pub uncertainty: f64,
    pub drift: f64,
}

impl Weighing {
    pub fn comparable(self, other: Self) -> bool {
        norm(sub(self.up, other.up)) < 0.02
            && self.drift < 2.0 * FORCE_STEP / G
            && other.drift < 2.0 * FORCE_STEP / G
    }
}

pub struct Tare {
    pub zero: V3,
    /// Знак учитывает, как датчик сообщает реакцию на тяжесть.
    pub weight: f64,
    pub com: V3,
}

impl Tare {
    pub fn fit(samples: &[Sample]) -> Option<Self> {
        if samples.len() < 3 {
            return None;
        }
        let mean = |f: fn(&Sample) -> V3| {
            scale(samples.iter().map(f).fold([0.0; 3], add), 1.0 / samples.len() as f64)
        };
        let (up, force, torque) = (mean(|s| s.up), mean(|s| s.force), mean(|s| s.torque));
        let mut variance = 0.0;
        let mut projection = 0.0;
        let mut normal = [[0.0; 3]; 3];
        let mut rhs = [0.0; 3];
        for s in samples {
            let d = sub(s.up, up);
            let d2 = dot(d, d);
            variance += d2;
            projection += dot(d, sub(s.force, force));
            // Из центрированных моментов исчезает постоянный ноль момента.
            // Матрица для ЦМ: сумма (|d|² I − d dᵀ).
            rhs = add(rhs, cross(d, sub(s.torque, torque)));
            for i in 0..3 {
                for j in 0..3 {
                    normal[i][j] += if i == j { d2 } else { 0.0 } - d[i] * d[j];
                }
            }
        }
        let [a, b, c] = normal;
        let cofactors = [cross(b, c), cross(c, a), cross(a, b)];
        let det = dot(a, cofactors[0]);
        // Для ЦМ нужны два существенно разных направления изменения тяжести.
        if det <= 0.02 * variance.powi(3) {
            return None;
        }
        let weight = projection / variance;
        let zero = sub(force, scale(up, weight));
        let com = cofactors.map(|row| dot(row, rhs) / (det * weight));
        if weight.abs() < 1.0
            || norm(com) > 0.25
            || samples.iter().any(|s| {
                norm(sub(s.force, add(zero, scale(s.up, weight)))) > 2.0 * FORCE_STEP
                    || norm(sub(sub(s.torque, torque), scale(cross(com, sub(s.up, up)), weight))) > 0.004
            })
        {
            return None;
        }
        Some(Self { zero, weight, com })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fits_tool_with_quantized_noisy_wrench() {
        let zero = [0.020, -0.031, 0.015];
        let torque_zero = [0.004, -0.006, 0.001];
        let com = [0.012, -0.025, 0.063];
        let weight = -5.91;
        let directions = [[0.0, 0.0, -1.0], [0.94, 0.341174442, 0.0], [0.0, 1.0, 0.0]];
        let samples = directions.map(|up| {
            let mut window = Window::default();
            let quantized = |v: V3, step: f64, i: usize| {
                std::array::from_fn(|k| {
                    let noise = ((i * (7 + 4 * k) % 101) as f64 / 100.0 - 0.5) * step;
                    ((v[k] + noise) / step).round() * step
                })
            };
            let force = add(zero, scale(up, weight));
            let torque = add(torque_zero, cross(com, scale(up, weight)));
            for i in 0..100 {
                let wrench = Wrench { force: quantized(force, FORCE_STEP, i), torque: quantized(torque, 0.0003, i) };
                window.add([0.0; 6], up, wrench, None, i >= 50);
            }
            window.sample().unwrap()
        });
        let fit = Tare::fit(&samples).unwrap();
        assert!(norm(sub(fit.zero, zero)) < 0.003);
        assert!((fit.weight - weight).abs() < 0.003);
        assert!(norm(sub(fit.com, com)) < 0.001);
        assert!(Tare::fit(&[samples[0], samples[1], samples[1]]).is_none());
    }
}
