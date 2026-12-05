//! Статические весы ATI. Все векторы тарировки заданы в осях датчика.

use crate::geometry::{V3, add, cross, dot, norm, scale, sub};
use crate::{DT, FILTER_S, FLOW_ACCEL, G, TILT_ACCEL};
use std::collections::VecDeque;

const FORCE_STEP: f64 = 0.02;

// Половина шага ATI — оценка σ из каталога модели; размах кванта учитываем отдельно.
const FORCE_NOISE: f64 = 0.01;
const COMPARISON_S: f64 = 1.5;
const RATE_FILTER_S: f64 = 0.12;
// Время успокоения весов при движении кисти задаёт окно. Нечётная длина для медианы.
const JUMP_SAMPLES: usize = (FILTER_S / DT) as usize | 1;

#[derive(Default)]
pub struct FlowGuard {
    previous: Option<f64>,
    raw_window: VecDeque<f64>,
    mean: Option<f64>,
    flow_since: Option<f64>,
    missing_since: Option<f64>,
    window: Option<(f64, f64)>,
    loss: [f64; 2],
}

impl FlowGuard {
    pub fn sample(
        &mut self, t: f64, raw: Option<f64>, rate: Option<[f64; 2]>, held: f64, speed: f64, dt: f64,
    ) -> Option<String> {
        let Some(mass) = raw.filter(|m| m.is_finite()) else {
            let since = *self.missing_since.get_or_insert(t);
            return (t - since >= 0.020).then(|| "нет свежего сигнала ATI".into());
        };
        self.missing_since = None;
        // Шесть σ двух отсчётов ATI и полный шаг квантования.
        let noise = (6.0 * 2.0_f64.sqrt() * FORCE_NOISE + FORCE_STEP) / G;
        let previous = self.previous.replace(mass);
        let Some([low, high]) = rate else {
            // На пуске два соседних отсчёта могут оказаться по разные стороны выбора люфта.
            // Берём полный размах инерционной силы ±m·r·α.
            let range = 2.0 * held * 0.16 * (TILT_ACCEL + speed * speed) / G;
            return previous.map(|m| mass - m).filter(|jump| jump.abs() > noise + range)
                .map(|jump| format!("скачок массы ATI при пуске {:.1} г", jump * 1000.0));
        };
        let dynamic = held * 0.16 * (FLOW_ACCEL + speed * speed) / G;
        self.raw_window.push_back(mass);
        if self.raw_window.len() > 2 * JUMP_SAMPLES {
            self.raw_window.pop_front();
        }
        if self.raw_window.len() == 2 * JUMP_SAMPLES {
            // Две медианы берутся из сырых отсчётов, отдельно от оценки налитого.
            // Удар по передаче даёт короткий выброс силы; ступень сохраняется в следующем окне.
            let median = |start: usize| {
                let mut values: [f64; JUMP_SAMPLES] = std::array::from_fn(|i| self.raw_window[start + i]);
                values.sort_unstable_by(f64::total_cmp);
                values[JUMP_SAMPLES / 2]
            };
            let jump = median(JUMP_SAMPLES) - median(0);
            let limit = noise + 2.0 * dynamic + high * dt * JUMP_SAMPLES as f64;
            if jump.abs() > limit {
                return Some(format!("скачок массы ATI {:.1} г, предел {:.1} г за {:.0} мс",
                    jump * 1000.0, limit * 1000.0, dt * JUMP_SAMPLES as f64 * 1000.0));
            }
        }
        let mean = self.mean.get_or_insert(mass);
        *mean += (mass - *mean) * dt / (RATE_FILTER_S + dt);
        let flow_since = *self.flow_since.get_or_insert(t);
        // После старта отсчёт массы ещё несёт инерцию наклона. Базу окна
        // берём после трёх постоянных фильтра, когда вклад первого отсчёта ниже 5 %.
        if t - flow_since < 3.0 * RATE_FILTER_S {
            return None;
        }
        let (since, start) = *self.window.get_or_insert((t, *mean));
        self.loss[0] += low * dt;
        self.loss[1] += high * dt;
        if t - since < COMPARISON_S {
            return None;
        }
        let measured = start - *mean;
        let expected = self.loss;
        self.window = Some((t, *mean));
        self.loss = [0.0; 2];
        // Два конца окна, запас на подвижность тары и задержку сглаживания.
        let tolerance = 2.0 * (noise + dynamic) + RATE_FILTER_S * high;
        (measured < expected[0] - tolerance || measured > expected[1] + tolerance).then(|| format!(
            "расход ATI не согласуется с моделью: {:.1} г за окно, расчёт {:.1}–{:.1} г, запас {:.1} г",
            measured * 1000.0, expected[0] * 1000.0, expected[1] * 1000.0, tolerance * 1000.0))
    }
}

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
    fn скачок_массы_и_потеря_сигнала_ати() {
        let mut guard = FlowGuard::default();
        let rate = Some([0.02, 0.04]);
        for i in 0..2 * JUMP_SAMPLES + 4 {
            // Один выброс от передачи не меняет физический вес груза.
            let mass = if (JUMP_SAMPLES..JUMP_SAMPLES + 18).contains(&i) { 0.94 } else { 1.0 };
            assert!(guard.sample(i as f64 * DT, Some(mass), rate, 1.0, 0.02, DT).is_none());
        }
        let start = 2 * JUMP_SAMPLES + 4;
        let alarm = (start..start + JUMP_SAMPLES).find_map(|i|
            guard.sample(i as f64 * DT, Some(0.90), rate, 1.0, 0.02, DT));
        assert!(alarm.unwrap().contains("скачок"));
        assert!(guard.sample(1.00, None, rate, 1.0, 0.004, DT).is_none());
        assert!(guard.sample(1.03, None, rate, 1.0, 0.004, DT).unwrap().contains("свежего"));
    }

    #[test]
    fn переход_к_потоку_не_задаёт_базу_расхода() {
        let mut guard = FlowGuard::default();
        for i in 0..600 {
            let t = f64::from(i) * DT;
            let transient = if i == 0 { -0.100 } else { 0.0 };
            let mass = 1.0 - 0.030 * t + transient;
            assert!(guard.sample(t, Some(mass), Some([0.026, 0.034]), 1.0, 0.04, DT).is_none());
        }
    }

    #[test]
    fn устойчивое_расхождение_потери_массы_с_расходом() {
        for loss in [0.0, 0.030, 0.100] {
            let mut guard = FlowGuard::default();
            let alarm = (0..500).find_map(|i| {
                let t = f64::from(i) * 0.004;
                let noise = if i % 2 == 0 { 0.002 } else { -0.002 };
                guard.sample(t, Some(1.0 - loss * t + noise), Some([0.026, 0.034]), 1.0, 0.04, 0.004)
            });
            if loss == 0.030 {
                assert!(alarm.is_none());
            } else {
                assert!(alarm.unwrap().contains("расход ATI"));
            }
        }
    }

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
