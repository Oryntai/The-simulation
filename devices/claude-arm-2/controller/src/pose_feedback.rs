//! Внешний контур по AS5048A после передачи, поверх упреждения по статической модели.

use crate::DT;

pub const ENCODER_STEP: f64 = std::f64::consts::TAU / 16384.0;
// От команды до отсчёта проходит несколько тактов. Сравниваем с предыдущей
// позой, чтобы контур не пытался компенсировать запаздывание на каждом переезде.
const DELAY: usize = 4;
const DEAD_BAND: f64 = ENCODER_STEP;
pub const LIMIT: f64 = 0.65 * std::f64::consts::PI / 180.0;
const SLEW: f64 = 1.0 * std::f64::consts::PI / 180.0;

#[derive(Default)]
pub struct PoseFeedback {
    history: [[f64; 6]; DELAY],
    slot: usize,
    ready: bool,
    error: [f64; 6],
    offset: [f64; 6],
}

impl PoseFeedback {
    pub fn update(&mut self, desired: [f64; 6], measured: [f64; 6], track: bool, hold: bool) -> [f64; 6] {
        if !self.ready {
            self.history.fill(desired);
            self.ready = true;
        }
        let reference = std::mem::replace(&mut self.history[self.slot], desired);
        self.slot = (self.slot + 1) % DELAY;
        for i in 0..6 {
            // Интегратор с зоной нечувствительности и насыщением. За быстрый
            // реверс он не успевает переложить поправку на другую сторону зазора.
            let error = if track { reference[i] - measured[i] } else { 0.0 };
            self.error[i] += DT / (0.08 + DT) * (error - self.error[i]);
            let delta = if track {
                let error = self.error[i];
                5.0 * (error.abs() - DEAD_BAND).max(0.0).copysign(error)
            } else if hold {
                0.0
            } else {
                -self.offset[i] / DT
            };
            self.offset[i] = (self.offset[i] + delta.clamp(-SLEW, SLEW) * DT).clamp(-LIMIT, LIMIT);
        }
        self.offset
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn output_converges_after_reversal_through_gap() {
        let mut feedback = PoseFeedback::default();
        let half_gap = 0.55f64.to_radians() / 2.0;
        let mut output: f64 = -half_gap;
        let mut commands = [0.0; DELAY];
        let mut previous = 0.0;
        for target in [0.0, -0.02, 0.02] {
            let mut last_sign = 0.0;
            let mut reversals = 0;
            for tick in 0..1000 {
                let slot = tick % DELAY;
                let drive = commands[slot];
                output = output.clamp(drive - half_gap, drive + half_gap);
                let encoder = (output / ENCODER_STEP).round() * ENCODER_STEP;
                let offset = feedback.update([target; 6], [encoder; 6], true, false)[0];
                assert!((offset - previous).abs() <= SLEW * DT + 1e-12);
                assert!(offset.abs() <= LIMIT);
                let delta = offset - previous;
                if delta.abs() > 1e-10 {
                    if last_sign * delta < 0.0 {
                        reversals += 1;
                    }
                    last_sign = delta.signum();
                }
                commands[slot] = target + offset;
                previous = offset;
            }
            assert!((output - target).abs() <= 1.5 * ENCODER_STEP);
            assert!(reversals <= 1, "{reversals} смен направления поправки");
        }
    }

    #[test]
    fn encoder_quantization_does_not_move_the_command() {
        let mut feedback = PoseFeedback::default();
        for i in 0..1000 {
            let measured = (i % 2) as f64 * ENCODER_STEP;
            assert_eq!(feedback.update([ENCODER_STEP / 2.0; 6], [measured; 6], true, false), [0.0; 6]);
        }
    }
}
