//! Контроллер кронштейна со стороны компьютера.
//!
//! Claude пишет программу навыков (JSON в аргументах), контроллер исполняет её 250 раз в секунду:
//! обратная кинематика сферического запястья, плавные траектории, весы в руке (ATI Mini40),
//! зрение (камера глубины D405 на ладони), налив по весу с наводкой струи по модели жидкости.
//! Суставы держат угол сами (драйверы), схват — по току, то есть по силе. Протокол — stdin/stdout
//! платформы.

mod bottle;
mod geometry;
mod pose_feedback;
mod scale;
mod vision;

use std::error::Error;
use std::io;
use std::process::ExitCode;
use std::sync::Arc;

use serde::Deserialize;
use sim_control::transport::serve_worker;
use sim_control::{ControlContract, ControlError, Controller, InputChannel, InputKind, OutputChannel};
use sim_signal::{ChannelId, Command, Observation, PixelFormat, Rng, SignalId};

use bottle::Bottle;
use geometry::{Geometry, Mat, V3, add, angle_axis, apply, cross, dot, matmul, min_jerk, norm, rot, scale, sub, transpose, unit};
use pose_feedback::PoseFeedback;
use scale::{Weighing, Window, Wrench};

const G: f64 = 9.80665;
/// Постоянная фильтра весов, с: дрожь руки даёт ±4 г на 0.1 с.
const FILTER_S: f64 = 0.25;
const DT: f64 = 1.0 / 250.0;
const TILT_ACCEL: f64 = 30.0;
const FLOW_ACCEL: f64 = 0.3;
const TILT_SPEED_FILTER_S: f64 = 0.044;
const MAX_FLOW: f64 = 60e-6;
const WEIGH_SETTLE: f64 = 0.35;
const VERIFY_S: f64 = 1.10;
/// Запас наведения: примерно 2–3 пикселя верхней камеры на рабочей глубине.
const MUG_POSITION_MARGIN: f64 = 0.007;
/// Срок команды и обратной связи в контракте шины (пять тактов компьютера).
const BUS_AGE_NS: u64 = 20_000_000;
/// Два периода D405, экспозиция 8 мс, доставка 30 мс, такт компьютера и задержка шины.
const FRAME_AGE_NS: u64 = 2 * 33_333_334 + 8_000_000 + 30_000_000 + 4_000_000 + 1_200_000;
/// Запас на отставание за срок команды при пределе скорости отсечки 8 рад/с. Защёлка сравнивает
/// энкодер не с командой, а с моделью привода (`DriveModel`): штатное запаздывание контура в запас не входит.
const TRACKING_LIMIT: f64 = 8.0 * BUS_AGE_NS as f64 * 1e-9;
/// Приводы в режиме положения по `device.toml`: П-контур положения (1/с) и предел скорости (рад/с).
/// Поворот, плечо, локоть — 20 и 3; ротация, запястье, кисть (AK60-6) — 30 и 6.
const DRIVE_GAIN: [f64; 6] = [20.0, 20.0, 20.0, 30.0, 30.0, 30.0];
const DRIVE_SPEED: [f64; 6] = [3.0, 3.0, 3.0, 6.0, 6.0, 6.0];

/// Где был бы исправный привод, если бы исполнял команды компьютера: П-контур с пределом скорости.
/// На отсечке кисть ведётся 8 рад/с, а привод ходит до 6 рад/с с отставанием ω/30, так что голая
/// разница с командой переходит 0.16 рад без всякого отказа (Д28 в DEFECTS.md).
#[derive(Default)]
struct DriveModel {
    at: Option<f64>,
    q: [f64; 6],
    /// Модельные позы за два срока шины: команда идёт до привода и отсчёт до компьютера каждый
    /// не дольше срока, поэтому энкодер сверяется с моделью на любом сдвиге в этом окне.
    trail: std::collections::VecDeque<[f64; 6]>,
}

impl DriveModel {
    fn reset(&mut self, t: f64, q: [f64; 6]) {
        self.at = Some(t);
        self.q = q;
        self.trail.clear();
        self.trail.push_back(q);
    }

    fn advance(&mut self, t: f64, command: &[f64; 6]) {
        let Some(at) = self.at else { return self.reset(t, *command) };
        let mut left = (t - at).max(0.0);
        while left > 0.0 {
            let h = left.min(1e-3);
            for i in 0..6 {
                let speed = (DRIVE_GAIN[i] * (command[i] - self.q[i])).clamp(-DRIVE_SPEED[i], DRIVE_SPEED[i]);
                self.q[i] += speed * h;
            }
            left -= h;
        }
        self.at = Some(t);
        self.trail.push_back(self.q);
        let keep = (2.0 * BUS_AGE_NS as f64 * 1e-9 / DT).ceil() as usize + 1;
        while self.trail.len() > keep {
            self.trail.pop_front();
        }
    }

    /// Наибольшее по суставам расхождение энкодера с ближайшей модельной позой окна.
    fn error(&self, measured: &[f64; 6]) -> f64 {
        (0..6).map(|i| self.trail.iter().map(|p| (measured[i] - p[i]).abs()).fold(f64::INFINITY, f64::min))
            .fold(0.0, f64::max)
    }
}
/// Короткий перезапуск: срок контрольной точки налитой массы и места постановки.
const CHECKPOINT_AGE_NS: u64 = 100_000_000;

#[derive(Deserialize)]
struct Config {
    arm: geometry::ArmModel,
    geometry: Geometry,
    bottle: bottle::Spec,
    camera: vision::Camera,
    expect: vision::Expect,
    /// Куда записать сводный кадр глубины навыка look (PGM) — для отладки.
    #[serde(default)]
    dump: Option<String>,
    #[serde(default)]
    overhead: Option<V3>,
    #[serde(default)]
    fault_monitor: bool,
    program: Vec<Skill>,
}

/// Кружка, как её увидела камера: центр, высота и внутренний радиус края.
#[derive(Clone, Copy)]
struct Mug {
    center: [f64; 2],
    rim_z: f64,
    radius: f64,
    outer: f64,
}

/// Система хвата и постановки: начало на оси бутылки, `a` — подход, `across` — сжатие, z — вверх.
#[derive(Clone, Copy)]
struct PickupFrame {
    origin: [f64; 2],
    a: V3,
    across: V3,
}

impl PickupFrame {
    fn dir(&self, v: V3) -> V3 {
        add(add(scale(self.a, v[0]), scale(self.across, v[1])), [0.0, 0.0, v[2]])
    }
    fn point(&self, p: V3) -> V3 {
        let h = self.dir([p[0], p[1], 0.0]);
        [self.origin[0] + h[0], self.origin[1] + h[1], p[2]]
    }
}

/// Этап навыка «посмотреть»: переезд в позу, затем накопление свежих кадров.
#[derive(Deserialize, Clone, Copy, Debug)]
struct View {
    p: V3,
    approach: V3,
    closing: V3,
}

impl View {
    fn rotation(self) -> Mat {
        geometry::frame(self.approach, self.closing)
    }
}

enum Look {
    Moving(Path),
    Gathering { since: f64, stack: vision::Stack },
}

#[derive(Deserialize, Clone, Debug)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
enum Skill {
    /// Разжать схват током `current` (отрицательный — к упору раскрытия).
    Open { current: f64, t: f64 },
    /// Сжать схват током `current`: сила около 42 Н на ампер.
    Grip { current: f64, t: f64 },
    /// Переезд центра захвата в точку `p` с осью подхода `approach` и осью сжатия `closing`.
    /// `joint` — по суставам, иначе по прямой в пространстве. `of = "бутылка"` — координаты и оси
    /// в системе найденной бутылки (x — подход, y — сжатие, z — высота над столом).
    Move { p: V3, approach: V3, closing: V3, t: f64, #[serde(default)] joint: bool, #[serde(default)] of: Option<String> },
    /// Посмотреть на стол: центр захвата в `p` с осями `approach`/`closing`, после остановки
    /// накопить `frames` свежих кадров глубины и найти бутылку и кружку.
    Look {
        p: V3,
        approach: V3,
        closing: V3,
        t: f64,
        frames: usize,
        #[serde(default)]
        tare_sample: bool,
        #[serde(default)]
        retry: Option<View>,
        #[serde(default)]
        verify: bool,
    },
    /// Повторно измерить край кружки с вертикальной бутылкой в схвате.
    RecheckMug { frames: usize },
    /// Снять статический отсчёт пустого схвата для многопозной тары.
    TareSample { t: f64 },
    /// Последний отсчёт и расчёт тары; для старых программ допустима одна поза.
    Tare { t: f64 },
    /// Взвесить груз в руке: среднее за `t` секунд.
    Weigh { t: f64 },
    /// Налить `grams` граммов в кружку. Наклон к кружке вокруг оси подхода.
    Pour {
        grams: f64,
        head_mm: f64,
        lead_g: f64,
        max_s: f64,
        // Старые программы могут содержать срок долива. Он больше не влияет на налив.
        #[serde(default, rename = "finish_by_s")]
        _legacy_finish_by: Option<f64>,
    },
    Wait { t: f64 },
}

/// Траектория суставов на текущий навык.
enum Path {
    Joint { q0: [f64; 6], q1: [f64; 6], t0: f64, dur: f64 },
    Line { p0: V3, r0: Mat, p1: V3, r1: Mat, t0: f64, dur: f64 },
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Stage {
    Approach,
    Tilt,
    Flow,
    Cut,
    Settle,
    Upright,
    Verify,
}

struct PourState {
    stage: Stage,
    since: f64,
    theta: f64,
    mouth: V3,
    path: Option<Path>,
    start_mass: f64,
    target: f64,
    lead: f64,
    head: f64,
    max_s: f64,
    began: f64,
    /// Скорость наклона, рад/с: наклон ведётся с ограничением ускорения, без рывков.
    omega: f64,
    /// Оценка объёма: меняется не быстрее предела расхода.
    volume: f64,
    volume_margin: f64,
    launch_upper: f64,
    /// Для запуска и отсечки цель фиксируется на весь переход.
    transition_angle: f64,
    measured_tilt: Option<(f64, f64)>,
    lifted: bool,
    /// Центр захвата на начало отсечки: отсечка — поворот кистью вокруг него.
    cut_from: Option<V3>,
    dry_target: Option<[f64; 6]>,
    guard: scale::FlowGuard,
    last_rim_frame: u64,
    last_rim_seen: Option<f64>,
    last_rim_center: Option<[f64; 2]>,
    abort: bool,
}

/// Наклон к цели с ограничением скорости `rate` и ускорения `accel`: торможение заранее.
fn approach_angle(theta: f64, omega: f64, target: f64, rate: f64, accel: f64, dt: f64) -> (f64, f64) {
    let error = target - theta;
    // Запас на текущий такт и тормозной путь после него.
    let tick = accel * dt;
    let stop = ((tick * tick + 2.0 * accel * error.abs()).sqrt() - tick).min(rate);
    let stop = (if error.abs() <= tick * dt { error.abs() / dt } else { stop }).copysign(error);
    let omega = omega + (stop - omega).clamp(-accel * dt, accel * dt);
    (theta + omega * dt, omega)
}

fn tilt_ready((theta, omega): (f64, f64), (actual, actual_speed): (f64, f64), target: f64) -> bool {
    (theta - target).abs() <= 0.15f64.to_radians() && omega.abs() <= 0.05
        && (actual - target).abs() < 0.75f64.to_radians() && actual_speed.abs() <= 0.08
}

fn flow_angle(stage: Stage, theta: f64, omega: f64, target: f64, cap: f64) -> (f64, f64) {
    let (rate, accel) = if stage == Stage::Tilt {
        (3.0, TILT_ACCEL)
    } else {
        // Если в следующий такт ещё переносится скорость запуска, сохраняем торможение.
        (0.1, if omega.abs() > 0.1 { TILT_ACCEL } else { FLOW_ACCEL })
    };
    let (next, speed) = approach_angle(theta, omega, target.min(cap), rate, accel, DT);
    // При резком пересмотре объёма граница имеет приоритет над плавностью команды.
    if next > cap { (cap, 0.0) } else { (next, speed) }
}

struct Inputs {
    joints: [SignalId; 6],
    jaw: SignalId,
    force: [SignalId; 3],
    torque: [SignalId; 3],
    camera: SignalId,
    overhead: Option<SignalId>,
    echo: Option<SignalId>,
    checkpoint: Option<[SignalId; 6]>,
}

struct Outputs {
    joints: [ChannelId; 6],
    gripper: ChannelId,
    mass: ChannelId,
    poured: ChannelId,
    tilt: ChannelId,
    stage: ChannelId,
    /// Что увидела камера: бутылка x, y и кружка x, y.
    seen: [ChannelId; 4],
    safety: Option<[ChannelId; 6]>,
    checkpoint: Option<[ChannelId; 6]>,
}

#[derive(Default)]
struct Safety {
    last_tick: Option<u64>,
    boot: u64,
    latched: bool,
    blocked: bool,
    loaded: bool,
    halt: bool,
    recovery: Option<Recovery>,
    unknown_grip: bool,
    shoulder: Option<ShoulderRecovery>,
    shoulder_flow_error: Option<(u64, f64)>,
}

const SHOULDER: usize = 1;
const MAXON_RATE: f64 = 3.0;
// При медленном ходе в потоке остаётся поправка внешнего контура
// плюс максимально возможное запаздывание плеча на один такт.
const SHOULDER_FLOW_ERROR: f64 = pose_feedback::LIMIT + MAXON_RATE * DT;
const SHOULDER_DRIFT_NS: u64 = 3 * (DT * 1e9) as u64;

impl Safety {
    fn shoulder_drifting(&mut self, now: u64, error: Option<f64>) -> bool {
        let Some(error) = error else {
            self.shoulder_flow_error = None;
            return false;
        };
        let (then, prior) = *self.shoulder_flow_error.get_or_insert((now, error));
        let elapsed = now.saturating_sub(then);
        if elapsed < SHOULDER_DRIFT_NS {
            return false;
        }
        self.shoulder_flow_error = Some((now, error));
        // В установившемся потоке сравниваем рост ошибки, чтобы не ждать
        // исчерпания всего позиционного допуска при свободном оседании.
        elapsed <= BUS_AGE_NS
            && error.abs() > 6.0 * pose_feedback::ENCODER_STEP
            && (error - prior) * error.signum() > 4.0 * pose_feedback::ENCODER_STEP
    }
}

// Момент AK60-6 на выходе передачи. Поворот кисти ограничен 6 А, две другие оси — 9 А.
const AK60_NM_PER_A: f64 = 0.078 * 6.0 * 0.9;

struct ShoulderRecovery {
    payload: f64,
    torque_margin: f64,
    dry_angle: f64,
    cut_since: f64,
    speed: f64,
    cutting: bool,
    estimate_allowed: bool,
    reported_hold: bool,
    last_shoulder: Option<(f64, f64)>,
}

/// Выпрямление по измеренной позе при потере памяти процесса.
struct Recovery {
    tcp: V3,
    upright: Mat,
    axis: V3,
    angle: f64,
    speed: f64,
    dry_angle: f64,
    lifted: bool,
    path: Option<Path>,
}

struct Kent {
    arm: geometry::ArmModel,
    geometry: Geometry,
    bottle: Bottle,
    spec: bottle::Spec,
    camera: vision::Camera,
    expect: vision::Expect,
    /// Край кружки и неподвижная система хвата и постановки бутылки.
    mug: Option<Mug>,
    frame: Option<PickupFrame>,
    bottle_seen: Option<([f64; 2], f64)>,
    look_retry: bool,
    overhead: Option<V3>,
    overhead_depth: Option<(u64, Arc<[u8]>)>,
    flow_bias: f64,
    skip_pour: bool,
    look: Option<Look>,
    /// Последний кадр глубины: момент начала экспозиции и пиксели.
    depth: Option<(u64, Arc<[u8]>)>,
    q_meas: [f64; 6],
    pose_feedback: PoseFeedback,
    dump: Option<String>,
    program: Vec<Skill>,
    inputs: Inputs,
    outputs: Outputs,
    index: usize,
    since: f64,
    started: bool,
    q_cmd: [f64; 6],
    shoulder_setpoint: Option<f64>,
    grip: f64,
    path: Option<Path>,
    /// Поза бутылки для наклона и направление к кружке после повторного обзора.
    carry: Option<Mat>,
    toward_mug: V3,
    window: Window,
    tare_samples: Vec<scale::Sample>,
    tare: Option<scale::Tare>,
    mass: Option<Weighing>,
    filtered: Option<f64>,
    pour: Option<PourState>,
    poured: f64,
    drive: DriveModel,
    /// Разжатие с удержанием губы у упора: предел тока, А.
    open_limit: Option<f64>,
    /// Губа: прошлый отсчёт энкодера и сглаженная скорость.
    jaw_prev: Option<(f64, f64)>,
    jaw_speed: f64,
    safety: Safety,
}

fn overhead_rotation() -> Mat {
    geometry::frame([0.0, 0.0, -1.0], [0.0, 1.0, 0.0])
}

fn distance_xy(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn gather(stack: &mut vision::Stack, depth: &Option<(u64, Arc<[u8]>)>, since: f64, frames: usize) -> Result<(), String> {
    if stack.frames < frames
        && let Some((captured, data)) = depth
        && *captured >= (since * 1e9) as u64
        && *captured > stack.last_captured
    {
        stack.add(data, *captured)?;
    }
    Ok(())
}

impl Kent {
    fn new(config: Config, inputs: Inputs, outputs: Outputs) -> Self {
        Self {
            arm: config.arm,
            geometry: config.geometry,
            bottle: Bottle::new(&config.bottle),
            spec: config.bottle,
            camera: config.camera,
            expect: config.expect,
            mug: None,
            frame: None,
            bottle_seen: None,
            look_retry: false,
            overhead: config.overhead,
            overhead_depth: None,
            flow_bias: 0.0,
            skip_pour: false,
            look: None,
            depth: None,
            q_meas: [0.0; 6],
            pose_feedback: PoseFeedback::default(),
            dump: config.dump,
            program: config.program,
            inputs,
            outputs,
            index: 0,
            since: 0.0,
            started: false,
            q_cmd: [0.0; 6],
            shoulder_setpoint: None,
            grip: 0.0,
            path: None,
            carry: None,
            toward_mug: [0.0; 3],
            window: Window::default(),
            tare_samples: Vec::new(),
            tare: None,
            mass: None,
            filtered: None,
            pour: None,
            poured: 0.0,
            drive: DriveModel::default(),
            open_limit: None,
            jaw_prev: None,
            jaw_speed: 0.0,
            safety: Safety::default(),
        }
    }

    /// Сила датчика в мировых осях по углам энкодеров.
    fn world_force(&self, q: &[f64; 6], f: V3) -> V3 {
        let (_, r) = self.geometry.forward(q);
        let force = self.tare.as_ref().map_or(f, |tare| sub(f, tare.zero));
        apply(&r, force)
    }

    /// Масса в руке по мировой z силы: груз тянет в ту же сторону, что и вес схвата при тарировке.
    fn mass_of(&self, fz: f64) -> Option<f64> {
        let weight = self.tare.as_ref()?.weight;
        Some((fz - weight) * weight.signum() / G)
    }

    /// Журнал этапов в stderr: что контроллер делает и думает. Платформа очищает окружение
    /// процесса, но stderr наследуется.
    fn note(&self, t: f64, text: &str) {
        eprintln!("контроллер {t:8.3} с, навык {}: {text}", self.index);
    }

    fn next_skill(&mut self, t: f64) {
        match self.program.get(self.index) {
            Some(Skill::Grip { .. }) => self.safety.loaded = true,
            Some(Skill::Open { .. }) => self.safety.loaded = false,
            _ => {}
        }
        let what = match self.program.get(self.index) {
            Some(Skill::Weigh { .. }) => format!("взвешено {:.1} г", self.mass.map_or(f64::NAN, |m| m.kg) * 1000.0),
            Some(Skill::Tare { .. }) => {
                let tare = self.tare.as_ref().expect("тара рассчитана");
                format!("тара {:.3} Н, ноль ATI {:.4?} Н, ЦМ {:.1?} мм от ATI",
                    tare.weight, tare.zero, scale(tare.com, 1000.0))
            }
            Some(Skill::Pour { .. }) => format!("налито по весам {:.1} г", self.poured * 1000.0),
            Some(skill) => format!("готово {skill:?}").chars().take(90).collect(),
            None => String::new(),
        };
        self.note(t, &what);
        self.index += 1;
        self.since = t;
        self.path = None;
        self.window = Window::default();
    }

    /// Точка и оси навыка в мире: как есть или в системе найденной бутылки.
    fn anchored(&self, of: Option<&str>, p: V3, approach: V3, closing: V3) -> Result<(V3, V3, V3), String> {
        match of {
            None => Ok((p, approach, closing)),
            Some("бутылка") => {
                let f = self.frame.ok_or("движение от бутылки до навыка look")?;
                Ok((f.point(p), f.dir(approach), f.dir(closing)))
            }
            Some(other) => Err(format!("неизвестная опора движения «{other}»")),
        }
    }

    fn follow(&mut self, path: &Path, t: f64) -> Result<bool, String> {
        match *path {
            Path::Joint { q0, q1, t0, dur } => {
                let s = min_jerk((t - t0) / dur);
                self.q_cmd = std::array::from_fn(|i| q0[i] + s * (q1[i] - q0[i]));
                Ok(t >= t0 + dur)
            }
            Path::Line { p0, r0, p1, r1, t0, dur } => {
                let s = min_jerk((t - t0) / dur);
                let p = add(p0, scale(sub(p1, p0), s));
                let (axis, angle) = angle_axis(&matmul(&transpose(&r0), &r1));
                let r = matmul(&r0, &rot(axis, angle * s));
                self.q_cmd = self.geometry.inverse(p, &r, &self.q_cmd)?;
                Ok(t >= t0 + dur)
            }
        }
    }

    /// Ось бутылки в мире при наклоне `theta` к кружке, если захват в позе `carry`.
    fn tool_at(&self, carry: &Mat, theta: f64) -> (Mat, V3) {
        let up = [carry[0][1], carry[1][1], carry[2][1]];
        let toward = self.toward(carry);
        let k = unit(cross(up, toward));
        let r = matmul(&rot(k, theta), carry);
        (r, [r[0][1], r[1][1], r[2][1]])
    }

    /// Направление от бутылки к кружке по горизонтали, запомненное в начале налива.
    fn toward(&self, _carry: &Mat) -> V3 {
        self.toward_mug
    }

    /// Углы для горла в `mouth` при наклоне `theta`.
    fn pour_pose(&self, carry: &Mat, mouth: V3, theta: f64) -> Result<[f64; 6], String> {
        let (r, axis) = self.tool_at(carry, theta);
        let tcp = sub(mouth, scale(axis, self.spec.mouth_above_grasp));
        self.geometry.inverse(tcp, &r, &self.q_cmd)
    }

    /// Высота горла с запасом над столом для дна бутылки и над краем кружки для струи.
    fn mouth_height(&self, theta: f64, mug: Mug) -> f64 {
        let lowest = self.spec.height * theta.cos() + self.spec.radius * theta.sin() + 0.015;
        lowest.max(mug.rim_z + 0.03)
    }

    /// Горло над кружкой при установившейся струе. Высота от текущего наклона
    /// `theta`, снос от рабочего наклона `flow`.
    fn aim(&self, carry: &Mat, theta: f64, flow: f64, volume: f64) -> V3 {
        let mug = self.mug.expect("кружка найдена до налива");
        let toward = self.toward(carry);
        let (_, axis) = self.tool_at(carry, flow);
        let z = self.mouth_height(theta, mug);
        let jet = self.bottle.jet(flow, volume, G);
        let drift = bottle::landing(scale(axis, jet.speed), z - mug.rim_z, G);
        let along = dot(drift, toward);
        let shift = along.clamp(0.0, mug.radius - 0.012);
        let c = [mug.center[0], mug.center[1], z];
        sub(c, scale(toward, shift))
    }

    /// Пуск: наводим горло по середине диапазона точек падения, от первой
    /// оторвавшейся струи до струи с запасом напора на движение бутылки.
    fn launch_aim(&self, carry: &Mat, theta: f64, volume: f64, head: f64) -> V3 {
        let mug = self.mug.expect("кружка найдена до налива");
        let z = self.mouth_height(theta, mug);
        let toward = self.toward(carry);
        // Оценка порога отрыва 0,15 м/с. Средняя скорость по сегменту среза
        // при слабом потоке составляет около 0,6 скорости у нижней кромки.
        let detach_speed: f64 = 0.15;
        let detach_head = (detach_speed / 0.6).powi(2) / (2.0 * G);
        // Ускорение порядка 0,1 g поперёк полости радиуса 40 мм меняет
        // высоту поверхности у кромки на величину порядка 4 мм.
        let far_head = head + 0.1 * self.spec.radius;
        let land = |head| {
            let tilt = self.bottle.theta_for_head(volume, head);
            let (_, axis) = self.tool_at(carry, tilt);
            let jet = self.bottle.jet(tilt, volume, G);
            let (_, across) = self.tool_at(carry, tilt - std::f64::consts::FRAC_PI_2);
            let origin = scale(across, jet.mouth_offset);
            let drift = bottle::landing(scale(axis, jet.speed), z + origin[2] - mug.rim_z, G);
            dot(add(origin, drift), toward)
        };
        let shift = 0.5 * (land(detach_head.min(far_head)) + land(far_head));
        sub([mug.center[0], mug.center[1], z], scale(toward, shift))
    }

    /// Запас по низу бутылки и стенке кружки вдоль проверяемого пути.
    fn pour_clearance(&self, q: &[f64; 6], mug: Mug) -> bool {
        self.pour_clearance_with_margin(q, mug, 0.005)
    }

    fn pour_clearance_with_margin(&self, q: &[f64; 6], mug: Mug, margin: f64) -> bool {
        let (tcp, r) = self.geometry.forward(q);
        let axis = [r[0][1], r[1][1], r[2][1]];
        let bottom = self.spec.mouth_above_grasp - self.spec.height;
        let vertical_radius = self.spec.radius * (1.0 - axis[2].powi(2)).max(0.0).sqrt();
        [bottom, 0.0, bottom + 0.195, self.spec.mouth_above_grasp].into_iter().all(|h| {
            let p = add(tcp, scale(axis, h));
            let at_neck = h == self.spec.mouth_above_grasp;
            let radius = if at_neck { 0.014 } else { self.spec.radius };
            p[2] - vertical_radius > margin
                && (p[2] - radius > mug.rim_z + margin
                    || distance_xy([p[0], p[1]], mug.center) > mug.outer + radius + margin)
        })
    }

    fn joint_clearance(&self, q0: [f64; 6], q1: [f64; 6], mug: Mug) -> bool {
        (0..=32).all(|i| {
            let f = f64::from(i) / 32.0;
            self.pour_clearance(&std::array::from_fn(|j| q0[j] + f * (q1[j] - q0[j])), mug)
        })
    }

    /// Проверяем позы на полном и остаточном объёме и переходы между ними.
    fn check_pour_candidate(
        &self, carry: &Mat, start: [f64; 6], mug: Mug, volume: f64, end_volume: f64, head: f64,
    ) -> Result<[f64; 6], String> {
        let dry = (self.bottle.theta_for_head(volume, 0.0) - 10f64.to_radians()).max(0.0);
        let launch = self.launch_aim(carry, dry, volume, head);
        let mut q = start;
        let pose = |mouth, theta, near: &[f64; 6]| {
            let (r, axis) = self.tool_at(carry, theta);
            self.geometry.inverse(sub(mouth, scale(axis, self.spec.mouth_above_grasp)), &r, near)
        };
        let first = pose(launch, dry, &q)?;
        if !self.joint_clearance(start, first, mug) {
            return Err("на сухом подходе мало зазора".into());
        }
        q = first;
        let flow = self.bottle.theta_for_head(volume, head);
        let check = |mouth, theta, q: [f64; 6]| -> Result<[f64; 6], String> {
            let next = pose(mouth, theta, &q)?;
            if next.iter().zip(q).any(|(a, b)| (a - b).abs() > 0.45) || !self.pour_clearance(&next, mug) {
                return Err("мало зазора или разрыв ветви суставов".into());
            }
            Ok(next)
        };
        for i in 1..=12 {
            let theta = dry + (flow - dry) * f64::from(i) / 12.0;
            q = check(self.launch_aim(carry, theta, volume, head), theta, q)?;
        }
        for i in 0..=14 {
            let remaining = volume + (end_volume - volume) * f64::from(i) / 14.0;
            let theta = self.bottle.theta_for_head(remaining, head);
            let mouth = self.aim(carry, theta, theta, remaining);
            let (_, axis) = self.tool_at(carry, theta);
            let (_, across) = self.tool_at(carry, theta - std::f64::consts::FRAC_PI_2);
            let jet = self.bottle.jet(theta, remaining, G);
            let lip = add(mouth, scale(across, jet.mouth_offset));
            let impact = add(lip, bottle::landing(scale(axis, jet.speed), lip[2] - mug.rim_z, G));
            if distance_xy([impact[0], impact[1]], mug.center) + 0.006 > mug.radius {
                return Err("расчётная струя за краем кружки".into());
            }
            q = check(mouth, theta, q)?;
        }
        let (tcp, _) = self.geometry.forward(&q);
        let theta = self.bottle.theta_for_head(end_volume, head);
        let dry_cut = self.bottle.theta_for_head(end_volume, -0.008);
        for i in 1..=8 {
            let angle = theta + (dry_cut - theta) * f64::from(i) / 8.0;
            let (r, axis) = self.tool_at(carry, angle);
            q = check(add(tcp, scale(axis, self.spec.mouth_above_grasp)), angle, q)?;
            if i == 8 {
                let raised = add(tcp, [0.0, 0.0, 0.08]);
                let raised_q = self.geometry.inverse(raised, &r, &q)?;
                let mut upright = sub(raised, scale(self.toward(carry), 0.05));
                upright[2] = upright[2].max(0.20);
                let upright_q = self.geometry.inverse(upright, carry, &raised_q)?;
                if !self.joint_clearance(q, raised_q, mug) || !self.joint_clearance(raised_q, upright_q, mug) {
                    return Err("мало зазора при выпрямлении".into());
                }
                if let Some(Skill::Move { p, approach, closing, of, .. }) = self.program.get(self.index + 1) {
                    let (p, approach, closing) = self.anchored(of.as_deref(), *p, *approach, *closing)?;
                    let place = self.geometry.inverse(p, &geometry::frame(approach, closing), &upright_q)?;
                    if !self.joint_clearance(upright_q, place, mug) {
                        return Err("мало зазора на возврате к месту постановки".into());
                    }
                }
            }
        }
        Ok(first)
    }

    fn plan_pour(&mut self, t: f64, mug: Mug, upper: f64) -> Result<([f64; 6], Option<[f64; 6]>), String> {
        let (p, original) = self.geometry.forward(&self.q_cmd);
        let state = self.pour.as_ref().expect("задано");
        let (head, remaining) = (state.head, (upper - state.target / self.spec.density).max(0.0));
        let delta = [mug.center[0] - p[0], mug.center[1] - p[1], 0.0];
        if norm(delta) < mug.outer {
            return Err("кружка слишком близко к удерживаемой бутылке".into());
        }
        let up = [original[0][1], original[1][1], original[2][1]];
        self.toward_mug = unit(sub(delta, scale(up, dot(delta, up))));
        let toward = self.toward_mug;
        let nominal_radius = self.geometry.l1 + self.geometry.e_roll + self.geometry.l2b + mug.outer;
        let planned = if self.overhead.is_none() {
            let dry = (self.bottle.theta_for_head(upper, 0.0) - 10f64.to_radians()).max(0.0);
            self.pour_pose(&original, self.launch_aim(&original, dry, upper, head), dry)
        } else if self.frame.is_some_and(|f| dot(f.across, toward) < 0.0) {
            Err("кружка с другой стороны схвата; проверяю подход через вертикальную позу".into())
        } else if mug.center[0].hypot(mug.center[1]) > nominal_radius {
            Err("кружка за обычной рабочей зоной; проверяю вынос с промежуточной позой".into())
        } else if dot(apply(&original, [0.0, 0.0, 1.0]), delta).abs() > MUG_POSITION_MARGIN {
            Err("новое направление к кружке требует пересогласовать ось отсечки".into())
        } else {
            self.check_pour_candidate(&original, self.q_cmd, mug, upper, remaining, head)
        };
        match planned {
            Ok(dry) => {
                self.carry = Some(original);
                return Ok((dry, None));
            }
            Err(reason) => self.note(t, &format!("прямой подход: {reason}")),
        }
        let mut reason = String::from("нет свободной ветви выноса");
        // Сначала совмещаем ось быстрого вращения кисти с осью отсечки.
        // Остальные азимуты дают возможность обойти пределы суставов и вылета.
        for degrees in [-90.0_f64, 90.0, -75.0, 75.0, -45.0, 45.0, 0.0] {
            let a = apply(&rot([0.0, 0.0, 1.0], degrees.to_radians()), toward);
            let r = geometry::frame(a, cross([0.0, 0.0, 1.0], a));
            // Сначала вертикальная промежуточная поза, затем сухой вынос с другим хватом по азимуту.
            let waypoint = add(p, [-0.025, 0.0, 0.045]);
            let Ok(q) = self.geometry.inverse(waypoint, &r, &self.q_cmd) else { continue };
            if !self.joint_clearance(self.q_cmd, q, mug) {
                continue;
            }
            match self.check_pour_candidate(&r, q, mug, upper, remaining, head) {
                Ok(dry) => {
                    self.note(t, &format!("другой подход: поворот вокруг вертикали, промежуточная поза, азимут к кружке {degrees:+.0}°"));
                    self.carry = Some(r);
                    return Ok((q, Some(dry)));
                }
                Err(e) => reason = e,
            }
        }
        Err(reason)
    }

    fn record_static(&mut self, wrench: Option<Wrench>, mass: Option<f64>, second_half: bool) {
        if let Some(wrench) = wrench {
            let (_, r) = self.geometry.forward(&self.q_meas);
            self.window.add(self.q_meas, r[2], wrench, mass, second_half);
        }
    }

    fn flow_alarm(
        &mut self, t: f64, raw_mass: Option<f64>, mug: Mug, carry: &Mat, angle: f64, speed: f64,
    ) -> Option<String> {
        let state = self.pour.as_mut()?;
        let noise_angle = 0.75_f64.to_radians();
        let flow = (state.stage == Stage::Flow).then(|| {
            let volume = state.volume;
            let lo = self.bottle.jet((angle - noise_angle).max(0.0), (volume - state.volume_margin).max(0.0), G);
            let hi = self.bottle.jet(angle + noise_angle, volume + state.volume_margin, G);
            // Коэффициент острой кромки оценён, а не идентифицирован для горла ПЭТ.
            [lo.rate * 0.8, hi.rate * 1.2].map(|rate| rate * self.spec.density)
        });
        if let Some(reason) = state.guard.sample(t, raw_mass, flow, state.start_mass, speed, DT) {
            return Some(reason);
        }
        let origin = self.overhead?;
        let state = self.pour.as_mut()?;
        let previous = *state.last_rim_seen.get_or_insert(t);
        if t - previous > 0.30 {
            return Some("верхняя камера потеряла край кружки".into());
        }
        let (captured, frame) = self.overhead_depth.as_ref()?;
        if *captured <= state.last_rim_frame || t - *captured as f64 * 1e-9 > 0.1 {
            return None;
        }
        state.last_rim_frame = *captured;
        let prior = state.last_rim_center.unwrap_or(mug.center);
        let observed = vision::track_rim(frame, &self.camera, origin, self.flow_bias, Mug { center: prior, ..mug })?;
        let old = state.last_rim_center.replace(observed.center);
        state.last_rim_seen = Some(t);
        let jet = self.bottle.jet(angle, state.volume, G);
        let shift = distance_xy(observed.center, mug.center);
        if shift <= MUG_POSITION_MARGIN {
            return None;
        }
        let (tcp, measured) = self.geometry.forward(&self.q_meas);
        let axis = [measured[0][1], measured[1][1], measured[2][1]];
        let (_, across) = self.tool_at(carry, angle - std::f64::consts::FRAC_PI_2);
        let lip = add(add(tcp, scale(axis, self.spec.mouth_above_grasp)), scale(across, jet.mouth_offset));
        let impact = add(lip, bottle::landing(scale(axis, jet.speed), lip[2] - mug.rim_z, G));
        // Кадр задержан примерно на 30 мс. Поворот до прекращения течения и полёт
        // струи у края занимают ещё порядка 100–150 мс.
        let lead = old.map_or(0.0, |_| 0.18 / (t - previous).max(1.0 / 30.0));
        let projected = std::array::from_fn(|i| observed.center[i] + lead * (observed.center[i] - old.unwrap_or(observed.center)[i]));
        let unsafe_jet = [observed.center, projected].into_iter().any(|center|
            distance_xy(center, [impact[0], impact[1]]) + MUG_POSITION_MARGIN >= mug.radius);
        unsafe_jet.then(|| format!("кружка сместилась на {:.1} мм, расчётная струя выходит за край", shift * 1000.0))
    }

    fn emergency_cut(&mut self, t: f64, reason: &str) {
        let state = self.pour.as_mut().expect("задано");
        state.abort = true;
        self.skip_pour = true;
        state.stage = Stage::Cut;
        state.since = t;
        // Верхняя оценка объёма: сухая цель остаётся действительной при ошибке весов.
        state.transition_angle = self.bottle.theta_for_head(state.launch_upper, -0.012).min(state.theta);
        self.note(t, &format!("аварийная отсечка Cut → Upright: {reason}"));
    }

    fn latch(&mut self, t: f64, reason: &str) {
        if !self.safety.latched {
            self.note(t, &format!("защёлка безопасности: {reason}"));
        }
        self.safety.latched = true;
        self.skip_pour = true;
        self.open_limit = None;
    }

    fn begin_shoulder_recovery(&mut self, t: f64, missing: bool, upper: f64) {
        self.latch(t, if missing { "нет отсчётов энкодера плеча" } else { "плечо потеряло слежение" });
        self.safety.halt = true;
        self.safety.blocked = false;
        self.safety.recovery = None;
        self.pose_feedback = PoseFeedback::default();
        self.pour = None;
        self.safety.shoulder = Some(ShoulderRecovery {
            payload: upper * self.spec.density + self.spec.empty_kg,
            torque_margin: G * self.spec.grasp_mass_moment(),
            dry_angle: self.bottle.theta_for_head(upper, -0.012),
            cut_since: t,
            speed: 0.0,
            cutting: true,
            estimate_allowed: missing,
            reported_hold: false,
            last_shoulder: None,
        });
        self.note(t, "аварийная отсечка Cut → Upright без движения плечом");
    }

    fn shoulder_clearance(&self, q: &[f64; 6], mug: Mug, margin: f64) -> bool {
        let (tcp, r) = self.geometry.forward(q);
        let up = [r[0][1], r[1][1], r[2][1]];
        let bottom = self.spec.mouth_above_grasp - self.spec.height;
        // Три цилиндра корпуса, плечиков и горла из модели столкновений бутылки.
        [(0.0, 0.195, self.spec.radius), (0.195, 0.235, 0.026), (0.235, self.spec.height, 0.014)]
            .into_iter().all(|(lo, hi, radius)| {
                let (mut lo, mut hi) = (lo + bottom, hi + bottom);
                let vertical_radius = radius * (1.0 - up[2].powi(2)).max(0.0).sqrt();
                if tcp[2] + (lo * up[2]).min(hi * up[2]) - vertical_radius <= margin {
                    return false;
                }
                let rim = mug.rim_z + margin + vertical_radius - tcp[2];
                // Ограничиваем участок оси, от которого цилиндр может достать край.
                if up[2] > 1e-9 {
                    hi = hi.min(rim / up[2]);
                } else if up[2] < -1e-9 {
                    lo = lo.max(rim / up[2]);
                } else if rim < 0.0 {
                    return true;
                }
                if lo > hi {
                    return true;
                }
                let delta = [mug.center[0] - tcp[0], mug.center[1] - tcp[1], 0.0];
                let horizontal = [up[0], up[1], 0.0];
                let h = (dot(delta, horizontal) / dot(horizontal, horizontal).max(1e-12)).clamp(lo, hi);
                let separation = sub(delta, scale(horizontal, h));
                let distance = norm(separation);
                if distance <= mug.outer + margin {
                    return false;
                }
                let radial = radius * (1.0 - (dot(separation, up) / distance).powi(2)).max(0.0).sqrt();
                distance > mug.outer + margin + radial
            })
    }

    fn shoulder_recovery_step(&mut self, t: f64, mut q: [f64; 6], missing: bool) -> Option<[f64; 6]> {
        let mut state = self.safety.shoulder.take()?;
        let result = self.shoulder_target(t, &mut state, &mut q, missing);
        self.safety.shoulder = Some(state);
        result.then_some(q)
    }

    fn shoulder_target(&mut self, t: f64, state: &mut ShoulderRecovery, q: &mut [f64; 6], missing: bool) -> bool {
        let (Some(mug), Some(setpoint)) = (self.mug, self.shoulder_setpoint) else { return false };
        if missing {
            if !state.estimate_allowed {
                return false;
            }
            q[SHOULDER] = setpoint;
        }
        let tau = self.arm.gravity(q, state.payload, &self.geometry);
        let shoulder_error = if missing {
            self.arm.half_gap[SHOULDER] + (tau[SHOULDER].abs() + state.torque_margin) / self.arm.stiffness[SHOULDER]
        } else { 0.0 };
        // Когда энкодер доступен, учитываем оседание за время доставки команды.
        let lead = 0.5 * BUS_AGE_NS as f64 * 1e-9;
        let previous = std::mem::replace(&mut state.last_shoulder, (!missing).then_some((t, q[SHOULDER])));
        let drift = previous.filter(|(then, _)| !missing && t > *then && t - then <= 2.0 * DT)
            .map_or(0.0, |(then, angle)| (q[SHOULDER] - angle) * lead / (t - then));
        let mut predicted = *q;
        predicted[SHOULDER] += drift;
        let (_, r) = self.geometry.forward(q);
        let up = [r[0][1], r[1][1], r[2][1]];
        let roll = [r[0][2], r[1][2], r[2][2]];
        let vertical = [0.0, 0.0, 1.0];
        let tilt = up[2].clamp(-1.0, 1.0).acos();
        let dry = (state.dry_angle - shoulder_error).max(0.0);
        if state.cutting && tilt <= dry {
            state.cutting = false;
            state.speed = 0.0;
            self.note(t, "конец аварийной отсечки без движения плечом");
        }
        let margin = 0.005 + shoulder_error * (self.geometry.l1 + self.geometry.e_roll
            + self.geometry.l2b + self.geometry.tcp + self.spec.height);

        // Быстрая отсечка вращением кисти сохраняет центр захвата. Дальше
        // выпрямляем ось бутылки и при необходимости добавляем подъём локтем.
        let projected = sub(vertical, scale(roll, roll[2]));
        let roll_error = dot(cross(up, projected), roll).atan2(dot(up, projected));
        let axis = cross(up, vertical);
        const ROLL_RATE: f64 = 6.0;
        // При удерживаемом плече сначала идём к сухой границе. Если
        // отсчёт ещё не пересёк её за время полного поворота кисти,
        // задаём небольшое превышение против квантования и отставания.
        let cut_target = if missing && t - state.cut_since < std::f64::consts::PI / ROLL_RATE {
            dry
        } else {
            (dry - 0.75_f64.to_radians()).max(0.0)
        };
        let roll_cut = state.cutting && roll_error.abs() > 0.01;
        let (rate, accel, angle) = if roll_cut {
            (ROLL_RATE, 150.0, (tilt - cut_target).min(roll_error.abs()))
        } else {
            (1.5, 15.0, (tilt - if state.cutting { cut_target } else { 0.0 }).max(0.0))
        };
        let speed = (state.speed + accel * DT).min(rate).min((2.0 * accel * angle).sqrt());
        // Команда может опережать отсчёт на время штатной доставки и слежения.
        let travel = (speed * (DT + BUS_AGE_NS as f64 * 1e-9)).min(angle);
        let desired = if roll_cut {
            matmul(&rot(roll, travel.copysign(roll_error)), &r)
        } else if norm(axis) > 1e-9 {
            matmul(&rot(unit(axis), travel), &r)
        } else { r };
        // Поиск поднимающего хода локтя в обе стороны от измеренной позы.
        let elbow_step = MAXON_RATE * (DT + BUS_AGE_NS as f64 * 1e-9);
        let desired_up = [desired[0][1], desired[1][1], desired[2][1]];
        let desired_roll = [desired[0][2], desired[1][2], desired[2][2]];
        let rise_per_rad = self.geometry.tcp * cross(desired_up, desired_roll)[2];
        let lift = if drift != 0.0 && rise_per_rad.abs() > self.geometry.tcp / 4.0 {
            // Поворот вокруг оси бутылки сохраняет её наклон, но может поднять
            // TCP. Упреждаем потерю высоты центра запястья за срок команды
            // и постоянную времени позиционного контура AK60-6 (1/30 с).
            let wrist_z = |q: [f64; 6]| self.geometry.h0 + self.geometry.l1 * f64::cos(q[SHOULDER])
                + (self.geometry.e_roll + self.geometry.l2b) * f64::cos(q[SHOULDER] + q[2]);
            let descent = (wrist_z(*q) - wrist_z(predicted)).max(0.0) / lead;
            (descent * (BUS_AGE_NS as f64 * 1e-9 + 1.0 / 30.0) / rise_per_rad).clamp(-0.08, 0.08)
        } else { 0.0 };
        for twist in [lift, 0.0, -0.04, 0.04, -0.08, 0.08] {
            let target = matmul(&rot(desired_up, twist), &desired);
            for elbow in [0.0, -0.5, 0.5, -1.0, 1.0] {
                let mut near = predicted;
                near[2] += elbow * elbow_step;
                if !self.geometry.joint_within(2, near[2]) {
                    continue;
                }
                let Some(goal) = self.geometry.wrist(&target, &near) else { continue };
                if (2..6).any(|i| (goal[i] - q[i]).abs() > TRACKING_LIMIT)
                    || !(0..=4).all(|i| {
                        let s = f64::from(i) / 4.0;
                        let along = std::array::from_fn(|j| q[j] + s * (goal[j] - q[j]));
                        if missing {
                            self.pour_clearance_with_margin(&along, mug, margin)
                        } else {
                            self.shoulder_clearance(&along, mug, margin)
                        }
                    })
                {
                    continue;
                }
                let load = self.arm.gravity(&goal, state.payload, &self.geometry);
                let bare = self.arm.gravity(&goal, 0.0, &self.geometry);
                if (3..6).any(|i| load[i].abs().max(bare[i].abs()) + state.torque_margin
                    >= AK60_NM_PER_A * if i == 5 { 6.0 } else { 9.0 })
                {
                    continue;
                }
                self.q_cmd[SHOULDER] = goal[SHOULDER];
                self.q_cmd[2..].copy_from_slice(&goal[2..]);
                state.speed = speed;
                state.reported_hold = false;
                return true;
            }
        }
        if !state.reported_hold {
            self.note(t, &format!(
                "нет шага выпрямления: плечо {:.2}° ± {:.3}°, локоть {:.2}°, наклон {:.2}°, груз до {:.3} кг, момент запястья {:.2} Н·м + запас {:.2} Н·м",
                q[SHOULDER].to_degrees(), shoulder_error.to_degrees(), q[2].to_degrees(), tilt.to_degrees(),
                state.payload, tau[4].abs(), state.torque_margin));
            state.reported_hold = true;
        }
        false
    }

    fn begin_recovery(&mut self, t: f64, q: [f64; 6]) {
        self.q_meas = q;
        self.q_cmd = q;
        self.drive.reset(t, q);
        self.pose_feedback = PoseFeedback::default();
        self.path = None;
        self.look = None;
        if let Some((state, carry)) = self.pour.as_mut().zip(self.carry.as_ref()) {
            let (tcp, r) = self.geometry.forward(&q);
            let up = |r: &Mat| [r[0][1], r[1][1], r[2][1]];
            state.theta = dot(up(&r), up(carry)).clamp(-1.0, 1.0).acos();
            state.omega = 0.0;
            state.cut_from = Some(tcp);
            state.path = None;
            state.lifted = false;
            self.emergency_cut(t, "возврат по свежим энкодерам");
            return;
        }
        self.pour = None;
        self.carry = None;
        if !self.safety.loaded {
            self.safety.halt = true;
            return;
        }
        let (tcp, r) = self.geometry.forward(&q);
        let up = [r[0][1], r[1][1], r[2][1]];
        let vertical = [0.0, 0.0, 1.0];
        let axis = cross(vertical, up);
        let angle = dot(vertical, up).clamp(-1.0, 1.0).acos();
        self.safety.halt = self.frame.is_none();
        if !self.safety.halt && let Some(pour) = self.program.iter().position(|s| matches!(s, Skill::Pour { .. })) {
            // После выпрямления исполнится только хвост с проверенным местом постановки.
            self.index = self.index.max(pour + 1);
            self.since = t;
        }
        if angle > 0.75_f64.to_radians() && norm(axis) > 1e-6 {
            let axis = unit(axis);
            let upright = matmul(&rot(axis, -angle), &r);
            // Сначала пересечь границу сухого горла. Полный выпрямляющий ход
            // вокруг неподвижного TCP может вывести запястье к сингулярности.
            let full = self.bottle.capacity();
            let upper = self.filtered.filter(|mass| *mass >= self.spec.empty_kg).map_or(full, |mass| {
                ((mass - self.spec.empty_kg).max(0.0) / self.spec.density + 0.02 / (G * self.spec.density)).min(full)
            });
            let dry_angle = self.bottle.theta_for_head(upper, -0.012).min(angle);
            self.safety.recovery = Some(Recovery {
                tcp, upright, axis, angle, speed: 0.0, dry_angle, lifted: false, path: None,
            });
            self.note(t, "аварийная отсечка Cut → Upright по измеренной позе");
        } else if self.safety.halt {
            self.note(t, "вертикальное удержание: место постановки не подтверждено");
        }
    }

    fn recovery_step(&mut self, t: f64) -> Result<(), String> {
        let mut state = self.safety.recovery.take().expect("задано выпрямление");
        let cutting = (state.angle - state.dry_angle).abs() >= 1e-4 || state.speed.abs() >= 0.05;
        if cutting {
            let (angle, speed) = approach_angle(state.angle, state.speed, state.dry_angle, 8.0, 150.0, DT);
            let r = matmul(&rot(state.axis, angle), &state.upright);
            let q = self.geometry.inverse(state.tcp, &r, &self.q_cmd)?;
            // Даём внутренним приводам догнать команду, пока есть запас до
            // порога слежения. Следующий шаг снова требует свежих энкодеров.
            if q.iter().zip(self.q_meas).all(|(goal, actual)| (goal - actual).abs() < TRACKING_LIMIT / 2.0) {
                self.q_cmd = q;
                state.angle = angle;
                state.speed = speed;
            }
        } else {
            if state.path.is_none() {
                let (p, r) = self.geometry.forward(&self.q_cmd);
                state.path = Some(if state.lifted {
                    let toward = cross(state.axis, [0.0, 0.0, 1.0]);
                    let mut tcp = sub(p, scale(toward, 0.05));
                    tcp[2] = tcp[2].max(0.20);
                    let q1 = self.geometry.inverse(tcp, &state.upright, &self.q_cmd)?;
                    Path::Joint { q0: self.q_cmd, q1, t0: t, dur: 2.5 }
                } else {
                    Path::Line { p0: p, r0: r, p1: add(p, [0.0, 0.0, 0.08]), r1: r, t0: t, dur: 1.2 }
                });
            }
            if self.follow(state.path.as_ref().expect("путь задан"), t)? {
                if state.lifted {
                    self.note(t, "бутылка выпрямлена после перезапуска");
                    self.since = t;
                    return Ok(());
                }
                state.lifted = true;
                state.path = None;
            }
        }
        self.safety.recovery = Some(state);
        Ok(())
    }

    fn pour_step(&mut self, t: f64, wrench: Option<Wrench>, raw_mass: Option<f64>) -> Result<bool, String> {
        let Some(mug) = self.mug else { return Err("налив без кружки: сначала навык look".into()) };
        let Some(mass) = self.filtered else { return Err("налив без взвешивания".into()) };
        let state = self.pour.as_mut().expect("состояние налива задано");
        let measured = ((mass - self.spec.empty_kg) / self.spec.density).max(0.0);
        // На сухих участках и при выпрямлении весы видят ускорение, а объём держим прежним.
        let dt = DT;
        state.volume = if state.volume.is_nan() {
            ((state.start_mass - self.spec.empty_kg) / self.spec.density).max(0.0)
        } else if matches!(state.stage, Stage::Tilt | Stage::Flow | Stage::Cut | Stage::Settle) {
            measured.clamp((state.volume - MAX_FLOW * dt).max(0.0), state.volume + MAX_FLOW * dt)
        } else {
            state.volume
        };
        let volume = state.volume;
        let upper = match state.stage {
            Stage::Approach => volume + state.volume_margin,
            Stage::Tilt => state.launch_upper,
            _ => (volume + state.volume_margin).min(state.launch_upper),
        };
        let poured = (state.start_mass - self.spec.empty_kg) - volume * self.spec.density;
        self.poured = poured;
        if self.carry.is_none() {
            let head = state.head;
            match self.plan_pour(t, mug, upper) {
                Ok((first, dry_target)) => {
                    let carry = self.carry.expect("поза налива");
                    let theta = (self.bottle.theta_for_head(upper, 0.0) - 10f64.to_radians()).max(0.0);
                    let mouth = self.launch_aim(&carry, theta, upper, head);
                    let state = self.pour.as_mut().expect("задано");
                    state.theta = theta;
                    state.mouth = mouth;
                    state.transition_angle = self.bottle.theta_for_head(upper, head);
                    state.launch_upper = upper;
                    state.path = Some(Path::Joint {
                        q0: self.q_cmd, q1: first, t0: t, dur: if dry_target.is_some() { 1.5 } else { 3.0 },
                    });
                    state.dry_target = dry_target;
                }
                Err(reason) => {
                    self.skip_pour = true;
                    self.note(t, &format!("отказ от налива: кружка недостижима для безопасного налива ({reason}), бутылку ставлю обратно"));
                    return Ok(true);
                }
            }
        }
        let carry = self.carry.expect("поза налива");
        let state = self.pour.as_mut().expect("задано");
        let stage = state.stage;
        let (theta_now, mouth_now) = (state.theta, state.mouth);
        if (t * 250.0).round() as i64 % 125 == 0 {
            self.note(t, &format!("{stage:?}: наклон {:.1}°, горло ({:.0}, {:.0}, {:.0}) мм, в бутылке {:.0} мл, налито {:.1} г",
                theta_now.to_degrees(), mouth_now[0] * 1e3, mouth_now[1] * 1e3, mouth_now[2] * 1e3, volume * 1e6, poured * 1e3));
        }
        let state = self.pour.as_mut().expect("состояние налива задано");
        match stage {
            Stage::Approach => {
                let path = self.pour.as_mut().expect("задано").path.take().expect("путь задан");
                let done = self.follow(&path, t)?;
                let state = self.pour.as_mut().expect("задано");
                state.path = Some(path);
                if done && let Some(q1) = state.dry_target.take() {
                    state.path = Some(Path::Joint { q0: self.q_cmd, q1, t0: t, dur: 3.0 });
                } else if done {
                    state.stage = Stage::Tilt;
                    state.since = t;
                    state.began = t;
                    state.path = None;
                }
            }
            Stage::Tilt | Stage::Flow => {
                let (theta0, mouth0, target_g) = (state.theta, state.mouth, state.target);
                // Последние 20 г — напором 0.8 от рабочего: расход меньше, упреждение отсечки
                // и ошибка весов в граммах тоже.
                let head = if stage == Stage::Flow && poured > target_g - 0.020 { state.head * 0.8 } else { state.head };
                let cap = self.bottle.theta_for_head(upper, state.head);
                let target = if stage == Stage::Tilt {
                    state.transition_angle.min(cap)
                } else {
                    self.bottle.theta_for_head(upper, head)
                };
                let (theta, omega) = flow_angle(stage, theta0, state.omega, target, cap);
                let (_, measured_r) = self.geometry.forward(&self.q_meas);
                let up = |r: &Mat| [r[0][1], r[1][1], r[2][1]];
                let actual_angle = dot(up(&carry), up(&measured_r)).clamp(-1.0, 1.0).acos();
                // Скорость по энкодерам сглаживаем, чтобы квант угла не гнал фазу.
                let actual_speed = state.measured_tilt.map_or(0.0, |(previous, speed)| {
                    speed + ((actual_angle - previous) - speed * DT) / TILT_SPEED_FILTER_S
                });
                let lead = state.lead;
                let began = state.began;
                let max_s = state.max_s;
                if let Some(reason) = self.flow_alarm(t, raw_mass, mug, &carry, actual_angle, actual_speed) {
                    self.emergency_cut(t, &reason);
                    return Ok(false);
                }
                // Упреждение: отставание фильтра и вода, что вытечет за время отсечки.
                let flow = self.bottle.jet(theta, volume, G).rate.min(MAX_FLOW) * self.spec.density;
                let anticipation = lead + flow * (FILTER_S + 0.15);
                let cut = poured >= target_g - anticipation || t - began >= max_s;
                let cut_angle = cut.then(|| self.bottle.theta_for_head(upper, -0.008));
                let goal = if stage == Stage::Tilt {
                    self.launch_aim(&carry, theta, upper, head)
                } else {
                    self.aim(&carry, theta, target, upper)
                };
                // Горло к точке наводки — сглаженно (постоянная 0.5 с), без ступенек скорости.
                let step = 0.03 * dt;
                let mouth = std::array::from_fn(|i| mouth0[i] + ((goal[i] - mouth0[i]) * dt / 0.5).clamp(-step, step));
                match self.pour_pose(&carry, mouth, theta) {
                    Ok(q) => self.q_cmd = q,
                    Err(reason) => {
                        self.emergency_cut(t, &reason);
                        return Ok(false);
                    }
                }
                let state = self.pour.as_mut().expect("задано");
                state.theta = theta;
                state.omega = omega;
                state.mouth = mouth;
                state.measured_tilt = Some((actual_angle, actual_speed));
                if stage == Stage::Tilt && tilt_ready((theta, omega), (actual_angle, actual_speed), target) {
                    state.stage = Stage::Flow;
                    state.since = t;
                }
                if let Some(angle) = cut_angle {
                    state.stage = Stage::Cut;
                    state.since = t;
                    state.transition_angle = angle.min(theta);
                    self.note(t, &format!("начало отсечки: команда {:.2}°, по энкодерам {:.2}°, цель {:.2}°, налито {:.1} г",
                        theta.to_degrees(), actual_angle.to_degrees(), angle.min(theta).to_degrees(), poured * 1e3));
                }
            }
            Stage::Cut => {
                // Ось наклона совпадает с осью вращения кисти: отсечка — быстрый поворот кистью вокруг
                // центра захвата (AK60-6 до ~10 рад/с), полоса медленной струи проходится за миллисекунды.
                let target = state.transition_angle;
                let (theta, omega) = approach_angle(state.theta, state.omega, target, 8.0, 150.0, dt);
                let tcp = match state.cut_from {
                    Some(tcp) => tcp,
                    None => {
                        let (tcp, _) = self.geometry.forward(&self.q_cmd);
                        state.cut_from = Some(tcp);
                        tcp
                    }
                };
                let (r, _) = self.tool_at(&carry, theta);
                self.q_cmd = self.geometry.inverse(tcp, &r, &self.q_cmd)?;
                let state = self.pour.as_mut().expect("задано");
                state.theta = theta;
                state.omega = omega;
                if (theta - target).abs() < 1e-4 && omega.abs() < 0.05 {
                    state.stage = if state.abort { Stage::Upright } else { Stage::Settle };
                    state.since = t;
                    self.note(t, if self.pour.as_ref().is_some_and(|s| s.abort) { "конец аварийной отсечки, выпрямление" } else { "конец команды отсечки, начало выдержки" });
                }
            }
            Stage::Settle => {
                if t - state.since > 0.6 {
                    state.stage = Stage::Upright;
                    state.since = t;
                }
            }
            Stage::Upright => {
                if state.path.is_none() {
                    let lifted = state.lifted;
                    let (p, r) = self.geometry.forward(&self.q_cmd);
                    let path = if !lifted {
                        // Сначала поднять бутылку с прежним наклоном: вода не течёт, дно уходит от стола.
                        Path::Line { p0: p, r0: r, p1: add(p, [0.0, 0.0, 0.08]), r1: r, t0: t, dur: 1.2 }
                    } else {
                        // Потом выпрямить, отводя горло от кружки, центр захвата не ниже 20 см.
                        let toward = self.toward(&carry);
                        let mut tcp = sub(p, scale(toward, 0.05));
                        tcp[2] = tcp[2].max(0.20);
                        Path::Joint { q0: self.q_cmd, q1: self.geometry.inverse(tcp, &carry, &self.q_cmd)?, t0: t, dur: 2.5 }
                    };
                    let state = self.pour.as_mut().expect("задано");
                    state.path = Some(path);
                }
                let path = self.pour.as_mut().expect("задано").path.take().expect("путь задан");
                let done = self.follow(&path, t)?;
                let state = self.pour.as_mut().expect("задано");
                if !done {
                    state.path = Some(path);
                } else if !state.lifted {
                    state.lifted = true;
                } else {
                    state.theta = 0.0;
                    state.stage = Stage::Verify;
                    state.since = t;
                    self.window = Window::default();
                }
            }
            Stage::Verify => {
                let elapsed = t - state.since;
                if elapsed >= VERIFY_S {
                    let initial = self.mass.expect("груз взвешен");
                    if let Some(final_mass) = self.window.weighing()
                        && initial.comparable(final_mass)
                    {
                        self.poured = initial.kg - final_mass.kg;
                        self.note(t, &format!("проверка дозы: {:.1} г, запас весов ±{:.1} г",
                            self.poured * 1e3, (initial.uncertainty + final_mass.uncertainty) * 1e3));
                    } else {
                        self.note(t, "проверка дозы: нет сопоставимого статического взвешивания");
                    }
                    self.carry = None;
                    return Ok(true);
                }
                if elapsed >= WEIGH_SETTLE {
                    self.record_static(wrench, raw_mass, elapsed >= (WEIGH_SETTLE + VERIFY_S) * 0.5);
                }
            }
        }
        Ok(false)
    }

    fn stop_before_grip(&mut self, t: f64, reason: &str) {
        self.note(t, &format!("отказ до хвата: {reason}"));
        self.index = self.program.len();
        self.look = None;
    }

    fn pickup_frame(&self, origin: [f64; 2], mug: Mug) -> PickupFrame {
        let d = unit([mug.center[0] - origin[0], mug.center[1] - origin[1], 0.0]);
        let side = if d[1] < 0.0 { -1.0 } else { 1.0 };
        // Подход со стороны основания. При большом выносе по x берём бутылку вдоль x.
        let a = if d[1].abs() < 0.5 { [1.0, 0.0, 0.0] } else { scale([d[1], -d[0], 0.0], side) };
        PickupFrame { origin, a, across: [-a[1], a[0], 0.0] }
    }

    fn look_step(
        &mut self, t: f64, wrench: Option<Wrench>, view: View, dur: f64, frames: usize,
        tare_sample: bool, retry: Option<View>, verify: bool,
    ) -> Result<(), String> {
        match self.look.take() {
            None => {
                let q1 = self.geometry.inverse(view.p, &view.rotation(), &self.q_cmd)?;
                self.look = Some(Look::Moving(Path::Joint { q0: self.q_cmd, q1, t0: t, dur }));
            }
            Some(Look::Moving(path)) => {
                self.look = Some(if self.follow(&path, t)? {
                    Look::Gathering { since: t, stack: vision::Stack::new(&self.camera) }
                } else {
                    Look::Moving(path)
                });
            }
            Some(Look::Gathering { since, mut stack }) => {
                if tare_sample && t >= since + 0.4 {
                    self.record_static(wrench, None, false);
                }
                gather(&mut stack, &self.depth, since + 0.4, frames)?;
                let tare = self.window.sample().filter(|_| tare_sample);
                if stack.frames < frames || (tare_sample && tare.is_none()) {
                    if t - since > 3.0 {
                        let reason = if stack.frames < frames {
                            format!("камера: {} свежих кадров из {frames}", stack.frames)
                        } else {
                            "неподвижная тара ATI в позе камеры не набрана".into()
                        };
                        if verify {
                            self.note(t, &format!("постановка не подтверждена: {reason}"));
                            self.next_skill(t);
                        } else {
                            self.stop_before_grip(t, &reason);
                        }
                    } else {
                        self.look = Some(Look::Gathering { since, stack });
                    }
                    return Ok(());
                }
                if !verify && let Some(path) = &self.dump {
                    let _ = std::fs::write(path, stack.pgm(&self.camera));
                }
                let (tcp, r) = self.geometry.forward(&self.q_meas);
                let (bottle, mut mug, lean, bias, table_points) = match vision::scene(&stack, &self.camera, tcp, &r) {
                    Ok(scene) => {
                        let bottle = scene.bottle(&self.expect);
                        let center = bottle.as_ref().ok().map(|b| b.0);
                        let lean = center.filter(|_| verify).and_then(|c| scene.bottle_lean(c, &self.expect));
                        let (bias, table_points) = (scene.bias, scene.table_points);
                        (bottle, scene.mug(&self.camera, &self.expect, center), lean, bias, table_points)
                    }
                    Err(reason) => (Err(reason.clone()), Err(reason), None, 0.0, 0),
                };
                if mug.is_err() && (verify || self.look_retry)
                    && let Some(wide) = self.wide_mug(t, bottle.as_ref().ok().map(|b| b.0))
                {
                    mug = Ok(wide);
                }
                if !verify {
                    self.bottle_seen = bottle.as_ref().ok().copied().or(self.bottle_seen);
                    self.mug = mug.as_ref().ok().copied().or(self.mug);
                }
                let found = if verify {
                    bottle.as_ref().ok().copied().zip(mug.as_ref().ok().copied())
                } else {
                    self.bottle_seen.zip(self.mug)
                };
                let Some(((center, shoulder), new_mug)) = found else {
                    let reason = bottle.err().into_iter().chain(mug.err()).collect::<Vec<_>>().join("; ");
                    if !self.look_retry && let Some(view) = retry {
                        self.note(t, &format!("второй взгляд: {reason}"));
                        match self.geometry.inverse(view.p, &view.rotation(), &self.q_cmd) {
                            Ok(q1) => {
                                self.look_retry = true;
                                self.window = Window::default();
                                self.look = Some(Look::Moving(Path::Joint { q0: self.q_cmd, q1, t0: t, dur: dur.min(1.1) }));
                                return Ok(());
                            }
                            Err(e) => self.note(t, &format!("вторая поза недостижима: {e}")),
                        }
                    }
                    if verify {
                        self.note(t, &format!("постановка не подтверждена: {reason}"));
                        self.look_retry = false;
                        self.next_skill(t);
                    } else {
                        self.stop_before_grip(t, &reason);
                    }
                    return Ok(());
                };
                self.look_retry = false;
                self.note(t, &format!(
                    "вижу: бутылка ({:.1}, {:.1}) мм, плечики до {:.1} мм; кружка ({:.1}, {:.1}) мм, край {:.1} мм,                      радиус {:.1}/{:.1} мм; смещение глубины {:.2} мм по {} точкам стола, кадров {}",
                    center[0] * 1e3, center[1] * 1e3, shoulder * 1e3,
                    new_mug.center[0] * 1e3, new_mug.center[1] * 1e3, new_mug.rim_z * 1e3,
                    new_mug.radius * 1e3, new_mug.outer * 1e3, bias * 1e3, table_points, stack.frames));
                if verify {
                    let frame = self.frame.expect("исходная поза бутылки");
                    let error = distance_xy(center, frame.origin);
                    let mug_shift = self.mug.map_or(0.0, |old| distance_xy(old.center, new_mug.center));
                    let confirmed = error <= 0.020 && lean.is_some_and(|angle| angle.to_degrees() <= 8.0);
                    self.note(t, &format!("{}: бутылка смещена на {:.1} мм, наклон {:.1}°, кружка смещена на {:.1} мм",
                        if confirmed { "постановка подтверждена" } else { "постановка не подтверждена" },
                        error * 1e3, lean.unwrap_or(f64::NAN).to_degrees(), mug_shift * 1e3));
                    self.bottle_seen = Some((center, shoulder));
                    self.mug = Some(new_mug);
                } else {
                    self.tare_samples.extend(tare);
                    self.frame = Some(self.pickup_frame(center, new_mug));
                    // Даже при горизонтальной оси бутылки горло дальше TCP не более чем на эту длину.
                    let reach = self.geometry.l1 + self.geometry.e_roll + self.geometry.l2b + self.geometry.tcp
                        + self.spec.mouth_above_grasp + new_mug.radius;
                    if self.overhead.is_some() && new_mug.center[0].hypot(new_mug.center[1]) > reach {
                        self.stop_before_grip(t, "кружка за физическим вылетом горла");
                        return Ok(());
                    }
                }
                self.next_skill(t);
            }
        }
        Ok(())
    }

    fn wide_mug(&self, t: f64, bottle: Option<[f64; 2]>) -> Option<Mug> {
        let origin = self.overhead?;
        let (captured, data) = self.overhead_depth.as_ref()?;
        if t - *captured as f64 * 1e-9 > 0.1 {
            return None;
        }
        let camera = vision::Camera { mount: [0.0; 3], ..self.camera };
        let mut stack = vision::Stack::new(&camera);
        stack.add(data, *captured).ok()?;
        vision::scene(&stack, &camera, origin, &overhead_rotation()).ok()?.mug(&camera, &self.expect, bottle).ok()
    }

    fn recheck_mug(&mut self, t: f64, frames: usize) -> Result<(), String> {
        let origin = self.overhead.ok_or("для повторного обзора нужна верхняя камера")?;
        let camera = vision::Camera { mount: [0.0; 3], ..self.camera };
        let rotation = overhead_rotation();
        let mut stack = match self.look.take() {
            Some(Look::Gathering { stack, .. }) => stack,
            _ => vision::Stack::new(&camera),
        };
        gather(&mut stack, &self.overhead_depth, self.since, frames)?;
        if stack.frames >= frames {
            let (held, _) = self.geometry.forward(&self.q_meas);
            let old = self.mug.expect("первичный обзор");
            let result = vision::scene(&stack, &camera, origin, &rotation).and_then(|scene| {
                self.flow_bias = scene.bias;
                scene.mug(&camera, &self.expect, Some([held[0], held[1]]))
            });
            match result {
                Ok(mug) => {
                    self.note(t, &format!(
                        "повторный взгляд с бутылкой: кружка ({:.1}, {:.1}) мм, край {:.1} мм, радиус {:.1} мм, сдвиг {:.1} мм",
                        mug.center[0] * 1e3, mug.center[1] * 1e3, mug.rim_z * 1e3, mug.radius * 1e3,
                        distance_xy(old.center, mug.center) * 1e3));
                    self.mug = Some(mug);
                    self.next_skill(t);
                    return Ok(());
                }
                Err(reason) => self.note(t, &format!("повторный взгляд: {reason}")),
            }
        } else if t - self.since < 0.85 {
            self.look = Some(Look::Gathering { since: self.since, stack });
            return Ok(());
        } else {
            self.note(t, "повторный взгляд: нет свежих кадров верхней камеры");
        }
        self.skip_pour = true;
        self.note(t, "отказ от налива: край кружки не подтверждён, бутылку ставлю обратно");
        self.next_skill(t);
        Ok(())
    }

    fn run_skill(&mut self, t: f64, wrench: Option<Wrench>, raw_mass: Option<f64>) -> Result<(), String> {
        let Some(skill) = self.program.get(self.index).cloned() else { return Ok(()) };
        let elapsed = t - self.since;
        match skill {
            Skill::Open { current, t: dur } => {
                // Разжать — не в упор: упор рейки держит губу, а не ток. Губа удерживается в 2 мм от
                // упора по своему энкодеру, ток не больше заданного.
                self.open_limit = Some(current.abs());
                if elapsed >= dur {
                    self.next_skill(t);
                }
            }
            Skill::Grip { current, t: dur } => {
                self.open_limit = None;
                // Ток нарастает за 0.2 с: губа не бьёт по предмету.
                let from = self.grip;
                let s = (elapsed / 0.2).min(1.0);
                let target = from + s * (current - from);
                if elapsed >= dur {
                    self.grip = current;
                    self.next_skill(t);
                } else if s >= 1.0 {
                    self.grip = current;
                } else {
                    self.grip = target;
                }
            }
            Skill::Move { p, approach, closing, t: dur, joint, of } => {
                if self.path.is_none() {
                    let (p, approach, closing) = self.anchored(of.as_deref(), p, approach, closing)?;
                    let r1 = geometry::frame(approach, closing);
                    let (p0, r0) = self.geometry.forward(&self.q_cmd);
                    self.path = Some(if joint {
                        Path::Joint { q0: self.q_cmd, q1: self.geometry.inverse(p, &r1, &self.q_cmd)?, t0: t, dur }
                    } else {
                        Path::Line { p0, r0, p1: p, r1, t0: t, dur }
                    });
                }
                let path = self.path.take().expect("путь задан");
                let done = self.follow(&path, t)?;
                self.path = Some(path);
                if done {
                    self.next_skill(t);
                }
            }
            Skill::TareSample { t: dur } | Skill::Tare { t: dur } => {
                if elapsed >= dur * 0.5 {
                    self.record_static(wrench, None, false);
                }
                if elapsed >= dur {
                    let sample = self.window.sample().ok_or("неподвижная тара ATI не набрана")?;
                    if matches!(skill, Skill::TareSample { .. }) {
                        self.tare_samples.push(sample);
                    } else if self.tare_samples.is_empty() {
                        self.tare = Some(scale::Tare { zero: [0.0; 3], weight: dot(sample.up, sample.force), com: [0.0; 3] });
                    } else {
                        self.tare_samples.push(sample);
                        self.tare = Some(scale::Tare::fit(&self.tare_samples).ok_or("несогласованные позы тары ATI")?);
                        self.tare_samples.clear();
                    }
                    self.next_skill(t);
                }
            }
            Skill::Weigh { t: dur } => {
                if elapsed >= WEIGH_SETTLE {
                    self.record_static(wrench, raw_mass, elapsed >= (WEIGH_SETTLE + dur) * 0.5);
                }
                if elapsed >= dur {
                    let mass = self.window.weighing().ok_or("неподвижное взвешивание не набрано")?;
                    self.mass = Some(mass);
                    self.filtered = Some(mass.kg);
                    self.next_skill(t);
                }
            }
            Skill::Pour { grams, head_mm, lead_g, max_s, .. } => {
                if self.skip_pour && self.pour.is_none() {
                    self.next_skill(t);
                    return Ok(());
                }
                let previous_stage = self.pour.as_ref().map(|state| state.stage);
                if self.pour.is_none() {
                    let start = self.mass.ok_or("налив без взвешивания")?;
                    self.pour = Some(PourState {
                        stage: Stage::Approach,
                        since: t,
                        theta: 0.0,
                        mouth: [0.0; 3],
                        path: None,
                        start_mass: start.kg,
                        target: grams.max(0.0) / 1000.0,
                        lead: lead_g / 1000.0,
                        head: head_mm / 1000.0,
                        max_s,
                        began: t,
                        omega: 0.0,
                        volume: f64::NAN,
                        // Один шаг ATI в добавление к неопределённости начального взвешивания.
                        volume_margin: (start.uncertainty + 0.02 / G) / self.spec.density,
                        launch_upper: 0.0,
                        transition_angle: 0.0,
                        measured_tilt: None,
                        lifted: false,
                        cut_from: None,
                        dry_target: None,
                        guard: scale::FlowGuard::default(),
                        last_rim_frame: 0,
                        last_rim_seen: None,
                        last_rim_center: None,
                        abort: false,
                    });
                }
                let done = self.pour_step(t, wrench, raw_mass)?;
                let stage = if done { None } else { self.pour.as_ref().map(|state| state.stage) };
                if stage != previous_stage {
                    // Переход для привязки пролива и изгиба к отсчётам физики.
                    let phase = stage.map_or_else(|| "Done".into(), |stage| format!("{stage:?}"));
                    self.note(t, &format!("фаза налива {} нс: {phase}", (t * 1e9).round() as u64));
                }
                if done {
                    self.pour = None;
                    self.next_skill(t);
                }
            }
            Skill::Look { p, approach, closing, t: dur, frames, tare_sample, retry, verify } => {
                self.look_step(t, wrench, View { p, approach, closing }, dur, frames, tare_sample, retry, verify)?;
            }
            Skill::RecheckMug { frames } => self.recheck_mug(t, frames)?,
            Skill::Wait { t: dur } => {
                if elapsed >= dur {
                    self.next_skill(t);
                }
            }
        }
        Ok(())
    }
}

impl Controller for Kent {
    fn step(&mut self, observation: &Observation, _rng: &mut Rng) -> Result<Command, ControlError> {
        let now = observation.time.0;
        let t = observation.time.as_secs();
        let read = |id: SignalId| observation.latest(id).filter(|v| v.is_finite());
        let q = self.inputs.joints.map(read);
        let jaw = read(self.inputs.jaw);
        let axes = |[x, y, z]: [SignalId; 3]| Some([read(x)?, read(y)?, read(z)?]);
        let force = axes(self.inputs.force);
        let wrench = force.zip(axes(self.inputs.torque)).map(|(force, torque)| Wrench { force, torque });
        let last = self.safety.last_tick.replace(now);
        if last.is_none() {
            self.safety.boot = now;
            if now > BUS_AGE_NS {
                self.latch(t, "пуск после начала опыта, состояние программы потеряно");
                self.safety.unknown_grip = true;
                self.safety.halt = true;
            }
        }
        let feedback = q.iter().all(Option::is_some) && jaw.is_some();
        if !self.started && !self.safety.latched && now <= BUS_AGE_NS && !feedback {
            return Ok(Command::default());
        }
        if self.safety.unknown_grip && feedback
            && let Some(ids) = self.inputs.checkpoint
            && let [Some(current), Some(x), Some(y), Some(heading), Some(payload), Some(saved)] = ids.map(read)
            && (0.0..=CHECKPOINT_AGE_NS as f64 * 1e-9).contains(&(t - saved))
        {
            self.safety.unknown_grip = false;
            self.safety.loaded = current > 0.0;
            self.grip = current;
            // Геометрия губ: раскрытие около 95 мм, бутылка 80 мм, ход до упора 30 мм.
            // Отсекаем обе крайние зоны с учётом изгиба подушек и изменения диаметра.
            if self.safety.loaded && jaw.is_some_and(|x| (0.008..=0.026).contains(&x)) {
                let (sin, cos) = heading.sin_cos();
                self.frame = Some(PickupFrame { origin: [x, y], a: [cos, sin, 0.0], across: [-sin, cos, 0.0] });
                self.filtered = Some(payload);
                self.safety.halt = false;
                self.safety.blocked = true;
                self.note(t, "по контрольной точке подтверждены ток хвата и место постановки");
            } else {
                self.note(t, "постановка заблокирована: захват бутылки не подтверждён по ходу губы");
            }
        }
        if let Some(frame) = observation.frame(self.inputs.camera)
            && frame.valid
            && frame.format == PixelFormat::DepthMm16
            && self.depth.as_ref().is_none_or(|(c, _)| *c != frame.captured.0)
        {
            self.depth = Some((frame.captured.0, Arc::clone(&frame.data)));
        }
        if let Some(frame) = self.inputs.overhead.and_then(|id| observation.frame(id))
            && frame.valid && frame.format == PixelFormat::DepthMm16
            && self.overhead_depth.as_ref().is_none_or(|(c, _)| *c != frame.captured.0)
        {
            self.overhead_depth = Some((frame.captured.0, Arc::clone(&frame.data)));
        }
        let angles = q.map(|v| v.unwrap_or_default());
        let echo_stale = self.inputs.echo.is_some_and(|id| now - self.safety.boot > BUS_AGE_NS
            && read(id).is_none_or(|stamp| t - stamp > BUS_AGE_NS as f64 * 1e-9));
        let lost_request = last.is_some_and(|last| now.saturating_sub(last) > BUS_AGE_NS);
        if self.started {
            self.drive.advance(t, &self.q_cmd);
        }
        let tracking_lost = feedback && self.safety.loaded && self.started
            && self.drive.error(&angles) > TRACKING_LIMIT;
        let missing_shoulder = q[SHOULDER].is_none();
        let others_ready = jaw.is_some() && q.iter().enumerate()
            .all(|(i, v)| i == SHOULDER || v.is_some_and(|a| (a - self.q_cmd[i]).abs() <= TRACKING_LIMIT));
        let in_flow = self.pour.as_ref().is_some_and(|p| p.stage == Stage::Flow);
        let shoulder_limit = if in_flow { SHOULDER_FLOW_ERROR } else { TRACKING_LIMIT };
        let shoulder_error = angles[SHOULDER] - self.q_cmd[SHOULDER];
        let drift = if self.inputs.echo.is_some() && in_flow && feedback && !echo_stale && !lost_request {
            Some(shoulder_error)
        } else { None };
        let shoulder_lost = self.safety.shoulder_drifting(now, drift)
            || missing_shoulder || shoulder_error.abs() > shoulder_limit;
        if self.inputs.echo.is_some() && !self.safety.latched
            && self.safety.loaded && self.started && self.shoulder_setpoint.is_some()
            && !echo_stale && !lost_request && shoulder_lost && others_ready
            && let Some(pour) = &self.pour
            && matches!(pour.stage, Stage::Tilt | Stage::Flow | Stage::Cut | Stage::Settle | Stage::Upright)
        {
            let upper = if pour.stage == Stage::Tilt { pour.launch_upper } else {
                (pour.volume + pour.volume_margin).min(pour.launch_upper)
            };
            self.begin_shoulder_recovery(t, missing_shoulder, upper);
        }
        if self.safety.shoulder.is_some() {
            let measured = if !echo_stale && !lost_request && others_ready {
                self.shoulder_recovery_step(t, angles, missing_shoulder)
            } else { None };
            return Ok(self.command(t, measured, jaw));
        }
        let blocked = !feedback || echo_stale || tracking_lost;
        if blocked || lost_request {
            let reason = if !feedback { "пропала обратная связь энкодера" }
                else if echo_stale { "срок подтверждения шины истёк" }
                else if tracking_lost { "превышена ошибка слежения сустава" }
                else { "пропуск запросов шины" };
            if self.safety.latched && !self.safety.blocked {
                self.note(t, &format!("движение остановлено: {reason}"));
            }
            self.latch(t, reason);
            self.safety.blocked = true;
        }
        let frame_stale = self.safety.loaded && !self.skip_pour
            && self.program[self.index.min(self.program.len())..].iter().any(|skill| matches!(skill, Skill::Pour { .. }))
            && (self.depth.as_ref().is_none_or(|(captured, _)| now.saturating_sub(*captured) > FRAME_AGE_NS)
                || self.inputs.overhead.is_some() && self.overhead_depth.as_ref().is_none_or(|(captured, _)| now.saturating_sub(*captured) > FRAME_AGE_NS));
        if frame_stale {
            self.latch(t, "истёк срок кадра глубины");
            self.safety.blocked = true;
        }
        if blocked || self.safety.unknown_grip {
            return Ok(self.command(t, None, None));
        }
        let q = angles;
        let jaw = jaw.expect("проверена обратная связь");
        if !self.started {
            self.started = true;
            self.q_cmd = q;
            self.drive.reset(t, q);
            self.since = t;
        }
        self.q_meas = q;
        if self.safety.blocked {
            self.safety.blocked = false;
            self.begin_recovery(t, q);
        }
        let raw_mass = force.and_then(|f| self.mass_of(self.world_force(&q, f)[2]));
        // Фильтр весов в движении; статические окна используют исходные отсчёты.
        if self.mass.is_some()
            && let Some(m) = raw_mass
        {
            let alpha = DT / (FILTER_S + DT);
            self.filtered = Some(self.filtered.map_or(m, |f| f + alpha * (m - f)));
        }
        // Скорость губы по энкодеру, сглаживание 10 мс.
        if let Some((prev, then)) = self.jaw_prev
            && t > then
        {
            let raw = (jaw - prev) / (t - then);
            let alpha = (t - then) / (0.01 + t - then);
            self.jaw_speed += alpha * (raw - self.jaw_speed);
        }
        self.jaw_prev = Some((jaw, t));
        let result = if self.safety.recovery.is_some() {
            self.recovery_step(t)
        } else if self.safety.halt {
            Ok(())
        } else {
            self.run_skill(t, wrench, raw_mass)
        };
        if let Err(e) = result {
            if !self.safety.latched {
                return Err(ControlError::Execution(format!("навык {}: {e}", self.index)));
            }
            self.note(t, &format!("безопасный возврат остановлен: {e}"));
            self.safety.recovery = None;
            self.safety.halt = true;
            self.pour = None;
        }
        Ok(self.command(t, Some(q), Some(jaw)))
    }
}

impl Kent {
    fn command(&mut self, t: f64, measured: Option<[f64; 6]>, jaw: Option<f64>) -> Command {
        // Упреждение просадки: груз — то, что показали весы в руке.
        let stage = self.pour.as_ref().map(|p| p.stage);
        let mut targets = Vec::new();
        if let Some(q) = measured {
            let payload = self.filtered.unwrap_or(0.0).max(0.0);
            let track = matches!(stage, Some(Stage::Approach | Stage::Tilt | Stage::Flow));
            let hold = matches!(stage, Some(Stage::Cut | Stage::Settle));
            if let Some(state) = &self.safety.shoulder {
                let command = self.arm.compensate(&self.q_cmd, state.payload, &self.geometry);
                targets.extend((2..6).map(|i| (self.outputs.joints[i], command[i])));
            } else {
                let offset = self.pose_feedback.update(self.q_cmd, q, track, hold);
                let command = self.arm.compensate(&self.q_cmd, payload, &self.geometry);
                self.shoulder_setpoint = Some(command[SHOULDER] + offset[SHOULDER]);
                targets.extend(self.outputs.joints.iter().zip(command).zip(offset)
                    .map(|((&channel, angle), correction)| (channel, angle + correction)));
            }
        }
        // Удержание губы в 2 мм от упора: ПД по энкодеру. Приведённая масса губы с ротором около
        // 8.8 кг, 42 Н на ампер: полоса 15 рад/с, затухание 0.7.
        let grip = match self.open_limit.zip(jaw) {
            Some((limit, jaw)) => (47.0 * (0.002 - jaw) - 4.4 * self.jaw_speed).clamp(-limit, limit),
            None => self.grip,
        };
        self.grip = grip;
        if !self.safety.unknown_grip {
            targets.push((self.outputs.gripper, grip));
        }
        targets.push((self.outputs.mass, self.filtered.unwrap_or(0.0)));
        targets.push((self.outputs.poured, self.poured));
        targets.push((self.outputs.tilt, self.pour.as_ref().map_or(0.0, |p| p.theta)));
        targets.push((self.outputs.stage, self.index as f64));
        let (bx, by) = self.bottle_seen.map_or((0.0, 0.0), |([x, y], _)| (x, y));
        let [mx, my] = self.mug.map_or([0.0; 2], |m| m.center);
        let seen = [bx, by, mx, my];
        targets.extend(self.outputs.seen.iter().zip(seen).map(|(c, v)| (*c, v)));
        if let Some([echo, safe, phase, captured, shoulder_power, wrist_power]) = self.outputs.safety {
            let phase_value = match stage {
                Some(Stage::Approach) => 1.0,
                Some(Stage::Tilt) => 2.0,
                Some(Stage::Flow) => 3.0,
                Some(Stage::Cut) => 4.0,
                Some(Stage::Settle) => 5.0,
                Some(Stage::Upright) => 6.0,
                Some(Stage::Verify) => 7.0,
                None if self.safety.shoulder.as_ref().is_some_and(|s| s.cutting) => 4.0,
                None if self.safety.shoulder.is_some() => 6.0,
                None if self.safety.recovery.as_ref().is_some_and(|s| s.path.is_some() || s.lifted) => 6.0,
                None if self.safety.recovery.is_some() => 4.0,
                None => 0.0,
            };
            targets.extend([
                (echo, t),
                (safe, f64::from(self.safety.latched)),
                (phase, phase_value),
                (captured, self.depth.as_ref().map_or(0.0, |(ns, _)| *ns as f64 * 1e-9)),
                (shoulder_power, 1.0),
                (wrist_power, 1.0),
            ]);
        }
        if let Some(checkpoint) = self.outputs.checkpoint && !self.safety.unknown_grip {
            let (origin, heading) = self.frame.map_or(([0.0, 0.0], 0.0), |f| (f.origin, f.a[1].atan2(f.a[0])));
            let current = if self.safety.loaded { grip.max(0.0) } else { 0.0 };
            targets.extend(checkpoint.into_iter().zip([
                current, origin[0], origin[1], heading, self.filtered.unwrap_or(0.0), t,
            ]));
        }
        Command { targets }
    }
}

struct Args(std::vec::IntoIter<String>);

impl Args {
    fn take(&mut self, what: &str) -> Result<String, String> {
        self.0.next().ok_or_else(|| format!("нет параметра: {what}"))
    }
    fn num<T: std::str::FromStr>(&mut self, what: &str) -> Result<T, String> {
        self.take(what)?.parse().map_err(|_| format!("неверный параметр: {what}"))
    }
}

/// Контрольная точка на стороне приёмника, отдельно от процесса программы.
struct Checkpoint {
    inputs: [SignalId; 6],
    outputs: [ChannelId; 6],
    saved: Option<[f64; 6]>,
}

impl Controller for Checkpoint {
    fn step(&mut self, observation: &Observation, _rng: &mut Rng) -> Result<Command, ControlError> {
        if let [Some(a), Some(x), Some(y), Some(heading), Some(mass), Some(t)] =
            self.inputs.map(|id| observation.latest(id))
        {
            self.saved = Some([a, x, y, heading, mass, t]);
        }
        Ok(Command {
            targets: self.saved.map_or_else(Vec::new, |saved| self.outputs.into_iter().zip(saved).collect()),
        })
    }
}

fn checkpoint_worker(mut args: Args) -> Result<(), Box<dyn Error>> {
    let limit: u32 = args.num("размер сообщения")?;
    let age: u64 = args.num("срок сообщения")?;
    let mut inputs = Vec::new();
    let mut outputs = Vec::new();
    for _ in 0..6 {
        let id = SignalId(args.num("номер входа")?);
        let name = args.take("имя входа")?;
        let unit = args.take("единица входа")?;
        inputs.push(InputChannel { id, name, unit: unit.clone(), kind: InputKind::Scalar { max_age_ns: age } });
        outputs.push(OutputChannel {
            id: ChannelId(args.num("номер выхода")?), name: args.take("имя выхода")?,
            unit, max_age_ns: age,
        });
    }
    let memory = Checkpoint {
        inputs: std::array::from_fn(|i| inputs[i].id),
        outputs: std::array::from_fn(|i| outputs[i].id),
        saved: None,
    };
    let contract = ControlContract::new(inputs, outputs)?;
    serve_worker(io::stdin().lock(), io::stdout().lock(), &contract, limit, memory)?;
    Ok(())
}

fn run() -> Result<(), Box<dyn Error>> {
    let mut a = Args(std::env::args().skip(1).collect::<Vec<_>>().into_iter());
    if a.0.as_slice().first().is_some_and(|arg| arg == "--checkpoint") {
        a.take("ключ")?;
        return checkpoint_worker(a);
    }
    // Сверка модели без платформы: --gravity <программа JSON> q1..q6 груз.
    if std::env::args().nth(1).as_deref() == Some("--gravity") {
        a.take("ключ")?;
        let config: Config = serde_json::from_str(&a.take("программа JSON")?)?;
        let mut q = [0.0; 6];
        for v in &mut q {
            *v = a.num("угол")?;
        }
        let payload: f64 = a.num("груз")?;
        println!("{:?}", config.arm.gravity(&q, payload, &config.geometry));
        return Ok(());
    }
    let limit: u32 = a.num("размер сообщения")?;
    let in_age: u64 = a.num("срок входа")?;
    let out_age: u64 = a.num("срок выхода")?;
    let mut channels = Vec::new();
    let mut ids = Vec::new();
    // 6 энкодеров, энкодер схвата, 3 силы, 3 момента.
    for _ in 0..13 {
        let id = SignalId(a.num("номер входа")?);
        ids.push(id);
        channels.push(InputChannel {
            id,
            name: a.take("имя входа")?,
            unit: a.take("единица входа")?,
            kind: InputKind::Scalar { max_age_ns: in_age },
        });
    }
    // Камера глубины: номер, имя, единица, сроки экспозиции и доставки.
    let camera = SignalId(a.num("номер камеры")?);
    channels.push(InputChannel {
        id: camera,
        name: a.take("имя камеры")?,
        unit: a.take("единица камеры")?,
        kind: InputKind::Image {
            format: PixelFormat::DepthMm16,
            max_capture_age_ns: a.num("срок экспозиции")?,
            max_delivery_age_ns: a.num("срок доставки")?,
        },
    });
    let mut outputs = Vec::new();
    let mut out_ids = Vec::new();
    // 6 суставов, схват, 4 телеметрии, 4 увиденных координаты.
    for _ in 0..15 {
        let id = ChannelId(a.num("номер выхода")?);
        out_ids.push(id);
        outputs.push(OutputChannel { id, name: a.take("имя выхода")?, unit: a.take("единица выхода")?, max_age_ns: out_age });
    }
    let config: Config = serde_json::from_str(&a.take("программа JSON")?)?;
    let overhead = if config.overhead.is_some() {
        let id = SignalId(a.num("номер верхней камеры")?);
        channels.push(InputChannel {
            id,
            name: a.take("имя верхней камеры")?,
            unit: a.take("единица верхней камеры")?,
            kind: InputKind::Image {
                format: PixelFormat::DepthMm16,
                max_capture_age_ns: a.num("срок экспозиции")?,
                max_delivery_age_ns: a.num("срок доставки")?,
            },
        });
        Some(id)
    } else {
        None
    };
    let (echo, safety, checkpoint_in, checkpoint_out) = if config.fault_monitor {
        let id = SignalId(a.num("номер эха")?);
        channels.push(InputChannel {
            id, name: a.take("имя эха")?, unit: a.take("единица эха")?,
            kind: InputKind::Scalar { max_age_ns: in_age },
        });
        let mut diagnostics = [ChannelId(0); 6];
        for channel in &mut diagnostics {
            let id = ChannelId(a.num("номер выхода защиты")?);
            outputs.push(OutputChannel {
                id, name: a.take("имя выхода защиты")?, unit: a.take("единица выхода защиты")?, max_age_ns: out_age,
            });
            *channel = id;
        }
        let mut checkpoint_in = [SignalId(0); 6];
        let mut checkpoint_out = [ChannelId(0); 6];
        for (input, output) in checkpoint_in.iter_mut().zip(&mut checkpoint_out) {
            *input = SignalId(a.num("номер входа контрольной точки")?);
            channels.push(InputChannel {
                id: *input, name: a.take("имя входа контрольной точки")?,
                unit: a.take("единица входа контрольной точки")?,
                kind: InputKind::Scalar { max_age_ns: CHECKPOINT_AGE_NS },
            });
            *output = ChannelId(a.num("номер выхода контрольной точки")?);
            outputs.push(OutputChannel {
                id: *output, name: a.take("имя выхода контрольной точки")?,
                unit: a.take("единица выхода контрольной точки")?, max_age_ns: out_age,
            });
        }
        (Some(id), Some(diagnostics), Some(checkpoint_in), Some(checkpoint_out))
    } else {
        (None, None, None, None)
    };
    if a.0.next().is_some() {
        return Err("лишние параметры".into());
    }
    let contract = ControlContract::new(channels, outputs)?;
    let inputs = Inputs {
            joints: std::array::from_fn(|i| ids[i]),
            jaw: ids[6],
            force: [ids[7], ids[8], ids[9]],
            torque: [ids[10], ids[11], ids[12]],
            camera,
            overhead,
            echo,
            checkpoint: checkpoint_in,
    };
    let outputs = Outputs {
            joints: std::array::from_fn(|i| out_ids[i]),
            gripper: out_ids[6],
            mass: out_ids[7],
            poured: out_ids[8],
            tilt: out_ids[9],
            stage: out_ids[10],
            seen: [out_ids[11], out_ids[12], out_ids[13], out_ids[14]],
            safety,
            checkpoint: checkpoint_out,
    };
    let kent = Kent::new(config, inputs, outputs);
    serve_worker(io::stdin().lock(), io::stdout().lock(), &contract, limit, kent)
        .map_err(|e: ControlError| -> Box<dyn Error> { e.to_string().into() })
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_controller() -> Kent {
        let args = include_str!("../../control.toml").lines().find_map(|l| l.strip_prefix("args = ")).unwrap();
        let args: Vec<String> = serde_json::from_str(args).unwrap();
        let config: Config = serde_json::from_str(&args[args.len() - 6]).unwrap();
        let sig = SignalId(0);
        let ch = ChannelId(0);
        Kent::new(config,
            Inputs { joints: [sig; 6], jaw: sig, force: [sig; 3], torque: [sig; 3], camera: sig, overhead: Some(sig), echo: None, checkpoint: None },
            Outputs { joints: std::array::from_fn(|i| ChannelId(i as u32 + 1)), gripper: ChannelId(7),
                mass: ch, poured: ch, tilt: ch, stage: ch, seen: [ch; 4], safety: None, checkpoint: None })
    }

    #[test]
    fn модель_привода_отличает_отставание_на_отсечке_от_остановки() {
        // Кисть ведут 8 рад/с на 0.6 рад, как на аварийной отсечке. Привод по данным ходит до 6 рад/с
        // с отставанием ω/30, отсчёт приходит на два срока шины позже. Это не потеря слежения.
        let mut model = DriveModel::default();
        let mut drive = DriveModel::default();
        let mut command = [0.0; 6];
        model.reset(0.0, command);
        drive.reset(0.0, command);
        let mut seen = std::collections::VecDeque::new();
        let mut worst_plain: f64 = 0.0;
        for tick in 1..=100 {
            let t = tick as f64 * DT;
            command[5] = (8.0 * t).min(0.6);
            drive.advance(t, &command);
            seen.push_back(drive.q);
            let measured = if seen.len() > 10 { seen.pop_front().unwrap() } else { seen[0] };
            model.advance(t, &command);
            assert!(model.error(&measured) < 0.02, "такт {tick}: {}", model.error(&measured));
            worst_plain = worst_plain.max((measured[5] - command[5]).abs());
        }
        // Прежняя проверка по голой команде здесь срабатывала.
        assert!(worst_plain > TRACKING_LIMIT);
        // Привод встал: расхождение с моделью растёт и переходит порог.
        let stuck = drive.q;
        let mut lost = false;
        for tick in 101..=200 {
            let t = tick as f64 * DT;
            command[5] = 0.6 - (8.0 * (t - 100.0 * DT)).min(0.6);
            model.advance(t, &command);
            lost |= model.error(&stuck) > TRACKING_LIMIT;
        }
        assert!(lost);
    }

    #[test]
    fn обнаружение_оседания_плеча_переживает_квантование_и_пропуск() {
        let mut safety = Safety::default();
        let step = pose_feedback::ENCODER_STEP;
        let tick_ns = (DT * 1e9) as u64;
        for tick in 0..12 {
            let error = if tick % 2 == 0 { -step } else { step };
            assert!(!safety.shoulder_drifting(tick * tick_ns, Some(error)));
        }
        assert!(!safety.shoulder_drifting(12 * tick_ns, None));
        assert!(!safety.shoulder_drifting(13 * tick_ns, Some(2.0 * step)));
        assert!(safety.shoulder_drifting(16 * tick_ns, Some(8.0 * step)));
    }

    #[test]
    fn при_обрыве_энкодера_плеча_бутылка_выпрямляется_на_исправных_осях() {
        let mut kent = test_controller();
        kent.mug = Some(Mug { center: [0.45, 0.10], rim_z: 0.095, radius: 0.037, outer: 0.041 });
        let mut q = [-15.4, 67.2, 107.3, -15.4, -84.9, 11.7].map(f64::to_radians);
        kent.shoulder_setpoint = Some(q[SHOULDER]);
        kent.q_cmd = q;
        kent.grip = 0.8;
        kent.begin_shoulder_recovery(0.0, true, 0.00093);
        for tick in 1..=2000 {
            let t = f64::from(tick) * DT;
            let measured = kent.shoulder_recovery_step(t, q, true);
            let cmd = kent.command(t, measured, Some(0.015));
            assert!(cmd.targets.contains(&(kent.outputs.gripper, 0.8)));
            assert!(!cmd.targets.iter().any(|(ch, _)| *ch == kent.outputs.joints[SHOULDER]));
            if measured.is_some() {
                for i in 2..6 {
                    q[i] += 30.0 * DT * (kent.q_cmd[i] - q[i]);
                }
            }
        }
        let (_, r) = kent.geometry.forward(&q);
        assert!(r[2][1] > 2f64.to_radians().cos(), "наклон {:.2}°", r[2][1].acos().to_degrees());
        assert!(kent.safety.latched && kent.safety.halt && kent.skip_pour);
    }

    #[test]
    fn подход_выбирается_по_видимой_кружке() {
        let mut kent = test_controller();
        let cases = [
            ([0.45, -0.10], [0.45, 0.10], None, false),
            ([0.40, -0.06], [0.50, 0.15], None, false),
            ([0.50, -0.14], [0.41, 0.06], None, false),
            ([0.45, -0.10], [0.45, 0.10], Some([0.50, 0.10]), true),
            ([0.45, 0.10], [0.45, -0.10], None, true),
            ([0.45, -0.10], [0.68, 0.09], None, true),
            ([0.45, -0.10], [0.45, 0.425], None, true),
        ];
        kent.index = kent.program.iter().position(|s| matches!(s, Skill::Pour { .. })).unwrap();
        for (origin, initial, moved, waypoint) in cases {
            let pickup_mug = Mug { center: initial, rim_z: 0.095, radius: 0.037, outer: 0.041 };
            let mug = Mug { center: moved.unwrap_or(initial), ..pickup_mug };
            let frame = kent.pickup_frame(origin, pickup_mug);
            let r = geometry::frame(frame.a, frame.across);
            kent.frame = Some(frame);
            kent.mug = Some(mug);
            kent.q_cmd = kent.geometry.inverse(frame.point([0.0, -0.008, 0.20]), &r, &[0.0; 6]).unwrap();
            kent.mass = Some(Weighing { kg: 1.0332, up: [0.0, 1.0, 0.0], uncertainty: 0.001, drift: 0.0 });
            kent.filtered = Some(1.0332);
            kent.pour = None;
            kent.carry = None;
            let index = kent.index;
            kent.run_skill(0.0, None, Some(1.0332)).unwrap();
            assert_eq!(kent.index, index, "кружка {:?}", mug.center);
            assert_eq!(kent.pour.as_ref().unwrap().dry_target.is_some(), waypoint, "кружка {:?}", mug.center);
        }
        let index = kent.index;
        kent.emergency_cut(0.1, "проверка перехода");
        kent.run_skill(0.104, None, Some(1.0332)).unwrap();
        assert_eq!(kent.index, index, "отсечка не прерывает текущий навык");
        assert!(kent.skip_pour);
        assert!(matches!(kent.pour.as_ref().unwrap().stage, Stage::Cut | Stage::Upright));
    }

    #[test]
    fn pour_accepts_programs_with_or_without_legacy_deadline() {
        for program in [
            r#"{"pour":{"grams":200,"head_mm":10,"lead_g":0.5,"max_s":25}}"#,
            r#"{"pour":{"grams":200,"head_mm":10,"lead_g":0.5,"max_s":25,"finish_by_s":45.5}}"#,
        ] {
            let skill = serde_json::from_str::<Skill>(program).unwrap();
            assert!(matches!(skill, Skill::Pour { grams: 200.0, max_s: 25.0, .. }));
        }
    }

    #[test]
    fn tilt_brakes_before_flow_and_flow_does_not_chase_jumping_goal() {
        let launch = 73f64.to_radians();
        assert!(!tilt_ready((launch, 2.0), (launch, 0.0), launch));
        assert!(!tilt_ready((launch, 0.0), (launch, 0.2), launch));
        assert!(!tilt_ready((launch - 0.01, 0.0), (launch - 0.01, 0.0), launch));
        let (mut theta, mut omega) = (53f64.to_radians(), 0.0);
        for _ in 0..250 {
            (theta, omega) = flow_angle(Stage::Tilt, theta, omega, launch, launch);
            assert!(theta <= launch);
            if tilt_ready((theta, omega), (theta, omega), launch) {
                break;
            }
        }
        assert!(tilt_ready((theta, omega), (theta, omega), launch));
        let next_goal = 117f64.to_radians();
        let cap = 75f64.to_radians();
        let (mut angle, mut speed) = (theta, omega);
        for _ in 0..250 {
            (angle, speed) = flow_angle(Stage::Flow, angle, speed, next_goal, cap);
            assert!(angle <= cap && speed.abs() <= 0.1);
        }
        assert!((angle - cap).abs() < 0.002);
        let (_, braking) = flow_angle(Stage::Flow, launch, 1.0, next_goal, cap);
        assert!((braking - (1.0 - 30.0 * DT)).abs() < 1e-9);
    }
}
