use std::{fmt::Write as _, path::PathBuf};

use sim_reality::{
    AcceptanceLimit, Alignment, Axis, BuildId, Capture, Channel, Criteria, CurveBinding,
    CurveSource, Experiment, ExperimentKind, Installation, Outcome, Parameter, Profile, Receipt,
    Role, Sampling, Simulation, Target, Validation, Verdict, analyze, analyze_with_validation,
};
use sim_runtime::{LogKind, Runtime, Status};
use sim_sense::{SensorCatalog, SensorSpec};
use sim_signal::{Command, Rate, Rng, Time};
use sim_world::{CompiledDrive, CompiledJoint, CompiledJointKind, CompiledWorld, EffortChannel};

const FORCE: &str = "ati-mini40-si-40-2-force";
const TORQUE: &str = "ati-mini40-si-40-2-torque";
const GRAVITY: f64 = 9.80665;

fn repo() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn build() -> BuildId {
    BuildId {
        design: "стенд".into(),
        revision: "1".into(),
    }
}

fn observation(name: &str, unit: &str) -> Channel {
    Channel {
        name: name.into(),
        unit: unit.into(),
        role: Role::Observation,
        sampling: Sampling::Event,
        allow_invalid: false,
    }
}

fn criteria(widths: &[(Parameter, f64)]) -> Criteria {
    Criteria {
        max_condition: 30.0,
        max_reduced_chi_square: 2.0,
        max_half_width: widths.iter().copied().collect(),
    }
}

fn csv<const N: usize>(channels: [(&str, &str); N], rows: &[(u64, [f64; N])]) -> String {
    let mut csv = format!(
        "sim-reality,1,synthetic\nbuild,стенд,1,{}\ntime_ns,signal,unit,seq,value,valid\n",
        rows.last().unwrap().0
    );
    for (seq, (at, values)) in rows.iter().enumerate() {
        for ((name, unit), value) in channels.iter().zip(values) {
            writeln!(csv, "{at},{name},{unit},{seq},{value:.16},1").unwrap();
        }
    }
    writeln!(csv, "end,{}", N * rows.len()).unwrap();
    csv
}

struct Instrument {
    noise: f64,
    quantum: f64,
}

impl Instrument {
    fn from_catalog(spec: &SensorSpec) -> Self {
        Self {
            noise: spec.model["noise_std"].value().unwrap(),
            quantum: spec.model["quantum"].value().unwrap(),
        }
    }

    fn sigma(&self) -> f64 {
        self.noise.hypot(self.quantum / 12.0_f64.sqrt())
    }

    fn observe(&self, value: f64, rng: &mut Rng) -> f64 {
        ((value + self.noise * rng.normal()) / self.quantum).round() * self.quantum
    }
}

fn recovered(result: &sim_reality::Identification, parameter: Parameter, hidden: f64) {
    let estimate = result
        .estimates()
        .iter()
        .find(|e| e.parameter == parameter)
        .unwrap();
    let Outcome::Identified { value } = estimate.outcome else {
        panic!("{estimate:?}");
    };
    let error = (value / hidden - 1.0).abs() * 100.0;
    assert!(
        error <= 5.0,
        "{parameter:?}, скрытое {hidden}, оценка {value}, ошибка {error}%"
    );
}

fn receipt(id: &str, csv: &str, channels: &[Channel]) -> Receipt {
    Receipt {
        build: build(),
        log_fingerprint: format!(
            "{:016x}",
            Capture::parse(csv, channels).unwrap().fingerprint()
        ),
        capture_id: id.into(),
        calibration: "проверка привязки записи в тесте".into(),
        scope: "статический стенд".into(),
    }
}

#[test]
fn ati_offsets_and_independent_reacceptance() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/bench");
    let catalog_path = repo().join("catalog");
    let catalog = SensorCatalog::load(catalog_path.join("sensors")).unwrap();
    let channels = [("f", "N"), ("f_ref", "N"), ("m", "N*m"), ("m_ref", "N*m")];
    let models = ["сила", "момент"];
    let specs = [
        (Axis::Linear, FORCE, "f", "f_ref", "z", 0.006, 0.11, 0.045),
        (
            Axis::Angular,
            TORQUE,
            "m",
            "m_ref",
            "y",
            0.0001,
            0.0015,
            0.00065,
        ),
    ];
    let mut profile = Profile {
        build: build(),
        channels: channels.map(|(name, unit)| observation(name, unit)).into(),
        models: models.map(String::from).into(),
        experiments: Vec::new(),
        simulation: Some(Simulation {
            world: "world.toml".into(),
            catalog: Some(catalog_path),
            inputs: vec![],
            curves: vec![],
            apply: vec![],
            acceptance: vec![],
            validation_channels: None,
        }),
    };
    for (model, (axis, part, reading, reference, suffix, width, limit, uncertainty)) in
        models.into_iter().zip(specs)
    {
        let instrument = Instrument::from_catalog(catalog.get(part).unwrap());
        profile.experiments.push(Experiment {
            model: model.into(),
            input: ExperimentKind::SensorOffset {
                axis,
                reading: reading.into(),
                reference: reference.into(),
                sigma_effort: instrument.sigma(),
            },
            criteria: criteria(&[(Parameter::Bias, width)]),
        });
        let sim = profile.simulation.as_mut().unwrap();
        sim.curves.push(CurveBinding {
            model: model.into(),
            recorded: reading.into(),
            simulated: format!("{model}/{suffix}"),
            source: CurveSource::Observation,
            alignment: Alignment::Exact,
            uncertainty: Some(uncertainty),
        });
        sim.acceptance.push(AcceptanceLimit {
            model: model.into(),
            recorded: reading.into(),
            max_abs: limit,
        });
    }
    let hidden = [0.283, -0.00473];
    let generate = |seed, samples: u64| {
        let mut world = sim_world::load_and_compile(&root.join("world.toml")).unwrap();
        world.seed = seed;
        for (sensor, bias) in world.sensors.iter_mut().zip(hidden) {
            sensor.params.insert("bias".into(), bias);
        }
        let mut runtime = Runtime::load(world.clone()).unwrap();
        let sensors = sim_sense::install(&mut runtime, &world, &catalog).unwrap();
        let end = Time(samples * 1_000_000);
        assert_eq!(runtime.run_until(end).unwrap(), Status::Running);
        // Эталон стенда: поверенный груз 0,2 кг и плечо 0,1 м относительно датчика.
        let reference = 0.2 * GRAVITY;
        let force = sensors[0].signal("z").unwrap();
        let torque = sensors[1].signal("y").unwrap();
        let entries = |id: u32| {
            runtime.log().entries().iter().filter(move |entry| {
                entry.kind == LogKind::Observation && entry.id == id && entry.valid
            })
        };
        let rows = entries(force.0)
            .zip(entries(torque.0))
            .map(|(f, m)| {
                assert_eq!(f.at, m.at);
                (f.at.0, [f.value, reference, m.value, reference * 0.1])
            })
            .collect::<Vec<_>>();
        assert!(rows.len() >= samples as usize - 1);
        rows
    };
    let training = csv(channels, &generate(7412, 192));
    assert_eq!(training, csv(channels, &generate(7412, 192)));
    let report = analyze(&profile, &root, &training, None).unwrap();
    for (result, truth) in report.identifications.iter().zip(hidden) {
        recovered(result, Parameter::Bias, truth);
    }
    assert!(report.calibrations.is_empty());
    let control_channels = [channels[0], channels[2]];
    let control_rows: Vec<_> = generate(19043, 144)
        .into_iter()
        .map(|(at, [force, _, torque, _])| (at, [force, torque]))
        .collect();
    let control = csv(control_channels, &control_rows);
    // Здесь только контракт ветки recorded: метка подставляется для проверки приёмки с заверением.
    let training_record = training.replacen("1,synthetic", "1,recorded", 1);
    let control_record = control.replacen("1,synthetic", "1,recorded", 1);
    let source = receipt("калибровка", &training_record, &profile.channels);
    let validation_schema = control_channels.map(|(name, unit)| observation(name, unit));
    let check = receipt("контроль", &control_record, &validation_schema);
    profile.simulation.as_mut().unwrap().apply = models
        .into_iter()
        .map(|model| Installation {
            model: model.into(),
            target: Target::SensorBias,
        })
        .collect();
    assert!(analyze(&profile, &root, &training, None).is_err());
    assert!(
        analyze_with_validation(
            &profile,
            &root,
            &training_record,
            Some(&source),
            Some(Validation {
                csv: &training_record,
                receipt: Some(&source),
            })
        )
        .is_err()
    );
    profile.simulation.as_mut().unwrap().validation_channels = Some(validation_schema.into());
    let report = analyze_with_validation(
        &profile,
        &root,
        &training_record,
        Some(&source),
        Some(Validation {
            csv: &control_record,
            receipt: Some(&check),
        }),
    )
    .unwrap();
    let json = serde_json::to_value(&report).unwrap();
    for calibration in json["calibrations"].as_array().unwrap() {
        assert_eq!(calibration["source"], "measured");
        assert_eq!(calibration["build"]["revision"], "1");
        assert_eq!(calibration["log_fingerprint"], source.log_fingerprint);
    }
    assert_eq!(report.calibrations.len(), 2);
    let acceptance = report.acceptance.unwrap();
    assert!(acceptance.attested && acceptance.separate_capture);
    assert_eq!(acceptance.log_fingerprint, check.log_fingerprint);
    for model in models {
        assert_eq!(
            acceptance.before.as_ref().unwrap().models[model],
            Verdict::Rejected
        );
        assert_eq!(acceptance.after.models[model], Verdict::Accepted);
        assert_eq!(report.models[model].comparison, "compared");
    }
}

#[test]
fn ak60_reversal_resolves_gap_and_stiffness() {
    let catalog_path = repo().join("catalog");
    let catalog = sim_drive::DriveCatalog::load(catalog_path.join("drives")).unwrap();
    let sensors = SensorCatalog::load(catalog_path.join("sensors")).unwrap();
    let torque_meter = Instrument::from_catalog(sensors.get(TORQUE).unwrap());
    // BENCH.md, «Эталон угла и хода»: до 0,005°. Шум эталона не указан.
    // Берём шаг 0,005° и консервативную оценку СКО в половину шага, как у ATI.
    let quantum = 0.005_f64.to_radians();
    let angle_meter = Instrument {
        noise: quantum / 2.0,
        quantum,
    };
    let hidden_gap = 0.00214;
    let hidden_stiffness = 710.0;
    let world = CompiledWorld {
        name: "Стенд реверса".into(), seed: 24109, physics: Rate::hz(10_000).unwrap(),
        mjcf: r#"<mujoco><option timestep="0.0001" gravity="0 0 0" integrator="Euler"/>
            <worldbody><body name="выход"><joint name="ось" type="hinge" axis="0 0 1" stiffness="35" damping="1"/>
            <inertial pos="0 0 0" mass="0.4" diaginertia="0.003 0.003 0.003"/>
            </body></worldbody></mujoco>"#.into(),
        bodies: vec![], depth_optics: Default::default(), simplifications: vec![], sensors: vec![],
        joints: vec![CompiledJoint { name: "ось".into(), owner: "выход".into(), kind: CompiledJointKind::Hinge }],
        efforts: vec![EffortChannel { name: "вход".into(), joint: "ось".into(), dof: 0 }],
        drives: vec![CompiledDrive { name: "стендовый-привод".into(), owner: "выход".into(), part: "cubemars-ak60-6".into(),
            effort: "вход".into(), joint: "ось".into(), params: [
                ("current_limit_a", 6.0), ("motor_constant", 0.078), ("gear_efficiency", 0.9), ("backward_efficiency", 0.9),
                ("viscous_nm_per_rad_s", 2e-5), ("coulomb_nm", 0.0), ("static_friction_nm", 0.0),
                ("stribeck_rad_s", 10.0), ("friction_band_rad_s", 10.0), ("gear_input_inertia_kg_m2", 0.0),
                ("backlash", hidden_gap), ("coupling_stiffness", hidden_stiffness), ("coupling_damping", 0.35),
                ("control_hz", 2500.0), ("bus_delay_s", 0.0),
            ].into_iter().map(|(key, value)| (key.to_owned(), value)).collect(),
        }],
    };
    let mut runtime = Runtime::load(world.clone()).unwrap();
    let drive = sim_drive::install(&mut runtime, &world, &catalog)
        .unwrap()
        .remove(0);
    runtime.record_joint_state("ход стенда").unwrap();
    let index = |name| {
        runtime
            .log()
            .header()
            .truth
            .iter()
            .position(|spec| spec.name == name)
            .unwrap() as u32
    };
    let q = index("qpos[0]");
    let motor = index(&runtime.truth_spec(drive.motor_rad).unwrap().name);
    let torque = index(
        &runtime
            .truth_spec(drive.joint_torque_nm.unwrap())
            .unwrap()
            .name,
    );
    let mut angle_noise = Rng::stream(world.seed, "угловой эталон");
    let mut torque_noise = Rng::stream(world.seed, "измеритель момента");
    let mut rows = Vec::new();
    let mut start = 0;
    for current in [0.6, -0.6, 1.3, -1.3, 2.6, -2.6, 3.8, -3.8] {
        runtime
            .act(&Command {
                targets: vec![(drive.command, current)],
            })
            .unwrap();
        let dwell = start + 130_000_000;
        let end = start + 160_000_000;
        let result = runtime.run_until(Time(end)).unwrap();
        assert_eq!(result, Status::Running, "{:?}", runtime.failure());
        // Квазистатика после выдержки; момент и относительный угол читаются из одного такта.
        let log = runtime.log();
        let signal = |id| {
            log.entries()
                .iter()
                .rev()
                .take_while(|entry| entry.at.0 >= dwell)
                .filter(move |entry| {
                    entry.kind == LogKind::Truth && entry.id == id && entry.at.0 % 1_000_000 == 0
                })
                .collect::<Vec<_>>()
        };
        let position = signal(q);
        let motor_positions = signal(motor);
        let torques = signal(torque);
        assert_eq!(position.len(), motor_positions.len());
        assert_eq!(position.len(), torques.len());
        for ((q, rotor), t) in position.into_iter().zip(motor_positions).zip(torques).rev() {
            assert_eq!((q.at, q.at), (rotor.at, t.at));
            assert!(t.value.abs() < 2.0 && t.value.signum() == current.signum());
            let relative = rotor.value / 6.0 - q.value;
            rows.push((
                q.at.0,
                [
                    angle_meter.observe(relative, &mut angle_noise),
                    torque_meter.observe(t.value, &mut torque_noise),
                ],
            ));
        }
        start = end;
    }
    assert_eq!(rows.len(), 8 * 31);
    let channels = [("относительный-угол", "rad"), ("момент", "N*m")];
    let angle_sigma = angle_meter.sigma().hypot(torque_meter.sigma() / 600.0);
    let profile = Profile {
        build: build(),
        channels: channels.map(|(name, unit)| observation(name, unit)).into(),
        models: vec![drive.name.clone()],
        simulation: None,
        experiments: vec![Experiment {
            model: drive.name,
            input: ExperimentKind::Coupling {
                axis: Axis::Angular,
                relative_position: channels[0].0.into(),
                effort: channels[1].0.into(),
                sigma_position: angle_sigma,
                min_abs_effort: 0.1,
            },
            criteria: criteria(&[
                (Parameter::Backlash, 0.0000873),
                (Parameter::Stiffness, 30.0),
            ]),
        }],
    };
    let synthetic = csv(channels, &rows);
    let report = analyze(&profile, &repo(), &synthetic, None).unwrap();
    recovered(&report.identifications[0], Parameter::Backlash, hidden_gap);
    recovered(
        &report.identifications[0],
        Parameter::Stiffness,
        hidden_stiffness,
    );
    // Отдельно проверяем перенос результата в штатные поля номинального экземпляра.
    let recorded = synthetic.replacen("1,synthetic", "1,recorded", 1);
    let source = receipt("реверс", &recorded, &profile.channels);
    let report = analyze(&profile, &repo(), &recorded, Some(&source)).unwrap();
    let mut nominal = world;
    nominal.drives[0]
        .params
        .insert("backlash".into(), 0.001745329);
    nominal.drives[0]
        .params
        .insert("coupling_stiffness".into(), 600.0);
    let calibration = &report.calibrations[0];
    let parameters = calibration
        .parameters(&profile.build, &profile.models[0])
        .unwrap();
    calibration
        .apply(&profile.build, &mut nominal, Target::DriveCoupling)
        .unwrap();
    assert_eq!(
        nominal.drives[0].params["backlash"],
        parameters[&Parameter::Backlash].value
    );
    assert_eq!(
        nominal.drives[0].params["coupling_stiffness"],
        parameters[&Parameter::Stiffness].value
    );

    // Один знак нагружения: sign(T) совпадает с константой смещения нуля.
    rows.retain(|(_, [_, torque])| *torque > 0.0);
    let recorded = csv(channels, &rows).replacen("1,synthetic", "1,recorded", 1);
    let source = receipt("одна-ветвь", &recorded, &profile.channels);
    let report = analyze(&profile, &repo(), &recorded, Some(&source)).unwrap();
    let result = &report.identifications[0];
    let gap = &result.estimates()[0];
    assert_eq!(gap.parameter, Parameter::Backlash);
    assert!(
        matches!(gap.outcome, Outcome::NotAnalyzed { reason } if reason.contains("отброшенным направлением"))
    );
    assert!(gap.interval95.is_none());
    recovered(result, Parameter::Stiffness, hidden_stiffness);
    let parameters = report.calibrations[0]
        .parameters(&profile.build, &profile.models[0])
        .unwrap();
    assert!(!parameters.contains_key(&Parameter::Backlash));
    assert!(
        report.calibrations[0]
            .apply(&profile.build, &mut nominal, Target::DriveCoupling)
            .is_err()
    );
}
