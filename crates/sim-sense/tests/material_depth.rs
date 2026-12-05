mod common;

use std::sync::Arc;

use sim_runtime::{Evaluator, Runtime, Truth, TruthOut};
use sim_sense::{FrameTruthReader, SensorKind, install};
use sim_signal::{Rng, Time};
use sim_world::CompiledWorld;

use common::{CatalogDir, depth_optics, run, sensor, world};

const LAYERS: &str = r#"<geom name="передний" type="box" size="1 1 .01" pos="0 0 1.01"/>
    <geom name="второй" type="box" size="1 1 .01" pos="0 0 1.51"/>
    <geom name="фон" type="plane" size="1 1 .1" pos="0 0 2"/>"#;
const CLOSE_LAYERS: &str = r#"<geom name="передний" type="plane" size="1 1 .01" pos="0 0 .03"/>
    <geom name="второй" type="plane" size="1 1 .01" pos="0 0 .05"/>
    <geom name="фон" type="plane" size="1 1 .1" pos="0 0 2"/>"#;

fn scene(geometry: &str) -> CompiledWorld {
    world(geometry, "0 0 0", vec![sensor("кадр", "camera")])
}

fn camera(name: &str, settings: &[(&str, f64)]) -> CatalogDir {
    let dir = CatalogDir::new(name);
    let mut defaults = vec![
        ("width", 17.0),
        ("height", 9.0),
        ("fx", 40.0),
        ("fy", 40.0),
        ("cx", 8.5),
        ("cy", 4.5),
        ("exposure_s", 0.004),
        ("exposure_samples", 2.0),
    ];
    defaults.extend_from_slice(settings);
    dir.add("camera", SensorKind::DepthCamera, &defaults);
    dir
}

fn frames(world: &CompiledWorld, dir: &CatalogDir) -> Vec<Arc<[u8]>> {
    let mut rt = Runtime::load(world.clone()).unwrap();
    let id = install(&mut rt, world, &dir.catalog()).unwrap()[0]
        .signal("depth")
        .unwrap();
    (0..3)
        .map(|i| {
            run(&mut rt, (i * 10 + 6) as f64 / 1000.0);
            let obs = rt.observe();
            let frame = obs.frame(id).unwrap();
            assert_eq!(frame.captured, Time(i * 10_000_000));
            assert!(frame.valid);
            frame.data.clone()
        })
        .collect()
}

fn mm(data: &[u8], x: usize, y: usize) -> u16 {
    let i = (y * 17 + x) * 2;
    u16::from_le_bytes([data[i], data[i + 1]])
}

#[test]
fn zero_probabilities_preserve_frame_bytes_with_sensor_noise() {
    let dir = camera(
        "без оптики",
        &[
            ("noise_std", 0.008),
            ("hole_probability", 0.15),
            ("drift_rw_std", 0.01),
        ],
    );
    let mut world = scene(LAYERS);
    let original = frames(&world, &dir);
    world
        .depth_optics
        .insert("передний".into(), depth_optics(0.0, 0.0, 0.0, 0.0));
    assert_eq!(frames(&world, &dir), original);
}

#[derive(Clone)]
struct FrontTruth(FrameTruthReader);

impl Evaluator for FrontTruth {
    fn evaluate(&mut self, truth: &Truth<'_>, _: &mut Rng, _: &mut TruthOut) -> Result<(), String> {
        for frame in self.0.advance(truth)? {
            let front = frame.objects.iter().find(|g| g.name == "передний").unwrap();
            assert!(frame.object_ids.iter().all(|&id| id == Some(front.id)));
            assert!(
                frame
                    .depth_m
                    .iter()
                    .all(|z| z.is_some_and(|z| (z - 1.0).abs() < 1e-12))
            );
        }
        Ok(())
    }
}

#[test]
fn forced_transparent_hole_keeps_geometric_truth() {
    let dir = camera("оптическая дыра", &[]);
    let mut world = scene(LAYERS);
    world
        .depth_optics
        .insert("передний".into(), depth_optics(1.0, 0.0, 0.0, 0.0));
    let mut rt = Runtime::load(world.clone()).unwrap();
    let handles = install(&mut rt, &world, &dir.catalog()).unwrap();
    let id = handles[0].signal("depth").unwrap();
    rt.register_evaluator(
        "истина оптики",
        world.physics,
        FrontTruth(handles[0].frame_truth_reader().unwrap()),
    )
    .unwrap();
    run(&mut rt, 0.004);
    let obs = rt.observe();
    let frame = obs.frame(id).unwrap();
    assert!(frame.valid);
    assert!(frame.data.iter().all(|&byte| byte == 0));
}

#[test]
fn transmission_uses_next_distinct_geom_and_handles_multiple_layers() {
    let dir = camera("оптический проход", &[]);
    let mut world = scene(LAYERS);
    world
        .depth_optics
        .insert("передний".into(), depth_optics(0.0, 1.0, 0.0, 0.0));
    assert_eq!(mm(&frames(&world, &dir)[0], 8, 4), 1500);
    world
        .depth_optics
        .insert("второй".into(), depth_optics(0.0, 1.0, 0.0, 0.0));
    assert_eq!(mm(&frames(&world, &dir)[0], 8, 4), 2000);
    world
        .depth_optics
        .insert("фон".into(), depth_optics(0.0, 1.0, 0.0, 0.0));
    assert_eq!(mm(&frames(&world, &dir)[0], 8, 4), 0);
}

#[test]
fn glare_changes_only_pixels_inside_reflection_cone() {
    let dir = camera("блик", &[]);
    let mut world = scene(LAYERS);
    world
        .depth_optics
        .insert("передний".into(), depth_optics(0.0, 0.0, 1.0, 0.0));
    let holes = frames(&world, &dir);
    assert_eq!(mm(&holes[0], 8, 4), 0);
    assert_eq!(mm(&holes[0], 16, 4), 1000);

    world
        .depth_optics
        .insert("передний".into(), depth_optics(0.0, 0.0, 0.0, 1.0));
    let outliers = frames(&world, &dir);
    assert!(matches!(mm(&outliers[0], 8, 4), 900 | 1100));
    assert_eq!(mm(&outliers[0], 16, 4), 1000);

    let mut lit = scene(&format!(
        r#"{LAYERS}<light type="directional" dir="1 0 1"/>"#
    ));
    lit.depth_optics = world.depth_optics;
    assert_eq!(mm(&frames(&lit, &dir)[0], 8, 4), 1000);
}

#[test]
fn optical_stream_depends_on_seed_and_sensor_and_reuses_roll_across_samples() {
    let dir = camera("поток оптики", &[("readout_s", 0.002)]);
    let single = camera(
        "одна проба оптики",
        &[("readout_s", 0.002), ("exposure_samples", 1.0)],
    );
    let mut world = scene(LAYERS);
    world
        .depth_optics
        .insert("передний".into(), depth_optics(0.4, 0.3, 0.0, 0.0));
    let original = frames(&world, &dir);
    for expected in [0, 1000, 1500] {
        assert!(
            original[0]
                .chunks_exact(2)
                .any(|b| u16::from_le_bytes([b[0], b[1]]) == expected)
        );
    }
    assert_ne!(original[0], original[1]);
    assert_eq!(frames(&world, &dir), original);
    assert_eq!(frames(&world, &single), original);
    world.seed += 1;
    assert_ne!(frames(&world, &dir), original);
    world.seed -= 1;
    world.sensors[0].name = "другой кадр".into();
    assert_ne!(frames(&world, &dir), original);
}

#[test]
fn min_depth_masks_the_surface_selected_through_transparent_layers() {
    let dir = camera("порог глубины", &[("min_depth_m", 0.07)]);
    let mut world = scene(CLOSE_LAYERS);
    world
        .depth_optics
        .insert("передний".into(), depth_optics(0.0, 1.0, 0.0, 0.0));
    world
        .depth_optics
        .insert("второй".into(), depth_optics(0.0, 0.0, 0.0, 0.0));
    assert_eq!(mm(&frames(&world, &dir)[0], 8, 4), 0);
    world
        .depth_optics
        .insert("второй".into(), depth_optics(0.0, 1.0, 0.0, 0.0));
    assert_eq!(mm(&frames(&world, &dir)[0], 8, 4), 2000);

    world
        .depth_optics
        .insert("передний".into(), depth_optics(0.5, 0.0, 0.0, 0.0));
    assert!(frames(&world, &dir)[0].iter().all(|&byte| byte == 0));
}
