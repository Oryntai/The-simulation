//! Связь стендовых журналов с сигналами и моделями платформы.

mod acceptance;
mod calibration;
mod capture;
mod identify;
mod profile;
mod replay;

pub use acceptance::{AcceptanceLimit, AcceptanceReport, AcceptanceRun, CheckResult, Verdict};
pub use calibration::{Calibration, MeasuredCapture, MeasuredValue, Receipt, Target};
pub use capture::{BuildId, Capture, Channel, Origin, Role, Sampling};
pub use identify::{
    Axis, Criteria, Estimate, Experiment, ExperimentKind, Identification, Outcome, Parameter,
    identify,
};
pub use profile::{
    Installation, ModelReport, Profile, Report, Simulation, Validation, analyze,
    analyze_with_validation,
};
pub use replay::{
    AlignedPoint, Alignment, CurveBinding, CurveReport, CurveSource, Gap, InputBinding,
    ReplayReport, ReplayRuntime, replay,
};
