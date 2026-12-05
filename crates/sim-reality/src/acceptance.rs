use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};

use crate::{CurveBinding, CurveReport, Gap, Origin, ReplayReport};

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AcceptanceLimit {
    pub model: String,
    pub recorded: String,
    pub max_abs: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Verdict {
    Accepted,
    Rejected,
    NotAnalyzed,
}

#[derive(Debug, Serialize)]
pub struct CheckResult {
    pub curve: usize,
    pub max_abs: f64,
    pub gap: Option<Gap>,
    pub verdict: Verdict,
    pub reason: Option<&'static str>,
}

#[derive(Debug, Serialize)]
pub struct AcceptanceRun {
    pub journal: String,
    pub verdict: Verdict,
    pub models: BTreeMap<String, Verdict>,
    pub checks: Vec<CheckResult>,
}

#[derive(Debug, Serialize)]
pub struct AcceptanceReport {
    pub log_fingerprint: String,
    pub origin: Origin,
    pub attested: bool,
    pub separate_capture: bool,
    pub before: Option<AcceptanceRun>,
    pub after: AcceptanceRun,
}

pub(crate) fn bind(
    limits: &[AcceptanceLimit],
    curves: &[CurveBinding],
) -> Result<Vec<usize>, String> {
    let mut seen = BTreeSet::new();
    limits
        .iter()
        .map(|limit| {
            if !limit.max_abs.is_finite() || limit.max_abs < 0.0 {
                return Err("допуск приёмки должен быть конечным и неотрицательным".into());
            }
            let mut matches = curves.iter().enumerate().filter(|(_, curve)| {
                curve.model == limit.model && curve.recorded == limit.recorded
            });
            match matches.next() {
                Some((index, _)) if matches.next().is_none() && seen.insert(index) => Ok(index),
                _ => Err(format!(
                    "для допуска «{} / {}» нужна одна уникальная кривая",
                    limit.model, limit.recorded
                )),
            }
        })
        .collect()
}

fn check(curve: &CurveReport, limit: f64) -> (Verdict, Option<&'static str>) {
    use Verdict::*;
    let Some(gap) = &curve.gap else {
        return (NotAnalyzed, Some("нет сопоставимых отсчётов"));
    };
    let Some(uncertainty) = curve.uncertainty else {
        return (NotAnalyzed, Some("не задана погрешность контрольного ряда"));
    };
    if gap.max_abs - uncertainty > limit {
        (
            Rejected,
            Some("расхождение превышает допуск с учётом погрешности"),
        )
    } else if curve.state != "compared" {
        (NotAnalyzed, Some("неполное покрытие контрольного ряда"))
    } else if gap
        .upper_max_abs_at_samples
        .is_some_and(|upper| upper <= limit)
    {
        (Accepted, None)
    } else {
        (NotAnalyzed, Some("интервал расхождения пересекает допуск"))
    }
}

fn verdict(checks: impl Iterator<Item = Verdict>) -> Verdict {
    use Verdict::*;
    checks
        .reduce(|a, b| match (a, b) {
            (Rejected, _) | (_, Rejected) => Rejected,
            (NotAnalyzed, _) | (_, NotAnalyzed) => NotAnalyzed,
            (Accepted, Accepted) => Accepted,
        })
        .unwrap_or(NotAnalyzed)
}

pub(crate) fn evaluate(
    replay: &ReplayReport,
    models: &[String],
    limits: &[AcceptanceLimit],
    indices: &[usize],
) -> AcceptanceRun {
    let checks: Vec<_> = limits
        .iter()
        .zip(indices)
        .map(|(limit, &curve)| {
            let result = &replay.curves[curve];
            let (verdict, reason) = check(result, limit.max_abs);
            CheckResult {
                curve,
                max_abs: limit.max_abs,
                gap: result.gap.clone(),
                verdict,
                reason,
            }
        })
        .collect();
    AcceptanceRun {
        journal: replay.journal.clone(),
        verdict: verdict(checks.iter().map(|check| check.verdict)),
        models: models
            .iter()
            .map(|model| {
                let checks = checks
                    .iter()
                    .filter(|c| &replay.curves[c.curve].model == model);
                (model.clone(), verdict(checks.map(|c| c.verdict)))
            })
            .collect(),
        checks,
    }
}
