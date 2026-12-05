use std::{env, fs, io, path::Path, process::ExitCode};

use sim_reality::{Profile, Receipt, Validation, analyze_with_validation};

fn read(path: &Path) -> Result<String, String> {
    fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))
}

fn read_receipt(path: &Path) -> Result<Receipt, String> {
    toml::from_str(&read(path)?).map_err(|e| format!("{}: {e}", path.display()))
}

fn run() -> Result<(), String> {
    const USAGE: &str = "Использование: sim-reality run <профиль.toml> <лог.csv> [запись-замера.toml] [--validation лог.csv [--validation-receipt запись.toml]]";
    let args: Vec<_> = env::args_os().skip(1).collect();
    if args.len() == 1 && matches!(args[0].to_str(), Some("--help" | "-h")) {
        println!("{USAGE}");
        return Ok(());
    }
    let [verb, profile, csv, extra @ ..] = args.as_slice() else {
        return Err(USAGE.into());
    };
    if verb != "run" {
        return Err(USAGE.into());
    }
    let (receipt, options) = match extra {
        [path, rest @ ..] if !path.to_string_lossy().starts_with("--") => (Some(path), rest),
        _ => (None, extra),
    };
    let (control, control_receipt) = match options {
        [] => (None, None),
        [flag, csv] if flag == "--validation" => (Some(csv), None),
        [flag, csv, receipt_flag, receipt]
            if flag == "--validation" && receipt_flag == "--validation-receipt" =>
        {
            (Some(csv), Some(receipt))
        }
        _ => return Err(USAGE.into()),
    };
    let profile = Path::new(profile);
    let data = read(profile)?;
    let settings: Profile =
        toml::from_str(&data).map_err(|e| format!("{}: {e}", profile.display()))?;
    let csv = read(Path::new(csv))?;
    let receipt = receipt.map(|p| read_receipt(Path::new(p))).transpose()?;
    let control = control.map(|p| read(Path::new(p))).transpose()?;
    let control_receipt = control_receipt
        .map(|p| read_receipt(Path::new(p)))
        .transpose()?;
    let validation = control.as_deref().map(|csv| Validation {
        csv,
        receipt: control_receipt.as_ref(),
    });
    let root = profile.parent().unwrap_or_else(|| Path::new("."));
    let report = analyze_with_validation(&settings, root, &csv, receipt.as_ref(), validation)?;
    serde_json::to_writer_pretty(io::stdout().lock(), &report).map_err(|e| e.to_string())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}
