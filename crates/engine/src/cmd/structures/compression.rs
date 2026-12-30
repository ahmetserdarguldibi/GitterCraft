//! Explicit, native-only axial compression on the current scalar grid.
//! Documents cannot provide executable paths or solver arguments.
use cad_geom::structures::{fem, voxel::Volume};
use std::io::{Read, Write};
use std::{
    path::PathBuf,
    process::{Command, Stdio},
    time::{Duration, Instant},
};

fn solver() -> Result<PathBuf, String> {
    let missing = "Set RUSTMECH_RUSTFEM_EXEC to the absolute path of the RustFEM executable";
    if let Some(path) = std::env::var_os("RUSTMECH_RUSTFEM_EXEC") {
        let path = PathBuf::from(path);
        return (path.is_absolute() && path.is_file()).then_some(path).ok_or_else(|| missing.into());
    }
    let name = format!("rustfem{}", std::env::consts::EXE_SUFFIX);
    if let Some(paths) = std::env::var_os("PATH")
        && let Some(found) = std::env::split_paths(&paths).filter(|dir| dir.is_absolute()).map(|dir| dir.join(&name)).find(|file| file.is_file())
    {
        return Ok(found);
    }
    let dir = std::env::home_dir().ok_or(missing)?.join(".local/share/RustMech/rustfem-build");
    std::fs::read_dir(dir)
        .map_err(|_| missing)?
        .flatten()
        .map(|entry| entry.path().join("release").join(&name))
        .filter(|p| p.is_file())
        .max_by_key(|p| p.metadata().and_then(|m| m.modified()).ok())
        .ok_or_else(|| missing.into())
}

#[derive(serde::Deserialize)]
struct Axial {
    status: String,
    mode: String,
    axial_displacement_mm: f64,
    bottom_force_n: f64,
    top_force_n: f64,
    max_von_mises_mpa: f64,
}

impl Axial {
    fn reaction(&self, travel: f64) -> Result<f64, String> {
        let force = self.bottom_force_n;
        if self.status != "completed"
            || self.mode != "linear"
            || force <= 0.
            || (self.axial_displacement_mm + travel).abs() > travel * 0.001
            || (force + self.top_force_n).abs() > force * 0.001
        {
            return Err("RustFEM compression failed completion, displacement or force balance checks".into());
        }
        Ok(force)
    }
}

fn run(command: &mut Command) -> Result<(), String> {
    if solidcraft_doc::progress::cancelled() {
        return Err("RustFEM compression cancelled".into());
    }
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        command.creation_flags(0x0800_0000);
    }
    let mut child =
        command.stdin(Stdio::null()).stdout(Stdio::null()).stderr(Stdio::null()).spawn().map_err(|e| format!("Cannot start RustFEM ({e})"))?;
    let start = Instant::now();
    loop {
        if solidcraft_doc::progress::cancelled() {
            let _ = child.kill();
            let _ = child.wait();
            return Err("RustFEM compression cancelled".into());
        }
        match child.try_wait() {
            Ok(Some(status)) if status.success() => return Ok(()),
            Ok(Some(status)) => return Err(format!("RustFEM failed ({status})")),
            Ok(None) if start.elapsed() < Duration::from_secs(300) => std::thread::sleep(Duration::from_millis(50)),
            _ => {
                let _ = child.kill();
                let _ = child.wait();
                return Err("RustFEM timed out or could not be monitored".into());
            }
        }
    }
}

/// Read only a bounded legacy ASCII result from the just-finished solver.
/// Coordinates must match the submitted node order before any scalar is shown.
fn stress_map(input: impl Read, nodes: &[[f64; 3]], grid: &Volume) -> Option<Vec<Vec<Option<f64>>>> {
    use std::io::BufRead;
    let mut input = std::io::BufReader::new(input.take(768 << 20));
    let mut line = String::new();
    let mut next = |target: &mut String| -> Option<()> {
        target.clear();
        let count = input.by_ref().take(4096).read_line(target).ok()?;
        (count > 0 && count < 4096).then_some(())
    };
    for _ in 0..5 {
        next(&mut line)?;
    }
    if line.trim() != format!("POINTS {} double", nodes.len()) {
        return None;
    }
    for point in nodes {
        next(&mut line)?;
        let mut values = line.split_ascii_whitespace();
        for x in point {
            let value = values.next()?.parse::<f64>().ok()? * 1000.;
            if !value.is_finite() || (value - x).abs() > 1e-8 * x.abs().max(1.) {
                return None;
            }
        }
    }
    let expected = format!("POINT_DATA {}", nodes.len());
    let mut point_data = false;
    loop {
        next(&mut line)?;
        if line.trim() == expected {
            point_data = true;
        }
        if line.starts_with("CELL_DATA") {
            return None;
        }
        if point_data && line.trim() == "SCALARS VonMises_Node_MPa double 1" {
            break;
        }
    }
    next(&mut line)?;
    if line.trim() != "LOOKUP_TABLE default" {
        return None;
    }
    let ([x0, y0, _], [dx, dy, _], [nx, ny, _], _) = grid.grid();
    let bin = nx.max(ny).div_ceil(48).max(1);
    let mut rows = vec![vec![None::<f64>; nx.div_ceil(bin)]; ny.div_ceil(bin)];
    for [x, y, _] in nodes {
        next(&mut line)?;
        let stress = line.trim().parse::<f64>().ok()?;
        if !stress.is_finite() || stress < 0. {
            return None;
        }
        let col = ((x - x0) / dx).round() as usize / bin;
        let row = ((y - y0) / dy).round() as usize / bin;
        let peak = rows.get_mut(row)?.get_mut(col)?;
        *peak = Some(peak.unwrap_or_default().max(stress));
    }
    Some(rows)
}

pub(super) fn solve(
    body: &str,
    grid: &Volume,
    young_gpa: f64,
    poisson: f64,
    strain_percent: f64,
    results_folder: Option<&str>,
) -> Result<super::CompressionReport, String> {
    if !(young_gpa.is_finite() && young_gpa > 0. && poisson > -1. && poisson < 0.5 && strain_percent > 0. && strain_percent <= 1.) {
        return Err("Use E > 0 GPa, -1 < Poisson ratio < 0.5 and 0 < strain ≤ 1%".into());
    }
    let destination = results_folder.filter(|p| !p.is_empty()).map(PathBuf::from);
    if destination.as_ref().is_some_and(|p| !p.is_absolute() || !p.is_dir()) {
        return Err("Choose an existing absolute results folder".into());
    }
    let exe = solver()?;
    let mesh = fem::mesh(grid)?;
    let height = mesh.height_mm;
    let (nodes, elements) = (mesh.nodes.len(), mesh.hexes.len());
    let travel = height * (strain_percent / 100.);
    if !travel.is_finite() || travel <= 0. {
        return Err("Compression travel must be positive".into());
    }
    let io = |e: std::io::Error| format!("RustFEM job ({e})");
    let job = tempfile::Builder::new().prefix("voxel-fem-").suffix("_x").tempdir().map_err(io)?;
    let dir = job.path();
    // The solver reads metres, zero-based HEX8 indices and no separate face records.
    {
        let file = std::fs::File::create_new(dir.join("active.txt")).map_err(io)?;
        let mut data = std::io::BufWriter::new(file);
        writeln!(data, "{} {} 0", mesh.nodes.len(), mesh.hexes.len()).map_err(io)?;
        for [x, y, z] in &mesh.nodes {
            writeln!(data, "{:e} {:e} {:e}", x / 1000., y / 1000., z / 1000.).map_err(io)?;
        }
        for [a, b, c, d, e, f, g, h] in mesh.hexes {
            writeln!(data, "{a} {b} {c} {d} {e} {f} {g} {h}").map_err(io)?;
        }
        data.flush().map_err(io)?;
    }
    run(Command::new(exe).current_dir(dir).args([
        "--mode",
        "linear",
        "--test",
        "compression",
        "--geom",
        "active_mesh",
        "--mesh-file",
        "active.txt",
        "--material",
        "custom",
        "--E",
        &young_gpa.to_string(),
        "--nu",
        &poisson.to_string(),
        "--height",
        &height.to_string(),
        "--clamped",
        "--steps",
        "1",
        "--travel-mm",
        &travel.to_string(),
        "--json-out",
        "results.json",
        "--vtk",
        "results.vtk",
    ]))?;
    let output = std::fs::File::open(dir.join("results.json")).map_err(io)?;
    let result: Axial = serde_json::from_reader(output.take(4 << 20)).map_err(|e| format!("Invalid RustFEM result ({e})"))?;
    let reaction_n = result.reaction(travel)?;
    if !result.max_von_mises_mpa.is_finite() || result.max_von_mises_mpa < 0. {
        return Err("Invalid RustFEM stress".into());
    }
    let stress_xy_mpa = std::fs::File::open(dir.join("results.vtk")).ok().and_then(|file| stress_map(file, &mesh.nodes, grid));
    let mut report = super::CompressionReport {
        body: body.into(),
        stress_xy_mpa,
        reaction_n,
        travel_mm: travel,
        max_von_mises_mpa: result.max_von_mises_mpa,
        nodes,
        elements,
        results_folder: None,
    };
    if let Some(root) = destination {
        let temp = tempfile::Builder::new().prefix(".voxel-").suffix("_x").tempdir_in(&root).map_err(io)?;
        let id = solidcraft_doc::ids::new_object_id().map_err(|e| e.to_string())?;
        let target = root.join(format!("RustFEM-{id}"));
        for file in ["active.txt", "results.json", "results.vtk"] {
            std::fs::copy(dir.join(file), temp.path().join(file)).map_err(io)?;
        }
        report.results_folder = Some(target.to_string_lossy().into_owned());
        let compact = serde_json::json!({"mesh":"HEX8","young_gpa":young_gpa,"poisson":poisson,"strain_percent":strain_percent,
            "pitch_mm":grid.grid().1.into_iter().fold(f64::INFINITY,f64::min),"travel_mm":travel,"reaction_n":reaction_n,
            "max_von_mises_mpa":report.max_von_mises_mpa,"nodes":nodes,"elements":elements,"support":"clamped","axis":"Z","mode":"linear compression"});
        std::fs::write(temp.path().join("summary.json"), serde_json::to_vec_pretty(&compact).map_err(|e| e.to_string())?).map_err(io)?;
        if solidcraft_doc::progress::cancelled() {
            return Err("RustFEM compression cancelled".into());
        }
        std::fs::rename(temp.path(), target).map_err(io)?;
    }
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[ignore = "requires a local RustFEM solver"]
    fn voxel_compression_native_package() {
        use serde_json::json;
        let mut session = crate::Session::default();
        session.execute("file.new", &json!({"mode":"voxel","voxel_spacing":1})).unwrap();
        session.execute("solid.box", &json!({"length":4,"width":4,"height":4,"body_name":"Block"})).unwrap();
        let dir = tempfile::Builder::new().suffix("_x").tempdir().unwrap();
        let report = session
            .execute(
                "voxel.compression",
                &json!({
                    "body":"Block","young_gpa":1,"poisson":0,"strain_percent":0.1,"results_folder":dir.path()
                }),
            )
            .unwrap();
        assert_eq!(report["nodes"], 125);
        assert_eq!(report["elements"], 64);
        let points = report["stress_xy_mpa"]
            .as_array()
            .unwrap()
            .iter()
            .flat_map(|row| row.as_array().unwrap())
            .filter_map(serde_json::Value::as_f64)
            .collect::<Vec<_>>();
        assert_eq!(points.len(), 25);
        assert!(points.iter().all(|x| (x - 1.).abs() < 1e-6));
        assert!((report["reaction_n"].as_f64().unwrap() - 15.6692188725).abs() < 1e-5);
        let saved = PathBuf::from(report["results_folder"].as_str().unwrap());
        assert_eq!(saved.parent(), Some(dir.path()));
        for name in ["results.vtk", "summary.json", "active.txt", "results.json"] {
            assert!(std::fs::metadata(saved.join(name)).unwrap().len() > 0);
        }
    }

    #[test]
    fn axial_balance_checks() {
        let usable = || Axial {
            status: "completed".into(),
            mode: "linear".into(),
            axial_displacement_mm: -0.1,
            bottom_force_n: 12.,
            top_force_n: -12.,
            max_von_mises_mpa: 1.,
        };
        assert_eq!(usable().reaction(0.1).unwrap(), 12.);
        assert!(usable().reaction(0.2).is_err());
        assert!(Axial { top_force_n: 12., ..usable() }.reaction(0.1).is_err());
        assert!(Axial { status: "failed".into(), ..usable() }.reaction(0.1).is_err());
    }
}
