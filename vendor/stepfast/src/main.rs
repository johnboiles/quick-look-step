#![forbid(unsafe_code)]
use serde_json::{json, Value};
use std::{
    fs::File,
    io::{BufWriter, Read, Write},
    path::{Path, PathBuf},
    time::Instant,
};
use stepfast::atomic_output::{same_file, AtomicOutput};
use stepfast::part21::{Limits, StepFile};

const HELP:&str="STEPfast 0.1 — local STEP / 3MF / FCStd inspection and standalone viewing\n\nUsage:\n  stepfast inspect MODEL.step|MODEL.3mf|MODEL.FCStd\n  stepfast mesh MODEL.step|MODEL.3mf|MODEL.FCStd [OUTPUT.sfmesh|OUTPUT.ply|OUTPUT.html] [OPTIONS]\n  stepfast view MODEL.step|MODEL.3mf|MODEL.FCStd OUTPUT.html [OPTIONS]\n\nOptions:\n  --backend NAME      auto (default), planar, surface, bezier, analytic, stored, or occt\n  --linear MM         Absolute chordal deflection in millimetres (default 0.1)\n  --angular RAD       Angular deflection in radians (default 0.3)\n  --threads N         Up to N workers (default 1; native <=64, Rust facet checks <=4)\n  --properties        Measure exact B-rep surface area and volume\n  --allow-partial     Permit export of an explicitly partial preview\n  --max-mib N         File byte limit; also 3MF model XML limit (default 256 MiB)\n  --max-vertices N    Output vertex cap (default 8000000)\n  --max-triangles N   Output triangle cap (default 12000000)\n  --report FILE.json  Also write structured result to this path\n  --cache-dir DIR     Explicit content cache; hits reported separately\n\nOutput is JSON on stdout. Exit 0: complete; 2: invalid/failed; 3: partial.\nConservative Rust paths; unsupported geometry uses optional Open CASCADE.\n3MF: use auto; no cache or exact B-rep properties. Deflections do not change authored triangles.\nFCStd: saved visible BREP through optional OCCT; no Python, cache or exact document properties.\nNo installed Quick Look extension is modified.\n";

#[derive(Debug)]
struct Options {
    command: String,
    backend: String,
    input: PathBuf,
    output: Option<PathBuf>,
    report: Option<PathBuf>,
    cache_dir: Option<PathBuf>,
    max_bytes: usize,
    linear: f64,
    angular: f64,
    threads: u32,
    max_vertices: u64,
    max_triangles: u64,
    properties: bool,
    allow_partial: bool,
}
fn args() -> Result<Option<Options>, String> {
    let mut args = std::env::args_os().skip(1);
    let Some(command) = args.next() else {
        return Ok(None);
    };
    if command == "--help" || command == "-h" {
        return Ok(None);
    };
    if command == "--version" {
        println!("stepfast {}", env!("CARGO_PKG_VERSION"));
        std::process::exit(0);
    };
    let command = command.to_str().ok_or("command must be UTF-8")?.to_owned();
    if !["inspect", "mesh", "view"].contains(&command.as_str()) {
        return Err(format!("unknown command {command:?}"));
    }
    let input = PathBuf::from(args.next().ok_or("missing input STEP or 3MF file")?);
    let mut o = Options {
        command,
        backend: "auto".into(),
        input,
        output: None,
        report: None,
        cache_dir: None,
        max_bytes: 256 * 1024 * 1024,
        linear: 0.1,
        angular: 0.3,
        threads: 1,
        max_vertices: 8_000_000,
        max_triangles: 12_000_000,
        properties: false,
        allow_partial: false,
    };
    while let Some(a) = args.next() {
        let s = a.to_string_lossy();
        match s.as_ref() {
            "--backend" => {
                o.backend = args
                    .next()
                    .ok_or("--backend requires a name")?
                    .into_string()
                    .map_err(|_| "backend name must be UTF-8")?;
                if ![
                    "auto", "planar", "surface", "bezier", "analytic", "stored", "occt",
                ]
                .contains(&o.backend.as_str())
                {
                    return Err(
                        "backend must be auto, planar, surface, bezier, analytic, stored, or occt"
                            .into(),
                    );
                }
            }
            "--properties" => o.properties = true,
            "--allow-partial" => o.allow_partial = true,
            "--report" => o.report = Some(args.next().ok_or("--report requires a path")?.into()),
            "--cache-dir" => {
                o.cache_dir = Some(args.next().ok_or("--cache-dir requires a path")?.into())
            }
            "--linear" | "--angular" | "--threads" | "--max-mib" | "--max-vertices"
            | "--max-triangles" => {
                let v = args.next().ok_or_else(|| format!("{s} requires a value"))?;
                let v = v.to_str().ok_or("option must be UTF-8")?;
                match s.as_ref() {
                    "--linear" => o.linear = v.parse().map_err(|_| "invalid linear deflection")?,
                    "--angular" => {
                        o.angular = v.parse().map_err(|_| "invalid angular deflection")?
                    }
                    "--threads" => o.threads = v.parse().map_err(|_| "invalid thread count")?,
                    "--max-mib" => {
                        o.max_bytes = v
                            .parse::<usize>()
                            .map_err(|_| "invalid MiB limit")?
                            .checked_mul(1024 * 1024)
                            .ok_or("MiB limit overflows")?
                    }
                    "--max-vertices" => {
                        o.max_vertices = v.parse().map_err(|_| "invalid vertex cap")?
                    }
                    "--max-triangles" => {
                        o.max_triangles = v.parse().map_err(|_| "invalid triangle cap")?
                    }
                    _ => unreachable!(),
                }
            }
            _ if s.starts_with('-') => return Err(format!("unknown option {s:?}")),
            _ => {
                if o.output.is_some() {
                    return Err("more than one output path".into());
                }
                o.output = Some(a.into());
            }
        }
    }
    if o.command == "view"
        && o.output
            .as_ref()
            .and_then(|p| p.extension())
            .and_then(|e| e.to_str())
            != Some("html")
    {
        return Err("view requires an .html output path".into());
    }
    if let Some(output) = &o.output {
        if ![Some("sfmesh"), Some("ply"), Some("html")]
            .contains(&output.extension().and_then(|e| e.to_str()))
        {
            return Err("output extension must be .sfmesh, .ply, or .html".into());
        }
        prevent_input_overwrite(&o.input, output)?;
    }
    if let Some(report) = &o.report {
        prevent_input_overwrite(&o.input, report)?;
        if o.output
            .as_ref()
            .map(|p| same_file(p, report))
            .transpose()
            .map_err(|e| e.to_string())?
            .unwrap_or(false)
        {
            return Err("report and mesh output paths must differ".into());
        }
    }
    if o.max_bytes == 0 {
        return Err("file limit must be positive".into());
    }
    Ok(Some(o))
}

fn prevent_input_overwrite(input: &Path, output: &Path) -> Result<(), String> {
    if same_file(input, output).map_err(|e| e.to_string())? {
        return Err("refusing to overwrite the input model file".into());
    }
    Ok(())
}
fn elapsed(start: Instant) -> f64 {
    start.elapsed().as_secs_f64() * 1000.0
}

fn failure(mut result: Value, start: Instant, message: impl ToString) -> (Value, i32) {
    result["status"] = json!("failed");
    result["error"] = json!(message.to_string());
    result["timings_ms"]["total"] = json!(elapsed(start));
    (result, 2)
}

struct CacheEntry {
    directory: PathBuf,
    key: stepfast::cache::CacheKey,
    limits: stepfast::cache::Limits,
    provider: String,
}
fn cache_entry(o: &Options, bytes: &[u8], provider: &str) -> Option<CacheEntry> {
    let directory = o.cache_dir.as_ref()?;
    let settings = json!({"backend":o.backend,"linear":o.linear,"angular":o.angular,"threads":o.threads,"properties":o.properties,"max_vertices":o.max_vertices,"max_triangles":o.max_triangles,"provider":provider});
    Some(CacheEntry {
        directory: directory.clone(),
        key: stepfast::cache::CacheKey::new(
            bytes,
            &serde_json::to_vec(&settings).expect("finite settings JSON"),
            env!("STEPFAST_BUILD_FINGERPRINT"),
        ),
        limits: stepfast::cache::Limits {
            max_vertices: o.max_vertices as usize,
            max_triangles: o.max_triangles as usize,
            ..Default::default()
        },
        provider: provider.to_owned(),
    })
}
fn cache_lookup(entry: &CacheEntry, result: &mut Value) -> Option<stepfast::cache::CacheHit> {
    let start = Instant::now();
    let hit = stepfast::cache::lookup(&entry.directory, &entry.key, entry.limits);
    let duration = elapsed(start);
    let previous = result["timings_ms"]["cache_lookup"].as_f64().unwrap_or(0.);
    result["timings_ms"]["cache_lookup"] = json!(previous + duration);
    result["timings_ms"][if entry.provider == "rust" {
        "cache_lookup_rust"
    } else {
        "cache_lookup_native"
    }] = json!(duration);
    result["cache"] = json!({"status":"miss","key":entry.key.as_str(),"provider":entry.provider,"directory":entry.directory.to_string_lossy()});
    match hit {
        Ok(hit) => hit,
        Err(error) => {
            result["cache"]["lookup_error"] = json!(error.to_string());
            None
        }
    }
}
fn finish_cache_hit(
    o: &Options,
    start: Instant,
    mut result: Value,
    hit: stepfast::cache::CacheHit,
) -> (Value, i32) {
    result["cache"]["status"] = json!("hit");
    result["cache"]["source_timings_ms"] = hit.report["timings_ms"].clone();
    result["cache"]["source_native"] = hit.report["native"].clone();
    result["cache"]["note"]=json!("Geometry reused from an exact source/settings/implementation cache key. Source timings/native statistics describe the earlier computation, not this invocation.");
    for name in [
        "backend",
        "settings",
        "fast_path",
        "stored_path",
        "surface_path",
        "bezier_path",
        "geometry",
        "quality",
        "analytic_path",
        "cylinder_path",
        "tube_path",
        "frustum_path",
        "apex_path",
        "rounded_prism_path",
        "assembly_path",
        "coverage",
        "properties_computed",
        "entities",
        "entity_types",
        "presentation",
        "units",
    ] {
        if let Some(value) = hit.report.get(name) {
            result[name] = value.clone();
        }
    }
    let diagnostics = hit.report["diagnostics"]
        .as_array()
        .map(|a| {
            a.iter()
                .filter_map(|x| x.as_str().map(str::to_owned))
                .collect()
        })
        .unwrap_or_default();
    finish_mesh(o, start, result, hit.mesh, diagnostics, false, None)
}

fn run(o: &Options) -> (Value, i32) {
    let start = Instant::now();
    let mut result = json!({"tool":"stepfast","version":env!("CARGO_PKG_VERSION"),"build":env!("STEPFAST_BUILD_FINGERPRINT"),"embedded_browser":env!("STEPFAST_EMBEDDED_BROWSER")=="true","input":o.input.to_string_lossy(),"command":o.command,"backend_choice":o.backend,"status":"failed","timings_ms":{},"diagnostics":[],"units":"mm"});
    if !o.linear.is_finite()
        || o.linear <= 0.0
        || !o.angular.is_finite()
        || o.angular <= 0.0
        || o.angular > std::f64::consts::PI
        || !(1..=64).contains(&o.threads)
        || o.max_vertices == 0
        || o.max_triangles == 0
        || o.max_vertices > u32::MAX as u64
        || o.max_triangles > u32::MAX as u64
    {
        return failure(
            result,
            start,
            "invalid finite positive deflection, thread count, or mesh cap",
        );
    }
    if o.properties
        && matches!(
            o.backend.as_str(),
            "planar" | "surface" | "bezier" | "analytic"
        )
    {
        return failure(
            result,
            start,
            "--properties requests exact B-rep measurements from OCCT; use --backend auto or occt",
        );
    }
    let mut file = match File::open(&o.input) {
        Ok(f) => f,
        Err(e) => return failure(result, start, e),
    };
    let size = match file.metadata() {
        Ok(m) if m.is_file() => m.len(),
        Ok(_) => return failure(result, start, "input must be a regular file"),
        Err(e) => return failure(result, start, e),
    };
    if size > o.max_bytes as u64 {
        return failure(
            result,
            start,
            format!("input exceeds byte limit {}", o.max_bytes),
        );
    }
    if o.input.extension().and_then(|s| s.to_str()).is_some_and(|s| s.eq_ignore_ascii_case("3mf")) {
        result["bytes"] = json!(size);
        return run_threemf(o, start, result, file);
    }
    if o.input.extension().and_then(|s| s.to_str()).is_some_and(|s| s.eq_ignore_ascii_case("fcstd")) {
        result["bytes"] = json!(size);
        return run_fcstd(o, start, result, file);
    }
    let mut bytes = Vec::with_capacity(size as usize);
    if let Err(e) = Read::by_ref(&mut file)
        .take((o.max_bytes as u64).saturating_add(1))
        .read_to_end(&mut bytes)
    {
        return failure(result, start, e);
    }
    if bytes.len() > o.max_bytes {
        return failure(result, start, "input grew beyond byte limit while reading");
    }
    result["bytes"] = json!(bytes.len());
    result["timings_ms"]["read"] = json!(elapsed(start));
    let key_start = Instant::now();
    let rust_cache = if o.command != "inspect" && o.backend != "occt" && !o.properties {
        cache_entry(o, &bytes, "rust")
    } else {
        None
    };
    if let Some(entry) = &rust_cache {
        result["timings_ms"]["cache_key"] = json!(elapsed(key_start));
        if let Some(hit) = cache_lookup(entry, &mut result) {
            return finish_cache_hit(o, start, result, hit);
        }
    }
    let parse_start = Instant::now();
    let indexed = match StepFile::parse(
        &bytes,
        Limits {
            max_file_bytes: o.max_bytes,
            ..Limits::default()
        },
    ) {
        Ok(s) => s,
        Err(e) => return failure(result, start, e),
    };
    result["timings_ms"]["index"] = json!(elapsed(parse_start));
    let references_start = Instant::now();
    if let Err(e) = indexed.validate_references() {
        return failure(result, start, e);
    }
    result["timings_ms"]["references"] = json!(elapsed(references_start));
    let histogram = indexed.type_histogram();
    result["entity_types"] = json!(histogram);
    result["entities"] = json!(indexed.stats().entity_count);
    let texture_types: Vec<String> = histogram
        .keys()
        .filter(|name| name.contains("TEXTURE") || name.contains("IMAGE"))
        .map(|name| name.to_string())
        .collect();
    result["presentation"] = json!({"vertex_colors":true,"texture_entities":texture_types,"image_textures_supported":false});
    if o.command == "inspect" {
        result["status"] = json!("indexed");
        result["timings_ms"]["total"] = json!(elapsed(start));
        return (result, 0);
    }
    if o.backend == "auto" || o.backend == "stored" {
        let import_start = Instant::now();
        let stored = stepfast::stored_mesh::try_mesh(
            &indexed,
            stepfast::stored_mesh::StoredMeshLimits {
                max_vertices: o.max_vertices as usize,
                max_triangles: o.max_triangles as usize,
            },
        );
        result["timings_ms"]["stored_attempt"] = json!(elapsed(import_start));
        match stored {
            Ok(loaded) => {
                if o.properties {
                    return failure(result, start,
                        "This source contains authored triangles without an exact B-rep. Exact --properties are unavailable; mesh area and oriented volume are reported by an ordinary conversion.");
                }
                result["backend"] = json!("Rust stored mesh");
                result["settings"] =
                    json!({"linear_deflection":o.linear,"angular_deflection":o.angular});
                result["quality"] = json!(loaded.quality);
                result["coverage"] = json!(loaded.coverage);
                result["coverage"]["complete"] = json!(true);
                result["coverage"]["note"] = json!("Every supported source mesh item and authored triangle is imported. This is authored triangulation coverage, not exact B-rep tessellation or a source accuracy certificate.");
                result["fast_path"] = json!({"status":"supported","kind":"authored tessellation","unit_scale_to_mm":loaded.unit_scale_to_mm});
                result["properties_computed"] = json!(false);
                drop(indexed);
                drop(bytes);
                return finish_mesh(
                    o,
                    start,
                    result,
                    loaded.mesh,
                    loaded.diagnostics,
                    false,
                    rust_cache.as_ref(),
                );
            }
            Err(stepfast::stored_mesh::StoredMeshError::Unsupported(reason)) => {
                result["stored_path"] = json!({"status":"unsupported","reason":reason});
                if o.backend == "stored" {
                    return failure(
                        result,
                        start,
                        format!("stored backend unsupported: {reason}"),
                    );
                }
            }
            Err(error) => return failure(result, start, error),
        }
    }
    if (o.backend == "auto" || o.backend == "planar") && !o.properties {
        let fast_start = Instant::now();
        let config = stepfast::fast_planar::Config {
            max_vertices: o.max_vertices as usize,
            max_triangles: o.max_triangles as usize,
            ..Default::default()
        };
        let fast = stepfast::fast_planar::try_mesh(&indexed, config);
        result["timings_ms"]["planar_attempt"] = json!(elapsed(fast_start));
        match fast {
            Ok(loaded) => {
                result["backend"] = json!("Rust planar");
                result["fast_path"] = json!({"status":"supported","unit_scale_to_mm":loaded.unit_scale_to_mm,"solids":loaded.solids});
                result["coverage"] = json!({"faces_total":loaded.faces,"faces_meshed":loaded.faces,"faces_failed":0,"translation_errors":0,"note":"Conservative planar path: every source face and solid accounted for; verified closed manifold edges and supported trim polygons."});
                drop(indexed);
                drop(bytes);
                return finish_mesh(
                    o,
                    start,
                    result,
                    loaded.mesh,
                    loaded.diagnostics,
                    false,
                    rust_cache.as_ref(),
                );
            }
            Err(stepfast::fast_planar::FastPathError::Unsupported(reason)) => {
                result["fast_path"] = json!({"status":"unsupported","reason":reason});
                if o.backend == "planar" {
                    return failure(
                        result,
                        start,
                        format!("planar backend unsupported: {reason}"),
                    );
                }
            }
            Err(e) => return failure(result, start, e),
        }
    }
    if (o.backend == "auto" || o.backend == "surface") && !o.properties {
        let surface_start = Instant::now();
        let surface = stepfast::fast_planar::try_surface_mesh(
            &indexed,
            stepfast::fast_planar::Config {
                max_vertices: o.max_vertices as usize,
                max_triangles: o.max_triangles as usize,
                ..Default::default()
            },
        );
        result["timings_ms"]["surface_attempt"] = json!(elapsed(surface_start));
        match surface {
            Ok(loaded) => {
                result["backend"] = json!("Rust planar surface");
                result["surface_path"] =
                    json!({"status":"supported","unit_scale_to_mm":loaded.model.unit_scale_to_mm});
                result["geometry"] = json!({"kind":"planar_surface","solid_volume_mm3":null,"signed_volume_is_solid_volume":false,"note":"The mesh signed-volume field is an oriented triangle integral, not an established physical solid volume."});
                result["coverage"] = json!({"faces_total":loaded.model.faces,"faces_meshed":loaded.model.faces,"faces_failed":0,"translation_errors":0,"solids":0,"surface_models":loaded.surface_models,"open_shells":loaded.open_shells,"closed_shells":loaded.closed_shells,"boundary_edges":loaded.boundary_edges,"note":"Every source surface model, shell and face is accounted for; source orientation and planar trims are preserved. Closed shell labels do not establish solid validity or physical volume."});
                result["properties_computed"] = json!(false);
                drop(indexed);
                drop(bytes);
                return finish_mesh(
                    o,
                    start,
                    result,
                    loaded.model.mesh,
                    loaded.model.diagnostics,
                    false,
                    rust_cache.as_ref(),
                );
            }
            Err(stepfast::fast_planar::FastPathError::Unsupported(reason)) => {
                result["surface_path"] = json!({"status":"unsupported","reason":reason});
                if o.backend == "surface" {
                    return failure(
                        result,
                        start,
                        format!("surface backend unsupported: {reason}"),
                    );
                }
            }
            Err(error) => return failure(result, start, error),
        }
    }
    if (o.backend == "auto" || o.backend == "bezier") && !o.properties {
        let bezier_start = Instant::now();
        let surface = stepfast::fast_bezier::try_mesh(
            &indexed,
            stepfast::fast_bezier::Config {
                linear_deflection: o.linear,
                angular_deflection: o.angular,
                max_vertices: o.max_vertices as usize,
                max_triangles: o.max_triangles as usize,
            },
        );
        result["timings_ms"]["bezier_attempt"] = json!(elapsed(bezier_start));
        match surface {
            Ok(loaded) => {
                result["backend"] = json!("Rust bicubic surface");
                result["settings"] =
                    json!({"linear_deflection":o.linear,"angular_deflection":o.angular});
                stepfast::surface_report::bezier(&mut result, &loaded);
                drop(indexed);
                drop(bytes);
                return finish_mesh(
                    o,
                    start,
                    result,
                    loaded.model.mesh,
                    loaded.model.diagnostics,
                    false,
                    rust_cache.as_ref(),
                );
            }
            Err(stepfast::fast_planar::FastPathError::Unsupported(reason)) => {
                result["bezier_path"] = json!({"status":"unsupported","reason":reason});
                if o.backend == "bezier" {
                    return failure(
                        result,
                        start,
                        format!("bezier backend unsupported: {reason}"),
                    );
                }
            }
            Err(error) => return failure(result, start, error),
        }
    }
    if (o.backend == "auto" || o.backend == "analytic") && !o.properties {
        let config = stepfast::fast_analytic::Config {
            linear_deflection: o.linear,
            angular_deflection: o.angular,
            max_vertices: o.max_vertices as usize,
            max_triangles: o.max_triangles as usize,
        };
        let revolution = stepfast::fast_cylinder::Config {
            linear_deflection: o.linear,
            angular_deflection: o.angular,
            max_vertices: o.max_vertices as usize,
            max_triangles: o.max_triangles as usize,
        };
        let mut selected = None;
        let mut unsupported = Vec::new();
        macro_rules! attempt {
            ($key:literal, $kind:literal, $backend:literal, $path:expr) => {
                if selected.is_none() {
                    let attempt_start = Instant::now();
                    let candidate = $path;
                    result["timings_ms"][concat!($key, "_attempt")] =
                        json!(elapsed(attempt_start));
                    match candidate {
                        Ok(mesh) => selected = Some((mesh, $kind, $backend)),
                        Err(stepfast::fast_planar::FastPathError::Unsupported(reason)) => {
                            result[concat!($key, "_path")] =
                                json!({"status":"unsupported","reason":reason});
                            unsupported.push(format!("{}: {reason}", $kind));
                        }
                        Err(error) => return failure(result, start, error),
                    }
                }
            };
        }
        attempt!(
            "analytic",
            "analytic",
            "Rust analytic",
            stepfast::fast_analytic::try_mesh(&indexed, config)
        );
        attempt!(
            "cylinder",
            "cylinder",
            "Rust cylinder",
            stepfast::fast_cylinder::try_mesh(&indexed, revolution)
        );
        attempt!(
            "tube",
            "tube",
            "Rust tube",
            stepfast::fast_tube::try_mesh(&indexed, revolution)
        );
        attempt!(
            "frustum",
            "frustum",
            "Rust frustum",
            stepfast::fast_cone::try_mesh(&indexed, revolution)
        );
        attempt!(
            "apex",
            "apex cone",
            "Rust apex cone",
            stepfast::fast_apex::try_mesh(&indexed, revolution)
        );
        attempt!(
            "rounded_prism",
            "rounded prism",
            "Rust rounded prism",
            stepfast::fast_rounded_prism::try_mesh(&indexed, revolution)
        );
        match selected {
            Some((loaded, kind, backend)) => {
                result["backend"] = json!(backend);
                result["settings"] =
                    json!({"linear_deflection":o.linear,"angular_deflection":o.angular});
                result["fast_path"] = json!({"status":"supported","kind":kind,"unit_scale_to_mm":loaded.unit_scale_to_mm,"solids":loaded.solids});
                result["coverage"] = json!({"faces_total":loaded.faces,"faces_meshed":loaded.faces,"faces_failed":0,"translation_errors":0,"note":"Conservative analytic path: every source geometry/topology entity accounted for and canonical complete primitive proved."});
                drop(indexed);
                drop(bytes);
                return finish_mesh(
                    o,
                    start,
                    result,
                    loaded.mesh,
                    loaded.diagnostics,
                    false,
                    rust_cache.as_ref(),
                );
            }
            None if o.backend == "analytic" => {
                return failure(
                    result,
                    start,
                    format!("analytic backend unsupported: {}", unsupported.join("; ")),
                );
            }
            None => {}
        }
    }
    if o.backend == "auto" && !o.properties {
        let assembly_start = Instant::now();
        let assembled = stepfast::assembly::try_mesh_with_threads(
            &indexed,
            stepfast::assembly::Config {
                linear_deflection: o.linear,
                angular_deflection: o.angular,
                max_vertices: o.max_vertices as usize,
                max_triangles: o.max_triangles as usize,
            },
            o.threads,
        );
        result["timings_ms"]["assembly_attempt"] = json!(elapsed(assembly_start));
        match assembled {
            Ok(loaded) => {
                result["backend"] = json!("Rust assembly");
                result["settings"] =
                    json!({"linear_deflection":o.linear,"angular_deflection":o.angular});
                result["fast_path"] = json!({"status":"supported","kind":"rigid assembly","unit_scale_to_mm":loaded.unit_scale_to_mm,"solids":loaded.solids});
                result["coverage"] = json!({"faces_total":loaded.faces,"faces_meshed":loaded.faces,"faces_failed":0,"translation_errors":0,"note":"Conservative rigid assembly path: every source product, occurrence and surface style accounted for; each unique leaf independently meshed by a complete Rust geometry path."});
                drop(indexed);
                drop(bytes);
                return finish_mesh(
                    o,
                    start,
                    result,
                    loaded.mesh,
                    loaded.diagnostics,
                    false,
                    rust_cache.as_ref(),
                );
            }
            Err(stepfast::fast_planar::FastPathError::Unsupported(reason)) => {
                result["assembly_path"] = json!({"status":"unsupported","reason":reason});
            }
            Err(e) => return failure(result, start, e),
        }
    }
    drop(indexed);
    #[cfg(not(feature = "occt"))]
    {
        failure(
            result,
            start,
            "model requires OCCT fallback; this binary was built without that feature",
        )
    }
    #[cfg(feature = "occt")]
    {
        use stepfast::occt;
        let mut native_cache = None;
        if o.cache_dir.is_some() {
            let identity_start = Instant::now();
            match stepfast::provider_identity::native() {
                Ok(identity) => {
                    result["cache_provider"] = json!({"identity":identity.hash,"hashed_files":identity.files,"hashed_bytes":identity.bytes});
                    result["timings_ms"]["cache_provider_identity"] =
                        json!(elapsed(identity_start));
                    let key_start = Instant::now();
                    native_cache = cache_entry(o, &bytes, &format!("occt:{}", identity.hash));
                    result["timings_ms"]["cache_key_native"] = json!(elapsed(key_start));
                }
                Err(error) => {
                    result["cache"] = json!({"status":"disabled","reason":error});
                    result["timings_ms"]["cache_provider_identity"] =
                        json!(elapsed(identity_start));
                }
            }
            if let Some(entry) = &native_cache {
                if let Some(hit) = cache_lookup(entry, &mut result) {
                    return finish_cache_hit(o, start, result, hit);
                }
            }
        }
        let mut config = occt::Config::default();
        config.linear_deflection = o.linear;
        config.angular_deflection = o.angular;
        config.max_threads = o.threads;
        config.parallel = u32::from(o.threads > 1);
        config.max_vertices = o.max_vertices;
        config.max_triangles = o.max_triangles;
        config.compute_properties = u32::from(o.properties);
        let kernel_start = Instant::now();
        result["backend"] = json!(occt::version());
        result["timings_ms"]["kernel_load"] = json!(elapsed(kernel_start));
        result["settings"] = json!(config);
        let native_start = Instant::now();
        let loaded = match occt::load_bytes(&bytes, &o.input, config) {
            Ok(m) => m,
            Err(e) => {
                result["native"] = json!(e.stats);
                result["diagnostics"] = json!(e.diagnostics);
                return failure(result, start, e.message);
            }
        };
        drop(bytes);
        result["timings_ms"]["native_wall"] = json!(elapsed(native_start));
        result["timings_ms"]["mesh_copy"] = json!(loaded.copy_ms);
        result["native"] = json!(loaded.stats);
        result["properties_computed"] = json!(o.properties);
        let mut diagnostics = loaded.diagnostics;
        if !texture_types.is_empty() {
            diagnostics.push(
                "STEP image/texture entities detected; image textures are not rendered".into(),
            );
        }
        let partial = loaded.stats.status != 0
            || loaded.stats.faces_failed > 0
            || loaded.stats.load_errors > 0
            || loaded.stats.transfer_errors > 0;
        result["coverage"] = json!({"faces_total":loaded.stats.faces_total,"faces_meshed":loaded.stats.faces_meshed,"faces_failed":loaded.stats.faces_failed,"translation_errors":loaded.stats.load_errors+loaded.stats.transfer_errors,"note":"Face coverage describes transferred B-rep; inspect source inventory and native diagnostics for unsupported representations."});
        finish_mesh(
            o,
            start,
            result,
            loaded.mesh,
            diagnostics,
            partial,
            native_cache.as_ref(),
        )
    }
}

fn run_fcstd(o: &Options, start: Instant, mut result: Value, file: File) -> (Value, i32) {
    result["format"] = json!("FCStd");
    if !matches!(o.backend.as_str(), "auto" | "occt") {
        return failure(result, start, "FCStd saved BREP uses optional OCCT; use --backend auto or occt");
    }
    if o.properties {
        return failure(result, start, "Exact document properties are unavailable for FCStd saved-state previews");
    }
    if o.cache_dir.is_some() {
        return failure(result, start, "--cache-dir is not yet supported for FCStd");
    }
    #[cfg(not(feature = "occt"))]
    {
        let _ = file;
        result["geometry_status"] = json!("failed");
        failure(result, start, "FCStd interactive geometry requires the optional OCCT feature and a provider with sf_load_brep_memory; saved PNG extraction remains a separate portable library operation")
    }
    #[cfg(feature = "occt")]
    {
        let mut config=stepfast::occt::Config::default();
        config.linear_deflection=o.linear; config.angular_deflection=o.angular;
        config.max_vertices=o.max_vertices; config.max_triangles=o.max_triangles;
        config.max_threads=o.threads; config.parallel=u32::from(o.threads>1);
        let loaded=match stepfast::fcstd::read(file,&o.input,config) {
            Ok(loaded)=>loaded,
            Err(error)=>{
                for (key,value) in error.report.as_object().expect("FCStd object report") {
                    result[key]=value.clone();
                }
                return failure(result,start,error.message);
            }
        };
        for (key,value) in loaded.report.as_object().expect("FCStd object report") {
            result[key]=value.clone();
        }
        let partial=result["status"]=="partial";
        let diagnostics=serde_json::from_value::<Vec<String>>(result["diagnostics"].clone()).unwrap_or_default();
        if o.command=="inspect" {
            result["timings_ms"]["total"]=json!(elapsed(start));
            return (result,if partial {3}else{0});
        }
        finish_mesh(o,start,result,loaded.mesh,diagnostics,partial,None)
    }
}

fn run_threemf(o: &Options, start: Instant, mut result: Value, file: File) -> (Value, i32) {
    result["format"] = json!("3mf");
    if o.backend != "auto" {
        return failure(result, start, "3MF uses its portable mesh adapter; use --backend auto");
    }
    if o.properties {
        return failure(result, start, "3MF contains authored triangles; exact B-rep --properties are unavailable. Mesh area and oriented volume are reported by ordinary import.");
    }
    if o.cache_dir.is_some() {
        return failure(result, start, "--cache-dir is not yet supported for 3MF");
    }
    let import_start = Instant::now();
    let loaded = match stepfast::threemf::read(file, stepfast::threemf::Limits {
        max_package_bytes: o.max_bytes,
        max_model_bytes: o.max_bytes,
        max_vertices: o.max_vertices as usize,
        max_triangles: o.max_triangles as usize,
    }) {
        Ok(loaded) => loaded,
        Err(error) => return failure(result, start, error),
    };
    result["timings_ms"]["import_3mf"] = json!(elapsed(import_start));
    result["backend"] = json!("Rust 3MF mesh");
    result["threemf"] = json!(loaded.report);
    result["quality"] = json!({
        "geometry_source": "authored_tessellation",
        "source_accuracy": "unknown",
        "requested_deflections_applied": false,
        "normals": "flat triangle normals",
    });
    let triangles = loaded.mesh.indices.len() / 3;
    result["coverage"] = json!({
        "complete": true,
        "authored_triangles_imported": triangles,
        "authored_triangles_total": triangles,
        "note": "All triangles of every supported build-reachable instance are included. Counts include repeated instances. This is a surface preview, without manufacturing Boolean union or source accuracy certification.",
    });
    result["properties_computed"] = json!(false);
    let diagnostics = loaded.report.warnings;
    // Inspect performs the same complete import so unsupported geometry cannot
    // be presented as a successful metadata-only inspection.
    if o.command == "inspect" {
        match loaded.mesh.metrics() {
            Ok(metrics) => result["mesh"] = json!(metrics),
            Err(error) => return failure(result, start, error),
        }
        result["diagnostics"] = json!(diagnostics);
        result["status"] = json!("complete");
        result["timings_ms"]["total"] = json!(elapsed(start));
        return (result, 0);
    }
    finish_mesh(o, start, result, loaded.mesh, diagnostics, false, None)
}

fn finish_mesh(
    o: &Options,
    start: Instant,
    mut result: Value,
    mesh: stepfast::mesh::Mesh,
    mut diagnostics: Vec<String>,
    partial: bool,
    cache: Option<&CacheEntry>,
) -> (Value, i32) {
    let metrics_start = Instant::now();
    let metrics = match mesh.metrics() {
        Ok(m) => m,
        Err(e) => return failure(result, start, e),
    };
    let authored = result["quality"]["geometry_source"] == "authored_tessellation";
    if authored {
        result["quality"]["output_position_error_mm"] = json!(metrics.max_position_error);
    }
    if !authored && metrics.max_position_error > o.linear {
        return failure(result,start,format!("f32 position error {} mm exceeds requested deflection {} mm; per-part origins are required",metrics.max_position_error,o.linear));
    }
    result["timings_ms"]["validate_measure"] = json!(elapsed(metrics_start));
    if metrics.degenerate_triangles > 0 {
        let note = format!(
            "{} zero-area triangles in tessellation",
            metrics.degenerate_triangles
        );
        if !diagnostics.contains(&note) {
            diagnostics.push(note);
        }
    }
    if metrics.zero_normals > 0 {
        let note = format!(
            "{} zero vertex normals in tessellation",
            metrics.zero_normals
        );
        if !diagnostics.contains(&note) {
            diagnostics.push(note);
        }
    }
    result["mesh"] = json!(metrics);
    result["diagnostics"] = json!(diagnostics);
    result["status"] = json!(if partial { "partial" } else { "complete" });
    result["timings_ms"]["load_to_validated_mesh"] = json!(elapsed(start));
    if !partial {
        if let Some(cache) = cache {
            let cache_start = Instant::now();
            match stepfast::cache::store(&cache.directory, &cache.key, &mesh, &result, cache.limits)
            {
                Ok(()) => result["cache"]["write"] = json!("stored"),
                Err(error) => result["cache"]["write_error"] = json!(error.to_string()),
            }
            result["timings_ms"]["cache_write"] = json!(elapsed(cache_start));
        }
    }
    if let Some(path) = &o.output {
        if partial && !o.allow_partial {
            result["error"] = json!(if result["format"] == "FCStd" {
                "partial preview: export withheld; use --allow-partial and review separate geometry/appearance coverage"
            } else {
                "partial geometry: export withheld; use --allow-partial to inspect explicitly"
            });
            result["timings_ms"]["total"] = json!(elapsed(start));
            return (result, 3);
        }
        let export_start = Instant::now();
        let output = match AtomicOutput::new(path) {
            Ok(f) => f,
            Err(e) => return failure(result, start, e),
        };
        let mut output = BufWriter::new(output);
        let write = match path.extension().and_then(|e| e.to_str()) {
            Some("sfmesh") => stepfast::export::write_sfmesh(&mesh, &mut output),
            Some("ply") => stepfast::export::write_ply(&mesh, &mut output),
            Some("html") => stepfast::export::write_html(&mesh, &result, &mut output),
            _ => unreachable!(),
        }
        .and_then(|_| output.flush());
        if let Err(e) = write {
            return failure(result, start, e);
        }
        if let Err(e) = output
            .into_inner()
            .map_err(|e| e.into_error())
            .and_then(AtomicOutput::finish)
        {
            return failure(result, start, e);
        }
        result["output"] = json!(path.to_string_lossy());
        result["timings_ms"]["export"] = json!(elapsed(export_start));
    }
    result["timings_ms"]["total"] = json!(elapsed(start));
    (result, if partial { 3 } else { 0 })
}

fn main() {
    let options = match args() {
        Ok(Some(o)) => o,
        Ok(None) => {
            print!("{HELP}");
            return;
        }
        Err(e) => {
            eprintln!("{e}\n\n{HELP}");
            std::process::exit(2)
        }
    };
    let (mut result, mut code) = run(&options);
    if let Some(path) = &options.report {
        let written = AtomicOutput::new(path).and_then(|mut f| {
            serde_json::to_writer_pretty(&mut f, &result)?;
            f.write_all(b"\n")?;
            f.finish()
        });
        if let Err(e) = written {
            result["report_error"] = json!(e.to_string());
            code = 2;
        }
    }
    let stdout = std::io::stdout();
    let mut out = stdout.lock();
    if serde_json::to_writer(&mut out, &result)
        .and_then(|_| out.write_all(b"\n").map_err(serde_json::Error::io))
        .is_err()
    {
        std::process::exit(2);
    }
    std::process::exit(code);
}
