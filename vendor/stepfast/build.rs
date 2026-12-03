use std::{
    env,
    io::Read,
    path::{Path, PathBuf},
};

fn file_hash(path: &Path) -> std::io::Result<String> {
    let mut file = std::fs::File::open(path)?;
    let mut hash = blake3::Hasher::new();
    let mut buffer = [0u8; 65536];
    loop {
        let n = file.read(&mut buffer)?;
        if n == 0 {
            break;
        }
        hash.update(&buffer[..n]);
    }
    Ok(hash.finalize().to_hex().to_string())
}

fn source_fingerprint() {
    let mut paths = vec![
        PathBuf::from("Cargo.toml"),
        PathBuf::from("Cargo.lock"),
        PathBuf::from("build.rs"),
    ];
    for root in ["src", "native", "viewer"] {
        println!("cargo:rerun-if-changed={root}");
        for entry in std::fs::read_dir(root).expect("source directory") {
            let p = entry.expect("source entry").path();
            if p.is_file()
                && [
                    Some("rs"),
                    Some("cpp"),
                    Some("h"),
                    Some("html"),
                    Some("js"),
                    Some("css"),
                ]
                .contains(&p.extension().and_then(|s| s.to_str()))
            {
                paths.push(p);
            }
        }
    }
    paths.sort();
    let mut hash = blake3::Hasher::new();
    for path in paths {
        println!("cargo:rerun-if-changed={}", path.display());
        hash.update(path.to_string_lossy().as_bytes());
        hash.update(
            file_hash(&path)
                .expect("read implementation source")
                .as_bytes(),
        );
    }
    for name in [
        "TARGET",
        "PROFILE",
        "OPT_LEVEL",
        "CARGO_FEATURE_OCCT",
        "STEPFAST_OCCT_INCLUDE",
        "STEPFAST_OCCT_LIB",
        "STEPFAST_PREBUILT_OCCT_BRIDGE",
        "CARGO_ENCODED_RUSTFLAGS",
        "RUSTFLAGS",
        "RUSTC",
        "DEBUG",
    ] {
        hash.update(name.as_bytes());
        hash.update(env::var(name).unwrap_or_default().as_bytes());
    }
    let rustc = env::var_os("RUSTC").unwrap_or_else(|| "rustc".into());
    let compiler = std::process::Command::new(rustc)
        .arg("-Vv")
        .output()
        .expect("query Rust compiler identity");
    assert!(compiler.status.success(), "query Rust compiler identity");
    hash.update(&compiler.stdout);
    let mut cfg: Vec<_> = env::vars()
        .filter(|(name, _)| name.starts_with("CARGO_CFG_") || name.starts_with("CARGO_FEATURE_"))
        .collect();
    cfg.sort();
    for (name, value) in cfg {
        hash.update(name.as_bytes());
        hash.update(value.as_bytes());
    }
    println!(
        "cargo:rustc-env=STEPFAST_BUILD_FINGERPRINT={}",
        hash.finalize().to_hex()
    );
}

fn native_cache_manifest(bridge: &Path, lib: &str, out: &Path) {
    // Resolve the build's non-system dependency closure without loading it.
    // Cache use later requires every recorded file to still match by content.
    // An unavailable inventory merely disables native caching.
    let result = (|| -> Result<serde_json::Value, String> {
        let mut command = std::process::Command::new("python3");
        command.arg("tools/kernel_dependencies.py").arg(bridge);
        // A prebuilt bridge with only system dependencies needs no external
        // OCCT installation. Missing optional development search directories
        // must not disable caching for that self-contained provider.
        if Path::new(lib).is_dir() {
            command.arg("--search-dir").arg(lib);
        }
        let output = command.output().map_err(|e| e.to_string())?;
        if !output.status.success() {
            return Err(String::from_utf8_lossy(&output.stderr).into_owned());
        }
        let inventory: serde_json::Value =
            serde_json::from_slice(&output.stdout).map_err(|e| e.to_string())?;
        let files = inventory["files"]
            .as_array()
            .ok_or("missing dependency inventory")?;
        let mut records = Vec::new();
        let canonical = bridge.canonicalize().map_err(|e| e.to_string())?;
        for value in files {
            let path = PathBuf::from(value.as_str().ok_or("invalid dependency path")?);
            records.push(serde_json::json!({"path":path,"bridge":path==canonical,"hash":file_hash(&path).map_err(|e|e.to_string())?}));
        }
        Ok(serde_json::json!({"version":1,"files":records}))
    })();
    let manifest = match result {
        Ok(value) => value,
        Err(error) => {
            println!(
                "cargo:warning=native mesh cache unavailable: {}",
                error
                    .lines()
                    .next()
                    .unwrap_or("dependency inventory failed")
            );
            serde_json::json!({"version":1,"unavailable":error})
        }
    };
    std::fs::write(
        out.join("native-cache-manifest.json"),
        serde_json::to_vec(&manifest).expect("manifest JSON"),
    )
    .expect("save cache manifest");
}

fn browser_bundle(out: &Path) {
    let target_arch = env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_default();
    let directory = env::var_os("STEPFAST_WASM_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("artifacts/wasm"));
    println!("cargo:rerun-if-env-changed=STEPFAST_WASM_DIR");
    let mut module_bytes = Vec::new();
    let mut tail = String::new();
    // The Wasm build must not embed its own previous output or depend on it.
    if target_arch != "wasm32" {
        let glue = directory.join("stepfast_web.js");
        let module = directory.join("stepfast_web_bg.wasm");
        println!("cargo:rerun-if-changed={}", glue.display());
        println!("cargo:rerun-if-changed={}", module.display());
        if glue.is_file() && module.is_file() {
            let bytes = std::fs::read(&module).expect("read optional browser module");
            let glue = std::fs::read_to_string(&glue).expect("read optional browser glue");
            let value = serde_json::json!({"glue":glue,"module_hash":blake3::hash(&bytes).to_hex().to_string(),"module_bytes":bytes.len()});
            let script = value
                .to_string()
                .replace('<', "\\u003c")
                .replace('>', "\\u003e")
                .replace('&', "\\u0026")
                .replace('\u{2028}', "\\u2028")
                .replace('\u{2029}', "\\u2029");
            // The exporter streams base64 before this unchanged JSON suffix.
            // Keep the module raw in the executable, without its 4/3 expansion.
            tail = format!("\",{};", &script[1..]);
            module_bytes = bytes;
        }
    }
    println!(
        "cargo:rustc-env=STEPFAST_EMBEDDED_BROWSER={}",
        !tail.is_empty()
    );
    std::fs::write(out.join("browser-module.wasm"), module_bytes)
        .expect("save optional raw browser module");
    std::fs::write(out.join("browser-bundle-tail.js"), tail)
        .expect("save optional browser bundle metadata");
}

fn main() {
    source_fingerprint();
    let out = PathBuf::from(env::var_os("OUT_DIR").expect("Cargo OUT_DIR"));
    browser_bundle(&out);
    println!("cargo:rerun-if-changed=native");
    println!("cargo:rerun-if-changed=tools/kernel_dependencies.py");
    for name in [
        "STEPFAST_OCCT_INCLUDE",
        "STEPFAST_OCCT_LIB",
        "STEPFAST_PREBUILT_OCCT_BRIDGE",
    ] {
        println!("cargo:rerun-if-env-changed={name}");
    }
    if env::var_os("CARGO_FEATURE_OCCT").is_none() {
        return;
    }
    let target_os = env::var("CARGO_CFG_TARGET_OS").expect("Cargo target OS");
    let include = env::var("STEPFAST_OCCT_INCLUDE")
        .unwrap_or_else(|_| "third_party/occt-7.8.1/include".into());
    let lib = env::var("STEPFAST_OCCT_LIB").unwrap_or_else(|_| {
        if target_os == "macos" {
            "/Applications/FreeCAD.app/Contents/Resources/lib".into()
        } else {
            "/usr/lib/x86_64-linux-gnu".into()
        }
    });
    let filename=match target_os.as_str(){"macos"=>"libstepfast_occt.dylib","linux"=>"libstepfast_occt.so",_=>panic!("Native bridge build currently verified for macOS/Linux toolchains; use --no-default-features for portable Rust core")};
    let bridge = out.join(filename);
    if let Some(prebuilt) = env::var_os("STEPFAST_PREBUILT_OCCT_BRIDGE") {
        println!("cargo:rerun-if-changed={}", Path::new(&prebuilt).display());
        std::fs::copy(prebuilt, &bridge).expect("copy prebuilt OCCT bridge");
    } else {
        if !std::path::Path::new(&include)
            .join("STEPCAFControl_Reader.hxx")
            .is_file()
        {
            panic!("OCCT headers missing: run tools/setup_occt.py or set STEPFAST_OCCT_INCLUDE. For Rust-only use --no-default-features.");
        }
        // Shared bridge leaves OCCT out of the eager CLI dependency graph.
        // cc supplies architecture and SDK flags. Disable its Rust linker metadata.
        let mut build = cc::Build::new();
        build
            .cpp(true)
            .std("c++17")
            .opt_level(3)
            .cargo_metadata(false)
            .include(&include)
            .flag_if_supported("-Wno-deprecated-declarations");
        let compiler = build.get_compiler();
        let mut command = compiler.to_command();
        command
            .arg("native/stepfast.cpp")
            .arg("-o")
            .arg(&bridge)
            .arg("-fPIC");
        if target_os == "macos" {
            command
                .arg("-dynamiclib")
                .arg(format!("-Wl,-install_name,@rpath/{filename}"));
        } else {
            command.arg("-shared");
        }
        command
            .arg(format!("-L{lib}"))
            .arg(format!("-Wl,-rpath,{lib}"));
        for name in [
            "TKDESTEP",
            "TKXSBase",
            "TKXCAF",
            "TKVCAF",
            "TKCAF",
            "TKLCAF",
            "TKCDF",
            "TKMesh",
            "TKShHealing",
            "TKTopAlgo",
            "TKGeomAlgo",
            "TKBRep",
            "TKGeomBase",
            "TKG3d",
            "TKG2d",
            "TKMath",
            "TKernel",
        ] {
            command.arg(format!("-l{name}"));
        }
        let output = command.output().expect("run C++ compiler for OCCT bridge");
        if !output.status.success() {
            panic!(
                "OCCT bridge build failed:\n{}\n{}",
                String::from_utf8_lossy(&output.stdout),
                String::from_utf8_lossy(&output.stderr)
            );
        }
    }
    // OUT_DIR is PROFILE/build/PACKAGE/out. Also keep a development copy by the
    // executable. Distribution needs the bridge plus pinned OCCT dependencies.
    if let Some(profile) = out.ancestors().nth(3) {
        std::fs::copy(&bridge, profile.join(filename))
            .expect("copy native bridge alongside executable");
    }
    println!("cargo:rustc-env=STEPFAST_BUILT_BRIDGE={}", bridge.display());
    native_cache_manifest(&bridge, &lib, &out);
}
