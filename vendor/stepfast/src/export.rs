//! Portable outputs; HTML contains its renderer and all model data.
#![forbid(unsafe_code)]
use crate::mesh::Mesh;
use std::io::{self, Write};

fn invalid(e: impl std::fmt::Display) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, e.to_string())
}

pub fn write_sfmesh(mesh: &Mesh, mut out: impl Write) -> io::Result<()> {
    mesh.validate().map_err(invalid)?;
    out.write_all(b"STEPMSH1")?;
    out.write_all(&(mesh.vertices.len() as u32).to_le_bytes())?;
    out.write_all(&((mesh.indices.len() / 3) as u32).to_le_bytes())?;
    for x in mesh
        .origin
        .iter()
        .chain(mesh.bounds.min.iter())
        .chain(mesh.bounds.max.iter())
    {
        out.write_all(&x.to_le_bytes())?;
    }
    for v in &mesh.vertices {
        for x in v
            .position
            .iter()
            .chain(v.normal.iter())
            .chain(v.color.iter())
        {
            out.write_all(&x.to_le_bytes())?;
        }
    }
    for x in &mesh.indices {
        out.write_all(&x.to_le_bytes())?;
    }
    Ok(())
}

pub fn write_ply(mesh: &Mesh, mut out: impl Write) -> io::Result<()> {
    mesh.validate().map_err(invalid)?;
    write!(out,"ply\nformat binary_little_endian 1.0\ncomment STEPfast world-space double positions; sRGB colors\nelement vertex {}\nproperty double x\nproperty double y\nproperty double z\nproperty float nx\nproperty float ny\nproperty float nz\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nproperty uchar alpha\nelement face {}\nproperty list uchar uint vertex_indices\nend_header\n",mesh.vertices.len(),mesh.indices.len()/3)?;
    for v in &mesh.vertices {
        for (i, x) in v.position.iter().enumerate() {
            out.write_all(&(f64::from(*x) + mesh.origin[i]).to_le_bytes())?;
        }
        for x in v.normal {
            out.write_all(&x.to_le_bytes())?;
        }
        for x in v.color {
            out.write_all(&[(x * 255.0).round() as u8])?;
        }
    }
    for t in mesh.indices.chunks_exact(3) {
        out.write_all(&[3])?;
        for x in t {
            out.write_all(&x.to_le_bytes())?;
        }
    }
    Ok(())
}

pub fn write_html(
    mesh: &Mesh,
    metadata: &serde_json::Value,
    out: impl Write,
) -> io::Result<()> {
    write_html_with_bundle(
        mesh,
        metadata,
        include_bytes!(concat!(env!("OUT_DIR"), "/browser-module.wasm")),
        include_str!(concat!(env!("OUT_DIR"), "/browser-bundle-tail.js")),
        out,
    )
}

fn write_html_with_bundle(
    mesh: &Mesh,
    metadata: &serde_json::Value,
    module: &[u8],
    bundle_tail: &str,
    mut out: impl Write,
) -> io::Result<()> {
    let mut binary = Vec::with_capacity(88 + mesh.vertices.len() * 40 + mesh.indices.len() * 4);
    write_sfmesh(mesh, &mut binary)?;
    let (before, rest) = include_str!("../viewer/index.html")
        .split_once("/*__STEPFAST_WASM__*/")
        .ok_or_else(|| invalid("viewer browser marker missing"))?;
    let (between, after) = rest
        .split_once("/*__STEPFAST_EMBED__*/")
        .ok_or_else(|| invalid("viewer embedding marker missing"))?;
    out.write_all(before.as_bytes())?;
    if !bundle_tail.is_empty() {
        out.write_all(b"window.STEPFAST_WASM={\"base64\":\"")?;
        write_base64(module, &mut out)?;
        out.write_all(bundle_tail.as_bytes())?;
    }
    out.write_all(between.as_bytes())?;
    out.write_all(b"window.STEPFAST_EMBED={base64:\"")?;
    write_base64(&binary, &mut out)?;
    out.write_all(b"\",metadata:")?;
    // JSON is script-safe: no HTML end tags or JS line separator surprises.
    let json = serde_json::to_string(metadata)
        .map_err(invalid)?
        .replace('<', "\\u003c")
        .replace('>', "\\u003e")
        .replace('&', "\\u0026")
        .replace('\u{2028}', "\\u2028")
        .replace('\u{2029}', "\\u2029");
    out.write_all(json.as_bytes())?;
    out.write_all(b"};")?;
    out.write_all(after.as_bytes())
}

fn write_base64(bytes: &[u8], out: &mut impl Write) -> io::Result<()> {
    const ABC: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut buffer = Vec::with_capacity(16384);
    for chunk in bytes.chunks(3) {
        let a = chunk[0];
        let b = *chunk.get(1).unwrap_or(&0);
        let c = *chunk.get(2).unwrap_or(&0);
        buffer.extend_from_slice(&[
            ABC[(a >> 2) as usize],
            ABC[(((a & 3) << 4) | (b >> 4)) as usize],
            if chunk.len() > 1 {
                ABC[(((b & 15) << 2) | (c >> 6)) as usize]
            } else {
                b'='
            },
            if chunk.len() > 2 {
                ABC[(c & 63) as usize]
            } else {
                b'='
            },
        ]);
        if buffer.len() >= 16384 {
            out.write_all(&buffer)?;
            buffer.clear();
        }
    }
    out.write_all(&buffer)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn triangle() -> Mesh {
        Mesh {
            vertices: [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]
                .map(|position| crate::mesh::Vertex {
                    position,
                    normal: [0., 0., 1.],
                    color: crate::mesh::DEFAULT_COLOR_SRGB,
                })
                .to_vec(),
            indices: vec![0, 1, 2],
            origin: [0.; 3],
            bounds: crate::mesh::Bounds {
                min: [0.; 3],
                max: [1., 1., 0.],
            },
            max_position_error: 0.,
        }
    }

    fn safe_json(value: &serde_json::Value) -> String {
        value
            .to_string()
            .replace('<', "\\u003c")
            .replace('>', "\\u003e")
            .replace('&', "\\u0026")
            .replace('\u{2028}', "\\u2028")
            .replace('\u{2029}', "\\u2029")
    }

    // Reproduce the previous full-template expansion independently of the new
    // streaming path; both browser and model objects must keep identical bytes.
    fn previous_html(mesh: &Mesh, metadata: &serde_json::Value, bundle: &str) -> Vec<u8> {
        let template = include_str!("../viewer/index.html")
            .replace("/*__STEPFAST_WASM__*/", bundle);
        let (before, after) = template.split_once("/*__STEPFAST_EMBED__*/").unwrap();
        let mut binary = Vec::new();
        write_sfmesh(mesh, &mut binary).unwrap();
        let mut output = before.as_bytes().to_vec();
        output.extend_from_slice(b"window.STEPFAST_EMBED={base64:\"");
        write_base64(&binary, &mut output).unwrap();
        output.extend_from_slice(b"\",metadata:");
        output.extend_from_slice(safe_json(metadata).as_bytes());
        output.extend_from_slice(b"};");
        output.extend_from_slice(after.as_bytes());
        output
    }

    #[test]
    fn html_streaming_preserves_present_and_absent_browser_objects() {
        let mesh = triangle();
        let metadata = serde_json::json!({"status":"complete","name":"Styled sheet α"});
        let module = b"\0asm\x01\0\0\0";
        let glue = "export const label = 'Sheet α';\nexport const enabled = 1 < 2 && 3 > 2;\n";
        let values = serde_json::json!({"glue":glue,"module_bytes":module.len(),"module_hash":blake3::hash(module).to_hex().to_string()});
        let tail = format!("\",{};", &safe_json(&values)[1..]);
        let mut base64 = Vec::new();
        write_base64(module, &mut base64).unwrap();
        let mut historical = values;
        historical["base64"] = String::from_utf8(base64).unwrap().into();
        let historical = format!("window.STEPFAST_WASM={};", safe_json(&historical));
        for (raw, suffix, bundle) in [
            (module.as_slice(), tail.as_str(), historical.as_str()),
            (&[][..], "", ""),
        ] {
            let mut output = Vec::new();
            write_html_with_bundle(&mesh, &metadata, raw, suffix, &mut output).unwrap();
            assert_eq!(output, previous_html(&mesh, &metadata, bundle));
        }
    }

    #[test]
    fn compiled_browser_bytes_and_metadata_match_exported_object() {
        let module = include_bytes!(concat!(env!("OUT_DIR"), "/browser-module.wasm"));
        let tail = include_str!(concat!(env!("OUT_DIR"), "/browser-bundle-tail.js"));
        assert_eq!(tail.is_empty(), env!("STEPFAST_EMBEDDED_BROWSER") == "false");
        let bundle = if tail.is_empty() {
            assert!(module.is_empty());
            String::new()
        } else {
            let mut value: serde_json::Value = serde_json::from_str(&format!(
                "{{{}",
                tail.strip_prefix("\",").unwrap().strip_suffix(';').unwrap()
            ))
            .unwrap();
            assert_eq!(&module[..8], b"\0asm\x01\0\0\0");
            assert_eq!(value["module_bytes"], module.len());
            assert_eq!(value["module_hash"], blake3::hash(module).to_hex().as_str());
            assert!(value["glue"].as_str().unwrap().contains("export"));
            let mut base64 = Vec::new();
            write_base64(module, &mut base64).unwrap();
            value["base64"] = String::from_utf8(base64).unwrap().into();
            format!("window.STEPFAST_WASM={};", safe_json(&value))
        };
        let mesh = triangle();
        let metadata = serde_json::json!({"status":"complete","build":env!("STEPFAST_BUILD_FINGERPRINT")});
        let mut output = Vec::new();
        write_html(&mesh, &metadata, &mut output).unwrap();
        assert_eq!(output, previous_html(&mesh, &metadata, &bundle));
    }

    #[test]
    fn base64_vectors() {
        for (input, expected) in [
            ("", ""),
            ("f", "Zg=="),
            ("fo", "Zm8="),
            ("foo", "Zm9v"),
            ("foobar", "Zm9vYmFy"),
        ] {
            let mut out = Vec::new();
            write_base64(input.as_bytes(), &mut out).unwrap();
            assert_eq!(out, expected.as_bytes());
        }
    }
}
