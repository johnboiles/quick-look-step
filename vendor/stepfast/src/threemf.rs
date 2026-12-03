//! Portable 3MF Core mesh reader. Coordinates are normalized to millimetres.
//!
//! This adapter retains each resource mesh once while reading and expands build
//! instances into the existing flat-normal `Mesh` at the final packing boundary.
//! Unsupported required extensions and reachable unsupported geometry/properties
//! fail the import, rather than producing an apparently complete partial model.
#![forbid(unsafe_code)]

use crate::mesh::{Bounds, Mesh, Vertex, DEFAULT_COLOR_SRGB};
use quick_xml::events::{BytesStart, Event};
use quick_xml::name::{QName, ResolveResult};
use quick_xml::reader::NsReader;
use serde::Serialize;
use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};
use std::io::{BufRead, BufReader, Read, Seek, SeekFrom};

const CORE: &[u8] = b"http://schemas.microsoft.com/3dmanufacturing/core/2015/02";
const MATERIAL: &[u8] = b"http://schemas.microsoft.com/3dmanufacturing/material/2015/02";
const RELS: &[u8] = b"http://schemas.openxmlformats.org/package/2006/relationships";
const TYPES: &[u8] = b"http://schemas.openxmlformats.org/package/2006/content-types";
const MODEL_REL: &str = "http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel";
const MODEL_TYPE: &str = "application/vnd.ms-package.3dmanufacturing-3dmodel+xml";

/// Limits cover compressed input, each XML part, total source geometry, and the
/// expanded output. Every output triangle currently needs three render vertices.
#[derive(Clone, Copy, Debug)]
pub struct Limits {
    pub max_package_bytes: usize,
    pub max_model_bytes: usize,
    pub max_vertices: usize,
    pub max_triangles: usize,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            max_package_bytes: 256 * 1024 * 1024,
            max_model_bytes: 512 * 1024 * 1024,
            max_vertices: 6_000_000,
            max_triangles: 2_000_000,
        }
    }
}

#[derive(Debug, Serialize)]
pub struct Report {
    pub model_part: String,
    pub unit: String,
    pub unit_scale_mm: f64,
    pub package_bytes: u64,
    pub model_bytes: u64,
    pub source_objects: usize,
    pub source_vertices: usize,
    pub source_triangles: usize,
    pub build_items: usize,
    pub nonprintable_build_items: usize,
    pub mesh_instances: usize,
    pub output_vertices: usize,
    pub output_triangles: usize,
    pub warnings: Vec<String>,
}

#[derive(Debug)]
pub struct Imported {
    pub mesh: Mesh,
    pub report: Report,
}

#[derive(Debug)]
pub struct Error(String);
impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "3MF: {}", self.0)
    }
}
impl std::error::Error for Error {}
fn error(message: impl Into<String>) -> Error {
    Error(message.into())
}
fn context(where_: &str, e: impl std::fmt::Display) -> Error {
    error(format!("{where_}: {e}"))
}

/// Read an OPC/ZIP package without extracting files or invoking native libraries.
pub fn read<R: Read + Seek>(mut reader: R, limits: Limits) -> Result<Imported, Error> {
    let package_bytes = reader
        .seek(SeekFrom::End(0))
        .map_err(|e| context("input", e))?;
    if package_bytes > limits.max_package_bytes as u64 {
        return Err(error("package exceeds max_package_bytes"));
    }
    reader
        .seek(SeekFrom::Start(0))
        .map_err(|e| context("input", e))?;
    let mut archive = zip::ZipArchive::new(reader).map_err(|e| context("ZIP package", e))?;
    let relationships = small_part(&mut archive, "_rels/.rels", limits.max_model_bytes)?;
    let model_part = find_part_name(&archive, &start_part(&relationships)?)?;
    let content_types = small_part(&mut archive, "[Content_Types].xml", limits.max_model_bytes)?;
    check_content_type(&content_types, &model_part)?;
    let part = archive
        .by_name(&model_part)
        .map_err(|e| context("model part", e))?;
    let model_bytes = part.size();
    if model_bytes > limits.max_model_bytes as u64 {
        return Err(error("model XML exceeds max_model_bytes"));
    }
    let mut model = parse_model(BufReader::new(part), limits)?;
    let instances = instances(&model, limits)?;
    let mesh = pack(&model, &instances)?;
    if model.nonprintable != 0 {
        model.warn("Nonprintable build items are included in this visual preview.");
    }
    model.warn("Mesh normals are flat per triangle; render vertices and instances are expanded for the existing mesh API.");
    model.warn("Surface preview only: overlapping objects are not Boolean-unioned or evaluated with manufacturing positive-fill rules.");
    let report = Report {
        model_part,
        unit: model.unit,
        unit_scale_mm: model.scale,
        package_bytes,
        model_bytes,
        source_objects: model.objects.len(),
        source_vertices: model.vertices,
        source_triangles: model.triangles,
        build_items: model.build.len(),
        nonprintable_build_items: model.nonprintable,
        mesh_instances: instances.len(),
        output_vertices: mesh.vertices.len(),
        output_triangles: mesh.indices.len() / 3,
        warnings: model.warnings.into_iter().collect(),
    };
    Ok(Imported { mesh, report })
}

fn small_part<R: Read + Seek>(
    archive: &mut zip::ZipArchive<R>,
    name: &str,
    limit: usize,
) -> Result<Vec<u8>, Error> {
    let actual_name = find_part_name(archive, name)?;
    let part = archive
        .by_name(&actual_name)
        .map_err(|e| context(name, e))?;
    // Package manifests should be tiny; an independent bound avoids duplicating
    // the large model allowance just for relationships and content types.
    let bound = limit.min(4 * 1024 * 1024);
    if part.size() > bound as u64 {
        return Err(error(format!("{name} exceeds XML manifest size limit")));
    }
    let mut bytes = Vec::new();
    part.take(bound as u64 + 1)
        .read_to_end(&mut bytes)
        .map_err(|e| context(name, e))?;
    if bytes.len() > bound {
        return Err(error(format!("{name} exceeds XML manifest size limit")));
    }
    Ok(bytes)
}

fn find_part_name<R: Read + Seek>(
    archive: &zip::ZipArchive<R>,
    requested: &str,
) -> Result<String, Error> {
    // OPC part URI equivalence is ASCII case-insensitive. Keep the actual ZIP
    // spelling for the library lookup and reject ambiguous equivalent names.
    let mut candidates = archive
        .file_names()
        .filter(|name| name.eq_ignore_ascii_case(requested));
    let name = candidates
        .next()
        .ok_or_else(|| error(format!("missing package part {requested}")))?;
    if candidates.next().is_some() {
        return Err(error(format!("ambiguous package part {requested}")));
    }
    Ok(name.to_owned())
}

fn attr<'a>(element: &'a BytesStart<'a>, name: &[u8]) -> Result<Option<Cow<'a, str>>, Error> {
    for a in element.attributes() {
        let a = a.map_err(|e| context("XML attribute", e))?;
        if a.key.as_ref() == name {
            return a
                .unescape_value()
                .map(Some)
                .map_err(|e| context("XML attribute", e));
        }
    }
    Ok(None)
}
fn required<'a>(element: &'a BytesStart<'a>, name: &[u8]) -> Result<Cow<'a, str>, Error> {
    attr(element, name)?.ok_or_else(|| {
        error(format!(
            "missing {} attribute",
            String::from_utf8_lossy(name)
        ))
    })
}
fn number<T: std::str::FromStr>(element: &BytesStart<'_>, name: &[u8]) -> Result<Option<T>, Error> {
    attr(element, name)?
        .map(|s| {
            s.trim().parse().map_err(|_| {
                error(format!(
                    "invalid {} value {s:?}",
                    String::from_utf8_lossy(name)
                ))
            })
        })
        .transpose()
}
fn required_number<T: std::str::FromStr>(
    element: &BytesStart<'_>,
    name: &[u8],
) -> Result<T, Error> {
    number(element, name)?.ok_or_else(|| {
        error(format!(
            "missing {} attribute",
            String::from_utf8_lossy(name)
        ))
    })
}

fn namespace<'r>(
    reader: &'r NsReader<impl BufRead>,
    element: &BytesStart<'_>,
) -> Result<&'r [u8], Error> {
    match reader.resolve_element(element.name()).0 {
        ResolveResult::Bound(ns) => Ok(ns.into_inner()),
        ResolveResult::Unbound => Ok(&[]),
        ResolveResult::Unknown(prefix) => Err(error(format!(
            "undefined XML namespace prefix {}",
            String::from_utf8_lossy(&prefix)
        ))),
    }
}

fn start_part(bytes: &[u8]) -> Result<String, Error> {
    let mut reader = NsReader::from_reader(bytes);
    let mut buf = Vec::new();
    let mut model = None;
    loop {
        match reader
            .read_event_into(&mut buf)
            .map_err(|e| context("relationships XML", e))?
        {
            Event::Start(e) | Event::Empty(e) => {
                if namespace(&reader, &e)? == RELS
                    && e.local_name().as_ref() == b"Relationship"
                    && attr(&e, b"Type")?.as_deref() == Some(MODEL_REL)
                {
                    if attr(&e, b"TargetMode")?.is_some_and(|s| s != "Internal") {
                        return Err(error("external start model relationship is unsupported"));
                    }
                    let target = package_path(&required(&e, b"Target")?)?;
                    if model.replace(target).is_some() {
                        return Err(error("multiple start model relationships are unsupported"));
                    }
                }
            }
            Event::DocType(_) => return Err(error("XML document types are unsupported")),
            Event::Eof => break,
            _ => {}
        }
        buf.clear();
    }
    model.ok_or_else(|| error("package has no 3MF start model relationship"))
}

fn package_path(target: &str) -> Result<String, Error> {
    if target.contains(['\\', '?', '#', ':']) {
        return Err(error("unsupported package part URI"));
    }
    // OPC ZIP names use the escaped Part URI, not a percent-decoded filesystem
    // name. Validate escapes but preserve them (e.g. My%20Model.model).
    let mut input = target.as_bytes().iter().copied();
    while let Some(c) = input.next() {
        if c == b'%' {
            let a = input.next().and_then(|c| (c as char).to_digit(16));
            let b = input.next().and_then(|c| (c as char).to_digit(16));
            a.zip(b)
                .ok_or_else(|| error("invalid package URI escape"))?;
        }
    }
    let mut parts = Vec::new();
    for p in target.trim_start_matches('/').split('/') {
        match p {
            "" | "." => {}
            ".." => {
                if parts.pop().is_none() {
                    return Err(error("package URI leaves package root"));
                }
            }
            p => parts.push(p),
        }
    }
    if parts.is_empty() {
        return Err(error("empty model part URI"));
    }
    Ok(parts.join("/"))
}

fn check_content_type(bytes: &[u8], model: &str) -> Result<(), Error> {
    let mut reader = NsReader::from_reader(bytes);
    let mut buf = Vec::new();
    let mut default = None;
    let mut override_type = None;
    let extension = model.rsplit('.').next().unwrap_or("");
    loop {
        match reader
            .read_event_into(&mut buf)
            .map_err(|e| context("content types XML", e))?
        {
            Event::Start(e) | Event::Empty(e) if namespace(&reader, &e)? == TYPES => {
                match e.local_name().as_ref() {
                    b"Default" if required(&e, b"Extension")?.eq_ignore_ascii_case(extension) => {
                        default = Some(required(&e, b"ContentType")?.into_owned())
                    }
                    b"Override"
                        if package_path(&required(&e, b"PartName")?)?
                            .eq_ignore_ascii_case(model) =>
                    {
                        override_type = Some(required(&e, b"ContentType")?.into_owned())
                    }
                    _ => {}
                }
            }
            Event::DocType(_) => return Err(error("XML document types are unsupported")),
            Event::Eof => break,
            _ => {}
        }
        buf.clear();
    }
    if override_type.or(default).as_deref() != Some(MODEL_TYPE) {
        return Err(error("start model part lacks the 3MF model content type"));
    }
    Ok(())
}

#[derive(Clone, Copy, Debug)]
struct Transform([[f64; 4]; 3]);
impl Transform {
    const IDENTITY: Self = Self([[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.]]);
    fn parse(value: Option<Cow<'_, str>>) -> Result<Self, Error> {
        let Some(value) = value else {
            return Ok(Self::IDENTITY);
        };
        let values: Vec<f64> = value
            .split_whitespace()
            .map(|s| {
                s.parse::<f64>()
                    .map_err(|_| error("invalid transform number"))
            })
            .collect::<Result<_, _>>()?;
        if values.len() != 12 || values.iter().any(|v| !v.is_finite()) {
            return Err(error("transform requires twelve finite numbers"));
        }
        // 3MF serializes a row-vector 4x3 matrix. Transpose to our 3x4
        // column-vector affine matrix; translations are the final three values.
        let t = Self(std::array::from_fn(|row| {
            std::array::from_fn(|col| values[col * 3 + row])
        }));
        if !t.det().is_finite() || t.det() == 0. {
            return Err(error("singular or nonfinite transform is unsupported"));
        }
        Ok(t)
    }
    fn point(self, p: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|r| {
            self.0[r][0] * p[0] + self.0[r][1] * p[1] + self.0[r][2] * p[2] + self.0[r][3]
        })
    }
    fn then_local(self, local: Self) -> Result<Self, Error> {
        let t = Self(std::array::from_fn(|r| {
            std::array::from_fn(|c| {
                (0..3).map(|k| self.0[r][k] * local.0[k][c]).sum::<f64>()
                    + if c == 3 { self.0[r][3] } else { 0. }
            })
        }));
        if t.0.iter().flatten().any(|x| !x.is_finite()) || !t.det().is_finite() || t.det() == 0. {
            return Err(error("composed transform is singular or nonfinite"));
        }
        Ok(t)
    }
    fn det(self) -> f64 {
        let m = self.0;
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    }
}

#[derive(Default)]
struct SourceMesh {
    vertices: Vec<[f64; 3]>,
    triangles: Vec<Triangle>,
}
struct Triangle {
    vertices: [u32; 3],
    pid: Option<u32>,
    properties: [Option<usize>; 3],
}
struct Component {
    object: u32,
    transform: Transform,
}
struct Object {
    pid: Option<u32>,
    pindex: Option<usize>,
    kind: String,
    mesh: Option<SourceMesh>,
    components: Option<Vec<Component>>,
    unsupported: Vec<String>,
}
enum Property {
    Base(Vec<[f32; 4]>),
    Colors(Vec<[f32; 4]>),
    Unsupported(String),
}
struct Model {
    objects: BTreeMap<u32, Object>,
    properties: BTreeMap<u32, Property>,
    build: Vec<Component>,
    unit: String,
    scale: f64,
    vertices: usize,
    triangles: usize,
    nonprintable: usize,
    warnings: BTreeSet<String>,
}
impl Model {
    fn warn(&mut self, warning: impl Into<String>) {
        self.warnings.insert(warning.into());
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Tag {
    Model,
    Resources,
    Object,
    Mesh,
    Vertices,
    Vertex,
    Triangles,
    Triangle,
    Components,
    Component,
    Build,
    Item,
    Bases,
    Base,
    Colors,
    Color,
    Metadata,
    Other,
}

fn parse_model(input: impl BufRead, limits: Limits) -> Result<Model, Error> {
    let mut reader = NsReader::from_reader(input);
    reader.config_mut().trim_text(true);
    let mut model = Model {
        objects: BTreeMap::new(),
        properties: BTreeMap::new(),
        build: Vec::new(),
        unit: "millimeter".into(),
        scale: 1.,
        vertices: 0,
        triangles: 0,
        nonprintable: 0,
        warnings: BTreeSet::new(),
    };
    let mut stack = Vec::new();
    let mut object: Option<(u32, Object)> = None;
    let mut property: Option<(u32, Property)> = None;
    let mut ids = BTreeSet::new();
    let mut root_seen = false;
    let mut build_seen = false;
    let mut buf = Vec::new();
    loop {
        let event = reader
            .read_event_into(&mut buf)
            .map_err(|e| context("model XML", e))?;
        let empty = matches!(event, Event::Empty(_));
        match event {
            Event::Start(e) | Event::Empty(e) => {
                let ns = namespace(&reader, &e)?;
                let local = e.local_name();
                let name = local.as_ref();
                let parent = stack.last().copied();
                let mut tag = Tag::Other;
                if parent == Some(Tag::Other) || parent == Some(Tag::Metadata) {
                    // Once a foreign subtree has been reported, never interpret
                    // its descendants as ordinary Core model geometry.
                } else if ns == CORE {
                    tag = match (parent, name) {
                        (None, b"model") if !root_seen => {
                            root_seen = true;
                            model.unit = attr(&e, b"unit")?
                                .unwrap_or(Cow::Borrowed("millimeter"))
                                .into_owned();
                            model.scale = match model.unit.as_str() {
                                "micron" => 0.001,
                                "millimeter" => 1.,
                                "centimeter" => 10.,
                                "inch" => 25.4,
                                "foot" => 304.8,
                                "meter" => 1000.,
                                _ => return Err(error(format!("unsupported unit {}", model.unit))),
                            };
                            if let Some(required) = attr(&e, b"requiredextensions")? {
                                for prefix in required.split_whitespace() {
                                    let qname = format!("{prefix}:extension");
                                    match reader.resolve_element(QName(qname.as_bytes())).0 {
                                        ResolveResult::Bound(ns) => {
                                            return Err(error(format!(
                                                "unsupported required extension {prefix}: {}",
                                                String::from_utf8_lossy(ns.as_ref())
                                            )))
                                        }
                                        _ => {
                                            return Err(error(format!(
                                                "undefined required extension {prefix}"
                                            )))
                                        }
                                    }
                                }
                            }
                            Tag::Model
                        }
                        (Some(Tag::Model), b"resources") => Tag::Resources,
                        (Some(Tag::Model), b"build") if !build_seen => {
                            build_seen = true;
                            Tag::Build
                        }
                        (
                            Some(Tag::Model | Tag::Object | Tag::Item),
                            b"metadata" | b"metadatagroup",
                        ) => Tag::Metadata,
                        (Some(Tag::Resources), b"object") => {
                            let id = resource_id(&e, &mut ids)?;
                            let mut unsupported = Vec::new();
                            let kind = attr(&e, b"type")?
                                .unwrap_or(Cow::Borrowed("model"))
                                .into_owned();
                            unsupported.extend(foreign_attributes(&reader, &e)?);
                            object = Some((
                                id,
                                Object {
                                    pid: number(&e, b"pid")?,
                                    pindex: number(&e, b"pindex")?,
                                    kind,
                                    mesh: None,
                                    components: None,
                                    unsupported,
                                },
                            ));
                            Tag::Object
                        }
                        (Some(Tag::Object), b"mesh") => {
                            let object = &mut object.as_mut().unwrap().1;
                            if object.mesh.is_some() || object.components.is_some() {
                                return Err(error("object has more than one geometry definition"));
                            }
                            object.mesh = Some(SourceMesh::default());
                            Tag::Mesh
                        }
                        (Some(Tag::Mesh), b"vertices") => Tag::Vertices,
                        (Some(Tag::Mesh), b"triangles") => Tag::Triangles,
                        (Some(Tag::Vertices), b"vertex") => {
                            let p = [
                                required_number::<f64>(&e, b"x")?,
                                required_number(&e, b"y")?,
                                required_number(&e, b"z")?,
                            ];
                            if p.iter().any(|x| !x.is_finite()) {
                                return Err(error("nonfinite mesh vertex"));
                            }
                            model.vertices += 1;
                            if model.vertices > limits.max_vertices {
                                return Err(error("source geometry exceeds max_vertices"));
                            }
                            object
                                .as_mut()
                                .unwrap()
                                .1
                                .mesh
                                .as_mut()
                                .unwrap()
                                .vertices
                                .push(p);
                            Tag::Vertex
                        }
                        (Some(Tag::Triangles), b"triangle") => {
                            model.triangles += 1;
                            if model.triangles > limits.max_triangles {
                                return Err(error("source geometry exceeds max_triangles"));
                            }
                            object
                                .as_mut()
                                .unwrap()
                                .1
                                .mesh
                                .as_mut()
                                .unwrap()
                                .triangles
                                .push(Triangle {
                                    vertices: [
                                        required_number(&e, b"v1")?,
                                        required_number(&e, b"v2")?,
                                        required_number(&e, b"v3")?,
                                    ],
                                    pid: number(&e, b"pid")?,
                                    properties: [
                                        number(&e, b"p1")?,
                                        number(&e, b"p2")?,
                                        number(&e, b"p3")?,
                                    ],
                                });
                            Tag::Triangle
                        }
                        (Some(Tag::Object), b"components") => {
                            let object = &mut object.as_mut().unwrap().1;
                            if object.mesh.is_some() || object.components.is_some() {
                                return Err(error("object has more than one geometry definition"));
                            }
                            if object.pid.is_some() || object.pindex.is_some() {
                                return Err(error(
                                    "component objects cannot define pid/pindex properties",
                                ));
                            }
                            object.components = Some(Vec::new());
                            Tag::Components
                        }
                        (Some(Tag::Components), b"component") => {
                            let unsupported = foreign_attributes(&reader, &e)?;
                            let object = &mut object.as_mut().unwrap().1;
                            object.unsupported.extend(unsupported);
                            object.components.as_mut().unwrap().push(component(&e)?);
                            Tag::Component
                        }
                        (Some(Tag::Build), b"item") => {
                            let unsupported = foreign_attributes(&reader, &e)?;
                            if !unsupported.is_empty() {
                                return Err(error(format!(
                                    "unsupported build item attributes: {}",
                                    unsupported.join(", ")
                                )));
                            }
                            match attr(&e, b"printable")?.as_deref() {
                                Some("false" | "0") => model.nonprintable += 1,
                                Some("true" | "1") | None => {}
                                Some(_) => return Err(error("invalid printable value")),
                            }
                            model.build.push(component(&e)?);
                            Tag::Item
                        }
                        (Some(Tag::Resources), b"basematerials") => {
                            let id = resource_id(&e, &mut ids)?;
                            if attr(&e, b"displaypropertiesid")?.is_some() {
                                let description = "base-material display properties are unsupported";
                                model
                                    .properties
                                    .insert(id, Property::Unsupported(description.into()));
                                model.warn(format!("Unsupported optional resource {id}: {description}; importing fails if build geometry references it."));
                                Tag::Other
                            } else {
                                property = Some((id, Property::Base(Vec::new())));
                                Tag::Bases
                            }
                        }
                        (Some(Tag::Bases), b"base") => {
                            let color = color(&required(&e, b"displaycolor")?)?;
                            let Property::Base(colors) = &mut property.as_mut().unwrap().1 else {
                                unreachable!()
                            };
                            colors.push(color);
                            Tag::Base
                        }
                        _ => {
                            return Err(error(format!(
                                "unsupported or misplaced Core element {}",
                                String::from_utf8_lossy(name)
                            )))
                        }
                    };
                } else if ns == MATERIAL && parent == Some(Tag::Resources) && name == b"colorgroup"
                {
                    let id = resource_id(&e, &mut ids)?;
                    if attr(&e, b"displaypropertiesid")?.is_some() {
                        let description = "color-group display properties are unsupported";
                        model
                            .properties
                            .insert(id, Property::Unsupported(description.into()));
                        model.warn(format!("Unsupported optional resource {id}: {description}; importing fails if build geometry references it."));
                        // Keep this whole resource unsupported, including its
                        // children. A supported build need not use every resource.
                    } else {
                        property = Some((id, Property::Colors(Vec::new())));
                        tag = Tag::Colors;
                    }
                } else if ns == MATERIAL && parent == Some(Tag::Colors) && name == b"color" {
                    let mut c = color(&required(&e, b"color")?)?;
                    if c[3] != 1. {
                        model.warn("Color-group alpha is treated as opaque as required for simple color properties.");
                    }
                    c[3] = 1.;
                    let Property::Colors(colors) = &mut property.as_mut().unwrap().1 else {
                        unreachable!()
                    };
                    colors.push(c);
                    tag = Tag::Color;
                } else {
                    let description = format!(
                        "{{{}}}{}",
                        String::from_utf8_lossy(ns),
                        String::from_utf8_lossy(name)
                    );
                    if !root_seen {
                        return Err(error("model root must use the 3MF Core namespace"));
                    }
                    if let Some((_, o)) = &mut object {
                        o.unsupported.push(description);
                    } else if parent == Some(Tag::Resources) {
                        if attr(&e, b"id")?.is_some() {
                            let id = resource_id(&e, &mut ids)?;
                            model
                                .properties
                                .insert(id, Property::Unsupported(description.clone()));
                        }
                        model.warn(format!("Unsupported optional resource {description}; importing fails if build geometry references it."));
                    } else if parent == Some(Tag::Build) {
                        return Err(error(format!("unsupported build content {description}")));
                    } else {
                        model.warn(format!("Ignored optional extension content {description}."));
                    }
                }
                if matches!(
                    tag,
                    Tag::Mesh
                        | Tag::Vertices
                        | Tag::Vertex
                        | Tag::Triangles
                        | Tag::Triangle
                        | Tag::Components
                ) {
                    object
                        .as_mut()
                        .unwrap()
                        .1
                        .unsupported
                        .extend(foreign_attributes(&reader, &e)?);
                } else if matches!(tag, Tag::Bases | Tag::Base | Tag::Colors | Tag::Color) {
                    let foreign = foreign_attributes(&reader, &e)?;
                    if !foreign.is_empty() {
                        return Err(error(format!(
                            "unsupported visual property attributes: {}",
                            foreign.join(", ")
                        )));
                    }
                } else if matches!(tag, Tag::Model | Tag::Resources | Tag::Build) {
                    for foreign in foreign_attributes(&reader, &e)? {
                        model.warn(format!("Ignored optional container attribute {foreign}."));
                    }
                }
                if empty {
                    finish(tag, &mut object, &mut property, &mut model)?;
                } else {
                    stack.push(tag);
                }
            }
            Event::End(_) => {
                let tag = stack
                    .pop()
                    .ok_or_else(|| error("unexpected XML closing element"))?;
                finish(tag, &mut object, &mut property, &mut model)?;
            }
            Event::DocType(_) => return Err(error("XML document types are unsupported")),
            Event::Decl(e) => {
                if let Some(encoding) = e.encoding() {
                    let encoding = encoding.map_err(|e| context("XML encoding", e))?;
                    if !encoding.eq_ignore_ascii_case(b"utf-8") {
                        return Err(error("only UTF-8 3MF model XML is supported"));
                    }
                }
            }
            Event::Eof => break,
            _ => {}
        }
        buf.clear();
    }
    if !root_seen || !build_seen || !stack.is_empty() {
        return Err(error("incomplete model XML"));
    }
    if model.build.is_empty() {
        return Err(error("model build contains no items"));
    }
    Ok(model)
}

fn resource_id(e: &BytesStart<'_>, ids: &mut BTreeSet<u32>) -> Result<u32, Error> {
    let id = required_number(e, b"id")?;
    if id == 0 || !ids.insert(id) {
        return Err(error("resource IDs must be positive and unique"));
    }
    Ok(id)
}
fn component(e: &BytesStart<'_>) -> Result<Component, Error> {
    Ok(Component {
        object: required_number(e, b"objectid")?,
        transform: Transform::parse(attr(e, b"transform")?)?,
    })
}
fn foreign_attributes(
    reader: &NsReader<impl BufRead>,
    e: &BytesStart<'_>,
) -> Result<Vec<String>, Error> {
    let mut unsupported = Vec::new();
    for a in e.attributes() {
        let a = a.map_err(|e| context("XML attribute", e))?;
        if a.key.as_ref().starts_with(b"xmlns") {
            continue;
        }
        match reader.resolve_attribute(a.key).0 {
            ResolveResult::Bound(ns)
                if ns.as_ref() != CORE
                    && ns.as_ref() != b"http://www.w3.org/XML/1998/namespace" =>
            {
                unsupported.push(format!(
                    "{} ({})",
                    String::from_utf8_lossy(a.key.as_ref()),
                    String::from_utf8_lossy(ns.as_ref())
                ))
            }
            ResolveResult::Unknown(prefix) => {
                return Err(error(format!(
                    "undefined XML attribute prefix {}",
                    String::from_utf8_lossy(&prefix)
                )))
            }
            _ => {}
        }
    }
    Ok(unsupported)
}
fn finish(
    tag: Tag,
    object: &mut Option<(u32, Object)>,
    property: &mut Option<(u32, Property)>,
    model: &mut Model,
) -> Result<(), Error> {
    if tag == Tag::Object {
        let (id, o) = object
            .take()
            .ok_or_else(|| error("invalid object nesting"))?;
        if let Some(mesh) = &o.mesh {
            if mesh.triangles.iter().any(|t| {
                t.vertices
                    .iter()
                    .any(|&v| v as usize >= mesh.vertices.len())
            }) {
                return Err(error(format!(
                    "object {id} contains out-of-range vertex indices"
                )));
            }
        }
        model.objects.insert(id, o);
    } else if tag == Tag::Bases || tag == Tag::Colors {
        let (id, p) = property
            .take()
            .ok_or_else(|| error("invalid property nesting"))?;
        model.properties.insert(id, p);
    }
    Ok(())
}

fn color(value: &str) -> Result<[f32; 4], Error> {
    let digits = value
        .strip_prefix('#')
        .ok_or_else(|| error("color must start with #"))?;
    if (digits.len() != 6 && digits.len() != 8) || !digits.is_ascii() {
        return Err(error("color requires #RRGGBB or #RRGGBBAA"));
    }
    let mut c = [1.; 4];
    for (i, channel) in c.iter_mut().enumerate().take(digits.len() / 2) {
        *channel = u8::from_str_radix(&digits[i * 2..i * 2 + 2], 16)
            .map_err(|_| error("invalid hexadecimal color"))? as f32
            / 255.;
    }
    Ok(c)
}

struct Instance {
    object: u32,
    transform: Transform,
}
fn instances(model: &Model, limits: Limits) -> Result<Vec<Instance>, Error> {
    enum Visit {
        Enter(u32, Transform),
        Leave(u32),
    }
    let mut todo: Vec<_> = model
        .build
        .iter()
        .rev()
        .map(|b| Visit::Enter(b.object, b.transform))
        .collect();
    let mut active = BTreeSet::new();
    let mut result = Vec::new();
    let mut triangles = 0usize;
    while let Some(visit) = todo.pop() {
        match visit {
            Visit::Leave(id) => {
                active.remove(&id);
            }
            Visit::Enter(id, transform) => {
                if !active.insert(id) {
                    return Err(error(format!("component cycle reaches object {id}")));
                }
                let object = model
                    .objects
                    .get(&id)
                    .ok_or_else(|| error(format!("missing referenced object {id}")))?;
                if !object.unsupported.is_empty() {
                    return Err(error(format!(
                        "object {id} uses unsupported content: {}",
                        object.unsupported.join(", ")
                    )));
                }
                todo.push(Visit::Leave(id));
                if let Some(mesh) = &object.mesh {
                    if !matches!(
                        object.kind.as_str(),
                        "model" | "solidsupport" | "support" | "surface"
                    ) {
                        return Err(error(format!(
                            "reachable object {id} has unsupported type {}",
                            object.kind
                        )));
                    }
                    if mesh.triangles.is_empty() {
                        return Err(error(format!(
                            "reachable mesh object {id} has no triangles"
                        )));
                    }
                    triangles = triangles
                        .checked_add(mesh.triangles.len())
                        .ok_or_else(|| error("expanded triangle count overflow"))?;
                    if triangles > limits.max_triangles {
                        return Err(error("expanded instances exceed max_triangles"));
                    }
                    if triangles
                        .checked_mul(3)
                        .is_none_or(|n| n > limits.max_vertices || n > u32::MAX as usize)
                    {
                        return Err(error(
                            "expanded render geometry exceeds max_vertices or u32 indices",
                        ));
                    }
                    result.push(Instance {
                        object: id,
                        transform,
                    });
                } else if let Some(components) = &object.components {
                    if components.is_empty() {
                        return Err(error(format!("reachable component object {id} is empty")));
                    }
                    for component in components.iter().rev() {
                        todo.push(Visit::Enter(
                            component.object,
                            transform.then_local(component.transform)?,
                        ));
                    }
                } else {
                    return Err(error(format!(
                        "reachable object {id} has no supported mesh or components"
                    )));
                }
            }
        }
    }
    Ok(result)
}

fn triangle_colors(
    model: &Model,
    object: &Object,
    triangle: &Triangle,
) -> Result<[[f32; 4]; 3], Error> {
    // An absent p1 assigns the complete object default to this triangle,
    // irrespective of secondary property values or a triangle pid override.
    let pid = if triangle.properties[0].is_none() {
        object.pid
    } else {
        triangle.pid.or(object.pid)
    };
    let Some(pid) = pid else {
        return Ok([DEFAULT_COLOR_SRGB; 3]);
    };
    let p1 = triangle.properties[0]
        .or(object.pindex)
        .ok_or_else(|| error(format!("property resource {pid} has no p1/object pindex")))?;
    // Core §4.1: when either secondary property is absent, use p1 for
    // the entire triangle, even when the other secondary property is present.
    let properties = match triangle.properties {
        [Some(_), Some(p2), Some(p3)] => [p1, p2, p3],
        _ => [p1; 3],
    };
    let property = model
        .properties
        .get(&pid)
        .ok_or_else(|| error(format!("missing property resource {pid}")))?;
    let colors = match property {
        Property::Base(colors) => {
            if properties.iter().any(|&p| p != p1) {
                return Err(error(
                    "a triangle cannot interpolate different base materials",
                ));
            }
            colors
        }
        Property::Colors(colors) => colors,
        Property::Unsupported(kind) => {
            return Err(error(format!(
                "referenced unsupported material/property {pid}: {kind}"
            )))
        }
    };
    let mut result = [[0.; 4]; 3];
    for i in 0..3 {
        result[i] = *colors.get(properties[i]).ok_or_else(|| {
            error(format!(
                "property index {} is outside resource {pid}",
                properties[i]
            ))
        })?;
    }
    Ok(result)
}

fn points(
    model: &Model,
    instance: &Instance,
    mesh: &SourceMesh,
    triangle: &Triangle,
) -> Result<[[f64; 3]; 3], Error> {
    let p = triangle.vertices.map(|i| {
        instance
            .transform
            .point(mesh.vertices[i as usize])
            .map(|c| c * model.scale)
    });
    if p.iter().flatten().any(|c| !c.is_finite()) {
        return Err(error(
            "transformed geometry exceeds finite coordinate range",
        ));
    }
    Ok(p)
}
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] - b[i])
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn length(a: [f64; 3]) -> f64 {
    a[0].hypot(a[1]).hypot(a[2])
}

fn pack(model: &Model, instances: &[Instance]) -> Result<Mesh, Error> {
    let mut bounds = Bounds {
        min: [f64::INFINITY; 3],
        max: [f64::NEG_INFINITY; 3],
    };
    let mut count = 0;
    for instance in instances {
        let object = &model.objects[&instance.object];
        let mesh = object.mesh.as_ref().unwrap();
        for triangle in &mesh.triangles {
            triangle_colors(model, object, triangle)?;
            for p in points(model, instance, mesh, triangle)? {
                for i in 0..3 {
                    bounds.min[i] = bounds.min[i].min(p[i]);
                    bounds.max[i] = bounds.max[i].max(p[i]);
                }
            }
            count += 3;
        }
    }
    if count == 0 || !bounds.diagonal().is_finite() {
        return Err(error("empty mesh or nonfinite mesh extent"));
    }
    let origin = bounds.center();
    let mut vertices = Vec::with_capacity(count);
    let mut indices = Vec::with_capacity(count);
    let mut max_position_error: f64 = 0.;
    for instance in instances {
        let object = &model.objects[&instance.object];
        let mesh = object.mesh.as_ref().unwrap();
        let mirrored = instance.transform.det() < 0.;
        for triangle in &mesh.triangles {
            let mut p = points(model, instance, mesh, triangle)?;
            let mut colors = triangle_colors(model, object, triangle)?;
            if mirrored {
                p.swap(1, 2);
                colors.swap(1, 2);
            }
            let a = sub(p[1], p[0]);
            let b = sub(p[2], p[0]);
            let n = cross(a, b);
            let norm = length(n);
            if !norm.is_finite() {
                return Err(error("triangle normal exceeds finite range"));
            }
            let normal = if norm == 0. {
                [0.; 3]
            } else {
                n.map(|v| (v / norm) as f32)
            };
            let packed = p.map(|p| sub(p, origin).map(|x| x as f32));
            if packed.iter().flatten().any(|x| !x.is_finite()) {
                return Err(error("local mesh coordinates exceed f32 range"));
            }
            let q = packed.map(|p| p.map(f64::from));
            if cross(sub(q[1], q[0]), sub(q[2], q[0])) == [0.; 3] {
                let edge_scale = a
                    .iter()
                    .map(|x| x * x)
                    .sum::<f64>()
                    .max(b.iter().map(|x| x * x).sum::<f64>());
                if norm > edge_scale * 1e-12 {
                    return Err(error("f32 packing collapses nondegenerate geometry; model needs per-part origins or f64 rendering"));
                }
            }
            for i in 0..3 {
                max_position_error = max_position_error.max(length(sub(q[i], sub(p[i], origin))));
                indices.push(vertices.len() as u32);
                vertices.push(Vertex {
                    position: packed[i],
                    normal,
                    color: colors[i],
                });
            }
        }
    }
    let mesh = Mesh {
        vertices,
        indices,
        origin,
        bounds,
        max_position_error,
    };
    mesh.validate().map_err(|e| context("packed mesh", e))?;
    Ok(mesh)
}
