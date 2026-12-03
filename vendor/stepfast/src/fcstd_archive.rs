//! Bounded reading of the saved FCStd scene. No document code is executed and
//! no archive member is extracted to disk. FreeCAD's own BREP placement is kept
//! in the BREP; only placements of scene ancestors are returned separately.
use quick_xml::events::{BytesStart, Event};
use quick_xml::Reader;
use serde::Serialize;
use serde_json::json;
use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::io::{Read, Seek, SeekFrom};

const MAX_ARCHIVE: u64 = 128 * 1024 * 1024;
const MAX_TOTAL: u64 = 256 * 1024 * 1024;
const MAX_MEMBER: usize = 64 * 1024 * 1024;
const MAX_XML: usize = 8 * 1024 * 1024;
const MAX_ENTRIES: usize = 10_000;
const IDENTITY: [f64; 16] = [
    1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.,
];

#[derive(Debug, Serialize)]
pub struct Object {
    pub name: String,
    pub label: String,
    pub member: String,
    pub transform: [f64; 16],
    pub color: Option<[f32; 4]>,
}

#[derive(Debug, Default, Serialize)]
pub struct Scene {
    pub objects: Vec<Object>,
    pub warnings: Vec<String>,
    pub geometry_warnings: Vec<String>,
    pub appearance_warnings: Vec<String>,
    pub skipped: Vec<serde_json::Value>,
}
impl Scene {
    fn geometry_warning(&mut self, message: String) {
        self.warnings.push(message.clone());
        self.geometry_warnings.push(message);
    }
    fn appearance_warning(&mut self, message: String) {
        self.warnings.push(message.clone());
        self.appearance_warnings.push(message);
    }
}

#[derive(Debug, Serialize)]
pub struct Thumbnail {
    #[serde(skip)]
    pub bytes: Vec<u8>,
    pub width: u32,
    pub height: u32,
}

pub struct Archive<R: Read + Seek> {
    zip: zip::ZipArchive<R>,
    entries: BTreeSet<String>,
    archive_bytes: u64,
    read_bytes: u64,
}

impl<R: Read + Seek> Archive<R> {
    pub fn open(mut reader: R) -> Result<Self, String> {
        let archive_bytes = reader.seek(SeekFrom::End(0)).map_err(io_error)?;
        if archive_bytes > MAX_ARCHIVE {
            return Err("archive exceeds 128 MiB limit".into());
        }
        let count = check_directory(&mut reader, archive_bytes)?;
        reader.rewind().map_err(io_error)?;
        let zip = zip::ZipArchive::new(reader).map_err(|e| format!("FCStd ZIP: {e}"))?;
        // zip 4.x merges duplicate decoded names in its index. The independent
        // directory pass checks raw names; this checks decoded-name collisions.
        if zip.len() != count {
            return Err("duplicate archive member names are unsupported".into());
        }
        let entries = zip.file_names().map(str::to_owned).collect();
        Ok(Self {
            zip,
            entries,
            archive_bytes,
            read_bytes: 0,
        })
    }

    pub fn archive_bytes(&self) -> u64 {
        self.archive_bytes
    }
    /// Uncompressed bytes actually read, including XML and optional thumbnail.
    pub fn read_bytes(&self) -> u64 {
        self.read_bytes
    }

    fn read(&mut self, name: &str, limit: usize) -> Result<Vec<u8>, String> {
        let mut member = self.zip.by_name(name).map_err(|e| format!("{name}: {e}"))?;
        if member.size() > limit as u64 || member.encrypted() {
            return Err(format!("oversized/encrypted member unsupported: {name}"));
        }
        let mut bytes = Vec::with_capacity(member.size() as usize);
        (&mut member)
            .take(limit as u64 + 1)
            .read_to_end(&mut bytes)
            .map_err(|e| format!("{name}: {e}"))?;
        if bytes.len() > limit {
            return Err(format!("member exceeds read limit: {name}"));
        }
        self.read_bytes += bytes.len() as u64;
        Ok(bytes)
    }

    /// Read a selected BREP directly into memory. The native adapter checks its
    /// supported ASCII encoding and records unsupported shapes independently.
    pub fn read_brep(&mut self, member: &str) -> Result<Vec<u8>, String> {
        let bytes = self.read(member, MAX_MEMBER)?;
        if !bytes[..bytes.len().min(128)]
            .windows(b"CASCADE Topology V".len())
            .any(|part| part == b"CASCADE Topology V")
        {
            return Err(format!(
                "{member}: unsupported saved BREP encoding (ASCII CASCADE Topology expected)"
            ));
        }
        Ok(bytes)
    }

    /// Saved static image, independent of whether the interactive scene works.
    pub fn thumbnail(&mut self) -> Result<Option<Thumbnail>, String> {
        let name = "thumbnails/Thumbnail.png";
        if !self.entries.contains(name) {
            return Ok(None);
        }
        let bytes = self.read(name, MAX_XML)?;
        if bytes.len() < 24 || &bytes[..8] != b"\x89PNG\r\n\x1a\n" || &bytes[12..16] != b"IHDR" {
            return Err("saved thumbnail is not a PNG with an IHDR".into());
        }
        let width = u32::from_be_bytes(bytes[16..20].try_into().unwrap());
        let height = u32::from_be_bytes(bytes[20..24].try_into().unwrap());
        if width == 0 || width > 8192 || height == 0 || height > 8192 {
            return Err("saved thumbnail dimensions exceed limits".into());
        }
        Ok(Some(Thumbnail {
            bytes,
            width,
            height,
        }))
    }

    pub fn scene(&mut self) -> Result<Scene, String> {
        let doc = parse_xml(&self.read("Document.xml", MAX_XML)?, false)?;
        let mut scene = Scene::default();
        let gui = if self.entries.contains("GuiDocument.xml") {
            parse_xml(&self.read("GuiDocument.xml", MAX_XML)?, true)?.objects
        } else {
            scene.geometry_warning(
                "GuiDocument.xml is absent; saved visible-object choices cannot be established"
                    .into(),
            );
            BTreeMap::new()
        };
        let mut children = BTreeMap::<String, Vec<String>>::new();
        let mut parents = BTreeMap::<String, Vec<String>>::new();
        for name in &doc.order {
            let props = &doc.objects[name];
            let typ = doc.types.get(name).map(String::as_str).unwrap_or("");
            if !is_container(typ)
                && (!props.contains_key("Group") || typ == "App::DocumentObjectGroup")
            {
                continue;
            }
            let mut names = Vec::new();
            for key in ["Group", "OriginFeatures"] {
                if let Some(property) = props.get(key) {
                    for el in &property.elements {
                        if el.path == ["LinkList", "Link"] {
                            if let Some(value) = el.attrs.get("value").filter(|s| !s.is_empty()) {
                                if !names.contains(value) {
                                    names.push(value.clone());
                                }
                            }
                        }
                    }
                }
            }
            if let Some(origin) = element(props, "Origin", "Link") {
                if let Some(value) = origin.get("value").filter(|s| !s.is_empty()) {
                    if !names.contains(value) {
                        names.push(value.clone());
                    }
                }
            }
            for child in &names {
                parents.entry(child.clone()).or_default().push(name.clone());
            }
            children.insert(name.clone(), names);
        }
        let ambiguous: BTreeSet<String> = parents
            .iter()
            .filter(|(_, ps)| ps.len() > 1)
            .map(|(n, _)| n.clone())
            .collect();
        for name in &ambiguous {
            scene.geometry_warning(format!(
                "{name}: multiple scene parents are unsupported; subtree omitted"
            ));
        }
        let roots: Vec<String> = doc
            .order
            .iter()
            .filter(|n| !parents.contains_key(*n))
            .cloned()
            .collect();
        let mut walker = Walker {
            archive: self,
            doc: &doc,
            gui: &gui,
            children: &children,
            ambiguous: &ambiguous,
            visited: HashSet::new(),
            scene,
        };
        for root in &roots {
            walker.walk(root, IDENTITY, 0)?;
        }
        // Hidden and Body Tip descendants are intentionally not visited, but
        // remain rooted. Only disconnected cyclic subtrees need this warning.
        let mut rooted = HashSet::new();
        let mut stack = roots;
        while let Some(name) = stack.pop() {
            if !rooted.insert(name.clone()) {
                continue;
            }
            if let Some(names) = children.get(&name) {
                stack.extend(names.iter().cloned());
            }
        }
        for name in &doc.order {
            if !rooted.contains(name) {
                walker
                    .scene
                    .geometry_warning(format!("{name}: scene has no unambiguous root; omitted"));
            }
        }
        Ok(walker.scene)
    }
}

fn io_error(e: std::io::Error) -> String {
    format!("FCStd input: {e}")
}
fn u16le(b: &[u8]) -> u16 {
    u16::from_le_bytes(b[..2].try_into().unwrap())
}
fn u32le(b: &[u8]) -> u32 {
    u32::from_le_bytes(b[..4].try_into().unwrap())
}

/// Check the ordinary ZIP central directory before zip's deduplicating index.
/// FCStd files within these limits do not need ZIP64 or split ZIP archives;
/// those encodings are explicitly unsupported rather than silently truncated.
fn check_directory<R: Read + Seek>(reader: &mut R, length: u64) -> Result<usize, String> {
    let tail_length = length.min(22 + 65535) as usize;
    reader
        .seek(SeekFrom::End(-(tail_length as i64)))
        .map_err(io_error)?;
    let mut tail = vec![0; tail_length];
    reader.read_exact(&mut tail).map_err(io_error)?;
    let end = (0..tail.len().saturating_sub(21))
        .rev()
        .find(|&i| {
            tail[i..].starts_with(b"PK\x05\x06")
                && i + 22 + u16le(&tail[i + 20..]) as usize == tail.len()
        })
        .ok_or("FCStd ZIP end-of-directory record is missing")?;
    let eocd = &tail[end..];
    let count = u16le(&eocd[10..]) as usize;
    let size = u32le(&eocd[12..]) as u64;
    let start = u32le(&eocd[16..]) as u64;
    if count == u16::MAX as usize || size == u32::MAX as u64 || start == u32::MAX as u64 {
        return Err("ZIP64 FCStd archives are unsupported by this bounded reader".into());
    }
    if u16le(&eocd[4..]) != 0 || u16le(&eocd[6..]) != 0 || u16le(&eocd[8..]) as usize != count {
        return Err("split FCStd ZIP archives are unsupported".into());
    }
    if count > MAX_ENTRIES {
        return Err("archive exceeds 10000-member limit".into());
    }
    let eocd_offset = length - tail_length as u64 + end as u64;
    if start.checked_add(size) != Some(eocd_offset) {
        return Err("unsupported FCStd ZIP central-directory layout".into());
    }
    reader.seek(SeekFrom::Start(start)).map_err(io_error)?;
    let mut names = HashSet::new();
    let mut total = 0u64;
    for _ in 0..count {
        let mut header = [0; 46];
        reader.read_exact(&mut header).map_err(io_error)?;
        if &header[..4] != b"PK\x01\x02" {
            return Err("invalid FCStd ZIP central-directory entry".into());
        }
        let expanded = u32le(&header[24..]) as u64;
        total = total
            .checked_add(expanded)
            .ok_or("FCStd expanded-size overflow")?;
        if total > MAX_TOTAL {
            return Err("archive exceeds 256 MiB expanded-size limit".into());
        }
        let name_length = u16le(&header[28..]) as usize;
        let skip = u16le(&header[30..]) as i64 + u16le(&header[32..]) as i64;
        let mut name = vec![0; name_length];
        reader.read_exact(&mut name).map_err(io_error)?;
        if !names.insert(name) {
            return Err("duplicate archive member names are unsupported".into());
        }
        let position = reader.seek(SeekFrom::Current(skip)).map_err(io_error)?;
        if position > eocd_offset {
            return Err("FCStd ZIP central directory exceeds its declared size".into());
        }
    }
    if reader.stream_position().map_err(io_error)? != eocd_offset {
        return Err("unsupported FCStd ZIP central-directory layout".into());
    }
    Ok(count)
}

#[derive(Debug, Default)]
struct Property {
    elements: Vec<Element>,
}
#[derive(Debug)]
struct Element {
    path: Vec<String>,
    attrs: BTreeMap<String, String>,
}
type Props = BTreeMap<String, Property>;
#[derive(Default)]
struct Document {
    types: BTreeMap<String, String>,
    objects: BTreeMap<String, Props>,
    order: Vec<String>,
}

fn attributes(el: &BytesStart<'_>) -> Result<BTreeMap<String, String>, String> {
    let mut attrs = BTreeMap::new();
    for attr in el.attributes() {
        let attr = attr.map_err(|e| format!("FCStd XML attribute: {e}"))?;
        let key = std::str::from_utf8(attr.key.as_ref())
            .map_err(|e| format!("FCStd XML attribute: {e}"))?;
        let value = attr
            .unescape_value()
            .map_err(|e| format!("FCStd XML attribute: {e}"))?;
        if attrs.insert(key.to_owned(), value.into_owned()).is_some() {
            return Err(format!("duplicate XML attribute {key}"));
        }
    }
    Ok(attrs)
}
fn required_attr<'a>(attrs: &'a BTreeMap<String, String>, key: &str) -> Result<&'a str, String> {
    attrs
        .get(key)
        .filter(|v| !v.is_empty())
        .map(String::as_str)
        .ok_or_else(|| format!("FCStd XML lacks {key} attribute"))
}
fn relevant_property(name: &str) -> bool {
    matches!(
        name,
        "Placement"
            | "Group"
            | "OriginFeatures"
            | "Origin"
            | "Visibility"
            | "DisplayModeBody"
            | "Shape"
            | "Label"
            | "ShapeColor"
            | "ShapeMaterial"
            | "Transparency"
            | "DiffuseColor"
    )
}

fn parse_xml(bytes: &[u8], gui: bool) -> Result<Document, String> {
    let mut reader = Reader::from_reader(bytes);
    let mut doc = Document::default();
    let mut path = Vec::<String>::new();
    let mut object: Option<String> = None;
    let mut property: Option<String> = None;
    let mut root_seen = false;
    let mut sections = HashSet::new();
    let mut properties_seen = HashSet::new();
    let section = if gui {
        "ViewProviderData"
    } else {
        "ObjectData"
    };
    let object_tag = if gui { "ViewProvider" } else { "Object" };
    loop {
        let event = reader.read_event().map_err(|e| format!("FCStd XML: {e}"))?;
        let empty = matches!(event, Event::Empty(_));
        match event {
            Event::Start(ref el) | Event::Empty(ref el) => {
                let name = std::str::from_utf8(el.name().as_ref())
                    .map_err(|e| format!("FCStd XML name: {e}"))?
                    .to_owned();
                path.push(name);
                if path.len() > 256 {
                    return Err("FCStd XML exceeds 256-level nesting limit".into());
                }
                let attrs = attributes(el)?;
                if path.len() == 1 {
                    if path[0] != "Document" || root_seen {
                        return Err("FCStd XML must have one Document root".into());
                    }
                    root_seen = true;
                }
                if path.len() == 2 && (path[1] == section || (!gui && path[1] == "Objects")) {
                    if !sections.insert(path[1].clone()) {
                        return Err(format!("duplicate FCStd XML section {}", path[1]));
                    }
                }
                if !gui && path == ["Document", "Objects", "Object"] {
                    let name = required_attr(&attrs, "name")?.to_owned();
                    let typ = attrs.get("type").cloned().unwrap_or_default();
                    if doc.types.insert(name.clone(), typ).is_some() {
                        return Err(format!("duplicate FCStd object type {name}"));
                    }
                }
                if path == ["Document", section, object_tag] {
                    let name = required_attr(&attrs, "name")?.to_owned();
                    if doc.objects.insert(name.clone(), Props::new()).is_some() {
                        return Err(format!("duplicate FCStd object data {name}"));
                    }
                    doc.order.push(name.clone());
                    object = Some(name);
                }
                if path == ["Document", section, object_tag, "Properties"] {
                    let name = object.as_ref().ok_or("FCStd properties lack object")?;
                    if !properties_seen.insert(name.clone()) {
                        return Err(format!("duplicate Properties for {name}"));
                    }
                }
                if path == ["Document", section, object_tag, "Properties", "Property"] {
                    let name = required_attr(&attrs, "name")?.to_owned();
                    let props = doc
                        .objects
                        .get_mut(object.as_ref().ok_or("FCStd property lacks object")?)
                        .unwrap();
                    if props.insert(name.clone(), Property::default()).is_some() {
                        return Err(format!("duplicate FCStd property {name}"));
                    }
                    property = Some(name);
                } else if path.len() > 5
                    && path[0] == "Document"
                    && path[1] == section
                    && path[2] == object_tag
                    && path[3] == "Properties"
                    && path[4] == "Property"
                {
                    if let Some(prop) = property.as_ref().filter(|n| relevant_property(n)) {
                        let target = doc
                            .objects
                            .get_mut(object.as_ref().unwrap())
                            .unwrap()
                            .get_mut(prop)
                            .unwrap();
                        let subpath = path[5..].to_vec();
                        if subpath.len() == 1 && target.elements.iter().any(|el| el.path == subpath)
                        {
                            return Err(format!("duplicate FCStd {prop}/{}", subpath[0]));
                        }
                        target.elements.push(Element {
                            path: subpath,
                            attrs,
                        });
                    }
                }
                // Empty elements have no matching End event.
                if empty {
                    if path.len() == 5 {
                        property = None;
                    }
                    if path.len() == 3 {
                        object = None;
                    }
                    path.pop();
                }
            }
            Event::End(_) => {
                if path.len() == 5 {
                    property = None;
                }
                if path.len() == 3 {
                    object = None;
                }
                path.pop().ok_or("unexpected FCStd XML closing element")?;
            }
            Event::DocType(_) => {
                return Err("FCStd XML with a DTD/entity declaration is unsupported".into())
            }
            Event::Eof => break,
            _ => {}
        }
    }
    if !root_seen || !path.is_empty() {
        return Err("incomplete FCStd XML document".into());
    }
    Ok(doc)
}

fn element<'a>(
    props: &'a Props,
    property: &str,
    tag: &str,
) -> Option<&'a BTreeMap<String, String>> {
    props
        .get(property)?
        .elements
        .iter()
        .find(|el| el.path == [tag])
        .map(|el| &el.attrs)
}
fn is_container(typ: &str) -> bool {
    matches!(typ, "App::Part" | "PartDesign::Body" | "App::Origin")
}
fn is_non_geometry(typ: &str) -> bool {
    matches!(
        typ,
        "Spreadsheet::Sheet"
            | "App::MaterialObject"
            | "App::MaterialObjectPython"
            | "App::DocumentObjectGroup"
    )
}
fn number(attrs: &BTreeMap<String, String>, key: &str, default: f64) -> Result<f64, String> {
    attrs
        .get(key)
        .map(|v| {
            v.parse::<f64>()
                .map_err(|_| format!("invalid FCStd {key}: {v}"))
        })
        .unwrap_or(Ok(default))
}
fn placement(props: &Props) -> Result<[f64; 16], String> {
    let Some(p) = element(props, "Placement", "PropertyPlacement") else {
        return Ok(IDENTITY);
    };
    let mut x = number(p, "Q0", 0.)?;
    let mut y = number(p, "Q1", 0.)?;
    let mut z = number(p, "Q2", 0.)?;
    let mut w = number(p, "Q3", 1.)?;
    if ["A", "Ox", "Oy", "Oz"].iter().all(|k| p.contains_key(*k)) {
        let a = number(p, "A", 0.)?;
        let axis = [
            number(p, "Ox", 0.)?,
            number(p, "Oy", 0.)?,
            number(p, "Oz", 0.)?,
        ];
        let length = axis.iter().map(|v| v * v).sum::<f64>().sqrt();
        if !a.is_finite() || !length.is_finite() || length < 1e-12 {
            return Err("invalid placement axis-angle".into());
        }
        [x, y, z] = axis.map(|v| v / length * (a / 2.).sin());
        w = (a / 2.).cos();
    }
    let t = [
        number(p, "Px", 0.)?,
        number(p, "Py", 0.)?,
        number(p, "Pz", 0.)?,
    ];
    if ![x, y, z, w, t[0], t[1], t[2]].iter().all(|v| v.is_finite()) {
        return Err("nonfinite placement".into());
    }
    let n = (x * x + y * y + z * z + w * w).sqrt();
    if !n.is_finite() || n < 1e-12 {
        return Err("invalid placement quaternion".into());
    }
    x /= n;
    y /= n;
    z /= n;
    w /= n;
    Ok([
        1. - 2. * (y * y + z * z),
        2. * (x * y - z * w),
        2. * (x * z + y * w),
        t[0],
        2. * (x * y + z * w),
        1. - 2. * (x * x + z * z),
        2. * (y * z - x * w),
        t[1],
        2. * (x * z - y * w),
        2. * (y * z + x * w),
        1. - 2. * (x * x + y * y),
        t[2],
        0.,
        0.,
        0.,
        1.,
    ])
}
fn multiply(a: [f64; 16], b: [f64; 16]) -> [f64; 16] {
    let mut out = [0.; 16];
    for r in 0..4 {
        for c in 0..4 {
            out[r * 4 + c] = (0..4).map(|k| a[r * 4 + k] * b[k * 4 + c]).sum();
        }
    }
    out
}

struct Walker<'a, R: Read + Seek> {
    archive: &'a mut Archive<R>,
    doc: &'a Document,
    gui: &'a BTreeMap<String, Props>,
    children: &'a BTreeMap<String, Vec<String>>,
    ambiguous: &'a BTreeSet<String>,
    visited: HashSet<String>,
    scene: Scene,
}
impl<R: Read + Seek> Walker<'_, R> {
    fn walk(&mut self, name: &str, transform: [f64; 16], depth: usize) -> Result<(), String> {
        if depth > 128 {
            return Err("scene exceeds 128-level limit".into());
        }
        if self.ambiguous.contains(name) {
            return Ok(());
        }
        if !self.visited.insert(name.to_owned()) {
            self.scene
                .geometry_warning(format!("{name}: repeated/cyclic scene reference omitted"));
            return Ok(());
        }
        let Some(props) = self.doc.objects.get(name) else {
            self.scene
                .geometry_warning(format!("{name}: scene object data is missing"));
            return Ok(());
        };
        let typ = self.doc.types.get(name).map(String::as_str).unwrap_or("");
        if is_non_geometry(typ) {
            self.scene
                .skipped
                .push(json!({"name":name, "reason":"non-3D document object"}));
            return Ok(());
        }
        let visible = self
            .gui
            .get(name)
            .and_then(|p| element(p, "Visibility", "Bool"))
            .and_then(|a| a.get("value"))
            .map(String::as_str);
        match visible {
            Some("false" | "0") => {
                self.scene
                    .skipped
                    .push(json!({"name":name, "reason":"saved visibility is false"}));
                return Ok(());
            }
            Some("true" | "1") => {}
            _ => {
                self.scene.geometry_warning(format!(
                    "{name}: saved visibility unavailable; subtree omitted"
                ));
                return Ok(());
            }
        }
        if typ.starts_with("App::Link")
            || props.contains_key("LinkedObject")
            || props.contains_key("LinkPlacement")
        {
            self.scene.geometry_warning(format!(
                "{name}: link instances/scales/overrides are unsupported; omitted"
            ));
            return Ok(());
        }
        if self.children.contains_key(name) && !is_container(typ) {
            self.scene.geometry_warning(format!(
                "{name} ({typ}): custom group scene semantics unsupported; subtree omitted"
            ));
            return Ok(());
        }
        if is_container(typ) {
            let use_shape = if typ == "PartDesign::Body" {
                let mode = self
                    .gui
                    .get(name)
                    .and_then(|p| element(p, "DisplayModeBody", "Integer"))
                    .and_then(|a| a.get("value"))
                    .map(String::as_str);
                match mode {
                    Some("0") => false,
                    Some("1") => true,
                    _ => {
                        self.scene.geometry_warning(format!(
                            "{name}: Body display mode unavailable; subtree omitted"
                        ));
                        return Ok(());
                    }
                }
            } else {
                false
            };
            if !use_shape {
                let ancestor = if matches!(typ, "App::Part" | "PartDesign::Body") {
                    multiply(transform, placement(props)?)
                } else {
                    transform
                };
                if let Some(children) = self.children.get(name) {
                    for child in children {
                        self.walk(child, ancestor, depth + 1)?;
                    }
                }
                return Ok(());
            }
        }
        let Some(member) = element(props, "Shape", "Part")
            .and_then(|p| p.get("file"))
            .filter(|s| !s.is_empty())
        else {
            self.scene.geometry_warning(format!(
                "{name} ({typ}): visible object has no supported saved Part BREP; omitted"
            ));
            return Ok(());
        };
        if !typ.starts_with("Part::") && !typ.starts_with("PartDesign::") {
            self.scene.geometry_warning(format!(
                "{name} ({typ}): saved shape semantics outside supported Part subset; omitted"
            ));
            return Ok(());
        }
        if typ.contains("Python") {
            self.scene.geometry_warning(format!(
                "{name}: saved BREP used; custom Python view-provider presentation not evaluated"
            ));
        }
        if !self.archive.entries.contains(member) {
            self.scene
                .geometry_warning(format!("{name}: saved BREP member is missing; omitted"));
            return Ok(());
        }
        let label = element(props, "Label", "String")
            .and_then(|p| p.get("value"))
            .map(String::as_str)
            .unwrap_or(name)
            .to_owned();
        let member = member.clone();
        let color = self.appearance(name)?;
        self.scene.objects.push(Object {
            name: name.to_owned(),
            label,
            member,
            transform,
            color,
        });
        Ok(())
    }

    fn appearance(&mut self, name: &str) -> Result<Option<[f32; 4]>, String> {
        let props = self
            .gui
            .get(name)
            .expect("visible object has GUI properties");
        let col = element(props, "ShapeColor", "PropertyColor");
        let material = element(props, "ShapeMaterial", "PropertyMaterial");
        let packed = if let Some(col) = col {
            col.get("value")
        } else {
            material.and_then(|m| m.get("diffuseColor"))
        };
        let Some(packed) = packed else {
            self.scene.appearance_warning(format!(
                "{name}: saved object color unavailable; default material used"
            ));
            return Ok(None);
        };
        let value = packed
            .parse::<u32>()
            .map_err(|_| format!("{name}: invalid saved color"))?;
        let alpha = if let Some(trans) = element(props, "Transparency", "Integer") {
            1. - number(trans, "value", 0.)? / 100.
        } else if let Some(mat) = material {
            1. - number(mat, "transparency", 0.)?
        } else {
            1.
        };
        if !alpha.is_finite() || !(0. ..=1.).contains(&alpha) {
            return Err(format!("{name}: invalid saved transparency"));
        }
        if props.contains_key("DiffuseColor") {
            let member = element(props, "DiffuseColor", "ColorList").and_then(|a| a.get("file"));
            let uniform = member
                .and_then(|member| self.archive.read(member, MAX_XML).ok())
                .is_some_and(|bytes| {
                    if bytes.len() < 4 {
                        return false;
                    }
                    let count = u32le(&bytes) as usize;
                    (bytes.len() - 4) % 4 == 0
                        && count == (bytes.len() - 4) / 4
                        && bytes[4..].chunks_exact(4).all(|c| u32le(c) == value)
                });
            if !uniform {
                self.scene.appearance_warning(format!(
                    "{name}: DiffuseColor face materials are not reconstructed; object color used"
                ));
            }
        }
        if props.contains_key("ShapeAppearance") {
            self.scene.appearance_warning(format!(
                "{name}: ShapeAppearance face materials are not reconstructed; object color used"
            ));
        }
        Ok(Some([
            ((value >> 24) & 255) as f32 / 255.,
            ((value >> 16) & 255) as f32 / 255.,
            ((value >> 8) & 255) as f32 / 255.,
            alpha as f32,
        ]))
    }
}
