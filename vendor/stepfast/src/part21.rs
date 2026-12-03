//! Bounded, dependency-free ISO 10303-21 (STEP physical file) index.
//!
//! This is a syntax index, not a geometry kernel or EXPRESS schema validator.
//! Input is borrowed, entity records are represented by 32-byte offsets, and
//! parameter values are decoded only when requested. No unsafe code is used.
//! Edition 3 ANCHOR/REFERENCE/SIGNATURE sections are rejected explicitly.
#![forbid(unsafe_code)]

use std::borrow::Cow;
use std::collections::BTreeMap;
use std::fmt;
use std::sync::OnceLock;

#[derive(Clone, Copy, Debug)]
pub struct Limits {
    pub max_file_bytes: usize,
    pub max_entities: usize,
    pub max_record_bytes: usize,
    pub max_string_bytes: usize,
    pub max_depth: usize,
    pub max_aggregate_values: usize,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            max_file_bytes: 1024 * 1024 * 1024,
            max_entities: 10_000_000,
            max_record_bytes: 16 * 1024 * 1024,
            max_string_bytes: 8 * 1024 * 1024,
            max_depth: 64,
            max_aggregate_values: 1_000_000,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ErrorKind {
    Limit(&'static str),
    Unexpected(&'static str),
    Unterminated(&'static str),
    InvalidNumber,
    InvalidId,
    DuplicateId(u64),
    UnsupportedSection(String),
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ParseError {
    pub offset: usize,
    pub kind: ErrorKind,
}

impl fmt::Display for ParseError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "STEP syntax error at byte {}: ", self.offset)?;
        match &self.kind {
            ErrorKind::Limit(s) => write!(f, "{} limit exceeded", s),
            ErrorKind::Unexpected(s) => write!(f, "expected {}", s),
            ErrorKind::Unterminated(s) => write!(f, "unterminated {}", s),
            ErrorKind::InvalidNumber => f.write_str("invalid numeric literal"),
            ErrorKind::InvalidId => f.write_str("instance id must be in 1..=u64::MAX"),
            ErrorKind::DuplicateId(id) => write!(f, "duplicate instance #{id}"),
            ErrorKind::UnsupportedSection(s) => write!(f, "unsupported section {s}"),
        }
    }
}
impl std::error::Error for ParseError {}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PresentationClues {
    pub color_entities: usize,
    pub style_entities: usize,
    pub material_entities: usize,
    pub texture_entities: usize,
}

#[derive(Clone, Debug, Default)]
pub struct Stats {
    pub source_bytes: usize,
    pub entity_count: usize,
    pub complex_entity_count: usize,
    pub reference_count: usize,
    pub data_sections: usize,
    pub max_depth: usize,
    pub presentation: PresentationClues,
}

// Eight 32-bit words, including the u64 id: independent of reference sparsity.
// type_id zero denotes a complex record. Padding is explicit so the index stays
// 32 bytes even on targets with different u64 alignment.
#[derive(Clone, Copy, Debug)]
struct Entry {
    id: u64,
    start: u32,
    end: u32,
    type_id: u32,
    params_start: u32,
    params_end: u32,
    _reserved: u32,
}

// Build the public histogram and the lookup table from one map, so repeated
// entity types need only one tree lookup during parsing. The map is temporary;
// the retained table has one borrowed string per distinct component/type name.
fn intern_type<'a>(
    name: &'a [u8],
    offset: usize,
    complex: bool,
    types: &mut BTreeMap<&'a [u8], (u32, usize, bool)>,
    names: &mut Vec<&'a str>,
) -> Result<u32, ParseError> {
    if let Some((id, count, seen_complex)) = types.get_mut(name) {
        *count += 1;
        *seen_complex |= complex;
        return Ok(*id);
    }
    let id = u32::try_from(names.len()).map_err(|_| ParseError {
        offset,
        kind: ErrorKind::Limit("distinct entity types"),
    })?;
    // Only a new identifier spelling needs conversion. Every caller obtained
    // these bytes from Parser::identifier(), which validates ASCII syntax.
    names.push(ascii(name));
    types.insert(name, (id, 1, complex));
    Ok(id)
}

// Preserve substring-based clues while scanning each validated ASCII type name
// once. Independent flags count a name at most once per category, including
// names such as FILL_AREA_STYLE_COLOUR that contribute to several categories.
fn presentation_flags(name: &str) -> u8 {
    let bytes = name.as_bytes();
    let mut flags = 0;
    for (offset, &first) in bytes.iter().enumerate() {
        let tail = &bytes[offset..];
        flags |= match first {
            b'C' if tail.starts_with(b"COLOUR") || tail.starts_with(b"COLOR") => 1,
            b'S' if tail.starts_with(b"STYLE") => 2,
            b'M' if tail.starts_with(b"MATERIAL") => 4,
            b'T' if tail.starts_with(b"TEXTURE") => 8,
            _ => 0,
        };
    }
    flags
}

const _: () = assert!(std::mem::size_of::<Entry>() == 32);

#[derive(Debug)]
pub struct StepFile<'a> {
    input: &'a [u8],
    entries: Vec<Entry>,
    stats: Stats,
    types: BTreeMap<&'a str, usize>,
    type_names: Vec<&'a str>,
    complex_type_names: Vec<&'a str>,
    reference_validation: OnceLock<Result<(), MissingReference>>,
}

impl<'a> StepFile<'a> {
    pub fn parse(input: &'a [u8], limits: Limits) -> Result<Self, ParseError> {
        if input.len() > limits.max_file_bytes || input.len() > u32::MAX as usize {
            return Err(ParseError {
                offset: 0,
                kind: ErrorKind::Limit("file bytes"),
            });
        }
        // Hard cap protects the recursive validator even if callers disable limits.
        if limits.max_depth > 256 {
            return Err(ParseError {
                offset: 0,
                kind: ErrorKind::Limit("configured depth (maximum 256)"),
            });
        }
        let mut p = Parser::new(input, limits);
        if input.starts_with(&[0xef, 0xbb, 0xbf]) {
            p.pos = 3;
        }
        p.expect_word(b"ISO-10303-21")?;
        p.expect(b';')?;
        p.expect_word(b"HEADER")?;
        p.expect(b';')?;
        loop {
            p.space()?;
            if p.word_at(b"ENDSEC") {
                break;
            }
            p.start_record();
            p.identifier()?;
            p.aggregate(1)?;
            p.expect(b';')?;
            p.end_record()?;
        }
        p.expect_word(b"ENDSEC")?;
        p.expect(b';')?;
        let mut entries = Vec::new();
        let mut type_info = BTreeMap::new();
        // Simple entities reuse a validated ASCII borrow. Strings elsewhere in
        // the file may use legacy byte encodings and need not be UTF-8.
        let mut type_names = vec![""];
        let mut complex_count = 0;
        let mut data_sections = 0;
        loop {
            p.space()?;
            if p.word_at(b"END-ISO-10303-21") {
                break;
            }
            if !p.word_at(b"DATA") {
                let start = p.pos;
                let name = p.identifier()?;
                return Err(ParseError {
                    offset: start,
                    kind: ErrorKind::UnsupportedSection(ascii(name).to_owned()),
                });
            }
            p.expect_word(b"DATA")?;
            p.space()?;
            if p.peek() == Some(b'(') {
                p.aggregate(1)?;
            }
            p.expect(b';')?;
            data_sections += 1;
            loop {
                p.space()?;
                if p.word_at(b"ENDSEC") {
                    break;
                }
                if entries.len() >= limits.max_entities {
                    return p.error(ErrorKind::Limit("entity count"));
                }
                let start = p.pos;
                p.start_record();
                let id = p.reference(false)?;
                p.expect(b'=')?;
                p.space()?;
                let mut entry = Entry {
                    id,
                    start: start as u32,
                    end: 0,
                    type_id: 0,
                    params_start: 0,
                    params_end: 0,
                    _reserved: 0,
                };
                if p.peek() == Some(b'(') {
                    complex_count += 1;
                    entry.params_start = p.pos as u32;
                    p.pos += 1;
                    p.space()?;
                    let mut components = 0usize;
                    while p.peek() != Some(b')') {
                        let name = p.identifier()?;
                        intern_type(name, p.pos, true, &mut type_info, &mut type_names)?;
                        p.aggregate(1)?;
                        components += 1;
                        if components > limits.max_aggregate_values {
                            return p.error(ErrorKind::Limit("complex components"));
                        }
                        p.space()?;
                    }
                    if components == 0 {
                        return p.error(ErrorKind::Unexpected("complex entity component"));
                    }
                    p.pos += 1;
                    entry.params_end = p.pos as u32;
                } else {
                    p.space()?;
                    let name = p.identifier()?;
                    entry.type_id =
                        intern_type(name, p.pos, false, &mut type_info, &mut type_names)?;
                    p.space()?;
                    entry.params_start = p.pos as u32;
                    p.aggregate(1)?;
                    entry.params_end = p.pos as u32;
                }
                p.expect(b';')?;
                p.end_record()?;
                entry.end = p.pos as u32;
                entries.push(entry);
            }
            p.expect_word(b"ENDSEC")?;
            p.expect(b';')?;
        }
        if data_sections == 0 {
            return p.error(ErrorKind::Unexpected("DATA section"));
        }
        p.expect_word(b"END-ISO-10303-21")?;
        p.expect(b';')?;
        p.space()?;
        if p.pos != input.len() {
            return p.error(ErrorKind::Unexpected("end of file"));
        }
        entries.sort_unstable_by_key(|e| e.id);
        for pair in entries.windows(2) {
            if pair[0].id == pair[1].id {
                return Err(ParseError {
                    offset: pair[0].start.max(pair[1].start) as usize,
                    kind: ErrorKind::DuplicateId(pair[0].id),
                });
            }
        }
        let mut types = BTreeMap::new();
        let mut complex_type_names = Vec::new();
        for (_, (id, count, complex)) in type_info {
            let name = type_names[id as usize];
            types.insert(name, count);
            if complex {
                complex_type_names.push(name);
            }
        }
        let mut presentation = PresentationClues::default();
        for (name, &count) in &types {
            let flags = presentation_flags(name);
            if flags & 1 != 0 {
                presentation.color_entities += count;
            }
            if flags & 2 != 0 || *name == "STYLED_ITEM" {
                presentation.style_entities += count;
            }
            if flags & 4 != 0 {
                presentation.material_entities += count;
            }
            if flags & 8 != 0 {
                presentation.texture_entities += count;
            }
        }
        let stats = Stats {
            source_bytes: input.len(),
            entity_count: entries.len(),
            complex_entity_count: complex_count,
            reference_count: p.references,
            data_sections,
            max_depth: p.max_depth,
            presentation,
        };
        let reference_validation = OnceLock::new();
        if let (Some(last), Ok(count)) = (entries.last(), u64::try_from(entries.len())) {
            // N distinct positive IDs whose maximum is N are exactly 1..=N.
            // Every parameter reference was already parsed, including nested
            // typed values and complex components. HEADER/DATA parameters are
            // a conservative superset of the entity references checked below.
            if last.id == count && p.max_reference <= count {
                let _ = reference_validation.set(Ok(()));
            }
        }
        Ok(Self {
            input,
            entries,
            stats,
            types,
            type_names,
            complex_type_names,
            reference_validation,
        })
    }

    pub fn entity(&self, id: u64) -> Option<Entity<'a>> {
        // Keep the cheap one-based probe before loading the first sorted ID.
        // Both probes verify identity; sparse IDs retain the same fallback.
        if let Some(index) = id.checked_sub(1).and_then(|i| usize::try_from(i).ok()) {
            if let Some(&entry) = self.entries.get(index).filter(|entry| entry.id == id) {
                return Some(self.view(entry));
            }
        }
        let first = self.entries.first()?.id;
        if let Some(index) = id.checked_sub(first).and_then(|i| usize::try_from(i).ok()) {
            if let Some(&entry) = self.entries.get(index).filter(|entry| entry.id == id) {
                return Some(self.view(entry));
            }
        }
        self.entries
            .binary_search_by_key(&id, |e| e.id)
            .ok()
            .map(|i| self.view(self.entries[i]))
    }

    /// Entities are returned in ascending numeric id order, independent of source order.
    pub fn entities(&self) -> impl ExactSizeIterator<Item = Entity<'a>> + DoubleEndedIterator + '_ {
        self.entries.iter().map(|&e| self.view(e))
    }
    /// Optional semantic check, performed once for this immutable file. Dense
    /// one-based IDs with all references in range are proven during parsing.
    /// Other files retain the ordered scan on the first call; later calls reuse
    /// exactly that result, including concurrent callers. Parsing still accepts
    /// syntactically valid references whose existence has not been established.
    pub fn validate_references(&self) -> Result<(), MissingReference> {
        *self.reference_validation.get_or_init(|| {
            for entity in self.entities() {
                for reference in entity.references() {
                    if self.entity(reference.id).is_none() {
                        return Err(MissingReference {
                            entity_id: entity.id,
                            reference,
                        });
                    }
                }
            }
            Ok(())
        })
    }

    pub fn stats(&self) -> &Stats {
        &self.stats
    }
    /// Complex records contribute one count for each component type.
    pub fn type_histogram(&self) -> &BTreeMap<&'a str, usize> {
        &self.types
    }
    /// Distinct type names contributed by complex records, in lexical order.
    /// A simple entity alone does not add its name. The strings borrow the input;
    /// this summary does not replace per-record component values or their order.
    pub fn complex_type_names(&self) -> &[&'a str] {
        &self.complex_type_names
    }
    pub fn source(&self) -> &'a [u8] {
        self.input
    }
    /// Bytes occupied by populated index records, excluding spare Vec capacity
    /// and the separate type histogram/name table. This is not process peak memory.
    pub fn index_bytes(&self) -> usize {
        self.entries.len() * std::mem::size_of::<Entry>()
    }

    fn view(&self, e: Entry) -> Entity<'a> {
        Entity {
            id: e.id,
            offset: e.start as usize,
            raw: &self.input[e.start as usize..e.end as usize],
            name: if e.type_id == 0 {
                None
            } else {
                Some(self.type_names[e.type_id as usize])
            },
            body: &self.input[e.params_start as usize + 1..e.params_end as usize - 1],
            body_offset: e.params_start as usize + 1,
            parameters: if e.type_id == 0 {
                None
            } else {
                Some(Aggregate {
                    inner: &self.input[e.params_start as usize + 1..e.params_end as usize - 1],
                    offset: e.params_start as usize + 1,
                })
            },
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Entity<'a> {
    pub id: u64,
    pub offset: usize,
    raw: &'a [u8],
    name: Option<&'a str>,
    parameters: Option<Aggregate<'a>>,
    body: &'a [u8],
    body_offset: usize,
}
impl<'a> Entity<'a> {
    /// A validated type name borrowed from the source. Equal names may share a
    /// canonical source occurrence; use offset/raw for this record's location.
    pub fn type_name(&self) -> Option<&'a str> {
        self.name
    }
    pub fn parameters(&self) -> Option<Aggregate<'a>> {
        self.parameters
    }
    pub fn raw(&self) -> &'a [u8] {
        self.raw
    }
    /// References in all nested values, excluding strings and comments.
    pub fn references(&self) -> References<'a> {
        References {
            source: self.body,
            offset: self.body_offset,
            pos: 0,
        }
    }
    pub fn is_complex(&self) -> bool {
        self.name.is_none()
    }
    pub fn components(&self) -> Components<'a> {
        if let (Some(name), Some(parameters)) = (self.name, self.parameters) {
            Components {
                single: Some(Component { name, parameters }),
                rest: &[],
                offset: 0,
            }
        } else {
            Components {
                single: None,
                rest: self.body,
                offset: self.body_offset,
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reference {
    pub id: u64,
    pub offset: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MissingReference {
    pub entity_id: u64,
    pub reference: Reference,
}
impl fmt::Display for MissingReference {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "STEP instance #{} refers to missing #{} at byte {}",
            self.entity_id, self.reference.id, self.reference.offset
        )
    }
}
impl std::error::Error for MissingReference {}

pub struct References<'a> {
    source: &'a [u8],
    offset: usize,
    pos: usize,
}
impl Iterator for References<'_> {
    type Item = Reference;
    fn next(&mut self) -> Option<Self::Item> {
        let s = self.source;
        while self.pos < s.len() {
            match s[self.pos] {
                b'\'' | b'"' => {
                    let quote = s[self.pos];
                    self.pos += 1;
                    while self.pos < s.len() {
                        if s[self.pos] == quote {
                            self.pos += 1;
                            if quote == b'\'' && s.get(self.pos) == Some(&quote) {
                                self.pos += 1;
                            } else {
                                break;
                            }
                        } else {
                            self.pos += 1;
                        }
                    }
                }
                b'/' if s.get(self.pos + 1) == Some(&b'*') => {
                    self.pos = skip_space(s, self.pos);
                }
                b'#' => {
                    let offset = self.offset + self.pos;
                    self.pos += 1;
                    let mut id = 0u64;
                    while let Some(&b @ b'0'..=b'9') = s.get(self.pos) {
                        // The validator already checked overflow and zero.
                        id = id * 10 + u64::from(b - b'0');
                        self.pos += 1;
                    }
                    return Some(Reference { id, offset });
                }
                _ => self.pos += 1,
            }
        }
        None
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Component<'a> {
    pub name: &'a str,
    pub parameters: Aggregate<'a>,
}

pub struct Components<'a> {
    single: Option<Component<'a>>,
    rest: &'a [u8],
    offset: usize,
}
impl<'a> Iterator for Components<'a> {
    type Item = Component<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.single.is_some() {
            return self.single.take();
        }
        let start = skip_space(self.rest, 0);
        if start >= self.rest.len() || self.rest[start] == b')' {
            return None;
        }
        let mut name_end = start;
        if self.rest.get(name_end) == Some(&b'!') {
            name_end += 1;
        }
        while self.rest.get(name_end).is_some_and(|b| ident_continue(*b)) {
            name_end += 1;
        }
        let open = skip_space(self.rest, name_end);
        let end = value_end(self.rest, open);
        let result = Component {
            name: ascii(&self.rest[start..name_end]),
            parameters: Aggregate {
                inner: &self.rest[open + 1..end - 1],
                offset: self.offset + open + 1,
            },
        };
        self.rest = &self.rest[end..];
        self.offset += end;
        Some(result)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Aggregate<'a> {
    inner: &'a [u8],
    offset: usize,
}
impl<'a> Aggregate<'a> {
    pub fn iter(&self) -> Values<'a> {
        Values {
            rest: self.inner,
            offset: self.offset,
        }
    }
    pub fn get(&self, index: usize) -> Option<Value<'a>> {
        self.iter().nth(index)
    }
    /// Borrow exactly `N` ordered values with one pass over the aggregate.
    ///
    /// Returns `None` if the field count differs. Each value retains the same
    /// source slice and absolute offset as [`Self::iter`]; no data is copied
    /// from the input and no heap allocation is needed.
    pub fn array<const N: usize>(&self) -> Option<[Value<'a>; N]> {
        let mut values = [Value {
            raw: &[],
            offset: self.offset,
        }; N];
        let mut iter = self.iter();
        for value in &mut values {
            *value = iter.next()?;
        }
        if iter.next().is_some() {
            return None;
        }
        Some(values)
    }
    pub fn len(&self) -> usize {
        self.iter().count()
    }
    pub fn is_empty(&self) -> bool {
        self.iter().next().is_none()
    }
    /// Raw aggregate contents, without the surrounding parentheses.
    pub fn raw(&self) -> &'a [u8] {
        self.inner
    }
}
impl<'a> IntoIterator for Aggregate<'a> {
    type Item = Value<'a>;
    type IntoIter = Values<'a>;
    fn into_iter(self) -> Self::IntoIter {
        self.iter()
    }
}

pub struct Values<'a> {
    rest: &'a [u8],
    offset: usize,
}
impl<'a> Iterator for Values<'a> {
    type Item = Value<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        let start = skip_space(self.rest, 0);
        if start == self.rest.len() {
            return None;
        }
        let end = match self.rest[start] {
            b'$' | b'*' => start + 1,
            b'#' | b'+' | b'-' | b'.' | b'0'..=b'9' => scalar_end(self.rest, start + 1),
            _ => value_end(self.rest, start),
        };
        let value = Value {
            raw: &self.rest[start..end],
            offset: self.offset + start,
        };
        let mut next = skip_space(self.rest, end);
        if self.rest.get(next) == Some(&b',') {
            next += 1;
        }
        self.rest = &self.rest[next..];
        self.offset += next;
        Some(value)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Value<'a> {
    raw: &'a [u8],
    pub offset: usize,
}
impl<'a> Value<'a> {
    pub fn raw(&self) -> &'a [u8] {
        self.raw
    }
    pub fn is_omitted(&self) -> bool {
        self.raw == b"$"
    }
    pub fn is_derived(&self) -> bool {
        self.raw == b"*"
    }
    pub fn as_reference(&self) -> Option<u64> {
        let digits = self.raw.strip_prefix(b"#")?;
        if digits.is_empty() {
            return None;
        }
        // References are decimal ASCII in the validated source. Decode the
        // borrowed bytes directly instead of validating UTF-8 a second time.
        digits.iter().try_fold(0u64, |value, &digit| {
            let digit = digit.checked_sub(b'0').filter(|&digit| digit < 10)?;
            value.checked_mul(10)?.checked_add(u64::from(digit))
        })
    }
    pub fn as_i64(&self) -> Option<i64> {
        std::str::from_utf8(self.raw).ok()?.parse().ok()
    }
    /// Returns None for non-numeric values and for numbers outside finite f64 range.
    pub fn as_f64(&self) -> Option<f64> {
        let first = *self.raw.first()?;
        if !first.is_ascii_digit() && first != b'+' && first != b'-' && first != b'.' {
            return None;
        }
        let s = std::str::from_utf8(self.raw).ok()?;
        let n: f64 = if s.contains(['D', 'd']) {
            s.replace(['D', 'd'], "E").parse().ok()?
        } else {
            s.parse().ok()?
        };
        n.is_finite().then_some(n)
    }
    pub fn as_enum(&self) -> Option<&'a str> {
        (self.raw.len() >= 3
            && self.raw[0] == b'.'
            && self.raw[self.raw.len() - 1] == b'.'
            && ident_start(self.raw[1]))
        .then(|| ascii(&self.raw[1..self.raw.len() - 1]))
    }
    pub fn as_bool(&self) -> Option<bool> {
        match self.raw {
            b".T." => Some(true),
            b".F." => Some(false),
            _ => None,
        }
    }
    pub fn as_aggregate(&self) -> Option<Aggregate<'a>> {
        (self.raw.first() == Some(&b'(')).then(|| Aggregate {
            inner: &self.raw[1..self.raw.len() - 1],
            offset: self.offset + 1,
        })
    }
    pub fn as_typed(&self) -> Option<Component<'a>> {
        let first = *self.raw.first()?;
        if !ident_start(first) && first != b'!' {
            return None;
        }
        let mut name_end = usize::from(first == b'!');
        while self.raw.get(name_end).is_some_and(|b| ident_continue(*b)) {
            name_end += 1;
        }
        // Comments may contain '('; locate the actual opener after the name.
        let open = skip_space(self.raw, name_end);
        Some(Component {
            name: ascii(&self.raw[..name_end]),
            parameters: Aggregate {
                inner: &self.raw[open + 1..self.raw.len() - 1],
                offset: self.offset + open + 1,
            },
        })
    }
    pub fn as_string(&self) -> Option<Result<Cow<'a, str>, StringError>> {
        (self.raw.first() == Some(&b'\''))
            .then(|| decode_string(&self.raw[1..self.raw.len() - 1], self.offset + 1))
    }
    /// Binary payload remains hexadecimal as written; the first digit is the
    /// unused bit count (0..3) specified by the STEP binary encoding.
    pub fn as_binary(&self) -> Option<(u8, &'a [u8])> {
        (self.raw.first() == Some(&b'"'))
            .then(|| (self.raw[1] - b'0', &self.raw[2..self.raw.len() - 1]))
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StringError {
    pub offset: usize,
    pub message: &'static str,
}
impl fmt::Display for StringError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "STEP string at byte {}: {}", self.offset, self.message)
    }
}
impl std::error::Error for StringError {}

fn decode_string<'a>(s: &'a [u8], offset: usize) -> Result<Cow<'a, str>, StringError> {
    let fail = |at, message| StringError {
        offset: offset + at,
        message,
    };
    if !s.contains(&b'\'') && !s.contains(&b'\\') {
        return std::str::from_utf8(s)
            .map(Cow::Borrowed)
            .map_err(|e| fail(e.valid_up_to(), "invalid UTF-8; use STEP character escapes"));
    }
    let mut out = String::with_capacity(s.len());
    let mut i = 0;
    while i < s.len() {
        match s[i] {
            b'\'' if s.get(i + 1) == Some(&b'\'') => {
                out.push('\'');
                i += 2;
            }
            b'\\' if s.get(i + 1) == Some(&b'\\') => {
                out.push('\\');
                i += 2;
            }
            b'\\' if s.get(i..i + 4) == Some(b"\\PA\\") => {
                i += 4;
            }
            b'\\' if s.get(i..i + 2) == Some(b"\\P") => {
                return Err(fail(i, "non-Latin-1 STEP alphabet is not decoded"))
            }
            b'\\' if s.get(i..i + 3) == Some(b"\\S\\") => {
                let ch = *s.get(i + 3).ok_or_else(|| fail(i, "truncated S escape"))?;
                if !(32..=126).contains(&ch) {
                    return Err(fail(i, "invalid S escape"));
                }
                out.push(char::from(ch + 128));
                i += 4;
            }
            b'\\' if s.get(i..i + 3) == Some(b"\\X\\") => {
                let digits = s
                    .get(i + 3..i + 5)
                    .ok_or_else(|| fail(i, "truncated X escape"))?;
                let n = hex(digits).ok_or_else(|| fail(i, "invalid X escape"))?;
                out.push(char::from(n as u8));
                i += 5;
            }
            b'\\' if s.get(i..i + 4) == Some(b"\\X2\\") || s.get(i..i + 4) == Some(b"\\X4\\") => {
                let width = if s[i + 2] == b'2' { 4 } else { 8 };
                let begin = i + 4;
                let mut end = begin;
                while s.get(end..end + 4) != Some(b"\\X0\\") {
                    if end >= s.len() {
                        return Err(fail(i, "unterminated Unicode escape"));
                    }
                    end += 1;
                }
                if (end - begin) % width != 0 {
                    return Err(fail(begin, "incomplete Unicode code unit"));
                }
                if width == 4 {
                    let mut units = Vec::with_capacity((end - begin) / 4);
                    for (n, digits) in s[begin..end].chunks_exact(4).enumerate() {
                        units.push(
                            hex(digits).ok_or_else(|| fail(begin + n * 4, "invalid Unicode hex"))?
                                as u16,
                        );
                    }
                    for ch in char::decode_utf16(units) {
                        out.push(ch.map_err(|_| fail(begin, "invalid UTF-16 surrogate pair"))?);
                    }
                } else {
                    for (n, digits) in s[begin..end].chunks_exact(8).enumerate() {
                        let cp = hex(digits)
                            .ok_or_else(|| fail(begin + n * 8, "invalid Unicode hex"))?;
                        out.push(
                            char::from_u32(cp)
                                .ok_or_else(|| fail(begin + n * 8, "invalid Unicode scalar"))?,
                        );
                    }
                }
                i = end + 4;
            }
            b'\\' => return Err(fail(i, "unsupported or malformed STEP escape")),
            b'\'' => return Err(fail(i, "unpaired quote")),
            _ => {
                let begin = i;
                while i < s.len() && s[i] != b'\\' && s[i] != b'\'' {
                    i += 1;
                }
                out.push_str(
                    std::str::from_utf8(&s[begin..i])
                        .map_err(|e| fail(begin + e.valid_up_to(), "invalid UTF-8"))?,
                );
            }
        }
    }
    Ok(Cow::Owned(out))
}
fn hex(s: &[u8]) -> Option<u32> {
    s.iter().try_fold(0u32, |a, &b| {
        a.checked_mul(16)?.checked_add((b as char).to_digit(16)?)
    })
}

struct Parser<'a> {
    input: &'a [u8],
    pos: usize,
    limits: Limits,
    record_start: Option<usize>,
    references: usize,
    max_reference: u64,
    max_depth: usize,
}
impl<'a> Parser<'a> {
    fn new(input: &'a [u8], limits: Limits) -> Self {
        Self {
            input,
            pos: 0,
            limits,
            record_start: None,
            references: 0,
            max_reference: 0,
            max_depth: 0,
        }
    }
    fn error<T>(&self, kind: ErrorKind) -> Result<T, ParseError> {
        Err(ParseError {
            offset: self.pos,
            kind,
        })
    }
    fn peek(&self) -> Option<u8> {
        self.input.get(self.pos).copied()
    }
    fn start_record(&mut self) {
        self.record_start = Some(self.pos);
    }
    fn check_record(&self) -> Result<(), ParseError> {
        if self
            .record_start
            .is_some_and(|s| self.pos - s > self.limits.max_record_bytes)
        {
            self.error(ErrorKind::Limit("record bytes"))
        } else {
            Ok(())
        }
    }
    fn end_record(&mut self) -> Result<(), ParseError> {
        self.check_record()?;
        self.record_start = None;
        Ok(())
    }
    fn space(&mut self) -> Result<(), ParseError> {
        loop {
            while self.peek().is_some_and(|b| b.is_ascii_whitespace()) {
                self.pos += 1;
            }
            if self.input.get(self.pos..self.pos + 2) != Some(b"/*") {
                return self.check_record();
            }
            let start = self.pos;
            self.pos += 2;
            while self.input.get(self.pos..self.pos + 2) != Some(b"*/") {
                if self.pos >= self.input.len() {
                    return Err(ParseError {
                        offset: start,
                        kind: ErrorKind::Unterminated("comment"),
                    });
                }
                self.pos += 1;
            }
            self.pos += 2;
        }
    }
    fn word_at(&self, word: &[u8]) -> bool {
        self.input.get(self.pos..self.pos + word.len()) == Some(word)
            && !self
                .input
                .get(self.pos + word.len())
                .is_some_and(|b| ident_continue(*b) || *b == b'-')
    }
    fn expect_word(&mut self, word: &'static [u8]) -> Result<(), ParseError> {
        self.space()?;
        if !self.word_at(word) {
            return self.error(ErrorKind::Unexpected(ascii(word)));
        }
        self.pos += word.len();
        Ok(())
    }
    fn expect(&mut self, b: u8) -> Result<(), ParseError> {
        self.space()?;
        if self.peek() != Some(b) {
            return self.error(ErrorKind::Unexpected(match b {
                b';' => "';'",
                b'(' => "'('",
                b')' => "')'",
                b'=' => "'='",
                b',' => "','",
                _ => "delimiter",
            }));
        }
        self.pos += 1;
        self.check_record()
    }
    fn identifier(&mut self) -> Result<&'a [u8], ParseError> {
        self.space()?;
        let start = self.pos;
        if self.peek() == Some(b'!') {
            self.pos += 1;
        }
        if !self.peek().is_some_and(ident_start) {
            return self.error(ErrorKind::Unexpected("identifier"));
        }
        self.pos += 1;
        while self.peek().is_some_and(ident_continue) {
            self.pos += 1;
        }
        self.check_record()?;
        Ok(&self.input[start..self.pos])
    }
    fn reference(&mut self, count: bool) -> Result<u64, ParseError> {
        self.space()?;
        if self.peek() != Some(b'#') {
            return self.error(ErrorKind::Unexpected("instance reference '#'"));
        }
        self.pos += 1;
        let start = self.pos;
        let mut n = 0u64;
        while let Some(b @ b'0'..=b'9') = self.peek() {
            n = n
                .checked_mul(10)
                .and_then(|v| v.checked_add(u64::from(b - b'0')))
                .ok_or(ParseError {
                    offset: self.pos,
                    kind: ErrorKind::InvalidId,
                })?;
            self.pos += 1;
        }
        if self.pos == start || n == 0 {
            return self.error(ErrorKind::InvalidId);
        }
        if count {
            self.references += 1;
            self.max_reference = self.max_reference.max(n);
        }
        Ok(n)
    }
    fn aggregate(&mut self, depth: usize) -> Result<usize, ParseError> {
        if depth > self.limits.max_depth {
            return self.error(ErrorKind::Limit("nesting depth"));
        }
        self.max_depth = self.max_depth.max(depth);
        self.expect(b'(')?;
        self.space()?;
        if self.peek() == Some(b')') {
            self.pos += 1;
            return Ok(0);
        }
        let mut count = 0;
        loop {
            if count >= self.limits.max_aggregate_values {
                return self.error(ErrorKind::Limit("aggregate values"));
            }
            self.value(depth)?;
            count += 1;
            self.space()?;
            match self.peek() {
                Some(b')') => {
                    self.pos += 1;
                    return Ok(count);
                }
                Some(b',') => {
                    self.pos += 1;
                }
                None => return self.error(ErrorKind::Unterminated("aggregate")),
                _ => return self.error(ErrorKind::Unexpected("',' or ')'")),
            }
        }
    }
    fn value(&mut self, depth: usize) -> Result<(), ParseError> {
        self.space()?;
        match self.peek() {
            Some(b'$' | b'*') => {
                self.pos += 1;
            }
            Some(b'#') => {
                self.reference(true)?;
            }
            Some(b'(') => {
                self.aggregate(depth + 1)?;
            }
            Some(b'\'') => self.string()?,
            Some(b'"') => self.binary()?,
            Some(b'.')
                if self
                    .input
                    .get(self.pos + 1)
                    .is_some_and(|b| ident_start(*b)) =>
            {
                self.pos += 1;
                // No whitespace or comments inside enumeration tokens.
                self.pos += 1;
                while self.peek().is_some_and(ident_continue) {
                    self.pos += 1;
                }
                if self.peek() != Some(b'.') {
                    return self.error(ErrorKind::Unexpected("closing '.' in enumeration"));
                }
                self.pos += 1;
            }
            Some(b'+' | b'-' | b'.' | b'0'..=b'9') => self.number()?,
            Some(b) if ident_start(b) || b == b'!' => {
                self.identifier()?;
                if self.aggregate(depth + 1)? != 1 {
                    return self.error(ErrorKind::Unexpected(
                        "exactly one parameter in typed value",
                    ));
                }
            }
            None => return self.error(ErrorKind::Unterminated("parameter")),
            _ => return self.error(ErrorKind::Unexpected("parameter")),
        }
        self.check_record()
    }
    fn number(&mut self) -> Result<(), ParseError> {
        if matches!(self.peek(), Some(b'+' | b'-')) {
            self.pos += 1;
        }
        let mut digits = 0;
        while self.peek().is_some_and(|b| b.is_ascii_digit()) {
            digits += 1;
            self.pos += 1;
        }
        if self.peek() == Some(b'.') {
            self.pos += 1;
            while self.peek().is_some_and(|b| b.is_ascii_digit()) {
                digits += 1;
                self.pos += 1;
            }
        }
        if digits == 0 {
            return self.error(ErrorKind::InvalidNumber);
        }
        if matches!(self.peek(), Some(b'E' | b'e' | b'D' | b'd')) {
            self.pos += 1;
            if matches!(self.peek(), Some(b'+' | b'-')) {
                self.pos += 1;
            }
            let begin = self.pos;
            while self.peek().is_some_and(|b| b.is_ascii_digit()) {
                self.pos += 1;
            }
            if self.pos == begin {
                return self.error(ErrorKind::InvalidNumber);
            }
        }
        Ok(())
    }
    fn string(&mut self) -> Result<(), ParseError> {
        let start = self.pos;
        self.pos += 1;
        loop {
            if self.pos - start > self.limits.max_string_bytes {
                return self.error(ErrorKind::Limit("string bytes"));
            }
            match self.peek() {
                Some(b'\'') => {
                    self.pos += 1;
                    if self.peek() == Some(b'\'') {
                        self.pos += 1;
                    } else {
                        return Ok(());
                    }
                }
                Some(0) => return self.error(ErrorKind::Unexpected("non-NUL string byte")),
                Some(_) => self.pos += 1,
                None => {
                    return Err(ParseError {
                        offset: start,
                        kind: ErrorKind::Unterminated("string"),
                    })
                }
            }
        }
    }
    fn binary(&mut self) -> Result<(), ParseError> {
        self.pos += 1;
        if !matches!(self.peek(), Some(b'0'..=b'3')) {
            return self.error(ErrorKind::Unexpected("binary unused-bits digit 0..3"));
        }
        self.pos += 1;
        let begin = self.pos;
        while self.peek().is_some_and(|b| b.is_ascii_hexdigit()) {
            self.pos += 1;
        }
        if self.pos - begin > self.limits.max_string_bytes {
            return self.error(ErrorKind::Limit("binary bytes"));
        }
        if self.peek() != Some(b'"') {
            return self.error(ErrorKind::Unexpected("closing binary quote"));
        }
        self.pos += 1;
        Ok(())
    }
}

fn ident_start(b: u8) -> bool {
    b.is_ascii_alphabetic() || b == b'_'
}
fn ident_continue(b: u8) -> bool {
    ident_start(b) || b.is_ascii_digit()
}
fn ascii(s: &[u8]) -> &str {
    std::str::from_utf8(s).expect("validated ASCII identifier")
}

// The functions below operate only on slices already accepted by Parser. Their
// loops nevertheless stay bounded by the slice, so bugs fail closed, not OOB.
fn skip_space(s: &[u8], mut i: usize) -> usize {
    loop {
        while s.get(i).is_some_and(|b| b.is_ascii_whitespace()) {
            i += 1;
        }
        if s.get(i..i.saturating_add(2)) != Some(b"/*") {
            return i.min(s.len());
        }
        i += 2;
        while i < s.len() && s.get(i..i + 2) != Some(b"*/") {
            i += 1;
        }
        i = (i + 2).min(s.len());
    }
}
// Parser accepts only contiguous reference, number and enumeration tokens.
// Their first byte selects this scan; none contains whitespace, a comment or
// an aggregate delimiter. Leave trailing comments/space for Values::next's
// unchanged skip_space call, preserving the exact borrowed scalar slice.
fn scalar_end(s: &[u8], mut i: usize) -> usize {
    while let Some(&b) = s.get(i) {
        if b.is_ascii_whitespace() || matches!(b, b',' | b')' | b'/') {
            break;
        }
        i += 1;
    }
    i
}
fn value_end(s: &[u8], mut i: usize) -> usize {
    let mut depth = 0usize;
    let mut last = i;
    while i < s.len() {
        match s[i] {
            b'\'' | b'"' => {
                let quote = s[i];
                i += 1;
                while i < s.len() {
                    if s[i] == quote {
                        i += 1;
                        if quote == b'\'' && s.get(i) == Some(&quote) {
                            i += 1;
                        } else {
                            break;
                        }
                    } else {
                        i += 1;
                    }
                }
                last = i;
            }
            b'/' if s.get(i + 1) == Some(&b'*') => {
                i = skip_space(s, i);
            }
            b'(' => {
                depth += 1;
                i += 1;
                last = i;
            }
            b')' if depth > 0 => {
                depth -= 1;
                i += 1;
                last = i;
                if depth == 0 {
                    return i;
                }
            }
            b',' | b')' if depth == 0 => return last,
            b if b.is_ascii_whitespace() => {
                i += 1;
            }
            _ => {
                i += 1;
                last = i;
            }
        }
    }
    last
}

#[path = "part21_source.rs"]
pub(crate) mod source;
