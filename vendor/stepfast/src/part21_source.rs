//! Internal read-only scoped source experiment. Public StepFile is unchanged.
#![forbid(unsafe_code)]
use super::*;
use std::collections::BTreeSet;

pub(crate) trait EntitySource<'a> {
    fn entity(&self, id: u64) -> Option<Entity<'a>>;
    fn entities(&self) -> impl ExactSizeIterator<Item = Entity<'a>> + DoubleEndedIterator + '_;
    fn type_histogram(&self) -> &BTreeMap<&'a str, usize>;
    fn complex_type_names(&self) -> &[&'a str];
    fn validate_references(&self) -> Result<(), MissingReference>;
}
impl<'a> EntitySource<'a> for StepFile<'a> {
    fn entity(&self, id: u64) -> Option<Entity<'a>> { StepFile::entity(self, id) }
    fn entities(&self) -> impl ExactSizeIterator<Item=Entity<'a>> + DoubleEndedIterator + '_ { StepFile::entities(self) }
    fn type_histogram(&self) -> &BTreeMap<&'a str,usize> { StepFile::type_histogram(self) }
    fn complex_type_names(&self) -> &[&'a str] { StepFile::complex_type_names(self) }
    fn validate_references(&self) -> Result<(),MissingReference> { StepFile::validate_references(self) }
}

/// This view never owns/copies the original STEP text and cannot resolve an
/// entity outside its selected closure. Offsets describe the exact virtual
/// serialization retained as the comparison/fallback path, not physical slices.
pub(crate) struct ScopedBody<'a> {
    entities: Vec<Entity<'a>>,
    types: BTreeMap<&'a str,usize>,
    complex: Vec<&'a str>,
    references: OnceLock<Result<(),MissingReference>>,
    pub(crate) virtual_bytes: usize,
}
impl<'a> ScopedBody<'a> {
    /// None means use the original serializer+parser; no relaxed limit/errors.
    /// `overlay` itself must be parsed using Limits::default by the caller.
    pub(crate) fn new(parent: &StepFile<'a>, ids: &[u64], overlay: &StepFile<'a>, header_bytes: usize, trailer_bytes: usize, include_styles: bool) -> Option<Self> {
        let limits=Limits::default();
        if ids.len()>limits.max_entities || parent.stats().max_depth>limits.max_depth || ids.windows(2).any(|p| p[0]>=p[1]) { return None; }
        let source_max=parent.entities().next_back().map(|e|e.id).unwrap_or(0);
        if overlay.entities().any(|e| e.id<=source_max && ids.binary_search(&e.id).is_err()) { return None; }
        let extra_count=if include_styles {overlay.entities().filter(|e|e.id>source_max).count()} else {0};
        let count=ids.len().checked_add(extra_count)?;
        if count>limits.max_entities {return None;}
        // A full record's byte length bounds each contained string/binary,
        // aggregate element count and complex component count. This deliberately
        // conservative gate retains the old parser for large records.
        let record_bound=limits.max_record_bytes.min(limits.max_string_bytes).min(limits.max_aggregate_values);
        let mut entities=Vec::new();
        entities.try_reserve_exact(count).ok()?;
        let mut offset=header_bytes;
        let mut types=BTreeMap::new();
        let mut complex=BTreeSet::new();
        let mut push=|entity:Entity<'a>|->Option<()> {
            if entity.raw.len()>record_bound { return None; }
            let body_offset=offset.checked_add(entity.body_offset.checked_sub(entity.offset)?)?;
            let params=entity.parameters.map(|p| Aggregate {inner:p.inner,offset:body_offset});
            let rebased=Entity {offset,body_offset,parameters:params,..entity};
            offset=offset.checked_add(entity.raw.len())?.checked_add(1)?;
            for component in entity.components() {
                *types.entry(component.name).or_insert(0)+=1;
                if entity.is_complex() {complex.insert(component.name);}
            }
            entities.push(rebased);
            Some(())
        };
        for &id in ids {
            let original=parent.entity(id)?;
            push(overlay.entity(id).unwrap_or(original))?;
        }
        if include_styles {
            for entity in overlay.entities().filter(|e|e.id>source_max) {push(entity)?;}
        }
        let virtual_bytes=offset.checked_add(trailer_bytes)?;
        if virtual_bytes>limits.max_file_bytes || virtual_bytes>u32::MAX as usize {return None;}
        Some(Self {entities,types,complex:complex.into_iter().collect(),references:OnceLock::new(),virtual_bytes})
    }
}
impl<'a> EntitySource<'a> for ScopedBody<'a> {
    fn entity(&self,id:u64)->Option<Entity<'a>> {
        if let Some(i)=id.checked_sub(1).and_then(|i|usize::try_from(i).ok()) {
            if let Some(&e)=self.entities.get(i).filter(|e|e.id==id){return Some(e);}
        }
        let first=self.entities.first()?.id;
        if let Some(i)=id.checked_sub(first).and_then(|i|usize::try_from(i).ok()) {
            if let Some(&e)=self.entities.get(i).filter(|e|e.id==id){return Some(e);}
        }
        self.entities.binary_search_by_key(&id,|e|e.id).ok().map(|i|self.entities[i])
    }
    fn entities(&self)->impl ExactSizeIterator<Item=Entity<'a>>+DoubleEndedIterator+'_ {self.entities.iter().copied()}
    fn type_histogram(&self)->&BTreeMap<&'a str,usize>{&self.types}
    fn complex_type_names(&self)->&[&'a str]{&self.complex}
    fn validate_references(&self)->Result<(),MissingReference>{
        *self.references.get_or_init(|| {
            for entity in self.entities() {
                for reference in entity.references() {
                    if self.entity(reference.id).is_none(){return Err(MissingReference {entity_id:entity.id,reference});}
                }
            }
            Ok(())
        })
    }
}
