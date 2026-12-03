//! Narrow accounting for descriptive product material and SI density metadata.
//! These properties do not alter geometry units, rendered materials or textures.
#![forbid(unsafe_code)]

use crate::fast_planar::{length_scale, FastPathError};
use crate::part21::{Entity, StepFile, Value};
use crate::revolution::{length_uncertainty, require_radians};
use std::borrow::Cow;
use std::collections::{BTreeMap, HashSet};

fn unsupported(message: impl Into<String>) -> FastPathError {
    FastPathError::Unsupported(format!("product properties: {}", message.into()))
}
fn entity<'a>(file: &StepFile<'a>, id: u64) -> Result<Entity<'a>, FastPathError> {
    file.entity(id)
        .ok_or_else(|| unsupported(format!("missing entity #{id}")))
}
fn named<'a, const N: usize>(
    file: &StepFile<'a>,
    id: u64,
    name: &str,
) -> Result<[Value<'a>; N], FastPathError> {
    let e = entity(file, id)?;
    if e.type_name() != Some(name) {
        return Err(unsupported(format!("#{id} requires simple {name}")));
    }
    e.parameters()
        .and_then(|p| p.array())
        .ok_or_else(|| unsupported(format!("#{id} {name} requires {N} fields")))
}
fn reference(value: Value<'_>) -> Result<u64, FastPathError> {
    value
        .as_reference()
        .ok_or_else(|| unsupported("expected reference"))
}
fn text<'a>(value: Value<'a>) -> Result<Cow<'a, str>, FastPathError> {
    value
        .as_string()
        .ok_or_else(|| unsupported("expected string"))?
        .map_err(|error| unsupported(error.to_string()))
}
fn one(value: Value<'_>) -> Result<u64, FastPathError> {
    let [item] = value
        .as_aggregate()
        .and_then(|p| p.array::<1>())
        .ok_or_else(|| unsupported("requires exactly one representation item"))?;
    reference(item)
}

fn exact_si_unit(
    file: &StepFile<'_>,
    id: u64,
    kind: &str,
    prefix: Option<&str>,
    unit_name: &str,
) -> Result<(), FastPathError> {
    let mut seen = HashSet::new();
    for c in entity(file, id)?.components() {
        if !seen.insert(c.name) {
            return Err(unsupported("repeated unit component"));
        }
        let valid = match c.name {
            name if name == kind => c.parameters.is_empty(),
            "NAMED_UNIT" => c
                .parameters
                .array::<1>()
                .is_some_and(|[dimensions]| dimensions.is_derived()),
            "SI_UNIT" => c.parameters.array::<2>().is_some_and(|[p, u]| {
                let prefix_matches = match prefix {
                    Some(expected) => p.as_enum() == Some(expected),
                    None => p.is_omitted(),
                };
                prefix_matches && u.as_enum() == Some(unit_name)
            }),
            _ => false,
        };
        if !valid {
            return Err(unsupported(format!(
                "#{id} requires exact {kind} SI definition"
            )));
        }
    }
    if seen.len() != 3 || !seen.contains(kind) {
        return Err(unsupported(format!("#{id} incomplete SI unit definition")));
    }
    Ok(())
}

// The caller already owns this product's geometry context. Validate it without
// claiming its entities as newly consumed by the nonvisual property graph.
fn validate_context(file: &StepFile<'_>, id: u64) -> Result<(), FastPathError> {
    let scale = length_scale(file, id)?;
    length_uncertainty(file, id, scale)?;
    require_radians(file, id)?;
    let e = entity(file, id)?;
    let mut names = HashSet::new();
    let mut length_units = 0;
    let mut angle_units = 0;
    let mut solid_angle_units = 0;
    for c in e.components() {
        names.insert(c.name); // length_scale already checks unique components.
        match c.name {
            "GEOMETRIC_REPRESENTATION_CONTEXT" => {}
            "REPRESENTATION_CONTEXT" => {
                let [identifier, kind] = c
                    .parameters
                    .array::<2>()
                    .ok_or_else(|| unsupported("representation context arity"))?;
                text(identifier)?;
                text(kind)?;
            }
            "GLOBAL_UNIT_ASSIGNED_CONTEXT" => {
                let [list] = c
                    .parameters
                    .array::<1>()
                    .ok_or_else(|| unsupported("unit context arity"))?;
                let values = list
                    .as_aggregate()
                    .and_then(|p| p.array::<3>())
                    .ok_or_else(|| unsupported("requires length, radian and steradian units"))?;
                let mut unit_ids = HashSet::new();
                for value in values {
                    let unit = reference(value)?;
                    if !unit_ids.insert(unit) {
                        return Err(unsupported("repeated context unit"));
                    }
                    let unit_entity = entity(file, unit)?;
                    if unit_entity.components().any(|c| c.name == "LENGTH_UNIT") {
                        // Exact length-unit schema and conversions checked by length_scale.
                        length_units += 1;
                    } else if unit_entity
                        .components()
                        .any(|c| c.name == "PLANE_ANGLE_UNIT")
                    {
                        // Exact SI radian schema checked by require_radians.
                        angle_units += 1;
                    } else {
                        exact_si_unit(file, unit, "SOLID_ANGLE_UNIT", None, "STERADIAN")?;
                        solid_angle_units += 1;
                    }
                }
            }
            "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT" => {
                let [list] = c
                    .parameters
                    .array::<1>()
                    .ok_or_else(|| unsupported("uncertainty context arity"))?;
                let values = list
                    .as_aggregate()
                    .ok_or_else(|| unsupported("uncertainty list"))?;
                for value in values {
                    let [_, _, name, description] =
                        named::<4>(file, reference(value)?, "UNCERTAINTY_MEASURE_WITH_UNIT")?;
                    text(name)?;
                    text(description)?;
                }
            }
            _ => return Err(unsupported("context component")),
        }
    }
    if !names.contains("REPRESENTATION_CONTEXT")
        || (length_units, angle_units, solid_angle_units) != (1, 1, 1)
    {
        return Err(unsupported("incomplete 3D geometry context"));
    }
    Ok(())
}

fn density(file: &StepFile<'_>, id: u64, consumed: &mut HashSet<u64>) -> Result<(), FastPathError> {
    let [label, value, units] = named::<3>(file, id, "MEASURE_REPRESENTATION_ITEM")?;
    if text(label)? != "density measure" {
        return Err(unsupported("measure item is not a density measure"));
    }
    let typed = value
        .as_typed()
        .filter(|t| t.name == "POSITIVE_RATIO_MEASURE")
        .ok_or_else(|| unsupported("density requires typed positive ratio measure"))?;
    let [amount] = typed
        .parameters
        .array::<1>()
        .ok_or_else(|| unsupported("density measure arity"))?;
    if !amount.as_f64().is_some_and(|amount| amount > 0.) {
        return Err(unsupported("density requires a finite positive amount"));
    }
    let units = reference(units)?;
    let [elements] = named::<1>(file, units, "DERIVED_UNIT")?;
    let elements = elements
        .as_aggregate()
        .and_then(|p| p.array::<2>())
        .ok_or_else(|| unsupported("density requires two SI unit elements"))?;
    let mut mass = false;
    let mut length = false;
    for element in elements {
        let element = reference(element)?;
        let [unit, exponent] = named::<2>(file, element, "DERIVED_UNIT_ELEMENT")?;
        let unit = reference(unit)?;
        match exponent.as_f64() {
            Some(1.) if !mass => {
                exact_si_unit(file, unit, "MASS_UNIT", Some("KILO"), "GRAM")?;
                mass = true;
            }
            Some(-3.) if !length => {
                exact_si_unit(file, unit, "LENGTH_UNIT", None, "METRE")?;
                length = true;
            }
            _ => return Err(unsupported("density requires kg^1 and metre^-3")),
        }
        consumed.extend([element, unit]);
    }
    if !mass || !length {
        return Err(unsupported("incomplete density units"));
    }
    consumed.extend([id, units]);
    Ok(())
}

/// Account for known nonvisual material-name/density property graphs.
///
/// The map binds already-accounted products to their canonical geometry context.
/// Returned entities exclude those product/context boundaries. The count is the
/// number of property-definition-representation roots, not rendered materials.
pub(crate) fn consume(
    file: &StepFile<'_>,
    product_contexts: &BTreeMap<u64, u64>,
) -> Result<(HashSet<u64>, usize), FastPathError> {
    if file
        .complex_type_names()
        .contains(&"PROPERTY_DEFINITION_REPRESENTATION")
    {
        return Err(unsupported("complex property representation"));
    }
    let mut consumed = HashSet::new();
    let mut validated_contexts = HashSet::new();
    let mut count = 0;
    for root in file
        .entities()
        .filter(|e| e.type_name() == Some("PROPERTY_DEFINITION_REPRESENTATION"))
    {
        let [property, representation] =
            named::<2>(file, root.id, "PROPERTY_DEFINITION_REPRESENTATION")?;
        let property = reference(property)?;
        let [kind, role, product] = named::<3>(file, property, "PROPERTY_DEFINITION")?;
        if text(kind)? != "material property" {
            return Err(unsupported("property is not descriptive material metadata"));
        }
        let role = text(role)?;
        let product = reference(product)?;
        let expected_context = *product_contexts
            .get(&product)
            .ok_or_else(|| unsupported("property does not bind a known product"))?;
        let [identifier, description, formation, frame] =
            named::<4>(file, product, "PRODUCT_DEFINITION")?;
        text(identifier)?;
        if !description.is_omitted() {
            text(description)?;
        }
        reference(formation)?;
        reference(frame)?;
        let representation = reference(representation)?;
        let [name, items, context] = named::<3>(file, representation, "REPRESENTATION")?;
        let context = reference(context)?;
        if context != expected_context {
            return Err(unsupported(
                "property representation uses another geometry context",
            ));
        }
        if validated_contexts.insert(context) {
            validate_context(file, context)?;
        }
        let item = one(items)?;
        match (role.as_ref(), text(name)?.as_ref()) {
            ("material name", "material name") => {
                let [name, description] =
                    named::<2>(file, item, "DESCRIPTIVE_REPRESENTATION_ITEM")?;
                text(name)?;
                text(description)?;
                consumed.insert(item);
            }
            ("density of part", "density") => density(file, item, &mut consumed)?,
            _ => return Err(unsupported("unsupported material property role")),
        }
        consumed.extend([root.id, property, representation]);
        count += 1;
    }
    Ok((consumed, count))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::part21::Limits;

    const SOURCE: &[u8] = br#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Ordinary product metadata'),'2;1');
FILE_NAME('material.step','2026-10-01T00:00:00',('STEPfast'),('STEPfast'),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=APPLICATION_CONTEXT('mechanical design');
#2=PRODUCT_CONTEXT('',#1,'mechanical');
#3=PRODUCT('part','part','',(#2));
#4=PRODUCT_DEFINITION_FORMATION('','',#3);
#5=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
#6=PRODUCT_DEFINITION('part','part',#4,#5);
#7=PRODUCT_DEFINITION_SHAPE('',$,#6);
#8=SHAPE_DEFINITION_REPRESENTATION(#7,#9);
#9=SHAPE_REPRESENTATION('',(#10),#14);
#10=AXIS2_PLACEMENT_3D('',#11,#12,#13);
#11=CARTESIAN_POINT('',(0.,0.,0.));
#12=DIRECTION('',(0.,0.,1.));
#13=DIRECTION('',(1.,0.,0.));
#14=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#15,#16,#17)) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#18)) REPRESENTATION_CONTEXT('','3D'));
#15=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
#16=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));
#17=(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT());
#18=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(.01),#15,'distance','model uncertainty');
#20=PROPERTY_DEFINITION_REPRESENTATION(#22,#24);
#21=PROPERTY_DEFINITION_REPRESENTATION(#23,#25);
#22=PROPERTY_DEFINITION('material property','material name',#6);
#23=PROPERTY_DEFINITION('material property','density of part',#6);
#24=REPRESENTATION('material name',(#26),#14);
#25=REPRESENTATION('density',(#27),#14);
#26=DESCRIPTIVE_REPRESENTATION_ITEM('Steel','Steel');
#27=MEASURE_REPRESENTATION_ITEM('density measure',POSITIVE_RATIO_MEASURE(7850.),#28);
#28=DERIVED_UNIT((#30,#29));
#29=DERIVED_UNIT_ELEMENT(#31,1.);
#30=DERIVED_UNIT_ELEMENT(#32,-3.);
#31=(MASS_UNIT() NAMED_UNIT(*) SI_UNIT(.KILO.,.GRAM.));
#32=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.));
ENDSEC;
END-ISO-10303-21;"#;

    #[test]
    fn ordinary_material_and_density_accounting_keeps_geometry_context_owned_by_caller() {
        let file = StepFile::parse(SOURCE, Limits::default()).unwrap();
        file.validate_references().unwrap();
        let before_scale = length_scale(&file, 14).unwrap();
        let (consumed, count) = consume(&file, &BTreeMap::from([(6, 14)])).unwrap();
        assert_eq!(count, 2);
        assert_eq!(consumed, (20..=32).collect());
        assert_eq!(before_scale, 1.);
        assert_eq!(length_scale(&file, 14).unwrap(), before_scale);
        assert!(!consumed.contains(&6) && !consumed.contains(&14));
    }

    #[test]
    fn ordinary_cad_without_properties_consumes_nothing() {
        let file = StepFile::parse(
            include_bytes!("../fixtures/generated/box.step"),
            Limits::default(),
        )
        .unwrap();
        let (consumed, count) = consume(&file, &BTreeMap::new()).unwrap();
        assert!(consumed.is_empty());
        assert_eq!(count, 0);
    }
}
