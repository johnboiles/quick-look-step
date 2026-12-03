//! Compact STEP-to-mesh interface. All Rust code except the optional OCCT FFI
//! boundary is safe Rust. Geometry support is reported, never silently assumed.
pub mod mesh;
pub mod part21;
pub mod export;
pub mod atomic_output;
pub mod fast_planar;
pub mod fast_analytic;
pub mod fast_cylinder;
pub mod fast_rounded_prism;
pub mod fast_cone;
pub mod fast_apex;
pub mod fast_tube;
pub mod fast_bezier;
pub mod surface_report;
pub mod stored_mesh;
mod revolution;
pub mod assembly;
mod assembly_properties;
mod composition_precision;
#[cfg(feature = "browser")]
pub mod browser;
pub mod import;
pub mod threemf;
mod fcstd_archive;
pub mod fcstd;
pub mod cache;
#[cfg(feature = "occt")]
pub mod occt;

#[cfg(feature = "occt")]
pub mod provider_identity;
