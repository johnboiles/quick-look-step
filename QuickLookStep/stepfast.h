#ifndef QUICKLOOK_STEPFAST_H
#define QUICKLOOK_STEPFAST_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* ABI 1. Arrays and strings are borrowed from an immutable owned model and stay
 * valid until qlsf_free. The caller must copy them before freeing the model.
 * Positions are local millimetres; world = origin + position. Bounds are world
 * millimetres. Normals are directions; colors are sRGB RGBA (straight alpha).
 * Input pointers must be valid/aligned for the documented types; string inputs
 * must be NUL-terminated UTF-8. Null inputs are handled as described below.
 * Do not free a model concurrently with a read, or call qlsf_free twice.
 */
typedef struct QLSFModel QLSFModel;
typedef struct {
    float position[3];
    float normal[3];
    float color[4];
} QLSFVertex;

typedef struct {
    double linear_deflection;
    double angular_deflection;
    uint64_t max_file_bytes;
    uint64_t max_vertices;
    uint64_t max_triangles;
    uint32_t max_threads;
    uint32_t reserved; /* zero */
} QLSFConfig;

typedef struct {
    const QLSFVertex *vertices;
    const uint32_t *indices;
    uint64_t vertex_count;
    uint64_t index_count; /* three indices per triangle */
    double origin[3];
    double bounds_min[3];
    double bounds_max[3];
    /* B-rep face counts; zero for authored stored triangulations. */
    uint64_t faces_total;
    uint64_t faces_meshed;
    uint64_t solids; /* zero for 3MF: solid topology is not certified */
    const char *backend;
    const char *diagnostics;
    const char *error;
    /* 0 complete; 1 usable partial FCStd preview; 2 failed (no arrays).
     * Status 1 may mean incomplete geometry OR approximate appearance. Consult
     * qlsf_metadata_json; never infer coverage solely from the face counts.
     * Callers without visible partial-preview reporting must reject status 1.
     * error contains an actionable description for status 1 and status 2. */
    uint32_t status;
    uint32_t reserved;
} QLSFView;

uint32_t qlsf_abi_version(void);
/* Defaults: .1 mm, .3 radians, 256 MiB, 8M vertices, 12M triangles, 4 workers.
 * Returns 0 only for a null output or a caught Rust unwind. */
int32_t qlsf_default_config(QLSFConfig *output);
/* Null config selects defaults. Null bridge path disables native fallback.
 * .3mf (case-insensitive extension) selects the portable 3MF importer, ignores
 * bridge, and caps both compressed package and model XML with max_file_bytes.
 * Authored triangles are not retessellated by the deflection settings. Coverage,
 * units, instance counts and packing displacement are retained in diagnostics.
 * .fcstd (case-insensitive) selects saved-state archive import and requires an
 * explicit bridge supporting sf_load_brep_memory. It does not run Python or
 * FreeCAD, recompute a document, or use a saved thumbnail as model geometry.
 * max_file_bytes bounds the checked compressed archive extent; the importer
 * additionally applies its own archive/XML/BREP limits. Mesh limits and
 * deflections apply to BREP tessellation. Partial arrays require status-1-aware
 * callers; source omissions and appearance limitations remain distinct in JSON.
 * For STEP, bridge must be an absolute path to the trusted bundled provider.
 * The first canonical provider path is fixed for this process; different later
 * paths fail explicitly. No process environment variable is changed.
 * Returns an owned success/error handle; null indicates a caught exceptional
 * boundary failure. Rust unwinds are caught; aborts/native faults are not.
 */
QLSFModel *qlsf_load_file(const char *utf8_path, const char *absolute_bridge_path,
                         const QLSFConfig *config);
/* Returns 1 for a valid model, including an error model; inspect view.status.
 * Returns 0 for null arguments or a caught Rust unwind. */
int32_t qlsf_get_view(const QLSFModel *model, QLSFView *output);
/* Additive ABI-1 function; QLSFView layout is unchanged. Returns borrowed UTF-8
 * JSON until qlsf_free; null for a null model or caught exceptional failure.
 * FCStd reports preserve status, geometry_status, appearance, warnings, native
 * diagnostics, coverage and object outcomes, including failed imports. An
 * ffi_error field identifies a post-import mesh validation failure; view.status
 * remains authoritative for whether arrays can be used. Formats/pre-import
 * failures without a structured report return {}. Copy before freeing. */
const char *qlsf_metadata_json(const QLSFModel *model);
/* Null is a no-op. Frees the owner; never reconstructs a Vec from array counts. */
void qlsf_free(QLSFModel *model);

#ifdef __cplusplus
}
#endif
#endif
