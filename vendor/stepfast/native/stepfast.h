#ifndef STEPFAST_NATIVE_H
#define STEPFAST_NATIVE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* ABI v2. Ownership: sf_load / sf_load_memory / sf_load_brep_memory return an owner,
 * including failures.
 * sf_get_data borrows arrays/text until sf_free. Never free borrowed pointers.
 * A null owner means allocation failed. Status: 0 complete, 1 partial, 2 failed.
 * Positions and deflection use millimetres; angles use radians.
 * Calls are serialized, but OCCT is not a memory-safe parser. Exception guards
 * cannot recover from kernel signals, aborts or memory corruption. Prevalidate
 * syntax/references and isolate untrusted input in a resource-limited process.
 * Output caps do not hard-bound the kernel's intermediate allocations. */
typedef struct SfModel SfModel;
typedef struct {
    double linear_deflection;
    double angular_deflection;
    uint64_t max_vertices;
    uint64_t max_triangles;
    uint32_t parallel;
    uint32_t max_threads;
    uint32_t compute_properties;
    uint32_t reserved;
} SfConfig;
typedef struct {
    double read_ms, transfer_ms, mesh_ms, extract_ms, properties_ms;
    double bbox_min[3], bbox_max[3];
    double surface_area, volume;
    uint64_t entities, roots_total, roots_transferred;
    uint64_t shapes, solids, faces_total, faces_unique, faces_meshed, faces_failed;
    uint64_t vertices, triangles, colored_vertices;
    uint64_t load_warnings, load_errors, transfer_warnings, transfer_errors;
    uint64_t diagnostic_count;
    uint32_t status;
    uint32_t reserved;
} SfStats;
typedef struct {
    const double *positions; /* 3 * stats.vertices */
    const float *normals;    /* 3 * stats.vertices */
    const float *colors;     /* 4 * stats.vertices, sRGB RGBA (alpha linear) */
    const uint32_t *indices; /* 3 * stats.triangles */
    const char *diagnostics; /* UTF-8-ish OCCT diagnostics, newline separated */
    SfStats stats;
} SfData;

SfModel *sf_load(const char *path, const SfConfig *config);
/* Preferred: imports the checked immutable bytes without reopening a path.
 * bytes must remain valid until return; label is only a diagnostic identifier.
 * Maximum input is 1 GiB. External STEP file references are rejected. */
SfModel *sf_load_memory(const uint8_t *bytes, uint64_t length, const char *label, const SfConfig *config);
/* Optional additive ABI v2 capability: read a saved ASCII OCCT BREP shape.
 * Maximum input is 1 GiB; bytes remain valid until return. Coordinates are
 * interpreted as millimetres without rescaling. Saved topology locations and
 * orientations are preserved. No FreeCAD recomputation, visibility filtering,
 * or colors are provided; callers apply document presentation separately.
 * Older ABI v2 providers may omit this symbol without affecting STEP loading. */
SfModel *sf_load_brep_memory(const uint8_t *bytes, uint64_t length, const char *label, const SfConfig *config);
int sf_get_data(const SfModel *model, SfData *out_data);
void sf_free(SfModel *model);
const char *sf_backend_version(void);
uint32_t sf_abi_version(void);
uint64_t sf_config_size(void);
uint64_t sf_stats_size(void);

#ifdef __cplusplus
}
#endif
#endif
