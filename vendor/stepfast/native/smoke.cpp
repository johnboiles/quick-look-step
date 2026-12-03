// Minimal ABI smoke runner. The Rust CLI is the supported user interface.
#include "stepfast.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>

int main(int argc, char** argv) {
    if (argc < 2) { std::fprintf(stderr, "usage: smoke model.step [max_triangles]\n"); return 64; }
    SfConfig config{0.1, 0.3, 20'000'000, 20'000'000, 1, 2, 1, 0};
    if (argc > 2) config.max_triangles = std::strtoull(argv[2], nullptr, 10);
    SfModel* model = sf_load(argv[1], &config);
    SfData data{};
    if (!model || !sf_get_data(model, &data)) { sf_free(model); return 70; }
    std::fprintf(stderr, "%s", data.diagnostics);
    const auto& s = data.stats;
    std::printf("{\"status\":%u,\"entities\":%llu,\"roots\":%llu,\"roots_transferred\":%llu,"
                "\"faces\":%llu,\"unique_faces\":%llu,\"meshed\":%llu,\"failed\":%llu,"
                "\"vertices\":%llu,\"triangles\":%llu,\"colored_vertices\":%llu,"
                "\"read_ms\":%.3f,\"transfer_ms\":%.3f,\"mesh_ms\":%.3f,\"extract_ms\":%.3f,"
                "\"bbox_min\":[%.9g,%.9g,%.9g],\"bbox_max\":[%.9g,%.9g,%.9g],"
                "\"area\":%.9g,\"volume\":%.9g}\n",
                s.status, (unsigned long long)s.entities, (unsigned long long)s.roots_total,
                (unsigned long long)s.roots_transferred, (unsigned long long)s.faces_total,
                (unsigned long long)s.faces_unique, (unsigned long long)s.faces_meshed,
                (unsigned long long)s.faces_failed, (unsigned long long)s.vertices,
                (unsigned long long)s.triangles, (unsigned long long)s.colored_vertices,
                s.read_ms, s.transfer_ms, s.mesh_ms, s.extract_ms,
                s.bbox_min[0], s.bbox_min[1], s.bbox_min[2],
                s.bbox_max[0], s.bbox_max[1], s.bbox_max[2], s.surface_area, s.volume);
    int result = s.status == 2 ? 1 : 0;
    for (uint64_t i = 0; i < s.vertices * 3; ++i)
        if (!std::isfinite(data.positions[i]) || !std::isfinite(data.normals[i])) result = 2;
    for (uint64_t i = 0; i < s.triangles * 3; ++i)
        if (data.indices[i] >= s.vertices) result = 2;
    sf_free(model);
    return result;
}
