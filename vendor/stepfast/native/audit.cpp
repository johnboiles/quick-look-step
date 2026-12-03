// Sanitizer/lifecycle/geometry audit for the bridge, independent of Rust.
#include "stepfast.h"
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using Model = std::unique_ptr<SfModel, decltype(&sf_free)>;
static SfConfig config{0.1, 0.3, 1'000'000, 2'000'000, 1, 2, 1, 0};

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void check_mesh(const SfData& data) {
    const auto& s = data.stats;
    require(s.vertices > 0 && s.triangles > 0, "Empty successful mesh");
    require(s.faces_meshed + s.faces_failed == s.faces_total, "Face accounting mismatch");
    for (uint64_t v = 0; v < s.vertices; ++v) {
        double norm2 = 0;
        for (int a = 0; a < 3; ++a) {
            require(std::isfinite(data.positions[3*v+a]), "Nonfinite position");
            const double normal = data.normals[3*v+a];
            require(std::isfinite(normal), "Nonfinite normal");
            norm2 += normal * normal;
        }
        require(std::abs(norm2 - 1.0) < 1e-4, "Non-unit normal");
        for (int c = 0; c < 4; ++c)
            require(std::isfinite(data.colors[4*v+c]) && data.colors[4*v+c] >= 0
                    && data.colors[4*v+c] <= 1, "Invalid RGBA component");
    }
    uint64_t inverted = 0;
    for (uint64_t i = 0; i < s.triangles; ++i) {
        const uint32_t a = data.indices[3*i], b = data.indices[3*i+1], c = data.indices[3*i+2];
        require(a < s.vertices && b < s.vertices && c < s.vertices, "Invalid triangle index");
        std::array<double,3> u{}, v{}, normal{};
        for (int j = 0; j < 3; ++j) {
            u[j] = data.positions[3*b+j] - data.positions[3*a+j];
            v[j] = data.positions[3*c+j] - data.positions[3*a+j];
            normal[j] = data.normals[3*a+j] + data.normals[3*b+j] + data.normals[3*c+j];
        }
        const std::array<double,3> cross{u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]};
        const double dot = cross[0]*normal[0]+cross[1]*normal[1]+cross[2]*normal[2];
        if (dot < -1e-10) ++inverted;
    }
    require(inverted == 0, "Triangle winding disagrees with vertex normals");
}

void run_case(const std::string& root, const char* name, bool valid, bool memory = true) {
    const std::string path = root + "/" + name;
    std::vector<uint8_t> bytes;
    if (memory) {
        std::ifstream input(path, std::ios::binary);
        require(input.good(), "Could not read audit fixture");
        bytes.assign(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
    }
    const auto original_bytes = bytes;
    Model model(memory ? sf_load_memory(bytes.data(), bytes.size(), "/no/such/file/diagnostic-label.step", &config)
                       : sf_load(path.c_str(), &config), sf_free);
    require(bytes == original_bytes, "Memory reader modified immutable input bytes");
    bytes.clear(); bytes.shrink_to_fit(); // Results must not borrow the input.
    require(model != nullptr, "sf_load returned null");
    SfData data{};
    require(sf_get_data(model.get(), &data) == 1, "sf_get_data failed");
    if (valid) {
        if (data.stats.status != 0) std::fprintf(stderr, "%s: %s\n", name, data.diagnostics);
        require(data.stats.status == 0, "Valid fixture returned incomplete status");
        check_mesh(data);
        if (std::string(name) == "assembly_colors.step") {
            require(data.stats.faces_total == 15 && data.stats.faces_unique == 9, "Assembly instance coverage wrong");
            std::map<std::array<int,4>, uint64_t> colors;
            for (uint64_t i=0;i<data.stats.vertices;++i) {
                std::array<int,4> color{};
                for (int j=0;j<4;++j) color[j]=static_cast<int>(std::round(data.colors[i*4+j]*1000));
                ++colors[color];
            }
            // STEP round-trip preserves these linear-source colors converted to sRGB.
            require(colors.size() == 3, "Assembly should contain red, green and blue");
            require(colors.count({349,906,537,1000}) == 1, "Missing green face override");
            require(colors.count({931,381,313,1000}) == 1, "Missing red part color");
            require(colors.count({313,506,955,1000}) == 1, "Missing blue part color");
            require(colors.at({349,906,537,1000}) == 8, "Green override must appear on both placed boxes");
        }
    } else {
        require(data.stats.status != 0, "Malformed fixture returned complete success");
        require(data.stats.diagnostic_count > 0, "Malformed fixture lacks diagnostic");
        if (data.stats.status == 2)
            require(data.stats.vertices == 0 && data.stats.triangles == 0, "Failure exposes partial buffers");
        else check_mesh(data);
        if (std::string(name)=="external_reference.step")
            require(std::string(data.diagnostics).find("External STEP file references are unsupported (2)") != std::string::npos,
                    "External STEP reference was not explicitly rejected");
    }
}

void missing_face_bound_regression(const std::string& root) {
    std::ifstream input(root + "/box.step", std::ios::binary);
    require(input.good(), "Could not read box regression fixture");
    std::string bytes((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    const std::string original = "#17 = ADVANCED_FACE('',(#18),#32,.F.);";
    const auto at = bytes.find(original);
    require(at != std::string::npos, "Box topology changed; update missing-bound regression");
    bytes.replace(at, original.size(), "#17 = ADVANCED_FACE('',(#999999),#32,.F.);");
    Model model(sf_load_memory(reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size(),
                               "missing-face-bound-regression.step", &config), sf_free);
    SfData data{};
    require(sf_get_data(model.get(), &data)==1, "Missing-bound regression returned no owner");
    require(data.stats.status==2 && data.stats.load_errors>0, "Read errors did not stop malformed import");
    require(data.stats.transfer_ms==0 && data.stats.roots_total==0,
            "Malformed import entered transfer or root discovery");
    require(data.stats.vertices==0 && data.stats.triangles==0, "Malformed import exposed buffers");
    require(std::string(data.diagnostics).find("transfer was not attempted") != std::string::npos,
            "Malformed read lacks explicit transfer-aborted diagnostic");
}

int main(int argc, char** argv) {
    try {
        require(argc == 2, "usage: native-audit fixtures/generated");
        const std::string root = argv[1];
        const char* valid[] = {"box.step","box_through_hole.step","cylinder.step","cone.step",
            "sphere.step","torus.step","bspline_patch.step","assembly_colors.step",
            "box_meters.step","box_inches.step","tiny_box_large_origin.step","rational_bspline_patch.step"};
        const char* invalid[] = {"malformed_missing_reference.step","malformed_negative_radius.step",
            "malformed_nonfinite_coordinate.step","malformed_truncated.step","unsupported_surface.step","wire_only.step","external_reference.step"};
        for (const auto* name : valid) run_case(root,name,true);
        for (const auto* name : invalid) run_case(root,name,false);
        missing_face_bound_regression(root);
        for (const auto* name : {"box.step","assembly_colors.step","rational_bspline_patch.step"})
            run_case(root,name,true,false);
        require(sf_abi_version()==2 && sf_config_size()==sizeof(SfConfig) && sf_stats_size()==sizeof(SfStats), "ABI probe mismatch");
        require(sf_get_data(nullptr,nullptr) == 0, "Null data lookup not rejected");
        sf_free(nullptr);
        for (int test=0;test<4;++test) {
            SfConfig bad = config;
            if (test==0) bad.linear_deflection=std::numeric_limits<double>::quiet_NaN();
            if (test==1) bad.angular_deflection=-1;
            if (test==2) bad.max_triangles=1;
            if (test==3) bad.max_threads=0;
            Model model(sf_load((root+"/box.step").c_str(),&bad),sf_free);
            SfData data{};
            require(sf_get_data(model.get(),&data)==1 && data.stats.status==2, "Invalid config accepted");
        }
        const uint8_t sentinel = 'x';
        for (int test=0;test<3;++test) {
            const uint8_t* bytes = test==0 ? nullptr : &sentinel;
            const uint64_t length = test==0 ? 0 : test==1 ? (uint64_t(1)<<30)+1 : UINT64_MAX;
            Model model(sf_load_memory(bytes,length,nullptr,&config),sf_free);
            SfData data{};
            require(sf_get_data(model.get(),&data)==1 && data.stats.status==2,"Invalid memory input accepted");
        }
        std::atomic<int> errors{0};
        std::vector<std::thread> threads;
        for (int t=0;t<4;++t) threads.emplace_back([&] {
            try { for(int i=0;i<5;++i) run_case(root,"assembly_colors.step",true); }
            catch(const std::exception& error) { std::fprintf(stderr,"Thread: %s\n",error.what()); ++errors; }
        });
        for(auto& thread:threads) thread.join();
        require(errors.load()==0,"Concurrent lifecycle audit failed");
        std::puts("PASS: 12 valid memory imports, 7 malformed/unsupported inputs, missing-face-bound regression rejected before transfer, 3 path imports, 4 limit/config failures, 3 invalid-memory inputs, ABI/null API calls, 20 concurrent memory load/free cycles; immutable input, independent mesh ownership, rejected external references, finite geometry, normals, winding and assembly sRGB colors.");
        return 0;
    } catch(const std::exception& error) {
        std::fprintf(stderr,"AUDIT FAILED: %s\n",error.what());
        return 1;
    }
}
