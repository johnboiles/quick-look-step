#include "stepfast.h"

#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <BRepTools.hxx>
#include <BRepGProp.hxx>
#include <BRepLib_ToolTriangulatedShape.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <GProp_GProps.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <IMeshTools_Parameters.hxx>
#include <IMeshData_Status.hxx>
#include <Interface_Check.hxx>
#include <Interface_CheckIterator.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Message_Printer.hxx>
#include <OSD_ThreadPool.hxx>
#include <Poly_Triangulation.hxx>
#include <Quantity_ColorRGBA.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <STEPConstruct_ExternRefs.hxx>
#include <Standard_Failure.hxx>
#include <Standard_Version.hxx>
#include <StepData_StepModel.hxx>
#include <StepData_UndefinedEntity.hxx>
#include <StepVisual_AnnotationOccurrence.hxx>
#include <StepVisual_ContextDependentInvisibility.hxx>
#include <StepVisual_DraughtingCallout.hxx>
#include <StepVisual_Invisibility.hxx>
#include <StepVisual_InvisibleItem.hxx>
#include <StepShape_Face.hxx>
#include <StepShape_FaceSurface.hxx>
#include <StepShape_NonManifoldSurfaceShapeRepresentation.hxx>
#include <TDocStd_Document.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <Transfer_TransientProcess.hxx>
#include <TransferBRep.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XCAFPrs.hxx>
#include <XCAFPrs_Style.hxx>
#include <XSControl_TransferReader.hxx>
#include <XSControl_WorkSession.hxx>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <streambuf>
#include <stdexcept>
#include <string>
#include <vector>

struct SfModel {
    std::vector<double> positions;
    std::vector<float> normals, colors;
    std::vector<uint32_t> indices;
    std::string diagnostics;
    SfStats stats{};
};

namespace {
using Clock = std::chrono::steady_clock;
// OCCT 7.8.1 has process-wide configuration and a default thread pool. Serializing
// imports makes this bridge safe for callers on multiple threads; meshing itself
// can use the explicitly bounded pool. No native objects cross the ABI.
std::mutex import_mutex;
constexpr uint64_t max_diagnostic_bytes = 1024 * 1024;

double elapsed(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

const char* failure_message(const Standard_Failure& error) {
    const char* message = error.GetMessageString();
    return message ? message : "unspecified OCCT failure";
}

void diagnostic(SfModel& model, const std::string& text, bool incomplete = false) {
    ++model.stats.diagnostic_count;
    if (model.diagnostics.size() < max_diagnostic_bytes) {
        const size_t remaining = max_diagnostic_bytes - model.diagnostics.size();
        model.diagnostics.append(text, 0, remaining);
        model.diagnostics += '\n';
    }
    if (incomplete && model.stats.status == 0) model.stats.status = 1;
}

class DiagnosticPrinter final : public Message_Printer {
public:
    explicit DiagnosticPrinter(SfModel& model) : model_(model) { SetTraceLevel(Message_Info); }
protected:
    void send(const TCollection_AsciiString& message, Message_Gravity gravity) const override {
        if (gravity < GetTraceLevel()) return;
        try {
            std::lock_guard<std::mutex> guard(mutex_);
            diagnostic(model_, std::string("OCCT message: ") + message.ToCString(), gravity >= Message_Alarm);
        } catch (...) {
            // Diagnostic allocation failure must not throw into OCCT's logger.
        }
    }
private:
    SfModel& model_;
    mutable std::mutex mutex_;
};

class CaptureMessages final {
public:
    explicit CaptureMessages(SfModel& model) : messenger_(Message::DefaultMessenger()) {
        Message_SequenceOfPrinters replacement;
        replacement.Append(new DiagnosticPrinter(model));
        saved_ = std::move(messenger_->ChangePrinters());
        messenger_->ChangePrinters() = std::move(replacement);
    }
    ~CaptureMessages() { messenger_->ChangePrinters() = std::move(saved_); }
    CaptureMessages(const CaptureMessages&) = delete;
    CaptureMessages& operator=(const CaptureMessages&) = delete;
private:
    Handle(Message_Messenger) messenger_;
    Message_SequenceOfPrinters saved_;
};

// std::streambuf's get area API takes char*, but an input-only stream never
// writes to the bytes. The const_cast is limited to adapting that legacy API;
// neither this buffer nor the reader receives an output stream.
class ReadOnlyMemoryBuffer final : public std::streambuf {
public:
    ReadOnlyMemoryBuffer(const uint8_t* bytes, size_t length)
        : begin_(const_cast<char*>(reinterpret_cast<const char*>(bytes))), length_(length) {
        setg(begin_, begin_, begin_ + length_);
    }
protected:
    pos_type seekoff(off_type offset, std::ios_base::seekdir direction,
                     std::ios_base::openmode which) override {
        if (!(which & std::ios_base::in) || (which & std::ios_base::out)) return pos_type(off_type(-1));
        off_type base = 0;
        if (direction == std::ios_base::cur) base = gptr() - eback();
        else if (direction == std::ios_base::end) base = static_cast<off_type>(length_);
        else if (direction != std::ios_base::beg) return pos_type(off_type(-1));
        if (offset < -base || offset > static_cast<off_type>(length_) - base)
            return pos_type(off_type(-1));
        const off_type position = base + offset;
        setg(begin_, begin_ + position, begin_ + length_);
        return pos_type(position);
    }
    pos_type seekpos(pos_type position, std::ios_base::openmode which) override {
        return seekoff(static_cast<off_type>(position), std::ios_base::beg, which);
    }
private:
    char* begin_;
    size_t length_;
};

std::string step_entity_label(const Handle(StepData_StepModel)& step_model,
                              const Handle(Standard_Transient)& entity) {
    if (!step_model.IsNull() && !entity.IsNull()) {
        const int source_id = step_model->IdentLabel(entity);
        if (source_id > 0) return "#" + std::to_string(source_id);
        const int index = step_model->Number(entity);
        if (index > 0)
            return "(model index " + std::to_string(index) + "; source label unavailable)";
    }
    return "(source entity unavailable)";
}

void collect_checks(SfModel& model, Interface_CheckIterator checks, bool transfer,
                    const Handle(StepData_StepModel)& step_model) {
    auto& errors = transfer ? model.stats.transfer_errors : model.stats.load_errors;
    auto& warnings = transfer ? model.stats.transfer_warnings : model.stats.load_warnings;
    for (checks.Start(); checks.More(); checks.Next()) {
        const auto& check = checks.Value();
        errors += check->NbFails();
        warnings += check->NbWarnings();
        auto entity = check->Entity();
        const int index = checks.Number();
        // Read check lists retain their source model. Transfer list numbers can
        // instead be transfer-map indices; use their attached entity handle.
        if (entity.IsNull() && !step_model.IsNull() && checks.Model() == step_model
            && index > 0 && index <= step_model->NbEntities())
            entity = step_model->Value(index);
        const std::string location = !entity.IsNull()
            ? "entity " + step_entity_label(step_model, entity)
            : index == 0 ? "global check"
            : "check index " + std::to_string(index) + " (source entity unavailable)";
        const std::string prefix = std::string(transfer ? "transfer" : "read")
            + " " + location;
        for (int i = 1; i <= check->NbFails(); ++i)
            diagnostic(model, prefix + " error: " + check->CFail(i), true);
        for (int i = 1; i <= check->NbWarnings(); ++i)
            diagnostic(model, prefix + " warning: " + check->CWarning(i));
    }
}

SfConfig valid_config(const SfConfig* input) {
    SfConfig config = input ? *input : SfConfig{0.1, 0.3, 20'000'000, 20'000'000, 1, 4, 0, 0};
    if (!std::isfinite(config.linear_deflection) || config.linear_deflection <= 0
        || !std::isfinite(config.angular_deflection) || config.angular_deflection <= 0
        || config.angular_deflection > 3.141592653589793)
        throw std::invalid_argument("Deflection must be finite and positive; angle must be <= pi");
    if (!config.max_vertices || !config.max_triangles)
        throw std::invalid_argument("Vertex and triangle limits must be positive");
    config.max_vertices = std::min<uint64_t>(config.max_vertices, UINT32_MAX);
    if (config.max_triangles > SIZE_MAX / (3 * sizeof(uint32_t)))
        throw std::invalid_argument("Triangle limit exceeds addressable allocation");
    if (config.max_threads == 0 || config.max_threads > 64)
        throw std::invalid_argument("max_threads must be between 1 and 64");
    return config;
}

struct FaceRecord {
    TopoDS_Face face;
    Quantity_ColorRGBA color;
    bool colored = false;
};

void append_face(SfModel& model, const FaceRecord& record, const SfConfig& config) {
    TopLoc_Location location;
    const Handle(Poly_Triangulation)& triangles = BRep_Tool::Triangulation(record.face, location);
    if (triangles.IsNull() || triangles->NbNodes() == 0 || triangles->NbTriangles() == 0) {
        ++model.stats.faces_failed;
        diagnostic(model, "face " + std::to_string(model.stats.faces_meshed + model.stats.faces_failed)
                   + ": missing triangulation", true);
        return;
    }
    const uint64_t nodes = static_cast<uint64_t>(triangles->NbNodes());
    const uint64_t count = static_cast<uint64_t>(triangles->NbTriangles());
    if (nodes > config.max_vertices - model.positions.size() / 3
        || count > config.max_triangles - model.indices.size() / 3)
        throw std::length_error("Mesh output exceeds configured vertex or triangle cap");

    if (!triangles->HasNormals())
        BRepLib_ToolTriangulatedShape::ComputeNormals(record.face, triangles);
    if (!triangles->HasNormals()) triangles->ComputeNormals();
    const gp_Trsf& transform = location.Transformation();
    const bool reversed = record.face.Orientation() == TopAbs_REVERSED;
    const bool reverse_winding = reversed != transform.IsNegative();
    const uint32_t base = static_cast<uint32_t>(model.positions.size() / 3);
    double red, green, blue;
    record.color.GetRGB().Values(red, green, blue, Quantity_TOC_sRGB);
    const std::array<float, 4> color{static_cast<float>(red), static_cast<float>(green),
                                    static_cast<float>(blue), record.color.Alpha()};
    const size_t old_positions = model.positions.size();
    const size_t old_normals = model.normals.size();
    const size_t old_colors = model.colors.size();
    const size_t old_indices = model.indices.size();
    try {
        for (int n = 1; n <= triangles->NbNodes(); ++n) {
            const gp_Pnt point = triangles->Node(n).Transformed(transform);
            gp_Dir normal = triangles->Normal(n).Transformed(transform);
            if (reversed) normal.Reverse();
            if (!std::isfinite(point.X()) || !std::isfinite(point.Y()) || !std::isfinite(point.Z())
                || !std::isfinite(normal.X()) || !std::isfinite(normal.Y()) || !std::isfinite(normal.Z()))
                throw std::runtime_error("Non-finite position or normal in triangulation");
            model.positions.insert(model.positions.end(), {point.X(), point.Y(), point.Z()});
            model.normals.insert(model.normals.end(), {static_cast<float>(normal.X()),
                static_cast<float>(normal.Y()), static_cast<float>(normal.Z())});
            model.colors.insert(model.colors.end(), color.begin(), color.end());
        }
        for (int t = 1; t <= triangles->NbTriangles(); ++t) {
            int a, b, c;
            triangles->Triangle(t).Get(a, b, c);
            if (a < 1 || b < 1 || c < 1 || static_cast<uint64_t>(a) > nodes
                || static_cast<uint64_t>(b) > nodes || static_cast<uint64_t>(c) > nodes)
                throw std::runtime_error("Out-of-range triangle index from OCCT");
            if (reverse_winding) std::swap(b, c);
            model.indices.insert(model.indices.end(), {base + static_cast<uint32_t>(a - 1),
                base + static_cast<uint32_t>(b - 1), base + static_cast<uint32_t>(c - 1)});
        }
    } catch (...) {
        // A face is atomic: never leave unmatched attribute/index buffers.
        model.positions.resize(old_positions);
        model.normals.resize(old_normals);
        model.colors.resize(old_colors);
        model.indices.resize(old_indices);
        throw;
    }
    ++model.stats.faces_meshed;
    if (record.colored) model.stats.colored_vertices += nodes;
}

// Source presentation inventory only. Physical transfer, visibility filtering,
// strict completeness gates and tessellation remain unchanged.
void report_presentation_policy(SfModel& model, const Handle(StepData_StepModel)& source) {
    uint64_t callouts = 0, annotations = 0, records = 0, contexts = 0, references = 0;
    std::array<uint64_t, 6> cases{};
    for (int i = 1; i <= source->NbEntities(); ++i) {
        const auto& entity = source->Value(i);
        if (entity->IsKind(STANDARD_TYPE(StepVisual_DraughtingCallout))) ++callouts;
        if (entity->IsKind(STANDARD_TYPE(StepVisual_AnnotationOccurrence))) ++annotations;
        const auto invisibility = Handle(StepVisual_Invisibility)::DownCast(entity);
        if (invisibility.IsNull()) continue;
        ++records;
        if (entity->IsKind(STANDARD_TYPE(StepVisual_ContextDependentInvisibility))) ++contexts;
        // The unchanged read-error gate runs before this inventory.
        if (invisibility->InvisibleItems().IsNull()) continue;
        for (int j = 1; j <= invisibility->NbInvisibleItems(); ++j) {
            const int kind = invisibility->InvisibleItemsValue(j).CaseNumber();
            ++references;
            if (kind >= 0 && kind < static_cast<int>(cases.size())) ++cases[kind];
        }
    }
    if (callouts || annotations)
        diagnostic(model, "STEP presentation: " + std::to_string(callouts)
                   + " draughting callout(s), " + std::to_string(annotations)
                   + " annotation occurrence(s); annotation/PMI graphics are not rendered");
    if (records)
        diagnostic(model, "STEP visibility metadata: " + std::to_string(records)
                   + " record(s), " + std::to_string(references)
                   + " item reference(s) [styled_item=" + std::to_string(cases[1])
                   + ", layer_assignment=" + std::to_string(cases[2])
                   + ", presentation_representation=" + std::to_string(cases[3])
                   + ", draughting_callout=" + std::to_string(cases[4])
                   + ", representation=" + std::to_string(cases[5])
                   + "]; visibility filtering is not applied; all transferred physical geometry is included");
    if (contexts)
        diagnostic(model, "STEP context-dependent visibility: " + std::to_string(contexts)
                   + " record(s); presentation contexts are not evaluated");
}

// Shared tail: importers supply placed face occurrences and an unplaced unique
// face compound for meshing. Extraction applies each occurrence's saved location
// and orientation through append_face, exactly as for the STEP importer.
void mesh_faces(SfModel& model, const TopoDS_Shape& whole_shape,
                const TopoDS_Shape& mesh_shape, const std::vector<FaceRecord>& faces,
                const SfConfig& config, const char* format) {
    const auto mesh_start = Clock::now();
    const auto& pool = OSD_ThreadPool::DefaultPool(static_cast<int>(config.max_threads));
    if (pool->NbThreads() != static_cast<int>(config.max_threads)) pool->Init(static_cast<int>(config.max_threads));
    pool->SetNbDefaultThreadsToLaunch(static_cast<int>(config.max_threads));
    IMeshTools_Parameters parameters;
    parameters.Deflection = config.linear_deflection;
    parameters.Angle = config.angular_deflection;
    parameters.DeflectionInterior = config.linear_deflection;
    parameters.AngleInterior = config.angular_deflection;
    parameters.Relative = false;
    parameters.InParallel = config.parallel != 0 && config.max_threads > 1;
    parameters.ControlSurfaceDeflection = true;
    parameters.EnableControlSurfaceDeflectionAllSurfaces = true;
    BRepMesh_IncrementalMesh mesher(mesh_shape, parameters);
    model.stats.mesh_ms = elapsed(mesh_start);
    const int mesh_status = mesher.GetStatusFlags();
    const int benign_mesh_flags = IMeshData_ReMesh | IMeshData_Reused;
    if (!mesher.IsDone() || mesh_status != 0)
        diagnostic(model, "OCCT meshing status flags=" + std::to_string(mesh_status)
                   + ", done=" + std::to_string(mesher.IsDone()),
                   !mesher.IsDone() || (mesh_status & ~benign_mesh_flags) != 0);

    const auto extract_start = Clock::now();
    uint64_t total_nodes = 0, total_triangles = 0;
    for (const auto& face : faces) {
        TopLoc_Location location;
        const auto& triangles = BRep_Tool::Triangulation(face.face, location);
        if (triangles.IsNull()) continue;
        const uint64_t nodes = static_cast<uint64_t>(triangles->NbNodes());
        const uint64_t count = static_cast<uint64_t>(triangles->NbTriangles());
        if (nodes > config.max_vertices - total_nodes || count > config.max_triangles - total_triangles)
            throw std::length_error("Mesh output exceeds configured vertex or triangle cap");
        total_nodes += nodes;
        total_triangles += count;
    }
    model.positions.reserve(static_cast<size_t>(total_nodes) * 3);
    model.normals.reserve(static_cast<size_t>(total_nodes) * 3);
    model.colors.reserve(static_cast<size_t>(total_nodes) * 4);
    model.indices.reserve(static_cast<size_t>(total_triangles) * 3);
    for (const auto& face : faces) {
        try { append_face(model, face, config); }
        catch (const std::length_error&) { throw; }
        catch (const Standard_Failure& error) {
            ++model.stats.faces_failed;
            diagnostic(model, std::string("face extraction failed: ") + failure_message(error), true);
        }
        catch (const std::runtime_error& error) {
            ++model.stats.faces_failed;
            diagnostic(model, std::string("face extraction failed: ") + error.what(), true);
        }
    }
    model.stats.vertices = model.positions.size() / 3;
    model.stats.triangles = model.indices.size() / 3;
    if (model.positions.empty()) throw std::runtime_error(std::string(format) + " model produced no valid triangles");
    for (int axis = 0; axis < 3; ++axis) {
        model.stats.bbox_min[axis] = std::numeric_limits<double>::infinity();
        model.stats.bbox_max[axis] = -std::numeric_limits<double>::infinity();
    }
    for (size_t i = 0; i < model.positions.size(); ++i) {
        const int axis = static_cast<int>(i % 3);
        model.stats.bbox_min[axis] = std::min(model.stats.bbox_min[axis], model.positions[i]);
        model.stats.bbox_max[axis] = std::max(model.stats.bbox_max[axis], model.positions[i]);
    }
    model.stats.extract_ms += elapsed(extract_start);
    if (config.compute_properties) {
        const auto properties_start = Clock::now();
        GProp_GProps surface, volume;
        BRepGProp::SurfaceProperties(whole_shape, surface);
        BRepGProp::VolumeProperties(whole_shape, volume, true);
        model.stats.surface_area = surface.Mass();
        model.stats.volume = volume.Mass();
        model.stats.properties_ms = elapsed(properties_start);
    }
}

void load_model(SfModel& model, const char* path, const SfConfig& config, std::istream* input = nullptr) {
    if (!path || !*path) throw std::invalid_argument("STEP path is null or empty");
    std::lock_guard<std::mutex> lock(import_mutex);
    CaptureMessages capture(model);
    STEPCAFControl_Reader reader;
    reader.SetColorMode(true);
    reader.SetNameMode(false);
    reader.SetLayerMode(false);
    reader.SetPropsMode(false);
    reader.SetGDTMode(false);
    reader.SetMatMode(false); // physical material metadata is not a PBR material
    reader.SetViewMode(false);
    const auto read_start = Clock::now();
    const IFSelect_ReturnStatus read_status = input ? reader.ReadStream(path, *input) : reader.ReadFile(path);
    model.stats.read_ms = elapsed(read_start);
    if (read_status != IFSelect_RetDone)
        throw std::runtime_error(std::string("OCCT STEP ") + (input ? "ReadStream" : "ReadFile")
                                 + " failed with status " + std::to_string(read_status));
    auto& basic = reader.ChangeReader();
    const auto& step_model = basic.StepModel();
    model.stats.entities = static_cast<uint64_t>(step_model->NbEntities());
    collect_checks(model, basic.WS()->ModelCheckList(false), false, step_model);
    // OCCT may report RetDone while retaining null mandatory references. Some
    // transfer paths dereference those fields rather than throwing an exception.
    // Never enter root discovery, external-reference traversal or transfer after
    // a reported read error. This is an additional gate, not a memory-safety
    // boundary: callers must validate input references and isolate untrusted CAD.
    if (model.stats.load_errors != 0)
        throw std::runtime_error("STEP read reported " + std::to_string(model.stats.load_errors)
                                 + " error(s); transfer was not attempted");
    report_presentation_policy(model, step_model);
    // Query the same representation-aware reference detector XCAF uses before
    // entering Transfer(), which would otherwise open referenced local files.
    // Do not call FileName(): it performs filesystem existence checks.
    STEPConstruct_ExternRefs external_references(basic.WS());
    external_references.LoadExternRefs();
    if (external_references.NbExternRefs() != 0)
        throw std::runtime_error("External STEP file references are unsupported ("
                                 + std::to_string(external_references.NbExternRefs())
                                 + "); no external files were loaded");
    for (int i = 1; i <= step_model->NbEntities(); ++i) {
        const auto& entity = step_model->Value(i);
        const auto unknown = Handle(StepData_UndefinedEntity)::DownCast(entity);
        if (!unknown.IsNull()) {
            const char* type = unknown->StepType();
            diagnostic(model, "unsupported STEP entity " + step_entity_label(step_model, entity) + ": "
                       + (type ? type : "unknown"), true);
        }
        if (entity->IsKind(STANDARD_TYPE(StepShape_NonManifoldSurfaceShapeRepresentation)))
            diagnostic(model, "Non-manifold STEP representation " + step_entity_label(step_model, entity)
                       + " is not enabled in the current import configuration", true);
    }
    model.stats.roots_total = static_cast<uint64_t>(basic.NbRootsForTransfer());
    if (!model.stats.roots_total) throw std::runtime_error("STEP file has no transferable geometry roots");
    Handle(TDocStd_Document) document = new TDocStd_Document("BinXCAF");
    const auto transfer_start = Clock::now();
    const bool transferred = reader.Transfer(document);
    model.stats.transfer_ms = elapsed(transfer_start);
    const auto& transfer_reader = basic.WS()->TransferReader();
    const auto& process = transfer_reader->TransientProcess();
    if (!process.IsNull()) collect_checks(model, process->CheckList(false), true, step_model);
    for (int i = 1; !process.IsNull() && i <= static_cast<int>(model.stats.roots_total); ++i)
        if (!TransferBRep::ShapeResult(process, basic.RootForTransfer(i)).IsNull())
            ++model.stats.roots_transferred;
    if (!transferred) diagnostic(model, "XCAF transfer reported failure", true);
    if (model.stats.roots_transferred < model.stats.roots_total)
        diagnostic(model, "Some STEP geometry roots did not transfer ("
                   + std::to_string(model.stats.roots_transferred) + "/"
                   + std::to_string(model.stats.roots_total) + ")", true);
    if (!process.IsNull()) {
        uint64_t unmapped_faces = 0;
        for (int i = 1; i <= step_model->NbEntities(); ++i) {
            const auto& entity = step_model->Value(i);
            // Oriented-face wrappers reference an underlying face and need not
            // have their own binder; check geometric and plain faceted faces.
            const bool source_face = entity->IsKind(STANDARD_TYPE(StepShape_FaceSurface))
                || entity->DynamicType() == STANDARD_TYPE(StepShape_Face);
            if (source_face && TransferBRep::ShapeResult(process, entity).IsNull()) {
                ++unmapped_faces;
                if (unmapped_faces <= 16)
                    diagnostic(model, "STEP face entity " + step_entity_label(step_model, entity)
                               + " has no transferred shape (possibly unused/alternative representation)", true);
            }
        }
        if (unmapped_faces)
            diagnostic(model, std::to_string(unmapped_faces)
                       + " source face entities have no transfer result; full source coverage is unproven", true);
    }

    const auto setup_start = Clock::now();
    const auto shape_tool = XCAFDoc_DocumentTool::ShapeTool(document->Main());
    TDF_LabelSequence labels;
    shape_tool->GetFreeShapes(labels);
    if (labels.IsEmpty()) throw std::runtime_error("STEP transfer produced no free shapes");
    TopoDS_Compound whole_shape, mesh_shape;
    BRep_Builder builder;
    builder.MakeCompound(whole_shape);
    builder.MakeCompound(mesh_shape);
    XCAFPrs_IndexedDataMapOfShapeStyle styles;
    for (int i = 1; i <= labels.Length(); ++i) {
        const TopoDS_Shape shape = shape_tool->GetShape(labels.Value(i));
        if (!shape.IsNull()) builder.Add(whole_shape, shape);
        XCAFPrs::CollectStyleSettings(labels.Value(i), TopLoc_Location(), styles);
    }
    struct ShapeRecord { TopoDS_Shape shape; XCAFPrs_Style style; uint32_t depth; };
    std::vector<ShapeRecord> stack{{whole_shape, XCAFPrs_Style(), 0}};
    std::vector<FaceRecord> faces;
    TopTools_IndexedMapOfShape unique_faces;
    bool hidden_shapes = false;
    while (!stack.empty()) {
        ShapeRecord current = std::move(stack.back());
        stack.pop_back();
        if (current.depth > 1024) throw std::runtime_error("Shape hierarchy exceeds depth limit 1024");
        if (const auto* style = styles.Seek(current.shape)) {
            if (style->IsSetColorSurf()) current.style.SetColorSurf(style->GetColorSurfRGBA());
            if (!style->IsVisible()) hidden_shapes = true;
        }
        if (current.shape.ShapeType() == TopAbs_SOLID) ++model.stats.solids;
        if (current.shape.ShapeType() == TopAbs_FACE) {
            const auto face = TopoDS::Face(current.shape);
            const bool colored = current.style.IsSetColorSurf();
            const Quantity_ColorRGBA color = colored ? current.style.GetColorSurfRGBA()
                : Quantity_ColorRGBA(0.72f, 0.75f, 0.8f, 1.0f);
            faces.push_back({face, color, colored});
            TopoDS_Shape local_face = face.Located(TopLoc_Location());
            const int previous_count = unique_faces.Extent();
            unique_faces.Add(local_face);
            if (unique_faces.Extent() != previous_count) builder.Add(mesh_shape, local_face);
            continue;
        }
        for (TopoDS_Iterator child(current.shape); child.More(); child.Next())
            stack.push_back({child.Value(), current.style, current.depth + 1});
    }
    model.stats.shapes = static_cast<uint64_t>(labels.Length());
    model.stats.faces_total = faces.size();
    model.stats.faces_unique = static_cast<uint64_t>(unique_faces.Extent());
    if (hidden_shapes) diagnostic(model, "STEP visibility flags encountered; all geometry is included");
    uint64_t standalone_edges = 0, standalone_vertices = 0;
    for (TopExp_Explorer edge(whole_shape, TopAbs_EDGE, TopAbs_FACE); edge.More(); edge.Next())
        ++standalone_edges;
    for (TopExp_Explorer vertex(whole_shape, TopAbs_VERTEX, TopAbs_EDGE); vertex.More(); vertex.Next())
        ++standalone_vertices;
    if (standalone_edges || standalone_vertices)
        diagnostic(model, "Unsupported standalone wire/point geometry: "
                   + std::to_string(standalone_edges) + " edges, "
                   + std::to_string(standalone_vertices) + " vertices", true);
    if (faces.empty()) throw std::runtime_error("No renderable faces: wire/point-only geometry is unsupported");
    model.stats.extract_ms = elapsed(setup_start);

    mesh_faces(model, whole_shape, mesh_shape, faces, config, "STEP");
}

void load_brep_model(SfModel& model, std::istream& input, const SfConfig& config) {
    std::lock_guard<std::mutex> lock(import_mutex);
    CaptureMessages capture(model);
    BRep_Builder builder;
    TopoDS_Shape whole_shape;
    const auto read_start = Clock::now();
    // The saved BREP already contains the geometric result. Do not initialize
    // FreeCAD, run feature recomputation, or infer an additional unit scale.
    BRepTools::Read(whole_shape, input, builder);
    model.stats.read_ms = elapsed(read_start);
    if (whole_shape.IsNull() || input.fail()) {
        ++model.stats.load_errors;
        throw std::runtime_error("OCCT BREP stream read failed or returned a null shape");
    }
    model.stats.roots_total = model.stats.roots_transferred = model.stats.shapes = 1;

    const auto setup_start = Clock::now();
    TopoDS_Compound mesh_shape;
    builder.MakeCompound(mesh_shape);
    struct ShapeRecord { TopoDS_Shape shape; uint32_t depth; };
    std::vector<ShapeRecord> stack{{whole_shape, 0}};
    std::vector<FaceRecord> faces;
    TopTools_IndexedMapOfShape unique_faces;
    while (!stack.empty()) {
        ShapeRecord current = std::move(stack.back());
        stack.pop_back();
        if (current.depth > 1024) throw std::runtime_error("Shape hierarchy exceeds depth limit 1024");
        if (current.shape.ShapeType() == TopAbs_SOLID) ++model.stats.solids;
        if (current.shape.ShapeType() == TopAbs_FACE) {
            const auto face = TopoDS::Face(current.shape);
            faces.push_back({face, Quantity_ColorRGBA(0.72f, 0.75f, 0.8f, 1.0f), false});
            const TopoDS_Shape local_face = face.Located(TopLoc_Location());
            const int previous_count = unique_faces.Extent();
            unique_faces.Add(local_face);
            if (unique_faces.Extent() != previous_count) builder.Add(mesh_shape, local_face);
            continue;
        }
        // Both cumulative flags are explicit: a saved parent location and
        // orientation must reach its face occurrences exactly once.
        for (TopoDS_Iterator child(current.shape, true, true); child.More(); child.Next())
            stack.push_back({child.Value(), current.depth + 1});
    }
    model.stats.faces_total = faces.size();
    model.stats.faces_unique = static_cast<uint64_t>(unique_faces.Extent());
    uint64_t standalone_edges = 0, standalone_vertices = 0;
    for (TopExp_Explorer edge(whole_shape, TopAbs_EDGE, TopAbs_FACE); edge.More(); edge.Next())
        ++standalone_edges;
    for (TopExp_Explorer vertex(whole_shape, TopAbs_VERTEX, TopAbs_EDGE); vertex.More(); vertex.Next())
        ++standalone_vertices;
    if (standalone_edges || standalone_vertices)
        diagnostic(model, "Unsupported standalone BREP wire/point geometry: "
                   + std::to_string(standalone_edges) + " edges, "
                   + std::to_string(standalone_vertices) + " vertices", true);
    if (faces.empty())
        throw std::runtime_error("No renderable BREP faces: wire/point-only geometry is unsupported");
    model.stats.extract_ms = elapsed(setup_start);
    mesh_faces(model, whole_shape, mesh_shape, faces, config, "BREP");
}

} // namespace

namespace {
template<class Loader>
SfModel* create_model(Loader&& loader) {
    std::unique_ptr<SfModel> result;
    try {
        result = std::make_unique<SfModel>();
        loader(*result);
    } catch (const Standard_Failure& error) {
        if (!result) return nullptr;
        result->stats.status = 2;
        try { diagnostic(*result, std::string("OCCT exception: ") + failure_message(error)); } catch (...) {}
    } catch (const std::exception& error) {
        if (!result) return nullptr;
        result->stats.status = 2;
        try { diagnostic(*result, error.what()); } catch (...) {}
    } catch (...) {
        if (!result) return nullptr;
        result->stats.status = 2;
        try { diagnostic(*result, "Unknown native exception"); } catch (...) {}
    }
    if (result && result->stats.status == 2) {
        result->positions.clear(); result->normals.clear(); result->colors.clear(); result->indices.clear();
        result->stats.vertices = result->stats.triangles = result->stats.colored_vertices = 0;
    }
    return result.release();
}
} // namespace

extern "C" SfModel* sf_load(const char* path, const SfConfig* config) {
    return create_model([&](SfModel& model) { load_model(model, path, valid_config(config)); });
}

extern "C" SfModel* sf_load_memory(const uint8_t* bytes, uint64_t length,
                                   const char* label, const SfConfig* config) {
    return create_model([&](SfModel& model) {
        if (!bytes) throw std::invalid_argument("STEP input bytes are null");
        constexpr uint64_t input_limit = uint64_t(1) << 30;
        if (length > input_limit || length > static_cast<uint64_t>(std::numeric_limits<std::streamsize>::max()))
            throw std::length_error("STEP input exceeds native 1 GiB memory-reader limit");
        ReadOnlyMemoryBuffer buffer(bytes, static_cast<size_t>(length));
        std::istream stream(&buffer);
        load_model(model, label && *label ? label : "memory.step", valid_config(config), &stream);
    });
}

extern "C" SfModel* sf_load_brep_memory(const uint8_t* bytes, uint64_t length,
                                        const char* label, const SfConfig* config) {
    return create_model([&](SfModel& model) {
        if (!bytes || length == 0) throw std::invalid_argument("BREP input bytes are null or empty");
        constexpr uint64_t input_limit = uint64_t(1) << 30;
        if (length > input_limit || length > static_cast<uint64_t>(std::numeric_limits<std::streamsize>::max()))
            throw std::length_error("BREP input exceeds native 1 GiB memory-reader limit");
        // label is a diagnostic identifier only; the BREP reader never opens it.
        if (label && *label) diagnostic(model, std::string("Saved BREP: ") + label);
        ReadOnlyMemoryBuffer buffer(bytes, static_cast<size_t>(length));
        std::istream stream(&buffer);
        load_brep_model(model, stream, valid_config(config));
    });
}

extern "C" int sf_get_data(const SfModel* model, SfData* output) {
    try {
        if (!model || !output) return 0;
        *output = {model->positions.data(), model->normals.data(), model->colors.data(),
                   model->indices.data(), model->diagnostics.c_str(), model->stats};
        return 1;
    } catch (...) { return 0; }
}

extern "C" void sf_free(SfModel* model) {
    try { delete model; } catch (...) {}
}

extern "C" const char* sf_backend_version(void) {
    try { return "OCCT " OCC_VERSION_COMPLETE "; STEPfast native ABI 2"; }
    catch (...) { return "unknown"; }
}

extern "C" uint32_t sf_abi_version(void) {
    try { return 2; } catch (...) { return 0; }
}

extern "C" uint64_t sf_config_size(void) {
    try { return sizeof(SfConfig); } catch (...) { return 0; }
}

extern "C" uint64_t sf_stats_size(void) {
    try { return sizeof(SfStats); } catch (...) { return 0; }
}
