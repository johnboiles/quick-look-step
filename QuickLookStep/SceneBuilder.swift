import SceneKit
import Cocoa
import Quartz

/// Shared by the app and both extensions. STEPfast owns conversion buffers;
/// SceneKit receives immutable copies before the result handle is released.
enum SceneBuilder {
    struct PreviewResult {
        let scene: SCNScene
        let notice: CoverageNotice?
        /// Owned copy, safe after the native result is freed.
        let metadataJSON: String
    }

    /// Callers without a persistent coverage notice, including thumbnails, must
    /// only display complete results. Saved document PNGs are never substituted.
    static func scene(for url: URL, providerURL: URL? = nil) throws -> SCNScene {
        try build(for: url, providerURL: providerURL, allowPartial: false).scene
    }

    static func preview(for url: URL, providerURL: URL? = nil) throws -> PreviewResult {
        try build(for: url, providerURL: providerURL, allowPartial: true)
    }

    private static func failure(_ message: String) -> NSError {
        NSError(domain: "STEPfast", code: 1,
                userInfo: [NSLocalizedDescriptionKey: message])
    }

    private struct FCStdMetadata: Decodable {
        struct Appearance: Decodable { let complete: Bool; let warnings: [String] }
        struct Coverage: Decodable { let complete: Bool }
        let format: String
        let status: String
        let geometry_status: String
        let geometry_warnings: [String]
        let appearance: Appearance
        let coverage: Coverage
        let ffi_error: String?
    }

    /// Status alone and attempted-face counts cannot certify document coverage.
    /// Require the separate geometry and appearance report to agree with it.
    static func fcstdNotice(status: UInt32, metadataJSON: String) throws -> CoverageNotice? {
        guard let data = metadataJSON.data(using: .utf8),
              let report = try? JSONDecoder().decode(FCStdMetadata.self, from: data),
              report.format == "FCStd", report.ffi_error == nil,
              ["complete", "partial"].contains(report.geometry_status) else {
            throw failure("FCStd coverage information is missing or invalid. This preview cannot be displayed safely.")
        }
        let geometryComplete = report.geometry_status == "complete"
        let appearanceComplete = report.appearance.complete
        let complete = geometryComplete && appearanceComplete
        guard report.coverage.complete == geometryComplete,
              report.status == (complete ? "complete" : "partial"),
              status == (complete ? 0 : 1),
              report.geometry_warnings.isEmpty == geometryComplete,
              report.appearance.warnings.isEmpty == appearanceComplete,
              (report.geometry_warnings + report.appearance.warnings).allSatisfy({
                  !$0.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty
              }) else {
            throw failure("FCStd coverage information is inconsistent. This preview cannot be displayed safely.")
        }
        guard !complete else { return nil }
        let warnings = report.geometry_warnings.map { CoverageNotice.Warning(kind: .geometry, message: $0) }
            + report.appearance.warnings.map { CoverageNotice.Warning(kind: .appearance, message: $0) }
        if !geometryComplete {
            return CoverageNotice(kind: .geometry, title: "Incomplete model",
                message: "Some saved geometry could not be displayed."
                    + (appearanceComplete ? "" : " Appearance is also approximate.")
                    + " Open this document in FreeCAD to inspect the full model.",
                geometryComplete: false, appearanceComplete: appearanceComplete, warnings: warnings)
        }
        return CoverageNotice(kind: .appearance, title: "Appearance approximate",
            message: "Geometry is complete. Some saved appearance information could not be reproduced.",
            geometryComplete: true, appearanceComplete: false, warnings: warnings)
    }

    private static func build(for url: URL, providerURL: URL?, allowPartial: Bool) throws -> PreviewResult {
        let provider = providerURL ?? Bundle.main.privateFrameworksURL?
            .appendingPathComponent("libstepfast_occt.dylib")
        let isThreeMF = url.pathExtension.caseInsensitiveCompare("3mf") == .orderedSame
        let isFCStd = url.pathExtension.caseInsensitiveCompare("fcstd") == .orderedSame
        guard isThreeMF || (provider.map { FileManager.default.fileExists(atPath: $0.path) } ?? false) else {
            throw failure("The bundled STEPfast geometry provider is missing. Reinstall this test build.")
        }
        guard qlsf_abi_version() == 1, MemoryLayout<QLSFVertex>.stride == 40 else {
            throw failure("Incompatible STEPfast library.")
        }
        let start = CFAbsoluteTimeGetCurrent()
        let model = url.path.withCString { path in
            if let provider, !isThreeMF {
                return provider.path.withCString { bridge in qlsf_load_file(path, bridge, nil) }
            }
            return qlsf_load_file(path, nil, nil)
        }
        guard let model else { throw failure("STEPfast could not allocate a conversion result.") }
        defer { qlsf_free(model) }
        var mesh = QLSFView()
        guard qlsf_get_view(model, &mesh) == 1 else {
            throw failure("STEPfast returned an invalid conversion result.")
        }
        let backend = mesh.backend.map { String(cString: $0) } ?? "unknown"
        let diagnostics = mesh.diagnostics.map { String(cString: $0) } ?? ""
        // The metadata pointer is borrowed from model, just like its arrays.
        let metadataJSON = qlsf_metadata_json(model).map { String(cString: $0) } ?? "{}"
        guard mesh.status == 0 || (isFCStd && mesh.status == 1) else {
            let message = mesh.error.map { String(cString: $0) } ?? "Unsupported model geometry."
            throw failure(message)
        }
        let notice = isFCStd ? try fcstdNotice(status: mesh.status, metadataJSON: metadataJSON) : nil
        if let notice, !allowPartial {
            throw failure("\(notice.title). \(notice.message) Open this file in QuickLookStep or Quick Look to view the coverage notice and details. A thumbnail is unavailable for a partial preview.")
        }
        guard let vertices = mesh.vertices, let indices = mesh.indices,
              mesh.vertex_count > 0, mesh.index_count > 0, mesh.index_count % 3 == 0,
              let vertexCount = Int(exactly: mesh.vertex_count),
              let indexCount = Int(exactly: mesh.index_count),
              vertexCount <= Int.max / 40, indexCount <= Int.max / 4 else {
            throw failure("STEPfast returned no renderable triangles.")
        }
        NSLog("STEPfast %@: %llu/%llu faces, %llu solids, %d triangles in %.2f ms. %@",
              backend, mesh.faces_meshed, mesh.faces_total, mesh.solids, indexCount / 3,
              (CFAbsoluteTimeGetCurrent() - start) * 1000, diagnostics)

        let vertexData = Data(bytes: vertices, count: vertexCount * 40)
        func source(_ semantic: SCNGeometrySource.Semantic, _ components: Int, _ offset: Int) -> SCNGeometrySource {
            SCNGeometrySource(data: vertexData, semantic: semantic, vectorCount: vertexCount,
                              usesFloatComponents: true, componentsPerVector: components,
                              bytesPerComponent: 4, dataOffset: offset, dataStride: 40)
        }
        let sources = [source(.vertex, 3, 0), source(.normal, 3, 12), source(.color, 4, 24)]
        // Transparent triangles must not write depth ahead of opaque triangles.
        // SceneKit sorts transparent nodes, not individual intersecting faces.
        var opaque: [UInt32] = []
        var transparent: [UInt32] = []
        opaque.reserveCapacity(indexCount)
        for triangle in stride(from: 0, to: indexCount, by: 3) {
            let a = indices[triangle], b = indices[triangle + 1], c = indices[triangle + 2]
            guard a < mesh.vertex_count, b < mesh.vertex_count, c < mesh.vertex_count else {
                throw failure("STEPfast returned an out-of-range triangle index.")
            }
            let hasAlpha = vertices[Int(a)].color.3 < 1 ||
                vertices[Int(b)].color.3 < 1 || vertices[Int(c)].color.3 < 1
            if hasAlpha { transparent.append(contentsOf: [a, b, c]) }
            else { opaque.append(contentsOf: [a, b, c]) }
        }
        let scene = SCNScene()
        let modelNode = SCNNode()
        modelNode.name = "STEPfast \(backend)"
        func addGeometry(_ triangles: [UInt32], transparent: Bool) {
            guard !triangles.isEmpty else { return }
            let data = triangles.withUnsafeBytes { Data($0) }
            let element = SCNGeometryElement(data: data, primitiveType: .triangles,
                                            primitiveCount: triangles.count / 3, bytesPerIndex: 4)
            let geometry = SCNGeometry(sources: sources, elements: [element])
            let material = SCNMaterial()
            material.lightingModel = .blinn
            material.diffuse.contents = NSColor.white
            material.isDoubleSided = true
            material.blendMode = .alpha
            material.writesToDepthBuffer = !transparent
            geometry.firstMaterial = material
            let node = SCNNode(geometry: geometry)
            node.name = transparent ? "translucent surfaces" : "opaque surfaces"
            node.renderingOrder = transparent ? 1 : 0
            modelNode.addChildNode(node)
        }
        addGeometry(opaque, transparent: false)
        addGeometry(transparent, transparent: true)
        scene.rootNode.addChildNode(modelNode)

        // Positions are already recentered in Rust. Keep them local to preserve
        // precision for assemblies located far from the world origin.
        let (minBounds, maxBounds) = modelNode.boundingBox
        let size = SCNVector3(maxBounds.x - minBounds.x, maxBounds.y - minBounds.y,
                              maxBounds.z - minBounds.z)
        let maxExtent = max(size.x, max(size.y, size.z))
        guard maxExtent.isFinite, maxExtent > 0 else { throw failure("The model has no finite spatial extent.") }
        let targetSize: CGFloat = 100
        let scaleFactor = targetSize / maxExtent
        let sf = Float(scaleFactor)
        guard sf.isFinite, sf > 0 else { throw failure("The model extent exceeds SceneKit display limits.") }
        modelNode.scale = SCNVector3(sf, sf, sf)
        modelNode.position = SCNVector3(Float(-(maxBounds.x + minBounds.x) * scaleFactor / 2),
                                       Float(-(maxBounds.y + minBounds.y) * scaleFactor / 2),
                                       Float(-(maxBounds.z + minBounds.z) * scaleFactor / 2))
        let cameraNode = SCNNode()
        cameraNode.name = "camera"
        let camera = SCNCamera()
        camera.zNear = 1
        camera.zFar = 10000
        camera.fieldOfView = 45
        cameraNode.camera = camera
        let sx = Double(size.x * scaleFactor)
        let sy = Double(size.y * scaleFactor)
        let sz = Double(size.z * scaleFactor)
        let radius = Float(hypot(hypot(sx, sy), sz) / 2)
        let distance = radius / tanf(Float(camera.fieldOfView) * .pi / 360)
        cameraNode.position = SCNVector3(distance, distance, distance)
        cameraNode.look(at: SCNVector3Zero)
        scene.rootNode.addChildNode(cameraNode)
        func makeOmni(intensity: CGFloat, position: SCNVector3) -> SCNNode {
            let node = SCNNode()
            node.light = SCNLight()
            node.light?.type = .omni
            node.light?.intensity = intensity
            node.position = position
            return node
        }
        scene.rootNode.addChildNode(makeOmni(intensity: 850, position: cameraNode.position))
        scene.rootNode.addChildNode(makeOmni(intensity: 700, position: SCNVector3(0, 0, -targetSize * 2)))
        let ambient = SCNNode()
        ambient.light = SCNLight()
        ambient.light?.type = .ambient
        ambient.light?.color = NSColor(white: 1, alpha: 1)
        ambient.light?.intensity = 300
        scene.rootNode.addChildNode(ambient)
        return PreviewResult(scene: scene, notice: notice, metadataJSON: metadataJSON)
    }
}

struct CoverageNotice: Equatable {
    enum Kind: String { case geometry, appearance }
    struct Warning: Equatable { let kind: Kind; let message: String }
    let kind: Kind
    let title: String
    let message: String
    let geometryComplete: Bool
    let appearanceComplete: Bool
    let warnings: [Warning]

    var details: String {
        warnings.map { "\($0.kind == .geometry ? "Geometry" : "Appearance"): \($0.message)" }
            .joined(separator: "\n\n")
    }
}

/// Finder's live Quick Look panel rendered native button bezels with unreadable
/// contrast in builds 1805/1806. Keep the proven explicit drawing path and native
/// NSButton interaction; its opaque surface now blends into the status strip.
@MainActor
private final class CoverageDetailsButton: NSButton {
    override var allowsVibrancy: Bool { false }
    override var title: String {
        didSet { invalidateIntrinsicContentSize(); needsDisplay = true }
    }
    override var font: NSFont? {
        didSet { invalidateIntrinsicContentSize(); needsDisplay = true }
    }
    override var isEnabled: Bool {
        didSet { needsDisplay = true }
    }
    private var titleFont: NSFont { font ?? .systemFont(ofSize: 12) }
    private var outline: NSBezierPath {
        NSBezierPath(roundedRect: bounds.insetBy(dx: 1, dy: 1), xRadius: 4, yRadius: 4)
    }
    override var intrinsicContentSize: NSSize {
        let width = (title as NSString).size(withAttributes: [.font: titleFont]).width
        return NSSize(width: ceil(width) + 16, height: 24)
    }

    override init(frame frameRect: NSRect) {
        super.init(frame: frameRect)
        setButtonType(.momentaryPushIn)
        isBordered = false
        focusRingType = .exterior
        font = .systemFont(ofSize: 12)
        title = "Details"
    }
    required init?(coder: NSCoder) { fatalError("Use init(frame:)") }

    override func viewDidChangeEffectiveAppearance() {
        super.viewDidChangeEffectiveAppearance()
        needsDisplay = true
    }

    override func draw(_ dirtyRect: NSRect) {
        // Resolve semantic colors during drawing, never cache resolved CGColors.
        let pressed = isEnabled && cell?.isHighlighted == true
        let shape = outline
        (pressed ? NSColor.selectedControlColor : .windowBackgroundColor).setFill()
        shape.fill()
        if NSWorkspace.shared.accessibilityDisplayShouldIncreaseContrast {
            NSColor.separatorColor.setStroke()
            shape.lineWidth = 1
            shape.stroke()
        }
        let textColor: NSColor = !isEnabled ? .disabledControlTextColor :
            (pressed ? .selectedControlTextColor : .linkColor)
        let attributes: [NSAttributedString.Key: Any] = [.font: titleFont, .foregroundColor: textColor]
        let text = title as NSString
        let size = text.size(withAttributes: attributes)
        text.draw(at: NSPoint(x: bounds.midX - size.width / 2,
                              y: bounds.midY - size.height / 2), withAttributes: attributes)
    }

    override var focusRingMaskBounds: NSRect { outline.bounds }
    override func drawFocusRingMask() {
        NSColor.black.setFill()
        outline.fill()
    }
}

/// Persistent status, shared by the host and Quick Look. The full coverage
/// explanation remains available in the anchored popover and accessibility help.
@MainActor
final class CoverageNoticeView: NSView {
    static let minimumHeight: CGFloat = 36
    static let preferredHeight: CGFloat = minimumHeight
    private(set) var notice: CoverageNotice?
    private let iconView = NSImageView(frame: .zero)
    private let titleLabel = NSTextField(wrappingLabelWithString: "")
    private let detailsButton = CoverageDetailsButton(frame: .zero)
    private var detailsPopover: NSPopover?
    private let accessibilityNotifications = NSWorkspace.shared.notificationCenter
    private let horizontalInset: CGFloat = 10
    private let verticalInset: CGFloat = 6
    private let iconSize: CGFloat = 14
    private let gap: CGFloat = 8

    override var isFlipped: Bool { true }
    override var allowsVibrancy: Bool { false }
    override var intrinsicContentSize: NSSize {
        NSSize(width: NSView.noIntrinsicMetric, height: fittingHeight(for: bounds.width > 0 ? bounds.width : 320))
    }

    private struct Layout {
        let titleWidth: CGFloat
        let titleHeight: CGFloat
        let rowHeight: CGFloat
        let buttonSize: NSSize
        let stacked: Bool
        let height: CGFloat
    }

    private func measuredLayout(for width: CGFloat) -> Layout {
        let finiteWidth = width.isFinite ? max(1, width) : 320
        let usableWidth = max(1, finiteWidth - 2 * horizontalInset)
        let buttonSize = detailsButton.intrinsicContentSize
        let inlineTitleWidth = usableWidth - iconSize - gap - gap - buttonSize.width
        let stacked = inlineTitleWidth < 100
        let titleWidth = max(1, stacked ? usableWidth - iconSize - gap : inlineTitleWidth)
        let textBounds = (titleLabel.stringValue as NSString).boundingRect(
            with: NSSize(width: max(1, titleWidth - 4), height: .greatestFiniteMagnitude),
            options: [.usesLineFragmentOrigin, .usesFontLeading],
            attributes: [.font: titleLabel.font ?? NSFont.systemFont(ofSize: 13, weight: .medium)])
        let titleHeight = max(16, ceil(textBounds.height) + 2)
        let rowHeight = max(titleHeight, stacked ? iconSize : buttonSize.height)
        let height = max(Self.minimumHeight, 2 * verticalInset + rowHeight +
                         (stacked ? 4 + buttonSize.height : 0))
        return Layout(titleWidth: titleWidth, titleHeight: titleHeight, rowHeight: rowHeight,
                      buttonSize: buttonSize, stacked: stacked, height: height)
    }

    /// Both AppKit's intrinsic layout and SwiftUI's size proposal use this measurement.
    func fittingHeight(for width: CGFloat) -> CGFloat {
        measuredLayout(for: max(1, width)).height
    }

    override init(frame frameRect: NSRect) {
        super.init(frame: frameRect)
        wantsLayer = true
        setAccessibilityIdentifier("coverage-notice")
        setContentHuggingPriority(.required, for: .vertical)
        setContentCompressionResistancePriority(.required, for: .vertical)
        iconView.imageScaling = .scaleProportionallyDown
        iconView.setAccessibilityIdentifier("coverage-notice-icon")
        iconView.setAccessibilityElement(false)
        titleLabel.font = .systemFont(ofSize: 13, weight: .medium)
        titleLabel.maximumNumberOfLines = 0
        titleLabel.lineBreakMode = .byWordWrapping
        titleLabel.setAccessibilityIdentifier("coverage-notice-title")
        detailsButton.target = self
        detailsButton.action = #selector(showDetails)
        detailsButton.setAccessibilityIdentifier("coverage-notice-details")
        for child in [iconView, titleLabel, detailsButton] { addSubview(child) }
        accessibilityNotifications.addObserver(self, selector: #selector(refreshAppearance),
            name: NSWorkspace.accessibilityDisplayOptionsDidChangeNotification, object: nil)
        refreshAppearance()
        isHidden = true
    }

    required init?(coder: NSCoder) { fatalError("Use init(frame:)") }
    deinit { accessibilityNotifications.removeObserver(self) }

    override func setFrameSize(_ newSize: NSSize) {
        let widthChanged = newSize.width != frame.width
        super.setFrameSize(newSize)
        if widthChanged { invalidateIntrinsicContentSize(); needsLayout = true }
    }

    override func layout() {
        super.layout()
        let measured = measuredLayout(for: bounds.width)
        let rowY = verticalInset
        iconView.frame = NSRect(x: horizontalInset, y: rowY + (measured.rowHeight - iconSize) / 2,
                                width: iconSize, height: iconSize)
        if titleLabel.preferredMaxLayoutWidth != measured.titleWidth {
            titleLabel.preferredMaxLayoutWidth = measured.titleWidth
        }
        titleLabel.frame = NSRect(x: horizontalInset + iconSize + gap,
            y: rowY + (measured.rowHeight - measured.titleHeight) / 2,
            width: measured.titleWidth, height: measured.titleHeight)
        detailsButton.frame = NSRect(x: max(horizontalInset, bounds.width - horizontalInset - measured.buttonSize.width),
            y: measured.stacked ? rowY + measured.rowHeight + 4 : rowY + (measured.rowHeight - measured.buttonSize.height) / 2,
            width: measured.buttonSize.width, height: measured.buttonSize.height)
    }

    override func viewDidChangeEffectiveAppearance() {
        super.viewDidChangeEffectiveAppearance()
        refreshAppearance()
    }

    @objc private func refreshAppearance() {
        titleLabel.textColor = .labelColor
        iconView.contentTintColor = notice?.kind == .geometry ? .systemOrange : .secondaryLabelColor
        needsDisplay = true
        iconView.needsDisplay = true
        titleLabel.needsDisplay = true
        detailsButton.needsDisplay = true
    }

    override func draw(_ dirtyRect: NSRect) {
        let outline = NSBezierPath(roundedRect: bounds.insetBy(dx: 0.5, dy: 0.5), xRadius: 5, yRadius: 5)
        NSColor.windowBackgroundColor.setFill()
        outline.fill()
        if NSWorkspace.shared.accessibilityDisplayShouldIncreaseContrast {
            NSColor.separatorColor.setStroke()
            outline.lineWidth = 1
            outline.stroke()
        }
        if notice?.kind == .geometry {
            NSColor.systemOrange.setFill()
            NSBezierPath(roundedRect: NSRect(x: 1, y: 7, width: 2, height: max(1, bounds.height - 14)),
                         xRadius: 1, yRadius: 1).fill()
        }
    }

    func update(_ notice: CoverageNotice?) {
        detailsPopover?.close()
        detailsPopover = nil
        self.notice = notice
        isHidden = notice == nil
        titleLabel.stringValue = notice?.title ?? ""
        let isGeometry = notice?.kind == .geometry
        let iconDescription = isGeometry ? "Warning" : "Information"
        iconView.image = NSImage(systemSymbolName: isGeometry ? "exclamationmark.triangle" : "info.circle",
                                 accessibilityDescription: iconDescription)
        iconView.setAccessibilityLabel(iconDescription)
        detailsButton.title = notice.map { "Details (\($0.warnings.count))" } ?? "Details"
        detailsButton.setAccessibilityLabel(notice.map { "Coverage warning details, \($0.warnings.count) warnings" })
        let explanation = notice.map { "\($0.title). \($0.message)\n\($0.details)" }
        setAccessibilityHelp(explanation)
        toolTip = explanation
        invalidateIntrinsicContentSize()
        needsLayout = true
        refreshAppearance()
    }

    @objc private func showDetails() {
        guard let notice else { return }
        let controller = NSViewController()
        let scroll = NSScrollView(frame: NSRect(x: 0, y: 0, width: 440, height: 240))
        scroll.hasVerticalScroller = true
        scroll.borderType = .noBorder
        let text = NSTextView(frame: scroll.bounds)
        text.isEditable = false
        text.isSelectable = true
        text.isRichText = false
        text.font = .systemFont(ofSize: 13)
        text.textColor = .textColor
        text.backgroundColor = .textBackgroundColor
        text.textContainerInset = NSSize(width: 12, height: 12)
        text.autoresizingMask = [.width]
        text.isVerticallyResizable = true
        text.isHorizontallyResizable = false
        text.textContainer?.widthTracksTextView = true
        text.string = "\(notice.title)\n\n\(notice.message)\n\n\(notice.details)"
        text.setAccessibilityLabel("Coverage warning details")
        scroll.documentView = text
        controller.view = scroll
        let popover = NSPopover()
        popover.behavior = .transient
        popover.contentSize = scroll.frame.size
        popover.contentViewController = controller
        detailsPopover = popover
        popover.show(relativeTo: detailsButton.bounds, of: detailsButton, preferredEdge: .maxY)
    }
}
