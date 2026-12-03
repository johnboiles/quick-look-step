import SwiftUI
import SceneKit
import Quartz
import Metal
import AppKit
import UniformTypeIdentifiers

/// Root UI used inside the demo host macOS app.
struct QuickLookStepHostView: View {
    var initialFileURL: URL? = nil
    var onFileOpen: () -> Void = {}
    @State private var loadedInitialFile = false
    @State private var scene: SCNScene? = nil
    @State private var coverageNotice: CoverageNotice? = nil
    @State private var loadError: String? = nil
    @State private var isTargeted: Bool = false
    @State private var isLoading: Bool = false
    @State private var loadingName: String = ""
    @State private var loadedName: String? = nil
    @State private var currentRequest: UUID? = nil
    @State private var loads = LatestWorkScheduler<SceneBuilder.PreviewResult>()

    var body: some View {
        VStack(spacing: 0) {
            if let coverageNotice {
                NativeCoverageNotice(notice: coverageNotice)
                    .frame(maxWidth: .infinity)
                    .padding(.horizontal, 10)
                    .padding(.top, 10)
            }
            ZStack {
                if let scene {
                    SceneKitView(scene: scene)
                        .frame(maxWidth: .infinity, maxHeight: .infinity)
                } else if !isLoading {
                    Text("Drop a STEP, 3MF or FCStd file")
                        .font(.headline)
                        .foregroundStyle(.secondary)
                }

                if isLoading {
                    ProgressView(loadingName)
                        .padding(16)
                        .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 12))
                }

                if let loadError {
                    VStack {
                        Spacer()
                        Text(loadError)
                            .foregroundStyle(.red)
                            .textSelection(.enabled)
                            .padding()
                    }
                }
            }
            .frame(maxWidth: .infinity, maxHeight: .infinity)
            .overlay(alignment: .topLeading) {
                VStack(alignment: .leading, spacing: 3) {
                    Text("STEPfast test")
                    if let loadedName { Text(loadedName).lineLimit(1) }
                }
                .font(.caption)
                .foregroundStyle(.secondary)
                .padding(10)
                .allowsHitTesting(false)
            }
        }
        .frame(maxWidth: .infinity, maxHeight: .infinity)
        .contentShape(Rectangle())
        .onDrop(of: [UTType.fileURL, UTType.url, UTType.item], isTargeted: $isTargeted) { providers in
            let types = [UTType.fileURL.identifier, UTType.url.identifier, UTType.item.identifier]
            guard let provider = providers.first(where: { provider in
                types.contains { provider.hasItemConformingToTypeIdentifier($0) }
            }), let type = types.first(where: { provider.hasItemConformingToTypeIdentifier($0) }) else {
                return false
            }

            // Resolve just the first eligible provider. This also avoids a
            // shared array mutated by concurrent item-provider callbacks.
            let request = UUID()
            currentRequest = request
            loads.cancel()
            clearPreview()
            loadError = nil
            isLoading = true
            loadingName = "Reading dropped file…"
            provider.loadItem(forTypeIdentifier: type, options: nil) { item, error in
                let url = Self.fileURL(from: item)
                DispatchQueue.main.async {
                    guard currentRequest == request else { return }
                    if let url {
                        loadStep(url, request: request)
                    } else {
                        isLoading = false
                        loadError = error?.localizedDescription ?? "Drop a local STEP, 3MF or FCStd file."
                    }
                }
            }
            return true
        }
        .background(isTargeted ? Color.accentColor.opacity(0.2) : Color.clear)
        .onChange(of: initialFileURL, initial: true) { _, url in
            guard !loadedInitialFile, let url, url.isFileURL else { return }
            loadedInitialFile = true
            onFileOpen()
            loadStep(url)
        }
        // Respond when the app is launched/opened with a file (Finder double-click, `open` CLI, etc.)
        .onOpenURL { url in
            guard url.isFileURL else { return }
            onFileOpen()
            loadStep(url)
        }
        .onDisappear {
            currentRequest = nil
            loads.cancel()
            isLoading = false
            clearPreview()
        }
    }

    // MARK: - Loading
    private func loadStep(_ url: URL, request: UUID = UUID()) {
        currentRequest = request
        clearPreview()
        loadError = nil
        isLoading = true
        loadingName = "Loading \(url.lastPathComponent)…"

        loads.submit(operation: {
            try autoreleasepool {
                let scoped = url.startAccessingSecurityScopedResource()
                defer {
                    if scoped { url.stopAccessingSecurityScopedResource() }
                }
                return try SceneBuilder.preview(for: url)
            }
        }, completion: { result in
            DispatchQueue.main.async {
                guard currentRequest == request else { return }
                isLoading = false
                switch result {
                case .success(let preview):
                    scene = preview.scene
                    coverageNotice = preview.notice
                    loadedName = url.lastPathComponent
                case .failure(let error):
                    clearPreview()
                    loadError = "\(url.lastPathComponent): \(error.localizedDescription)"
                }
            }
        })
    }

    private func clearPreview() {
        scene = nil
        coverageNotice = nil
        loadedName = nil
    }

    nonisolated private static func fileURL(from item: NSSecureCoding?) -> URL? {
        if let url = item as? URL { return url.isFileURL ? url : nil }
        let text: String?
        if let string = item as? String {
            text = string
        } else if let data = item as? Data {
            text = String(data: data, encoding: .utf8)
        } else {
            text = nil
        }
        guard let text else { return nil }
        if let url = URL(string: text), url.isFileURL { return url }
        return text.hasPrefix("/") ? URL(fileURLWithPath: text) : nil
    }
}

private struct NativeCoverageNotice: NSViewRepresentable {
    let notice: CoverageNotice

    func makeNSView(context: Context) -> CoverageNoticeView {
        let view = CoverageNoticeView(frame: .zero)
        view.update(notice)
        return view
    }

    func updateNSView(_ nsView: CoverageNoticeView, context: Context) {
        nsView.update(notice)
    }

    func sizeThatFits(_ proposal: ProposedViewSize, nsView: CoverageNoticeView, context: Context) -> CGSize? {
        let proposedWidth = proposal.width.flatMap { $0.isFinite ? $0 : nil }
        let currentWidth = nsView.bounds.width.isFinite && nsView.bounds.width > 0 ? nsView.bounds.width : 320
        let width = max(1, proposedWidth ?? currentWidth)
        return CGSize(width: width, height: nsView.fittingHeight(for: width))
    }
}
