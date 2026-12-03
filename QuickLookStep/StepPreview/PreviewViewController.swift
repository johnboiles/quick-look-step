//
//  PreviewViewController.swift
//  StepPreview
//
//  Created by John Boiles on 7/14/25.
//

import Cocoa
import Quartz
import SceneKit

@MainActor
class PreviewViewController: NSViewController, QLPreviewingController {

    @IBOutlet var scnView: SCNView!

    private let loads = LatestWorkScheduler<SceneBuilder.PreviewResult>()
    private var currentRequest: UUID?
    private(set) var previewResult: SceneBuilder.PreviewResult?
    private(set) var coverageNotice: CoverageNotice?
    private(set) var coverageNoticeView = CoverageNoticeView(frame: .zero)

    override var nibName: NSNib.Name? {
        return NSNib.Name("PreviewViewController")
    }

    override func loadView() {
        super.loadView()
        scnView.allowsCameraControl = true
        scnView.backgroundColor = .clear
        scnView.autoenablesDefaultLighting = false

        addVersionWatermark()
        installCoverageNotice()
    }

    func preparePreviewOfFile(at url: URL) async throws {
        let identity = UUID()
        currentRequest = identity
        loads.cancel()
        installCoverageNotice()
        clearPreview()
        let request = LatestWorkScheduler<SceneBuilder.PreviewResult>.Request()

        // The token exists before installing the continuation, so cancellation
        // before enqueue is also completed exactly once. Active native work
        // keeps its security scope until it finishes; cancellation never aborts it.
        let result: Result<SceneBuilder.PreviewResult, Error> = await withTaskCancellationHandler(operation: {
            await withCheckedContinuation { continuation in
                loads.submit(request, operation: {
                    try autoreleasepool {
                        let scoped = url.startAccessingSecurityScopedResource()
                        defer {
                            if scoped { url.stopAccessingSecurityScopedResource() }
                        }
                        return try SceneBuilder.preview(for: url)
                    }
                }, completion: { continuation.resume(returning: $0) })
            }
        }, onCancel: { request.cancel() })

        // A previous request may finish after Quick Look selects another file.
        // Neither its scene nor its error should replace the current preview.
        do {
            try Task.checkCancellation()
            guard currentRequest == identity else { throw CancellationError() }
            let preview = try result.get()
            previewResult = preview
            coverageNotice = preview.notice
            coverageNoticeView.update(preview.notice)
            scnView.scene = preview.scene
            scnView.pointOfView = preview.scene.rootNode.childNode(withName: "camera", recursively: true)
        } catch {
            if currentRequest == identity { clearPreview() }
            throw error
        }
    }

    override func viewWillDisappear() {
        super.viewWillDisappear()
        currentRequest = nil
        loads.cancel()
        clearPreview()
    }

    private func clearPreview() {
        previewResult = nil
        coverageNotice = nil
        coverageNoticeView.update(nil)
        scnView?.scene = nil
        scnView?.pointOfView = nil
    }

    private func installCoverageNotice() {
        // Loading the nib can install the banner itself. Resolve the view before
        // checking ownership so first preparation cannot add duplicate constraints.
        let container: NSView = view
        guard coverageNoticeView.superview == nil else { return }
        coverageNoticeView.translatesAutoresizingMaskIntoConstraints = false
        container.addSubview(coverageNoticeView)
        NSLayoutConstraint.activate([
            coverageNoticeView.leadingAnchor.constraint(equalTo: container.leadingAnchor, constant: 8),
            coverageNoticeView.trailingAnchor.constraint(equalTo: container.trailingAnchor, constant: -8),
            coverageNoticeView.topAnchor.constraint(equalTo: container.topAnchor, constant: 8),
            coverageNoticeView.heightAnchor.constraint(greaterThanOrEqualToConstant: CoverageNoticeView.minimumHeight)
        ])
    }

    private func addVersionWatermark() {
        let label = NSTextField(labelWithString: versionString())
        label.font = NSFont.systemFont(ofSize: 10)
        label.textColor = NSColor.labelColor.withAlphaComponent(0.2)
        label.alignment = .right
        label.translatesAutoresizingMaskIntoConstraints = false

        view.addSubview(label)
        NSLayoutConstraint.activate([
            label.trailingAnchor.constraint(equalTo: view.trailingAnchor, constant: -6),
            label.bottomAnchor.constraint(equalTo: view.bottomAnchor, constant: -4)
        ])
    }

    private func versionString() -> String {
        let info = Bundle.main.infoDictionary
        let version = info?["CFBundleShortVersionString"] as? String ?? "0"
        let build = info?["CFBundleVersion"] as? String ?? "0"
        return "STEPfast test · QuickLookStep v\(version) (\(build))"
    }

}
