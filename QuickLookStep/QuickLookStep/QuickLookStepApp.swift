//
//  QuickLookStepApp.swift
//  QuickLookStep
//
//  Created by John Boiles on 7/14/25.
//

import SwiftUI

@main
struct QuickLookStepApp: App {
    @NSApplicationDelegateAdaptor(HostApplicationDelegate.self) private var applicationDelegate

    var body: some Scene {
        WindowGroup(id: "viewer", for: HostOpenRequest.self) { $request in
            HostWindowRoot(applicationDelegate: applicationDelegate, request: request)
        }
    }
}

/// A window can later display a dropped file, so URL alone is not its identity.
struct HostOpenRequest: Codable, Hashable {
    var id = UUID()
    let url: URL
}

/// SwiftUI continues to own document URL routing and window creation. Keep only
/// its open-window action, never a closed host view or the scene it displayed.
private struct HostWindowRoot: View {
    @Environment(\.openWindow) private var openWindow
    @StateObject private var reference = HostWindowReference()
    let applicationDelegate: HostApplicationDelegate
    let request: HostOpenRequest?

    var body: some View {
        QuickLookStepHostView(initialFileURL: request?.url,
                             onFileOpen: { applicationDelegate.fileOpened(in: reference) })
            .background(HostWindowReader(reference: reference, attached: {
                applicationDelegate.presentPendingFileWindow()
            }))
            .onAppear {
                let action = openWindow
                applicationDelegate.openViewer = { action(id: "viewer") }
                applicationDelegate.openFileViewer = { action(id: "viewer", value: $0) }
                applicationDelegate.reopenPending = false
                applicationDelegate.drainPendingFiles()
            }
    }
}

/// Weak ownership avoids a window -> SwiftUI view -> window retention cycle.
@MainActor
private final class HostWindowReference: ObservableObject {
    weak var window: NSWindow?
}

private struct HostWindowReader: NSViewRepresentable {
    let reference: HostWindowReference
    let attached: () -> Void
    func makeNSView(context: Context) -> Reader {
        Reader(reference: reference, attached: attached)
    }
    func updateNSView(_ nsView: Reader, context: Context) { }
    final class Reader: NSView {
        let reference: HostWindowReference
        let attached: () -> Void
        init(reference: HostWindowReference, attached: @escaping () -> Void) {
            self.reference = reference; self.attached = attached
            super.init(frame: .zero)
        }
        required init?(coder: NSCoder) { fatalError("Programmatic window observer") }
        override func viewDidMoveToWindow() {
            super.viewDidMoveToWindow()
            reference.window = window
            if let window {
                // Viewer state can change through drops and is not a persisted
                // document. Restoring the initial request could reopen a stale
                // file; restoring an untyped window would show an empty viewer.
                window.isRestorable = false
                attached()
            }
        }
    }
}

@MainActor
final class HostApplicationDelegate: NSObject, NSApplicationDelegate {
    var openViewer: (() -> Void)?
    var openFileViewer: ((HostOpenRequest) -> Void)?
    var reopenPending = false
    private var pendingFiles: [HostOpenRequest] = []
    private var finishedLaunching = false
    private weak var pendingFileWindow: HostWindowReference?

    func application(_ sender: NSApplication, open urls: [URL]) {
        // SwiftUI's onOpenURL handles the first URL in a document-open batch;
        // AppKit forwards the remaining URLs here. Cold launch can deliver them
        // before a root has installed its environment's open-window action.
        pendingFiles += urls.filter(\.isFileURL).map { HostOpenRequest(url: $0) }
        drainPendingFiles()
    }

    func drainPendingFiles() {
        guard let openFileViewer else { return }
        let requests = pendingFiles
        pendingFiles.removeAll()
        for request in requests { openFileViewer(request) }
    }

    func applicationDidFinishLaunching(_ notification: Notification) {
        finishedLaunching = true
        presentPendingFileWindow()
    }

    fileprivate func fileOpened(in reference: HostWindowReference) {
        pendingFileWindow = reference
        presentPendingFileWindow()
    }

    fileprivate func presentPendingFileWindow() {
        guard finishedLaunching, let window = pendingFileWindow?.window else { return }
        pendingFileWindow = nil
        // SwiftUI can create an empty default window after the file recipient
        // during launch. Present the actual recipient once startup completes.
        // Never wait for conversion: a later result must not steal user focus.
        window.makeKeyAndOrderFront(nil)
    }

    func applicationShouldHandleReopen(_ sender: NSApplication, hasVisibleWindows flag: Bool) -> Bool {
        // Preserve AppKit's existing-window/minimized-window behavior. Menu and
        // auxiliary windows must not be mistaken for a closed model window.
        guard !flag, !sender.windows.contains(where: { $0.isMiniaturized }) else { return true }
        guard let openViewer else { return true }
        if !reopenPending {
            reopenPending = true
            openViewer()
        }
        return false
    }
}
