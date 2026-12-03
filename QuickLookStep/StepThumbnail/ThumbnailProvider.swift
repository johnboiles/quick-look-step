//
//  ThumbnailProvider.swift
//  StepThumbnail
//
//  Created by John Boiles on 7/14/25.
//

import QuickLookThumbnailing
import SceneKit
import Cocoa
import Metal

class ThumbnailProvider: QLThumbnailProvider {
    private static let conversionQueue = DispatchQueue(label: "com.johnboiles.QuickLookStep.thumbnail", qos: .userInitiated)
    override func provideThumbnail(for request: QLFileThumbnailRequest, _ handler: @escaping (QLThumbnailReply?, Error?) -> Void) {
        // Finder may need every item in a directory: these independent requests
        // remain FIFO. The provider SDK exposes no per-request cancellation hook.
        Self.conversionQueue.async {
            // Drain temporary SceneKit/Metal objects after each request instead
            // of retaining them until the dispatch queue's next pool drain.
            let result: Result<QLThumbnailReply, Error> = autoreleasepool {
                Result {
                    let scoped = request.fileURL.startAccessingSecurityScopedResource()
                    defer { if scoped { request.fileURL.stopAccessingSecurityScopedResource() } }
                    let cgImage = try Self.renderImage(for: request.fileURL,
                        pointSize: request.maximumSize, scale: CGFloat(request.scale))
                    let reply = QLThumbnailReply(contextSize: request.maximumSize, drawing: { ctx in
                        Self.draw(cgImage, in: ctx)
                    })

                    return reply
                }
            }
            // The reply retains the CGImage; scene/native cleanup precedes
            // delivery. Both success and error call the handler exactly once.
            switch result {
            case .success(let reply): handler(reply, nil)
            case .failure(let error): handler(nil, error)
            }
        }
    }

    // Shared with the no-window candidate harness; Finder uses the same path.
    static func renderImage(for url: URL, pointSize: CGSize, scale: CGFloat,
                            providerURL: URL? = nil) throws -> CGImage {
        let scene = try SceneBuilder.scene(for: url, providerURL: providerURL)
        let renderer = SCNRenderer(device: MTLCreateSystemDefaultDevice(), options: nil)
        renderer.scene = scene
        renderer.pointOfView = scene.rootNode.childNode(withName: "camera", recursively: true)
        let pixelSize = CGSize(width: pointSize.width * scale, height: pointSize.height * scale)
        let t0 = CFAbsoluteTimeGetCurrent()
        let image = renderer.snapshot(atTime: 0, with: pixelSize, antialiasingMode: .multisampling4X)
        NSLog("renderer.snapshot finished in %.2f ms", (CFAbsoluteTimeGetCurrent() - t0) * 1000)
        guard let cgImage = image.cgImage(forProposedRect: nil, context: nil, hints: nil) else {
            throw NSError(domain: "ThumbnailProvider", code: 2,
                userInfo: [NSLocalizedDescriptionKey: "Failed to create CGImage from snapshot"])
        }
        return cgImage
    }

    static func draw(_ image: CGImage, in context: CGContext) -> Bool {
        // Quick Look scales the bitmap by request.scale. Draw in
        // its actual user-space bounds, including Retina output.
        context.draw(image, in: context.boundingBoxOfClipPath)
        return true
    }

}
