import Foundation

/// Shared by the host and preview within each process. Native conversion is
/// synchronous and cannot safely be interrupted once a job has started.
enum SceneConversionExecutor {
    private static let queue = DispatchQueue(
        label: "com.johnboiles.QuickLookStep.conversion", qos: .userInitiated
    )

    static func enqueue(_ work: @escaping () -> Void) {
        queue.async { work() }
    }
}

/// One active operation and one replaceable pending operation per consumer.
/// The executor retains a pump, not each superseded operation's payload.
/// Mutable scheduling state is locked; operations and callbacks run unlocked.
final class LatestWorkScheduler<Output>: @unchecked Sendable {
    /// A one-shot completion gate, also usable before submission. Cancellation
    /// completes the request, but never interrupts the operation or its cleanup.
    final class Request: @unchecked Sendable {
        private let lock = NSLock()
        private var registered = false
        private var cancelled = false
        private var finished = false
        private var completion: ((Result<Output, Error>) -> Void)?

        func cancel() {
            lock.lock()
            cancelled = true
            let callback = completion
            completion = nil
            if registered { finished = true }
            lock.unlock()
            callback?(.failure(CancellationError()))
        }

        fileprivate func register(_ callback: @escaping (Result<Output, Error>) -> Void) -> Bool {
            lock.lock()
            precondition(!registered, "A load request can only be submitted once")
            registered = true
            let accepted = !cancelled
            if accepted { completion = callback }
            else { finished = true }
            lock.unlock()
            if !accepted { callback(.failure(CancellationError())) }
            return accepted
        }

        fileprivate func begin() -> Bool {
            lock.lock()
            defer { lock.unlock() }
            return registered && !cancelled && !finished
        }

        fileprivate func finish(_ result: Result<Output, Error>) {
            lock.lock()
            let callback = completion
            completion = nil
            finished = true
            lock.unlock()
            callback?(result)
        }
    }

    private struct Job {
        let request: Request
        let operation: () throws -> Output
    }

    private let lock = NSLock()
    private let enqueue: (@escaping () -> Void) -> Void
    private var pending: Job?
    private var active: Request?
    private var pumpScheduled = false

    /// An injected executor must serialize its callbacks, like the default queue.
    init(enqueue: @escaping (@escaping () -> Void) -> Void = SceneConversionExecutor.enqueue) {
        self.enqueue = enqueue
    }

    /// A new request supersedes this consumer's queued and active requests.
    /// Completions may run synchronously or on a worker/cancelling thread;
    /// consumers dispatch UI delivery to the main actor and check their identity.
    @discardableResult
    func submit(_ request: Request = Request(), operation: @escaping () throws -> Output,
                completion: @escaping (Result<Output, Error>) -> Void) -> Request {
        guard request.register(completion) else { return request }
        lock.lock()
        let previousPending = pending
        let previousActive = active
        pending = Job(request: request, operation: operation)
        let schedule = !pumpScheduled
        pumpScheduled = true
        lock.unlock()

        previousPending?.request.cancel()
        previousActive?.cancel()
        if schedule { enqueue { self.runNext() } }
        return request
    }

    func cancel() {
        lock.lock()
        let previousPending = pending
        let previousActive = active
        pending = nil
        lock.unlock()
        previousPending?.request.cancel()
        previousActive?.cancel()
    }

    private func runNext() {
        lock.lock()
        guard let job = pending else {
            pumpScheduled = false
            lock.unlock()
            return
        }
        pending = nil
        // Claim the start while holding the same lock used by replacement.
        // Request.begin only inspects locked state; it invokes no callbacks.
        let shouldRun = job.request.begin()
        active = shouldRun ? job.request : nil
        lock.unlock()

        // Claiming above is the start boundary. Later cancellation suppresses delivery
        // while allowing the synchronous operation and its defers to finish.
        if shouldRun {
            job.request.finish(Result { try job.operation() })
        }

        lock.lock()
        active = nil
        let schedule = pending != nil
        if !schedule { pumpScheduled = false }
        lock.unlock()
        // One operation per turn preserves fairness across independent owners.
        if schedule { enqueue { self.runNext() } }
    }
}
