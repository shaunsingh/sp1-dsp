import AppKit
import CoreAudio
import Observation
import OSLog
import SP1Host

private let log = Logger(subsystem: "community.sp1.mac", category: "audio")

/// The one object behind the menu: a switch, the settings and where the sound goes.
@MainActor
@Observable
public final class Player {
    public enum State: Equatable {
        case off, starting, waiting, playing
        /// Apps play but only silence arrives, which is how macOS answers without the permission.
        case unheard
        case failed(String)
    }

    public private(set) var state = State.off
    public private(set) var outputName: String?
    public private(set) var route = Route.headphones

    public var isOn: Bool {
        didSet {
            guard isOn != oldValue else { return }
            defaults.set(isOn, forKey: Key.isOn)
            restart()
        }
    }

    public var settings: ChainSettings {
        didSet {
            guard settings != oldValue else { return }
            defaults.set(try? JSONEncoder().encode(settings), forKey: Key.settings)
            apply()
        }
    }

    /// EQ slot, bypass and loudness reference of the output in use.
    public var current: RouteSettings {
        get { settings[route] }
        set { settings[route] = newValue }
    }

    private enum Key {
        static let isOn = "isOn", settings = "settings"
    }

    @ObservationIgnored private let defaults: UserDefaults
    @ObservationIgnored private var output: OutputDevice?
    @ObservationIgnored private var tap: SystemTap?
    @ObservationIgnored private var starting: Task<Void, Never>?
    @ObservationIgnored private var watching: Task<Void, Never>?
    @ObservationIgnored private var systemListener: PropertyListener?
    @ObservationIgnored private var deviceListeners: [PropertyListener] = []
    @ObservationIgnored private var wakes: Task<Void, Never>?

    public init(defaults: UserDefaults = .standard) {
        self.defaults = defaults
        isOn = defaults.bool(forKey: Key.isOn)
        settings = defaults.data(forKey: Key.settings).flatMap { try? JSONDecoder().decode(ChainSettings.self, from: $0) } ?? ChainSettings()
        followOutput()
        systemListener = PropertyListener(AudioHardwareSystem.shared, kAudioHardwarePropertyDefaultOutputDevice) { [weak self] in
            self?.followOutput()
            self?.restart()
        }
        wakes = Task { [weak self] in
            for await _ in NSWorkspace.shared.notificationCenter.notifications(named: NSWorkspace.didWakeNotification).map({ _ in () }) {
                self?.restart()
            }
        }
        if isOn { restart() }
    }

    public func load(_ url: URL) async throws {
        settings = try await ConfigFile.load(url, into: settings)
    }

    /// Gives the sound back to macOS at once, for quitting.
    public func shutDown() {
        starting?.cancel()
        watching?.cancel()
        tap?.close()
        tap = nil
    }

    private func followOutput() {
        output = (try? AudioHardwareSystem.shared.defaultOutputDevice).flatMap { try? OutputDevice($0) }
        outputName = output?.name
        route = output?.route ?? .headphones
        deviceListeners = output?.onFormatChange { [weak self] in
            self?.followOutput()
            self?.restart()
        } ?? []
        if let volume = output?.onVolumeChange({ [weak self] in self?.apply() }) { deviceListeners.append(volume) }
    }

    private func apply() {
        guard let output else { return }
        tap?.renderer.apply(settings, route: route, volume: output.volume)
    }

    private func restart() {
        shutDown()
        guard isOn else {
            state = .off
            return
        }
        state = .starting
        starting = Task {
            do {
                // a new device announces itself several times over
                try await Task.sleep(for: .milliseconds(150))
                guard let output else { throw TapError.notReady("No output") }
                let opened = try await SystemTap.open(on: output)
                guard !Task.isCancelled else { return opened.close() }
                tap = opened
                apply()
                try opened.start()
                log.notice("on \(output.name, privacy: .public) as \(self.route.rawValue, privacy: .public) at \(opened.sampleRate) Hz")
                state = .waiting
                watching = Task { await watch(opened) }
            } catch is CancellationError {
            } catch {
                // a newer start already took over
                guard !Task.isCancelled else { return }
                log.error("start failed: \(error.localizedDescription, privacy: .public)")
                shutDown()
                state = .failed(error.localizedDescription)
            }
        }
    }

    private static var othersPlay: Bool {
        let processes = (try? AudioHardwareSystem.shared.processes) ?? []
        return processes.contains { (try? $0.pid) != getpid() && (try? $0.isRunningOutput) == true }
    }

    private func watch(_ tap: SystemTap) async {
        var was = tap.renderer.stats, quiet = 0
        while (try? await Task.sleep(for: .seconds(1), tolerance: .milliseconds(200))) != nil {
            let now = tap.renderer.stats
            let runs = now.cycles != was.cycles, sounds = now.heard != was.heard
            if now.starved != was.starved || now.dropped != was.dropped {
                log.warning("starved \(now.starved) dropped \(now.dropped) frames")
            }
            was = now
            quiet = sounds || !runs ? 0 : quiet + 1
            if sounds {
                state = .playing
            } else if !runs {
                state = .waiting
            } else if quiet == 3, now.heard == 0, Self.othersPlay {
                state = .unheard
            } else if quiet >= 10, !Self.othersPlay {
                // a running device keeps the Mac awake
                quiet = 0
                try? tap.rearm()
            }
        }
    }
}
