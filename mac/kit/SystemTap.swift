import CoreAudio
import Foundation
import SP1Host

enum TapError: LocalizedError {
    case unavailable
    case notReady(String)

    var errorDescription: String? {
        switch self {
        case .unavailable: "macOS did not let SP1 tap the system audio."
        case .notReady(let name): "\(name) cannot be used as an output for SP1."
        }
    }
}

/// Takes what every other app plays and plays it back processed on one output.
///
/// The tap and the output live in one private aggregate device, so both run on the clock of the output. Apps are only
/// silenced while the tap is read: when SP1 stops, for whatever reason, macOS plays them directly again.
@MainActor
final class SystemTap {
    let renderer: Renderer
    let sampleRate: Double
    private let tap: AudioHardwareTap
    private let aggregate: AudioHardwareAggregateDevice
    private var io: AudioDeviceIOProcID?

    static func open(on output: OutputDevice) async throws -> SystemTap {
        let system = AudioHardwareSystem.shared
        // without this exclusion our own output would come back in
        guard let own = try system.process(for: getpid()), own.id != kAudioObjectUnknown else { throw TapError.unavailable }
        let description = CATapDescription(stereoGlobalTapButExcludeProcesses: [own.id])
        description.name = "SP1"
        description.isPrivate = true
        description.muteBehavior = .mutedWhenTapped
        guard let tap = try system.makeProcessTap(description: description) else { throw TapError.unavailable }

        var made: AudioHardwareAggregateDevice?
        do {
            guard let aggregate = try system.makeAggregateDevice(description: [
                kAudioAggregateDeviceNameKey: "SP1",
                kAudioAggregateDeviceUIDKey: "SP1-\(UUID().uuidString)",
                kAudioAggregateDeviceIsPrivateKey: true,
                kAudioAggregateDeviceIsStackedKey: false,
                // nothing runs until an app plays, an idle Mac can sleep
                kAudioAggregateDeviceTapAutoStartKey: true,
                kAudioAggregateDeviceMainSubDeviceKey: output.uid,
                kAudioAggregateDeviceSubDeviceListKey: [[kAudioSubDeviceUIDKey: output.uid]],
                kAudioAggregateDeviceTapListKey: [[kAudioSubTapUIDKey: description.uuid.uuidString, kAudioSubTapDriftCompensationKey: true]],
            ]) else { throw TapError.notReady(output.name) }
            made = aggregate
            // the streams turn up a moment after the device does
            for _ in 0..<40 where try !isReady(aggregate) { try await Task.sleep(for: .milliseconds(50)) }
            guard try isReady(aggregate) else { throw TapError.notReady(output.name) }
            return try SystemTap(tap: tap, aggregate: aggregate, output: output)
        } catch {
            if let made { try? system.destroyAggregateDevice(made) }
            try? system.destroyProcessTap(tap)
            throw error
        }
    }

    private static func isReady(_ device: AudioHardwareDevice) throws -> Bool {
        try device.inputStreamConfiguration.last?.mNumberChannels == 2 && !device.outputStreamConfiguration.isEmpty && device.nominalSampleRate > 0
    }

    private init(tap: AudioHardwareTap, aggregate: AudioHardwareAggregateDevice, output: OutputDevice) throws {
        sampleRate = try aggregate.nominalSampleRate
        guard let renderer = Renderer(sampleRate: sampleRate) else { throw TapError.notReady(output.name) }
        self.renderer = renderer
        self.tap = tap
        self.aggregate = aggregate

        // taps come after the inputs of the output device
        let inputs = UInt32(try aggregate.inputStreamConfiguration.count)
        let channels = try aggregate.outputStreamConfiguration.reduce(0) { $0 + $1.mNumberChannels }
        let stereo = try output.device.preferredOutputChannelsForStereo.map { $0 > 0 ? $0 - 1 : 0 }
        let (left, right) = stereo.count == 2 && stereo.allSatisfy { $0 < channels } ? (stereo[0], stereo[1]) : (0, min(1, channels - 1))
        sp1_host_set_layout(renderer.host, inputs - 1, left, right)

        var io: AudioDeviceIOProcID?
        let status = AudioDeviceCreateIOProcID(aggregate.id, sp1_host_io, UnsafeMutableRawPointer(renderer.host), &io)
        guard status == noErr, let io else { throw AudioHardwareError(status) }
        self.io = io
        if inputs > 1 {
            let status = sp1_host_mute_other_inputs(aggregate.id, io, inputs - 1, inputs)
            guard status == noErr else {
                AudioDeviceDestroyIOProcID(aggregate.id, io)
                self.io = nil
                throw AudioHardwareError(status)
            }
        }
    }

    func start() throws { try aggregate.start(IOProcID: io) }

    /// Back to waiting for the first app that plays.
    func rearm() throws {
        try aggregate.stop(IOProcID: io)
        try start()
    }

    /// The renderer must outlive the last callback, so this runs to the end before anything is released.
    func close() {
        guard let io else { return }
        self.io = nil
        AudioDeviceStop(aggregate.id, io)
        AudioDeviceDestroyIOProcID(aggregate.id, io)
        try? AudioHardwareSystem.shared.destroyAggregateDevice(aggregate)
        try? AudioHardwareSystem.shared.destroyProcessTap(tap)
    }

    isolated deinit { close() }
}
