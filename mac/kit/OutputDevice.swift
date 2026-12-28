import CoreAudio
import Foundation

extension AudioHardwareObject {
    /// Nil when the object has no such property.
    func value<T: BitwiseCopyable>(_ selector: AudioObjectPropertySelector, scope: AudioObjectPropertyScope = kAudioObjectPropertyScopeGlobal,
                                   element: AudioObjectPropertyElement = kAudioObjectPropertyElementMain, as type: T.Type) -> T? {
        let address = PropertyAddress(selector, scope: scope, element: element)
        guard hasProperty(address: address), let data = try? propertyData(address: address), data.count >= MemoryLayout<T>.size else { return nil }
        return data.withUnsafeBytes { $0.loadUnaligned(as: T.self) }
    }
}

/// Calls back on the main actor until it is released.
@MainActor
final class PropertyListener {
    private let id: AudioObjectID
    private var address: AudioObjectPropertyAddress
    private let block: AudioObjectPropertyListenerBlock

    init(_ object: AudioHardwareObject, _ selector: AudioObjectPropertySelector,
         scope: AudioObjectPropertyScope = kAudioObjectPropertyScopeGlobal,
         element: AudioObjectPropertyElement = kAudioObjectPropertyElementMain, onChange: @escaping @MainActor () -> Void) {
        id = object.id
        address = PropertyAddress(selector, scope: scope, element: element)
        block = { _, _ in MainActor.assumeIsolated(onChange) }
        AudioObjectAddPropertyListenerBlock(id, &address, .main, block)
    }

    isolated deinit { AudioObjectRemovePropertyListenerBlock(id, &address, .main, block) }
}

struct OutputDevice {
    let device: AudioHardwareDevice
    let uid: String
    let name: String
    let route: Route

    init(_ device: AudioHardwareDevice) throws {
        self.device = device
        uid = try device.uid
        name = try device.name
        route = Self.route(transport: try device.transportType,
                           source: device.value(kAudioDevicePropertyDataSource, scope: kAudioObjectPropertyScopeOutput, as: UInt32.self))
    }

    /// Spatial cues only work on headphones, so anything that is most likely a loudspeaker counts as one.
    static func route(transport: UInt32, source: UInt32?) -> Route {
        switch transport {
        case kAudioDeviceTransportTypeBluetooth, kAudioDeviceTransportTypeBluetoothLE: .bluetooth
        case kAudioDeviceTransportTypeBuiltIn: source == 0x6973_706B ? .speakers : .headphones // 'ispk'
        case kAudioDeviceTransportTypeHDMI, kAudioDeviceTransportTypeDisplayPort, kAudioDeviceTransportTypeAirPlay: .speakers
        default: .headphones
        }
    }

    /// The main control, or the left channel where a device only has one for each side.
    private var volumeElement: AudioObjectPropertyElement? {
        let left = (try? device.preferredOutputChannelsForStereo)?.first ?? 1
        return [kAudioObjectPropertyElementMain, left].first {
            device.hasProperty(address: PropertyAddress(kAudioDevicePropertyVolumeDecibels, scope: kAudioObjectPropertyScopeOutput, element: $0))
        }
    }

    /// Full scale without a volume control, the loudness curve is flat there.
    var volume: Double {
        guard let element = volumeElement,
              let db = device.value(kAudioDevicePropertyVolumeDecibels, scope: kAudioObjectPropertyScopeOutput, element: element, as: Float32.self),
              db.isFinite else { return 0 }
        return min(Double(db), 0)
    }

    @MainActor
    func onVolumeChange(_ action: @escaping @MainActor () -> Void) -> PropertyListener? {
        volumeElement.map {
            PropertyListener(device, kAudioDevicePropertyVolumeDecibels, scope: kAudioObjectPropertyScopeOutput, element: $0, onChange: action)
        }
    }

    /// The chain has to be rebuilt after any of these.
    @MainActor
    func onFormatChange(_ action: @escaping @MainActor () -> Void) -> [PropertyListener] {
        [PropertyListener(device, kAudioDevicePropertyNominalSampleRate, onChange: action),
         PropertyListener(device, kAudioDevicePropertyDeviceIsAlive, onChange: action),
         PropertyListener(device, kAudioDevicePropertyStreamConfiguration, scope: kAudioObjectPropertyScopeOutput, onChange: action),
         PropertyListener(device, kAudioDevicePropertyDataSource, scope: kAudioObjectPropertyScopeOutput, onChange: action)]
    }
}
