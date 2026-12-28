import CoreAudio
import Foundation
import Testing
@testable import SP1Kit

struct ConfigTests {
    /// Shape of `spcli eval sp.fnl --json`: absent options are null and there is more in it than a Mac needs.
    private let json = """
    {"slot": 0, "output": null, "gain": "high", "class-h": "auto", "bypass": false, "spatial": "dolby",
     "loudness": {"mode": "apple", "ref-spl": 80, "adaptive": true}, "atmos": {"mode": "mid"},
     "routes": {"hp": {"slot": 2, "bypass": true, "ref-spl": 85}, "spk": null, "bt": {"slot": 3, "bypass": false, "ref-spl": 98}},
     "slots": {"0": {"preamp-db": -4, "peak-db": 1.5, "net-peak-db": -2.5,
       "bands": [{"kind": "lsq", "freq-hz": 99, "gain-db": -7.33984375, "q": 0.703125},
                 {"kind": "pk", "freq-hz": 443, "gain-db": -0.46484375, "q": 2.19140625}]}},
     "wire": ["4B 01"], "usb-mode": "2.0", "cdc": ["loudness ref 80"]}
    """

    @Test func readsWhatSpcliPrints() async throws {
        let url = FileManager.default.temporaryDirectory.appending(path: "\(UUID().uuidString).json")
        try Data(json.utf8).write(to: url)
        defer { try? FileManager.default.removeItem(at: url) }
        var before = ChainSettings()
        before.low = 3
        let settings = try await ConfigFile.load(url, into: before)

        #expect(settings.slots.count == 4 && settings.slots[3] == Profile())
        #expect(settings.slots[0] == Profile(preamp: -4, bands: [Band(kind: .lowShelf, frequency: 99, gain: -7.33984375, q: 0.703125),
                                                               Band(kind: .peak, frequency: 443, gain: -0.46484375, q: 2.19140625)]))
        #expect(settings.spatial == .dolby && settings.loudness == .apple && settings.adaptive)
        #expect(settings.headphones == RouteSettings(slot: 2, bypass: true, referenceLevel: 85))
        #expect(settings.speakers == RouteSettings(slot: 0, bypass: false, referenceLevel: 80))
        #expect(settings.bluetooth == RouteSettings(slot: 3, bypass: false, referenceLevel: 98))
        #expect(settings.low == 3)
    }

    @Test func settingsSurviveARelaunch() throws {
        var settings = ChainSettings()
        settings.slots[1] = Profile(preamp: -3, bands: [Band(kind: .highPass, frequency: 30, gain: 0, q: 0.7)])
        settings.strength = 1.4
        #expect(try JSONDecoder().decode(ChainSettings.self, from: JSONEncoder().encode(settings)) == settings)
    }

    @Test func routesByTransport() {
        #expect(OutputDevice.route(transport: kAudioDeviceTransportTypeBluetooth, source: nil) == .bluetooth)
        #expect(OutputDevice.route(transport: kAudioDeviceTransportTypeBuiltIn, source: 0x6973_706B) == .speakers)
        #expect(OutputDevice.route(transport: kAudioDeviceTransportTypeBuiltIn, source: 0x6864_706E) == .headphones)
        #expect(OutputDevice.route(transport: kAudioDeviceTransportTypeUSB, source: nil) == .headphones)
        #expect(OutputDevice.route(transport: kAudioDeviceTransportTypeHDMI, source: nil) == .speakers)
    }
}
