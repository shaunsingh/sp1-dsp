import Foundation
import Testing
@testable import SP1Kit

@MainActor
struct PresetTests {
    @Test func fillingKeepsTheSound() {
        let bands = [Band(kind: .lowShelf, frequency: 99, gain: -7, q: 0.7), Band(kind: .peak, frequency: 3255, gain: 2.7, q: 2.2)]
        let profile = Profile(preamp: -4, bands: bands), filled = profile.filled
        #expect(filled.bands.count == 10 && filled.preamp == -4 && bands.allSatisfy(filled.bands.contains))
        #expect(filled.bands.map(\.frequency) == filled.bands.map(\.frequency).sorted())
        #expect(filled.filled == filled)
        let frequencies = [30.0, 99, 1000, 3255, 12000]
        for (a, b) in zip(profile.response(at: frequencies), filled.response(at: frequencies)) { #expect(abs(a - b) < 0.001) }
        #expect(Profile.flat.filled.bands.map(\.frequency) == [31, 63, 125, 250, 500, 1000, 2000, 4000, 8000, 16000])
    }

    @Test func presetsAreKept() throws {
        let suite = "sp1.tests.\(UUID().uuidString)"
        let defaults = try #require(UserDefaults(suiteName: suite))
        defer { defaults.removePersistentDomain(forName: suite) }

        let player = Player(defaults: defaults)
        player.profile = Profile(bands: [Band(kind: .peak, frequency: 1000, gain: 3, q: 1)])
        #expect(!player.savePreset(named: "  ") && player.presets.isEmpty)
        #expect(player.savePreset(named: " Vocals ") && player.currentPreset?.name == "Vocals")
        player.profile.bands[0].gain = 5
        #expect(player.currentPreset == nil && player.hasPreset(named: "Vocals"))
        player.savePreset(named: "Vocals")
        player.savePreset(named: "Bass")

        let relaunched = Player(defaults: defaults)
        #expect(relaunched.presets.map(\.name) == ["Bass", "Vocals"] && relaunched.presets[1].profile.bands[0].gain == 5)
        relaunched.deletePreset(relaunched.presets[0])
        #expect(relaunched.presets.map(\.name) == ["Vocals"] && relaunched.profile.bands[0].gain == 5)
    }

    @Test func renames() throws {
        let suite = "sp1.tests.\(UUID().uuidString)"
        let defaults = try #require(UserDefaults(suiteName: suite))
        defer { defaults.removePersistentDomain(forName: suite) }
        let player = Player(defaults: defaults)
        player.savePreset(named: "One")
        player.savePreset(named: "Two")
        #expect(!player.renamePreset(player.presets[0], to: "Two") && !player.renamePreset(player.presets[0], to: " "))
        #expect(player.renamePreset(player.presets[0], to: "One"))
        #expect(player.renamePreset(player.presets[0], to: " Zebra "))
        #expect(Player(defaults: defaults).presets.map(\.name) == ["Two", "Zebra"])
    }

    @Test func readsAutoEq() throws {
        let profile = try Profile(text: """
        Preamp: -4.1 dB\r
        Filter 1: ON LSC Fc 105 Hz Gain -1.3 dB Q 0.70\r
        Filter 2: ON PK Fc 160 Hz Gain -2.5 dB Q 0.63\r
        Filter 3: OFF PK Fc 76 Hz Gain 3.5 dB Q 1.35\r
        Filter 4: ON None\r
        Filter 5: ON HS Fc 10000 Hz Gain +4 dB\r
        Filter 6: ON HPQ Fc 20 Hz Q 0.5\r
        Filter: ON PEQ Fc 1000.5 Hz Gain 1 dB BW Oct 1
        """)
        #expect(profile.preamp == -4.1 && profile.bands.count == 5)
        #expect(profile.bands[0] == Band(kind: .lowShelf, frequency: 105, gain: -1.3, q: 0.7))
        #expect(profile.bands[1] == Band(kind: .peak, frequency: 160, gain: -2.5, q: 0.63))
        #expect(profile.bands[2].kind == .highShelf && abs(profile.bands[2].q - 0.7071) < 0.001)
        #expect(profile.bands[3] == Band(kind: .highPass, frequency: 20, gain: 0, q: 0.5))
        #expect(profile.bands[4].frequency == 1000.5 && abs(profile.bands[4].q - 1.414) < 0.001)
    }

    @Test func refusesWhatItCannotPlay() {
        let peak = "Filter: ON PK Fc 100 Hz Gain 1 dB Q 1"
        #expect(throws: EqualizerTextError.graphic) { try Profile(text: "GraphicEQ: 20 -1.0; 21 -1.1") }
        #expect(throws: EqualizerTextError.noFilters) { try Profile(text: "hello") }
        #expect(throws: EqualizerTextError.tooMany(11)) { try Profile(text: Array(repeating: peak, count: 11).joined(separator: "\n")) }
        #expect(throws: EqualizerTextError.unsupported("Filter 1: ON NO Fc 100 Hz")) { try Profile(text: "Filter 1: ON NO Fc 100 Hz") }
        #expect(throws: EqualizerTextError.self) { try Profile(text: "Filter 1: ON PK Fc 100 Hz Q 1") }
    }

    @Test func importsFiles() throws {
        let suite = "sp1.tests.\(UUID().uuidString)", folder = FileManager.default.temporaryDirectory.appending(path: suite)
        let defaults = try #require(UserDefaults(suiteName: suite))
        try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
        defer {
            defaults.removePersistentDomain(forName: suite)
            try? FileManager.default.removeItem(at: folder)
        }
        let file = { (name: String, text: String) in
            let url = folder.appending(path: name)
            try Data(text.utf8).write(to: url)
            return url
        }
        let player = Player(defaults: defaults)
        let good = try file("Buds ParametricEQ.txt", "Filter 1: ON PK Fc 100 Hz Gain 1 dB Q 1"), bad = try file("bad.txt", "")
        #expect(throws: EqualizerTextError.self) { try player.importPresets([good, bad]) }
        #expect(player.presets.isEmpty)
        try player.importPresets([good])
        try player.importPresets([good])
        #expect(player.presets.map(\.name) == ["Buds"] && player.currentPreset?.name == "Buds")
        let other = try file("Buds.txt", "Filter 1: ON PK Fc 200 Hz Gain 1 dB Q 1")
        try player.importPresets([other, other])
        #expect(player.presets.map(\.name) == ["Buds", "Buds 2"] && player.presets[0].profile.bands[0].frequency == 100)
    }
}
