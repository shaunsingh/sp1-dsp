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
}
