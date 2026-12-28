import Foundation
import Testing
@testable import SP1Kit

@MainActor
struct RendererTests {
    /// Half a second of a sine at half scale, long enough for every filter to settle.
    private func sine(_ frequency: Double, rate: Double, amplitude: Double = 0.5) -> [Float] {
        (0..<Int(rate / 2)).flatMap { frame in
            let x = Float(amplitude * sin(2 * .pi * frequency * Double(frame) / rate))
            return [x, x]
        }
    }

    /// Gain in dB of the settled second half.
    private func gain(_ settings: ChainSettings, frequency: Double, rate: Double = 48000, route: Route = .headphones,
                      volume: Double = 0, amplitude: Double = 0.1) throws -> Double {
        let renderer = try #require(Renderer(sampleRate: rate))
        renderer.apply(settings, route: route, volume: volume)
        let input = sine(frequency, rate: rate, amplitude: amplitude)
        let output = renderer.render(input)
        let power = { (x: [Float]) in x.suffix(x.count / 2).reduce(0.0) { $0 + Double($1 * $1) } }
        return 10 * log10(power(output) / power(input))
    }

    @Test(arguments: [44100.0, 48000, 96000, 192_000])
    func flatIsTransparent(rate: Double) throws {
        for frequency in [50.0, 1000, 20000] {
            #expect(abs(try gain(ChainSettings(), frequency: frequency, rate: rate) + 0.45) < 0.05)
        }
    }

    /// The resampler queue never runs dry or over, whatever the device asks for in one cycle.
    @Test(arguments: [8000.0, 44100, 48000, 88200, 192_000, 384_000], [15, 64, 441, 512, 4096])
    func hasNoGaps(rate: Double, buffer: Int) throws {
        let renderer = try #require(Renderer(sampleRate: rate))
        renderer.apply(ChainSettings(), route: .headphones, volume: 0)
        let silence = [Float](repeating: 0, count: 2 * buffer)
        for _ in 0..<Int(rate / 4) / buffer + 1 { _ = renderer.render(silence) }
        let stats = renderer.stats
        #expect(stats.starved == 0 && stats.dropped == 0)
    }

    @Test func equalizerFollowsTheProfile() throws {
        var settings = ChainSettings()
        let flat = try gain(settings, frequency: 1000)
        settings.slots[2] = Profile(preamp: -6, bands: [Band(kind: .peak, frequency: 1000, gain: 6, q: 1)])
        settings.headphones.slot = 2
        #expect(abs(try gain(settings, frequency: 1000) - flat) < 0.1)
        #expect(abs(try gain(settings, frequency: 20) - flat + 6) < 0.1)
        settings.headphones.bypass = true
        #expect(abs(try gain(settings, frequency: 20) - flat) < 0.1)
    }

    @Test func eachRouteHasItsOwnSlot() throws {
        var settings = ChainSettings()
        settings.slots[1] = Profile(preamp: -10)
        settings.bluetooth.slot = 1
        #expect(try gain(settings, frequency: 1000, route: .bluetooth) < gain(settings, frequency: 1000) - 9)
    }

    @Test func loudnessFollowsTheVolumeOfTheDevice() throws {
        var settings = ChainSettings()
        settings.loudness = .full
        let lift = { (volume: Double) in
            try gain(settings, frequency: 40, volume: volume) - gain(settings, frequency: 1000, volume: volume)
        }
        #expect(try lift(-30) > 5)
        #expect(try lift(-30) > lift(-10) + 1)
        #expect(abs(try lift(0)) < 0.5)
    }

    /// Full scale in, everything that boosts switched on: the lookahead has to hold.
    @Test(arguments: Route.allCases)
    func neverPassesTheCeiling(route: Route) throws {
        var settings = ChainSettings()
        settings.spatial = .dolby
        settings.strength = 2
        settings.loudness = .full
        (settings.low, settings.mid, settings.high) = (9, 9, 9)
        settings.slots[0] = Profile(preamp: 0, bands: [Band(kind: .peak, frequency: 60, gain: 10, q: 1)])
        for volume in [-40.0, -10, 0] {
            let renderer = try #require(Renderer(sampleRate: 48000))
            renderer.apply(settings, route: route, volume: volume)
            let peak = renderer.render(sine(60, rate: 48000, amplitude: 1)).map(abs).max() ?? 0
            #expect(peak <= (route == .bluetooth ? 0.842 : 0.951) && peak > 0.3)
        }
    }

    /// Loudness on its own must fit without the limiter working on every bass note.
    @Test func loudnessStaysClean() throws {
        var settings = ChainSettings()
        settings.loudness = .full
        let loud = try gain(settings, frequency: 40, volume: -30, amplitude: 1)
        let quiet = try gain(settings, frequency: 40, volume: -30, amplitude: 0.1)
        #expect(abs(loud - quiet) < 0.05)
    }

    @Test func spatialReachesTheOtherEarButNotOnSpeakers() throws {
        for (route, crosses) in [(Route.headphones, true), (.bluetooth, true), (.speakers, false)] {
            var settings = ChainSettings()
            settings.spatial = .dolby
            let renderer = try #require(Renderer(sampleRate: 48000))
            renderer.apply(settings, route: route, volume: -10)
            var left = sine(500, rate: 48000)
            for index in stride(from: 1, to: left.count, by: 2) { left[index] = 0 }
            let output = renderer.render(left)
            let right = stride(from: output.count / 2 + 1, to: output.count, by: 2).map { abs(output[$0]) }.max() ?? 0
            #expect((right > 0.01) == crosses)
        }
    }

    @Test func silenceInIsSilenceOut() throws {
        let renderer = try #require(Renderer(sampleRate: 48000))
        renderer.apply(ChainSettings(), route: .headphones, volume: 0)
        _ = renderer.render(sine(1000, rate: 48000))
        let tail = renderer.render([Float](repeating: 0, count: 48000))
        #expect(tail.suffix(24000).allSatisfy { $0 == 0 })
    }

    /// The curve in the panel is drawn from the filters, it has to match what plays.
    @Test func curveShowsWhatPlays() throws {
        var settings = ChainSettings()
        settings.slots[0] = Profile(bands: [
            Band(kind: .lowShelf, frequency: 99, gain: -7.3, q: 0.7), Band(kind: .peak, frequency: 1000, gain: 5, q: 2),
            Band(kind: .highShelf, frequency: 6400, gain: -4.3, q: 0.7), Band(kind: .lowPass, frequency: 15000, gain: 0, q: 0.7),
        ])
        let frequencies = [40.0, 200, 1000, 1400, 8000, 14000]
        let drawn = settings.slots[0].response(at: frequencies)
        let played = try frequencies.map { try gain(settings, frequency: $0) }
        for index in frequencies.indices {
            #expect(abs((played[index] - played[1]) - (drawn[index] - drawn[1])) < 0.05)
        }
    }

    /// Dragging a band sends a new profile many times a second.
    @Test func draggingABandDoesNotClick() throws {
        let renderer = try #require(Renderer(sampleRate: 48000))
        var settings = ChainSettings()
        settings.slots[0] = Profile.flat.filled
        renderer.apply(settings, route: .headphones, volume: 0)
        let tone = sine(250, rate: 48000, amplitude: 0.25)
        var output: [Float] = []
        for step in 0..<60 {
            settings.slots[0].bands[3].gain = 12 * sin(Double(step) / 6)
            renderer.apply(settings, route: .headphones, volume: 0)
            output += renderer.render(Array(tone[step * 800..<(step + 1) * 800]))
        }
        // past the start of the tone, which is a kink of its own
        let left = stride(from: 1600, to: output.count, by: 2).map { output[$0] }
        let bend = (1..<left.count - 1).map { abs(left[$0 + 1] - 2 * left[$0] + left[$0 - 1]) }.max() ?? 1
        let clean = (left.map(abs).max() ?? 0) * Float(pow(2 * Double.pi * 250 / 48000, 2))
        #expect(bend < 2 * clean)
    }

    /// Changing settings while a steady tone plays must not jump.
    @Test func changesDoNotClick() throws {
        let renderer = try #require(Renderer(sampleRate: 48000))
        var settings = ChainSettings()
        settings.slots[1] = Profile(preamp: -4, bands: [Band(kind: .lowShelf, frequency: 99, gain: -7, q: 0.7)])
        renderer.apply(settings, route: .headphones, volume: -20)
        let tone = sine(200, rate: 48000, amplitude: 0.25)
        var output: [Float] = [], position = 0
        let edits: [(inout ChainSettings) -> Void] = [
            { $0.headphones.slot = 1 }, { $0.headphones.bypass = true }, { $0.spatial = .dolby }, { $0.loudness = .apple },
            { $0.low = 6 }, { $0.strength = 0.3 }, { $0.headphones.bypass = false }, { $0.spatial = .off }, { $0.loudness = .off },
        ]
        for edit in edits {
            output += renderer.render(Array(tone[position..<position + 4800]))
            position += 4800
            edit(&settings)
            renderer.apply(settings, route: .headphones, volume: -20)
        }
        let steps = stride(from: 2, to: output.count, by: 2).map { abs(output[$0] - output[$0 - 2]) }
        // the steepest slope of the tone itself, twice over for the bass boost
        #expect((steps.max() ?? 1) < 0.25 * 2 * .pi * 200 / 48000 * 2.2)
    }
}
