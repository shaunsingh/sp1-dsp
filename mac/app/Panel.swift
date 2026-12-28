import SP1Kit
import SwiftUI
import UniformTypeIdentifiers

struct Panel: View {
    @Bindable var player: Player
    let loginItem: LoginItem
    let editor: EditorState

    var body: some View {
        VStack(alignment: .leading, spacing: 14) {
            Header(player: player)
            Notice(state: player.state)
            Divider()
            Group {
                Equalizer(player: player, editor: editor)
                SpatialControls(settings: $player.settings, route: player.route)
                Tone(settings: $player.settings)
                LoudnessControls(settings: $player.settings)
            }
            .disabled(!player.isOn)
            Divider()
            Footer(player: player, loginItem: loginItem)
        }
        .padding(16)
        .frame(width: 320)
    }
}

private struct Header: View {
    @Bindable var player: Player

    var body: some View {
        Toggle(isOn: $player.isOn) {
            VStack(alignment: .leading, spacing: 1) {
                Text("SP1").font(.headline)
                Text(player.outputName ?? "No output").font(.subheadline).foregroundStyle(.secondary).lineLimit(1)
            }
            .frame(maxWidth: .infinity, alignment: .leading)
        }
        .toggleStyle(.switch)
    }
}

private struct Notice: View {
    let state: Player.State
    @Environment(\.openURL) private var openURL

    var body: some View {
        switch state {
        case .failed(let reason):
            Label(reason, systemImage: "exclamationmark.triangle").font(.callout).fixedSize(horizontal: false, vertical: true)
        case .unheard:
            VStack(alignment: .leading, spacing: 6) {
                Label("No sound reaches SP1. Allow it to record system audio, then switch it off and on.", systemImage: "exclamationmark.triangle")
                    .font(.callout)
                    .fixedSize(horizontal: false, vertical: true)
                Button("Open Privacy Settings") {
                    openURL(URL(string: "x-apple.systempreferences:com.apple.preference.security?Privacy_AudioCapture")!)
                }
            }
        default:
            EmptyView()
        }
    }
}

private struct Equalizer: View {
    @Bindable var player: Player
    let editor: EditorState

    private var isOn: Binding<Bool> {
        Binding { !player.current.bypass } set: { player.current.bypass = !$0 }
    }

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            Toggle(isOn: isOn) { Text("Equalizer").frame(maxWidth: .infinity, alignment: .leading) }
                .toggleStyle(.switch)
                .controlSize(.mini)
            Picker("Equalizer slot", selection: $player.current.slot) {
                ForEach(0..<ChainSettings.slotCount, id: \.self) { slot in
                    Text(slot + 1, format: .number).tag(slot)
                }
            }
            .pickerStyle(.segmented)
            .labelsHidden()
            .disabled(player.current.bypass)
            EqualizerEditor(player: player, state: editor).disabled(player.current.bypass)
        }
    }
}

private struct SpatialControls: View {
    @Binding var settings: ChainSettings
    let route: Route

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            HStack {
                Text("Spatial")
                Spacer()
                if route == .speakers { Text("Headphones only").foregroundStyle(.secondary) }
            }
            Picker("Spatial", selection: $settings.spatial) {
                Text("Off").tag(Spatial.off)
                Text("Crossfeed").tag(Spatial.crossfeed)
                Text("Apple").tag(Spatial.apple)
                Text("Dolby").tag(Spatial.dolby)
            }
            .pickerStyle(.segmented)
            .labelsHidden()
            Fader("Strength", value: $settings.strength, in: 0...2, resting: 1) { $0.formatted(.percent.precision(.fractionLength(0))) }
                .disabled(settings.spatial == .off)
        }
        .disabled(route == .speakers)
    }
}

private struct Tone: View {
    @Binding var settings: ChainSettings

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            Text("Tone")
            Fader("Low", value: $settings.low, in: 0...9, resting: 0, format: decibels)
            Fader("Mid", value: $settings.mid, in: 0...9, resting: 0, format: decibels)
            Fader("High", value: $settings.high, in: 0...9, resting: 0, format: decibels)
        }
    }
}

private struct LoudnessControls: View {
    @Binding var settings: ChainSettings

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            Text("Loudness").help("Restores bass and treble at low volume. Follows the volume of the Mac.")
            Picker("Loudness", selection: $settings.loudness) {
                Text("Off").tag(Loudness.off)
                Text("Apple").tag(Loudness.apple)
                Text("Full").tag(Loudness.full)
            }
            .pickerStyle(.segmented)
            .labelsHidden()
            Toggle("Even out levels", isOn: $settings.adaptive)
                .help("Slowly brings quiet and loud programs to the same level.")
        }
    }
}

func decibels(_ value: Double) -> String {
    "\(value.formatted(.number.precision(.fractionLength(1)).sign(strategy: .always(includingZero: false)))) dB"
}

/// A slider with its value. A double click on the name puts it back.
struct Fader: View {
    let name: LocalizedStringKey
    @Binding var value: Double
    let range: ClosedRange<Double>
    let resting: Double
    let format: (Double) -> String

    init(_ name: LocalizedStringKey, value: Binding<Double>, in range: ClosedRange<Double>, resting: Double, format: @escaping (Double) -> String) {
        self.name = name
        _value = value
        self.range = range
        self.resting = resting
        self.format = format
    }

    var body: some View {
        HStack(spacing: 8) {
            Text(name)
                .foregroundStyle(.secondary)
                .frame(width: 56, alignment: .leading)
                .contentShape(.rect)
                .onTapGesture(count: 2) { value = resting }
            Slider(value: $value, in: range) { Text(name) }
                .labelsHidden()
                .accessibilityValue(format(value))
            Text(format(value)).monospacedDigit().foregroundStyle(.secondary).frame(width: 58, alignment: .trailing)
        }
        .controlSize(.small)
    }
}

private struct Footer: View {
    let player: Player
    let loginItem: LoginItem

    private var opensAtLogin: Binding<Bool> {
        Binding { loginItem.isEnabled } set: { wanted in
            do { try loginItem.set(wanted) } catch { present(error) }
        }
    }

    var body: some View {
        HStack {
            Menu("Options") {
                Button("Open Config…", action: openConfig)
                Toggle("Open at Login", isOn: opensAtLogin)
            }
            .fixedSize()
            Spacer()
            Button("Quit") { NSApp.terminate(nil) }.keyboardShortcut("q")
        }
    }

    /// The panel closes with the focus, so this cannot be one of its sheets.
    private func openConfig() {
        let open = NSOpenPanel()
        open.allowedContentTypes = [UTType(filenameExtension: "fnl"), .json].compactMap(\.self)
        open.message = "Choose an sp.fnl"
        NSApp.activate()
        guard open.runModal() == .OK, let url = open.url else { return }
        Task {
            do { try await player.load(url) } catch { present(error) }
        }
    }

    private func present(_ error: Error) {
        NSApp.activate()
        NSAlert(error: error).runModal()
    }
}
