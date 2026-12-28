import Observation
import SP1Kit
import SwiftUI

/// What the editor remembers while the panel is closed.
@MainActor
@Observable
final class EditorState {
    var isExpanded = false
    var band = 0
    /// Set while a preset is being named.
    var draft: String?
    var showsPresets = false
    /// The preset being renamed and what is typed so far.
    var renaming: Preset?
    var newName = ""

    func rename(_ preset: Preset) {
        renaming = preset
        newName = preset.name
    }
}

/// All ten bands of the slot in use: the curve, a slider for each and the details of the one picked.
struct EqualizerEditor: View {
    @Bindable var player: Player
    @Bindable var state: EditorState

    private var profile: Binding<Profile> {
        Binding { player.profile.filled } set: { player.profile = $0 }
    }

    var body: some View {
        DisclosureGroup("Bands", isExpanded: $state.isExpanded) {
            VStack(alignment: .leading, spacing: 8) {
                PresetBar(player: player, state: state)
                if state.showsPresets {
                    PresetList(player: player, state: state)
                } else {
                    ResponseCurve(profile: profile.wrappedValue, selected: state.band)
                    HStack(spacing: 0) {
                        ForEach(0..<Profile.bandCount, id: \.self) { index in
                            BandSlider(band: profile.bands[index], isSelected: state.band == index) { state.band = index }
                        }
                    }
                    BandDetails(band: profile.bands[state.band])
                    Fader("Preamp", value: profile.preamp, in: -24...0, resting: 0, format: decibels)
                        .help("Room for boosts is made on its own. This levels the slot against the others.")
                }
            }
            .padding(.top, 6)
        }
    }
}

private struct PresetBar: View {
    let player: Player
    let state: EditorState

    private var draft: Binding<String> {
        Binding { state.draft ?? "" } set: { state.draft = $0 }
    }

    private var title: String {
        player.profile.filled == Profile.flat.filled ? "Flat" : player.currentPreset?.name ?? "Custom"
    }

    var body: some View {
        HStack {
            if state.draft == nil {
                Button {
                    state.renaming = nil
                    state.showsPresets.toggle()
                } label: {
                    HStack(spacing: 4) {
                        Text(title).lineLimit(1).truncationMode(.middle)
                        Image(systemName: state.showsPresets ? "chevron.up" : "chevron.down").imageScale(.small)
                    }
                }
                .accessibilityLabel("Preset, \(title)")
                .contextMenu {
                    if let preset = player.currentPreset {
                        Button("Rename…") {
                            state.showsPresets = true
                            state.rename(preset)
                        }
                    }
                }
                Spacer(minLength: 0)
                Button("Import…", action: importFiles)
                Button("Save…") { state.draft = player.currentPreset?.name ?? "" }
            } else {
                TextField("Preset name", text: draft).onSubmit(save)
                Button("Cancel") { state.draft = nil }
                Button(player.hasPreset(named: draft.wrappedValue) ? "Replace" : "Save", action: save)
                    .disabled(draft.wrappedValue.trimmingCharacters(in: .whitespaces).isEmpty)
            }
        }
        .controlSize(.small)
    }

    private func importFiles() {
        let open = NSOpenPanel()
        open.allowedContentTypes = [.plainText]
        open.allowsMultipleSelection = true
        open.message = "Choose parametric EQ files from AutoEq, squig.link or Equalizer APO"
        NSApp.activate()
        guard open.runModal() == .OK else { return }
        do { try player.importPresets(open.urls) } catch { present(error) }
    }

    private func save() {
        guard player.savePreset(named: draft.wrappedValue) else { return }
        state.draft = nil
    }
}

/// Takes the place of the bands. It stays open, so presets can be compared by clicking through them.
private struct PresetList: View {
    let player: Player
    @Bindable var state: EditorState
    @FocusState private var isNaming: Bool

    var body: some View {
        ScrollView {
            LazyVStack(spacing: 1) {
                row("Flat", isCurrent: player.profile.filled == Profile.flat.filled) { player.profile = .flat }
                ForEach(player.presets) { preset in
                    if state.renaming == preset {
                        TextField("Preset name", text: $state.newName)
                            .focused($isNaming)
                            .onAppear { isNaming = true }
                            .onSubmit { rename(preset) }
                            .onExitCommand { state.renaming = nil }
                            .padding(.horizontal, 4)
                    } else {
                        HStack(spacing: 0) {
                            row(preset.name, isCurrent: player.currentPreset == preset) { player.profile = preset.profile }
                            Menu { actions(preset) } label: { Image(systemName: "ellipsis") }
                                .menuStyle(.borderlessButton)
                                .menuIndicator(.hidden)
                                .fixedSize()
                                .padding(.horizontal, 6)
                                .accessibilityLabel("Actions for \(preset.name)")
                        }
                        .contextMenu { actions(preset) }
                    }
                }
            }
            .padding(4)
        }
        .frame(height: 180)
        .background(.quaternary.opacity(0.5), in: .rect(cornerRadius: 6))
        .controlSize(.small)
    }

    private func row(_ name: String, isCurrent: Bool, load: @escaping () -> Void) -> some View {
        Button(action: load) {
            HStack(spacing: 6) {
                Image(systemName: "checkmark").imageScale(.small).opacity(isCurrent ? 1 : 0)
                Text(name).lineLimit(1).truncationMode(.middle)
                Spacer(minLength: 0)
            }
            .padding(.horizontal, 6)
            .padding(.vertical, 4)
            .contentShape(.rect)
        }
        .buttonStyle(.plain)
        .accessibilityAddTraits(isCurrent ? .isSelected : [])
    }

    @ViewBuilder
    private func actions(_ preset: Preset) -> some View {
        Button("Rename…") { state.rename(preset) }
        Button("Delete", role: .destructive) { player.deletePreset(preset) }
    }

    private func rename(_ preset: Preset) {
        if player.renamePreset(preset, to: state.newName) { state.renaming = nil } else { NSSound.beep() }
    }
}

private struct ResponseCurve: View {
    let profile: Profile
    let selected: Int

    private static let range = 15.0
    private static let octaves = log2(Band.frequencies.upperBound / Band.frequencies.lowerBound)

    var body: some View {
        Canvas { context, size in
            let x = { (frequency: Double) in log2(frequency / Band.frequencies.lowerBound) / Self.octaves * size.width }
            let y = { (gain: Double) in (0.5 - min(max(gain, -Self.range), Self.range) / Self.range / 2) * size.height }

            var grid = Path()
            for frequency in [100.0, 1000, 10000] {
                grid.move(to: CGPoint(x: x(frequency), y: 0))
                grid.addLine(to: CGPoint(x: x(frequency), y: size.height))
            }
            for gain in [-10.0, 0, 10] {
                grid.move(to: CGPoint(x: 0, y: y(gain)))
                grid.addLine(to: CGPoint(x: size.width, y: y(gain)))
            }
            context.stroke(grid, with: .color(.primary.opacity(0.12)), lineWidth: 0.5)

            let columns = Array(stride(from: 0, through: size.width, by: 2))
            let gains = profile.response(at: columns.map { Band.frequencies.lowerBound * pow(2, $0 / size.width * Self.octaves) })
            var curve = Path()
            curve.addLines(zip(columns, gains).map { CGPoint(x: $0, y: y($1)) })
            context.stroke(curve, with: .color(.accentColor), style: StrokeStyle(lineWidth: 1.5, lineJoin: .round))

            let band = profile.bands[selected]
            if let gain = profile.response(at: [band.frequency]).first {
                let dot = CGRect(x: x(band.frequency) - 3.5, y: y(gain) - 3.5, width: 7, height: 7)
                context.fill(Path(ellipseIn: dot), with: .color(.accentColor))
            }
        }
        .frame(height: 84)
        .background(.quaternary.opacity(0.5), in: .rect(cornerRadius: 6))
        .clipShape(.rect(cornerRadius: 6))
        .accessibilityHidden(true)
    }
}

private struct BandSlider: View {
    @Binding var band: Band
    let isSelected: Bool
    let select: () -> Void

    private var label: String {
        band.frequency < 1000 ? band.frequency.formatted(.number.precision(.fractionLength(0)))
            : "\((band.frequency / 1000).formatted(.number.precision(.significantDigits(1...2))))k"
    }

    var body: some View {
        VStack(spacing: 2) {
            VerticalSlider(value: $band.gain, range: Band.gains, label: "\(label) hertz", onTouch: select)
                .frame(height: 96)
                .disabled(!band.hasGain)
            Button(action: select) {
                Text(label)
                    .font(.caption2)
                    .monospacedDigit()
                    .foregroundStyle(isSelected ? AnyShapeStyle(.tint) : AnyShapeStyle(.secondary))
                    .fixedSize()
                    .frame(maxWidth: .infinity)
                    .contentShape(.rect)
            }
            .buttonStyle(.plain)
            .accessibilityAddTraits(isSelected ? .isSelected : [])
        }
        .frame(maxWidth: .infinity)
    }
}

/// SwiftUI has no vertical slider. A double click puts it back to the middle.
private struct VerticalSlider: NSViewRepresentable {
    @Binding var value: Double
    let range: ClosedRange<Double>
    let label: String
    let onTouch: () -> Void

    final class Slider: NSSlider {
        override func mouseDown(with event: NSEvent) {
            if event.clickCount == 2 {
                doubleValue = 0
                sendAction(action, to: target)
            } else {
                super.mouseDown(with: event)
            }
        }
    }

    @MainActor
    final class Coordinator: NSObject {
        var parent: VerticalSlider

        init(_ parent: VerticalSlider) { self.parent = parent }

        @objc func changed(_ slider: NSSlider) {
            parent.onTouch()
            // half a dB around the middle is hard to hit otherwise
            parent.value = abs(slider.doubleValue) < 0.25 ? 0 : (slider.doubleValue * 10).rounded() / 10
        }
    }

    func makeCoordinator() -> Coordinator { Coordinator(self) }

    func makeNSView(context: Context) -> Slider {
        let slider = Slider(value: value, minValue: range.lowerBound, maxValue: range.upperBound,
                            target: context.coordinator, action: #selector(Coordinator.changed))
        slider.isVertical = true
        slider.isContinuous = true
        slider.controlSize = .mini
        return slider
    }

    func updateNSView(_ slider: Slider, context: Context) {
        context.coordinator.parent = self
        slider.isEnabled = context.environment.isEnabled
        slider.setAccessibilityLabel(label)
        if slider.doubleValue != value { slider.doubleValue = value }
    }
}

private struct BandDetails: View {
    @Binding var band: Band

    var body: some View {
        HStack(spacing: 6) {
            Picker("Kind", selection: $band.kind) {
                Text("Peak").tag(Band.Kind.peak)
                Text("Low shelf").tag(Band.Kind.lowShelf)
                Text("High shelf").tag(Band.Kind.highShelf)
                Text("Low pass").tag(Band.Kind.lowPass)
                Text("High pass").tag(Band.Kind.highPass)
                Text("Off").tag(Band.Kind.bypass)
            }
            .labelsHidden()
            .fixedSize()
            Spacer(minLength: 0)
            field("Hz", $band.frequency, in: Band.frequencies, digits: 0, width: 46)
            field("Q", $band.q, in: Band.qs, digits: 2, width: 36)
            if band.hasGain { field("dB", $band.gain, in: Band.gains, digits: 1, width: 38) }
        }
        .controlSize(.small)
    }

    private func field(_ name: String, _ value: Binding<Double>, in range: ClosedRange<Double>, digits: Int, width: CGFloat) -> some View {
        let limited = Binding { value.wrappedValue } set: { value.wrappedValue = min(max($0, range.lowerBound), range.upperBound) }
        return HStack(spacing: 2) {
            TextField(name, value: limited, format: .number.grouping(.never).precision(.fractionLength(0...digits)))
                .multilineTextAlignment(.trailing)
                .monospacedDigit()
                .labelsHidden()
                .frame(width: width)
            Text(name).font(.caption).foregroundStyle(.secondary)
        }
    }
}
