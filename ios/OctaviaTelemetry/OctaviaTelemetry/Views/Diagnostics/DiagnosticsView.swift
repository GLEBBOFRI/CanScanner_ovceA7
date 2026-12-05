import SwiftUI

public struct DiagnosticsView: View {
    @EnvironmentObject private var bluetooth: BluetoothManager
    @State private var module: DiagnosticModule = .centralElectrics
    @State private var confirmClear = false

    public init() {}

    private var report: DiagnosticReport? {
        guard bluetooth.dtcReport?.module == module else { return nil }
        return bluetooth.dtcReport
    }

    private var canRead: Bool {
        (bluetooth.supportsDTC || bluetooth.isDemoMode) &&
        !bluetooth.dtcInProgress && !bluetooth.isClearingDTC &&
        bluetooth.currentDiagMode != .sniffer
    }

    public var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 16) {
                Picker("Блок управления", selection: $module) {
                    ForEach(DiagnosticModule.allCases) { item in
                        Text(item.title).tag(item)
                    }
                }
                .disabled(bluetooth.dtcInProgress || bluetooth.isClearingDTC)

                HStack {
                    Button {
                        bluetooth.readFaultCodes(module)
                    } label: {
                        Label("Прочитать ошибки", systemImage: "list.bullet.rectangle")
                    }
                    .buttonStyle(.borderedProminent)
                    .disabled(!canRead)

                    Button("Очистить блок", role: .destructive) {
                        confirmClear = true
                    }
                    .buttonStyle(.bordered)
                    .disabled(!canRead || report?.faults.isEmpty != false)
                }

                if bluetooth.dtcInProgress || bluetooth.isClearingDTC {
                    ProgressView(bluetooth.isClearingDTC ? "Запрос очистки…" : "Чтение кодов…")
                }
                if let result = bluetooth.lastDTCResult {
                    Text(result).foregroundStyle(VAGTheme.textMuted)
                }
                if let report {
                    if report.faults.isEmpty {
                        Text("В выбранном блоке нет сохранённых кодов")
                    } else {
                        ForEach(Array(report.faults.enumerated()), id: \.offset) { _, fault in
                            VStack(alignment: .leading, spacing: 4) {
                                Text(fault.code).font(.system(.body, design: .monospaced).bold())
                                if let description = fault.description { Text(description) }
                                Text(fault.statusText).font(.footnote).foregroundStyle(VAGTheme.textMuted)
                            }
                            .frame(maxWidth: .infinity, alignment: .leading)
                            .vagCard()
                        }
                        if report.truncated {
                            Text("Показаны первые \(report.faults.count) кодов")
                                .foregroundStyle(VAGTheme.textMuted)
                        }
                    }
                } else if !bluetooth.dtcInProgress && bluetooth.lastDTCResult == nil {
                    if bluetooth.currentDiagMode == .sniffer {
                        Text("Для диагностики выбери активный режим CAN")
                    } else if bluetooth.connectionStatus == .connected && !bluetooth.supportsDTC && !bluetooth.isDemoMode {
                        Text("Для диагностики обнови прошивку ESP32")
                    } else {
                        Text("Коды этого блока ещё не прочитаны")
                    }
                }
            }
            .frame(maxWidth: .infinity, alignment: .leading)
            .padding()
        }
        .background(VAGTheme.background.ignoresSafeArea())
        .confirmationDialog("Очистить память выбранного блока?", isPresented: $confirmClear, titleVisibility: .visible) {
            Button("Очистить \(module.title)", role: .destructive) {
                bluetooth.sendClearDTC(module: module)
            }
            Button("Отмена", role: .cancel) {}
        } message: {
            Text("Будут удалены все коды этого блока. После очистки приложение прочитает память повторно. Выполняй на стоянке с заглушенным двигателем и включённым зажиганием.")
        }
    }
}
