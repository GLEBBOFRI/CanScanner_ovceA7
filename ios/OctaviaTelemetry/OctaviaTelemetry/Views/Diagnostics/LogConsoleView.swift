//
//  LogConsoleView.swift
//  OctaviaTelemetry
//
//  Real-Time Diagnostic Terminal & Mode Selector
//  Škoda Octavia A7 1.6 MPI CWVA (EA211, MQB Architecture)
//

import SwiftUI
import CoreTransferable
import UniformTypeIdentifiers

/// Transferable document providing named octavia_log.txt export via AirDrop and Files
public struct LogFileDocument: Transferable, Sendable {
    public let text: String

    public init(text: String) {
        self.text = text
    }

    public static var transferRepresentation: some TransferRepresentation {
        DataRepresentation(exportedContentType: .plainText) { doc in
            Data(doc.text.utf8)
        }
        .suggestedFileName("octavia_log.txt")
    }
}

public struct LogConsoleView: View {
    @EnvironmentObject private var bluetooth: BluetoothManager
    @State private var autoScroll: Bool = true
    @State private var filterText: String = ""

    public init() {}

    public var body: some View {
        VStack(spacing: 0) {
            // MARK: - Header & Mode Selector
            VStack(spacing: 10) {
                // Mode Selector Segmented Control
                VStack(alignment: .leading, spacing: 4) {
                    HStack {
                        Image(systemName: "cpu")
                            .font(.system(size: 11, weight: .bold))
                            .foregroundColor(VAGTheme.skodaGreen)

                        Text("РЕЖИМ ДИАГНОСТИЧЕСКОГО ДВИЖКА (ESP32-C3)")
                            .font(.system(size: 10, weight: .bold, design: .rounded))
                            .foregroundColor(VAGTheme.textMuted)
                            .tracking(0.8)

                        Spacer()

                        Text(bluetooth.currentDiagMode.shortTitle)
                            .font(.system(size: 10, weight: .bold, design: .monospaced))
                            .foregroundColor(VAGTheme.skodaGreen)
                    }

                    Picker("Диагностический режим", selection: Binding(
                        get: { bluetooth.currentDiagMode },
                        set: { newMode in
                            bluetooth.setDiagnosticMode(newMode)
                        }
                    )) {
                        ForEach(DiagMode.allCases) { mode in
                            Text(mode.shortTitle).tag(mode)
                        }
                    }
                    .pickerStyle(.segmented)
                }

                // Mode Technical Description & Status Strip
                HStack(spacing: 8) {
                    Text(bluetooth.currentDiagMode.description)
                        .font(.system(size: 10, weight: .medium, design: .monospaced))
                        .foregroundColor(VAGTheme.instrumentWhite.opacity(0.85))
                        .lineLimit(1)
                        .truncationMode(.tail)

                    Spacer()

                    // Line count badge
                    HStack(spacing: 4) {
                        Circle()
                            .fill(bluetooth.connectionStatus == .connected ? VAGTheme.skodaGreen : VAGTheme.warningAmber)
                            .frame(width: 6, height: 6)

                        Text("\(bluetooth.logs.count) логов")
                            .font(.system(size: 10, weight: .bold, design: .monospaced))
                            .foregroundColor(VAGTheme.textMuted)
                    }
                    .padding(.horizontal, 6)
                    .padding(.vertical, 3)
                    .background(VAGTheme.cardBorder)
                    .cornerRadius(4)
                }

                // Actions Bar: Filter, Auto-scroll, Clear, Export
                HStack(spacing: 10) {
                    // Search / Filter Field
                    HStack(spacing: 6) {
                        Image(systemName: "magnifyingglass")
                            .font(.system(size: 11))
                            .foregroundColor(VAGTheme.textMuted)

                        TextField("Фильтр (напр. TX, RX, 0x7DF)...", text: $filterText)
                            .font(.system(size: 11, design: .monospaced))
                            .foregroundColor(VAGTheme.instrumentWhite)
                            .autocorrectionDisabled()
                            .textInputAutocapitalization(.never)

                        if !filterText.isEmpty {
                            Button {
                                filterText = ""
                            } label: {
                                Image(systemName: "xmark.circle.fill")
                                    .font(.system(size: 11))
                                    .foregroundColor(VAGTheme.textMuted)
                            }
                        }
                    }
                    .padding(.horizontal, 8)
                    .padding(.vertical, 5)
                    .background(Color.black.opacity(0.4))
                    .cornerRadius(6)
                    .overlay(
                        RoundedRectangle(cornerRadius: 6)
                            .stroke(VAGTheme.cardBorder, lineWidth: 1)
                    )

                    // Auto-scroll toggle
                    Button {
                        autoScroll.toggle()
                    } label: {
                        Image(systemName: autoScroll ? "arrow.down.to.line.circle.fill" : "arrow.down.to.line.circle")
                            .font(.system(size: 16))
                            .foregroundColor(autoScroll ? VAGTheme.skodaGreen : VAGTheme.textMuted)
                    }
                    .help("Автопрокрутка")

                    // Clear button
                    Button {
                        bluetooth.clearLogs()
                    } label: {
                        HStack(spacing: 4) {
                            Image(systemName: "trash")
                                .font(.system(size: 11))
                            Text("Сброс")
                                .font(.system(size: 11, weight: .bold))
                        }
                        .foregroundColor(VAGTheme.warningAmber)
                        .padding(.horizontal, 8)
                        .padding(.vertical, 5)
                        .background(VAGTheme.warningAmber.opacity(0.12))
                        .cornerRadius(6)
                    }

                    // ShareLink: Export octavia_log.txt via AirDrop/Files
                    ShareLink(
                        item: LogFileDocument(text: bluetooth.exportLogContent),
                        preview: SharePreview("octavia_log.txt", image: Image(systemName: "doc.text.fill"))
                    ) {
                        HStack(spacing: 4) {
                            Image(systemName: "square.and.arrow.up")
                                .font(.system(size: 11, weight: .bold))
                            Text("Экспорт")
                                .font(.system(size: 11, weight: .bold))
                        }
                        .foregroundColor(VAGTheme.instrumentWhite)
                        .padding(.horizontal, 10)
                        .padding(.vertical, 5)
                        .background(VAGTheme.skodaGreen)
                        .cornerRadius(6)
                    }
                }
            }
            .padding(.horizontal)
            .padding(.top, 10)
            .padding(.bottom, 10)
            .background(VAGTheme.cardBackground)

            Divider().background(VAGTheme.cardBorder)

            // MARK: - Dark Monospaced Terminal Output
            let displayedLogs = filteredLogs
            ScrollViewReader { proxy in
                ScrollView {
                    LazyVStack(alignment: .leading, spacing: 2) {
                        if displayedLogs.isEmpty {
                            VStack(spacing: 8) {
                                Image(systemName: "terminal")
                                    .font(.system(size: 28))
                                    .foregroundColor(VAGTheme.textMuted)

                                Text(bluetooth.connectionStatus == .connected
                                     ? "Ожидание диагностического трафика CAN/UDS..."
                                     : "Подключитесь к ESP32 или включите Демо-режим для симуляции")
                                    .font(.system(size: 11, weight: .medium, design: .monospaced))
                                    .foregroundColor(VAGTheme.textMuted)
                                    .multilineTextAlignment(.center)
                            }
                            .frame(maxWidth: .infinity, minHeight: 180)
                            .padding()
                        } else {
                            ForEach(Array(displayedLogs.enumerated()), id: \.offset) { index, line in
                                HStack(alignment: .top, spacing: 6) {
                                    Text(String(format: "%04d", index + 1))
                                        .font(.system(size: 10, weight: .regular, design: .monospaced))
                                        .foregroundColor(VAGTheme.textMuted.opacity(0.6))
                                        .frame(width: 32, alignment: .trailing)

                                    Text(line)
                                        .font(.system(size: 11, weight: .regular, design: .monospaced))
                                        .foregroundColor(colorForLogLine(line))
                                        .textSelection(.enabled)

                                    Spacer(minLength: 0)
                                }
                                .id(index)
                            }
                        }
                    }
                    .padding(.horizontal, 10)
                    .padding(.vertical, 8)
                }
                .background(Color(red: 0.05, green: 0.07, blue: 0.10))
                .onChange(of: bluetooth.logs.count) {
                    if autoScroll, !displayedLogs.isEmpty {
                        withAnimation(.easeOut(duration: 0.1)) {
                            proxy.scrollTo(displayedLogs.count - 1, anchor: .bottom)
                        }
                    }
                }
            }
        }
        .background(VAGTheme.background.ignoresSafeArea())
    }

    private var filteredLogs: [String] {
        if filterText.trimmingCharacters(in: .whitespaces).isEmpty {
            return bluetooth.logs
        }
        return bluetooth.logs.filter { $0.localizedCaseInsensitiveContains(filterText) }
    }

    private func colorForLogLine(_ line: String) -> Color {
        if line.contains("[MODE]") {
            return Color.cyan
        } else if line.contains("[OBD TX]") || line.contains("[UDS TX]") {
            return VAGTheme.skodaGreen
        } else if line.contains("[CAN TX]") {
            return Color(red: 0.4, green: 0.85, blue: 0.5)
        } else if line.contains("[CAN RX]") || line.contains("[OBD RX]") || line.contains("[UDS RX]") {
            return VAGTheme.instrumentWhite
        } else if line.contains("[TIMEOUT]") || line.contains("FAILED") || line.contains("NRC") || line.contains("ERROR") {
            return VAGTheme.warningAmber
        } else if line.contains("[SNIFF]") {
            return Color(red: 1.0, green: 0.65, blue: 0.3)
        } else if line.contains("[BLE]") || line.contains("[APP]") {
            return Color(red: 0.55, green: 0.75, blue: 1.0)
        }
        return VAGTheme.textMuted
    }
}
