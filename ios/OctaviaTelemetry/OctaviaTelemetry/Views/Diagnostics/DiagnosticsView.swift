//
//  DiagnosticsView.swift
//  OctaviaTelemetry
//
//  UDS Service 0x14 Diagnostics & ECU Fault Clearing
//  Škoda Octavia A7 1.6 MPI ME17.5.26
//

import SwiftUI
import UIKit

public struct DiagnosticsView: View {
    @EnvironmentObject private var bluetooth: BluetoothManager

    @State private var showConfirmModal: Bool = false
    @State private var hasPerformedClear: Bool = false

    private let impactLight = UIImpactFeedbackGenerator(style: .light)
    private let impactMedium = UIImpactFeedbackGenerator(style: .medium)
    private let impactHeavy = UIImpactFeedbackGenerator(style: .heavy)
    private let notificationHaptic = UINotificationFeedbackGenerator()

    public init() {}

    public var body: some View {
        ScrollView {
            VStack(spacing: 24) {
                // MARK: - ECU Identification Card
                VStack(alignment: .leading, spacing: 14) {
                    HStack {
                        Image(systemName: "cpu")
                            .foregroundColor(VAGTheme.skodaGreen)
                        Text("БЛОК УПРАВЛЕНИЯ ДВИГАТЕЛЕМ (ЭБУ)")
                            .font(.system(size: 11, weight: .bold, design: .rounded))
                            .foregroundColor(VAGTheme.textMuted)
                            .tracking(1.0)
                        Spacer()
                        Text("ONLINE")
                            .font(.system(size: 10, weight: .bold, design: .monospaced))
                            .foregroundColor(VAGTheme.skodaGreen)
                    }

                    VStack(alignment: .leading, spacing: 6) {
                        Text("Bosch ME17.5.26")
                            .font(.system(size: 22, weight: .black, design: .rounded))
                            .foregroundColor(VAGTheme.instrumentWhite)

                        Text("VAG V/A: 04E 907 309 AF | Бензин 1.6 MPI CWVA")
                            .font(.system(size: 12, weight: .medium, design: .monospaced))
                            .foregroundColor(VAGTheme.textMuted)
                    }

                    Divider().background(VAGTheme.cardBorder)

                    // Communication Protocol Spec
                    HStack(spacing: 16) {
                        VStack(alignment: .leading, spacing: 2) {
                            Text("ПРОТОКОЛ")
                                .font(.system(size: 9, weight: .bold))
                                .foregroundColor(VAGTheme.textMuted)
                            Text("UDS on ISO-TP")
                                .font(.system(size: 12, weight: .bold, design: .monospaced))
                                .foregroundColor(VAGTheme.instrumentWhite)
                        }

                        Spacer()

                        VStack(alignment: .trailing, spacing: 2) {
                            Text("CAN ID")
                                .font(.system(size: 9, weight: .bold))
                                .foregroundColor(VAGTheme.textMuted)
                            Text("0x7E0 → 0x7E8")
                                .font(.system(size: 12, weight: .bold, design: .monospaced))
                                .foregroundColor(VAGTheme.skodaGreen)
                        }
                    }
                }
                .vagCard()
                .padding(.horizontal)

                // MARK: - DTC Health Status
                let isDTCPresent = bluetooth.telemetry?.isDTCPresent ?? false
                VStack(spacing: 12) {
                    HStack(spacing: 14) {
                        Image(systemName: isDTCPresent ? "exclamationmark.shield.fill" : "checkmark.shield.fill")
                            .font(.system(size: 32))
                            .foregroundColor(isDTCPresent ? VAGTheme.warningAmber : VAGTheme.skodaGreen)

                        VStack(alignment: .leading, spacing: 4) {
                            Text(isDTCPresent ? "Обнаружены коды ошибок (DTC)" : "Ошибок в памяти ЭБУ нет")
                                .font(.system(size: 15, weight: .bold, design: .rounded))
                                .foregroundColor(VAGTheme.instrumentWhite)

                            Text(isDTCPresent ? "В памяти ME17.5.26 сохранены неисправности" : "Все системы двигателя функционируют в штатном режиме")
                                .font(.system(size: 11, weight: .medium, design: .rounded))
                                .foregroundColor(VAGTheme.textMuted)
                        }
                        Spacer()
                    }
                }
                .vagCard()
                .padding(.horizontal)

                // MARK: - Execution Status Banner (if cleared)
                if let result = bluetooth.lastDTCResult {
                    HStack(spacing: 12) {
                        Image(systemName: result.contains("успешно") || result.contains("OK") ? "checkmark.circle.fill" : "exclamationmark.octagon.fill")
                            .font(.system(size: 20))
                            .foregroundColor(result.contains("успешно") || result.contains("OK") ? VAGTheme.skodaGreen : VAGTheme.criticalRed)

                        Text(result)
                            .font(.system(size: 12, weight: .bold, design: .rounded))
                            .foregroundColor(VAGTheme.instrumentWhite)

                        Spacer()
                    }
                    .padding(14)
                    .background(VAGTheme.cardBackground)
                    .overlay(
                        RoundedRectangle(cornerRadius: 12)
                            .stroke(result.contains("успешно") || result.contains("OK") ? VAGTheme.skodaGreen.opacity(0.5) : VAGTheme.criticalRed.opacity(0.5), lineWidth: 1)
                    )
                    .cornerRadius(12)
                    .padding(.horizontal)
                }

                // MARK: - Clear All DTCs Big Action Button
                VStack(spacing: 12) {
                    Button {
                        impactMedium.prepare()
                        impactMedium.impactOccurred()
                        showConfirmModal = true
                    } label: {
                        HStack(spacing: 12) {
                            if bluetooth.isClearingDTC {
                                ProgressView()
                                    .progressViewStyle(CircularProgressViewStyle(tint: .white))
                            } else {
                                Image(systemName: "trash.circle.fill")
                                    .font(.system(size: 20, weight: .bold))
                            }

                            Text(bluetooth.isClearingDTC ? "Выполняется запрос UDS 0x14..." : "Очистить все ошибки (Clear all DTCs)")
                                .font(.system(size: 15, weight: .heavy, design: .rounded))
                        }
                        .foregroundColor(.white)
                        .frame(maxWidth: .infinity)
                        .padding(.vertical, 16)
                        .background(
                            LinearGradient(
                                colors: [Color(red: 0.90, green: 0.20, blue: 0.15), Color(red: 0.70, green: 0.10, blue: 0.10)],
                                startPoint: .top,
                                endPoint: .bottom
                            )
                        )
                        .cornerRadius(14)
                        .shadow(color: VAGTheme.criticalRed.opacity(0.4), radius: 8, y: 4)
                    }
                    .disabled(bluetooth.isClearingDTC)

                    Text("Передает команду UDS 0x14 (ClearDiagnosticInformation) во все группы")
                        .font(.system(size: 10, weight: .medium, design: .rounded))
                        .foregroundColor(VAGTheme.textMuted)
                        .multilineTextAlignment(.center)
                }
                .padding(.horizontal)
            }
            .padding(.vertical)
        }
        .background(VAGTheme.background.ignoresSafeArea())
        .sheet(isPresented: $showConfirmModal) {
            ClearDTCModalSheet {
                performClearDTC()
            }
            .presentationDetents([.fraction(0.45)])
            .presentationDragIndicator(.visible)
        }
    }

    private func performClearDTC() {
        showConfirmModal = false
        impactHeavy.prepare()
        impactHeavy.impactOccurred()

        bluetooth.sendClearDTC { success, message in
            notificationHaptic.prepare()
            if success {
                notificationHaptic.notificationOccurred(.success)
            } else {
                notificationHaptic.notificationOccurred(.error)
            }
        }
    }
}

// MARK: - Confirmation Modal Sheet

private struct ClearDTCModalSheet: View {
    @Environment(\.dismiss) private var dismiss
    let onConfirm: () -> Void

    var body: some View {
        ZStack {
            VAGTheme.background.ignoresSafeArea()

            VStack(spacing: 20) {
                Image(systemName: "exclamationmark.triangle.fill")
                    .font(.system(size: 40))
                    .foregroundColor(VAGTheme.warningAmber)

                VStack(spacing: 8) {
                    Text("Подтверждение очистки памяти DTC")
                        .font(.system(size: 17, weight: .bold, design: .rounded))
                        .foregroundColor(VAGTheme.instrumentWhite)

                    Text("Будет отправлен диагностический запрос UDS Service 0x14 с маской 0xFFFFFF (все группы неисправностей) в блок управления Bosch ME17.5.26.\n\nУбедитесь, что зажигание автомобиля включено (Клемма 15).")
                        .font(.system(size: 12, weight: .medium, design: .rounded))
                        .foregroundColor(VAGTheme.textMuted)
                        .multilineTextAlignment(.center)
                        .padding(.horizontal)
                }

                HStack(spacing: 16) {
                    Button {
                        dismiss()
                    } label: {
                        Text("Отмена")
                            .font(.system(size: 14, weight: .bold, design: .rounded))
                            .foregroundColor(VAGTheme.instrumentWhite)
                            .frame(maxWidth: .infinity)
                            .padding(.vertical, 14)
                            .background(VAGTheme.cardBackground)
                            .cornerRadius(12)
                            .overlay(RoundedRectangle(cornerRadius: 12).stroke(VAGTheme.cardBorder, lineWidth: 1))
                    }

                    Button {
                        onConfirm()
                    } label: {
                        Text("Сбросить ошибки")
                            .font(.system(size: 14, weight: .heavy, design: .rounded))
                            .foregroundColor(.white)
                            .frame(maxWidth: .infinity)
                            .padding(.vertical, 14)
                            .background(VAGTheme.criticalRed)
                            .cornerRadius(12)
                    }
                }
                .padding(.horizontal)
            }
            .padding()
        }
    }
}
