//
//  MainTabView.swift
//  OctaviaTelemetry
//
//  Root Navigation & Global HUD Header
//  Škoda Octavia A7 1.6 MPI Virtual Telemetry Terminal
//

import SwiftUI

public struct MainTabView: View {
    @EnvironmentObject private var bluetooth: BluetoothManager

    public init() {}

    public var body: some View {
        VStack(spacing: 0) {
            // MARK: - Global Status Header (Safe Area & Dynamic Island Aware)
            HStack(spacing: 12) {
                VStack(alignment: .leading, spacing: 2) {
                    HStack(spacing: 6) {
                        Image(systemName: "car.side.fill")
                            .font(.system(size: 14))
                            .foregroundColor(VAGTheme.skodaGreen)

                        Text("ŠKODA OCTAVIA A7")
                            .font(.system(size: 13, weight: .black, design: .rounded))
                            .foregroundColor(VAGTheme.instrumentWhite)
                            .tracking(1.2)
                    }

                    Text("EA211 CWVA 1.6 MPI • MQB")
                        .font(.system(size: 10, weight: .medium, design: .monospaced))
                        .foregroundColor(VAGTheme.textMuted)
                }

                Spacer()

                // Connection Status Pill
                Button {
                    if bluetooth.connectionStatus == .disconnected {
                        bluetooth.connect()
                    }
                } label: {
                    HStack(spacing: 6) {
                        Circle()
                            .fill(statusColor)
                            .frame(width: 8, height: 8)

                        Text(statusShortText)
                            .font(.system(size: 11, weight: .bold, design: .rounded))
                            .foregroundColor(statusColor)
                    }
                    .padding(.horizontal, 10)
                    .padding(.vertical, 6)
                    .background(statusColor.opacity(0.12))
                    .cornerRadius(20)
                    .overlay(
                        RoundedRectangle(cornerRadius: 20)
                            .stroke(statusColor.opacity(0.3), lineWidth: 1)
                    )
                }

                // Demo Mode Button (for testing without physical car)
                Button {
                    bluetooth.isDemoMode.toggle()
                } label: {
                    Image(systemName: bluetooth.isDemoMode ? "play.circle.fill" : "play.circle")
                        .font(.system(size: 18))
                        .foregroundColor(bluetooth.isDemoMode ? VAGTheme.warningAmber : VAGTheme.textMuted)
                }
            }
            .padding(.horizontal)
            .padding(.top, 8)
            .padding(.bottom, 12)
            .background(VAGTheme.cardBackground)

            Divider().background(VAGTheme.cardBorder)

            // MARK: - Main Tab Selection
            TabView {
                LiveCockpitView()
                    .tabItem {
                        Label("Приборы", systemImage: "speedometer")
                    }

                DeflectorConfiguratorView()
                    .tabItem {
                        Label("Дефлектор", systemImage: "rectangle.split.2x2")
                    }

                DiagnosticsView()
                    .tabItem {
                        Label("Диагностика", systemImage: "wrench.and.screwdriver")
                    }

                LogConsoleView()
                    .tabItem {
                        Label("Терминал", systemImage: "terminal")
                    }
            }
            .accentColor(VAGTheme.skodaGreen)
        }
        .background(VAGTheme.background.ignoresSafeArea())
        .preferredColorScheme(.dark)
    }

    private var statusColor: Color {
        switch bluetooth.connectionStatus {
        case .connected:
            return VAGTheme.skodaGreen
        case .scanning, .connecting:
            return VAGTheme.warningAmber
        case .disconnected, .error:
            return bluetooth.isDemoMode ? VAGTheme.warningAmber : VAGTheme.textMuted
        }
    }

    private var statusShortText: String {
        switch bluetooth.connectionStatus {
        case .connected:
            return "В СЕТИ"
        case .scanning:
            return "ПОИСК..."
        case .connecting:
            return "ПОДКЛЮЧЕНИЕ"
        case .disconnected:
            return bluetooth.isDemoMode ? "ДЕМО" : "ОФФЛАЙН"
        case .error:
            return "ОШИБКА"
        }
    }
}
