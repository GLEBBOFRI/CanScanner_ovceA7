//
//  LiveCockpitView.swift
//  OctaviaTelemetry
//
//  Virtual Cockpit Dashboard for Škoda Octavia A7 1.6 MPI (EA211 CWVA)
//

import SwiftUI

public struct LiveCockpitView: View {
    @EnvironmentObject private var bluetooth: BluetoothManager

    public init() {}

    public var body: some View {
        ScrollView {
            VStack(spacing: 20) {
                // MARK: - Speedometer & Tachometer Section
                HStack(alignment: .center, spacing: 24) {
                    // Digital Speedometer Display
                    VStack(spacing: 4) {
                        Text("\(bluetooth.telemetry?.vehicleSpeedKmh ?? 0)")
                            .font(.system(size: 64, weight: .black, design: .rounded))
                            .monospacedDigit()
                            .foregroundColor(VAGTheme.instrumentWhite)
                            .contentTransition(.numericText())

                        Text("КМ/Ч")
                            .font(.system(size: 13, weight: .heavy, design: .rounded))
                            .foregroundColor(VAGTheme.textMuted)
                            .tracking(2.0)

                        HStack(spacing: 6) {
                            Circle()
                                .fill(bluetooth.telemetry?.isCANOnline == true ? VAGTheme.skodaGreen : VAGTheme.textMuted)
                                .frame(width: 8, height: 8)
                            Text("CAN BUS")
                                .font(.system(size: 10, weight: .bold, design: .monospaced))
                                .foregroundColor(VAGTheme.textMuted)
                        }
                        .padding(.top, 8)
                    }
                    .frame(maxWidth: .infinity)
                    .vagCard()

                    // Tachometer Gauge
                    TachometerGaugeView(rpm: bluetooth.telemetry?.validFlags.contains(.engineRPM) == true ?
                                            bluetooth.telemetry?.engineRPM ?? 0 : 0)
                        .frame(maxWidth: .infinity)
                }
                .padding(.horizontal)

                // MARK: - Temperature Gauges (Oil & Coolant)
                HStack(spacing: 16) {
                    // Oil Temperature Gauge
                    let oilSource = bluetooth.telemetry?.oilSource
                    let oilTemp = bluetooth.telemetry?.oilTempC ?? 0
                    let isOilHot = bluetooth.telemetry?.isOilOverheat ?? false
                    TemperatureCard(
                        title: "МАСЛО",
                        value: oilSource != nil ? "\(oilTemp) °C" : "—",
                        subtitle: bluetooth.isDemoMode ? "ДЕМО" :
                                  (isOilHot ? "ВЫШЕ 108°" : bluetooth.telemetry?.oilSourceLabel ?? "НЕТ ДАННЫХ"),
                        icon: "drop.fill",
                        progress: calculateOilProgress(oilTemp),
                        accentColor: isOilHot ? VAGTheme.criticalRed : (oilTemp < 75 ? VAGTheme.coolantBlue : VAGTheme.skodaGreen),
                        isAlert: isOilHot
                    )

                    // Coolant Temperature Gauge
                    let hasCoolant = bluetooth.telemetry?.validFlags.contains(.coolantTemp) == true
                    let coolantTemp = bluetooth.telemetry?.coolantTempC ?? 0
                    let isCoolantHot = bluetooth.telemetry?.isCoolantOverheat ?? false
                    TemperatureCard(
                        title: "ОЖ ДВС",
                        value: hasCoolant ? "\(coolantTemp) °C" : "—",
                        subtitle: isCoolantHot ? "ВЫШЕ 105°" : (hasCoolant ? "ДАННЫЕ ЭБУ" : "НЕТ ДАННЫХ"),
                        icon: "thermometer.medium",
                        progress: calculateCoolantProgress(coolantTemp),
                        accentColor: isCoolantHot ? VAGTheme.criticalRed : VAGTheme.skodaGreen,
                        isAlert: isCoolantHot
                    )
                }
                .padding(.horizontal)

                if bluetooth.supportsAuxiliarySlots || bluetooth.atfTemperatureC != nil {
                    HStack {
                        Label("Масло АКПП", systemImage: "thermometer.medium")
                            .foregroundColor(VAGTheme.textMuted)
                        Spacer()
                        if let value = bluetooth.atfTemperatureC {
                            Text("\(value) °C").monospacedDigit()
                        }
                        if bluetooth.atfOutdated {
                            Text("Устаревший").foregroundColor(VAGTheme.warningAmber)
                        }
                    }
                    .font(.system(size: 13, weight: .semibold))
                    .vagCard()
                    .padding(.horizontal)
                }

                // MARK: - Electrical & Fuel Telemetry
                HStack(spacing: 16) {
                    // Battery Voltage & Alternator Status
                    let hasVoltage = bluetooth.telemetry?.validFlags.contains(.batteryVolt) == true
                    let volts = bluetooth.telemetry?.batteryVolts ?? 0.0
                    let isCharging = bluetooth.telemetry?.isAlternatorCharging ?? false
                    let isLowBatt = bluetooth.telemetry?.isBatteryLow ?? false

                    VStack(alignment: .leading, spacing: 10) {
                        HStack {
                            Image(systemName: "bolt.car.fill")
                                .foregroundColor(isCharging ? VAGTheme.skodaGreen : (isLowBatt ? VAGTheme.criticalRed : VAGTheme.warningAmber))
                            Text("АКБ / ГЕНЕРАТОР")
                                .font(.system(size: 11, weight: .bold, design: .rounded))
                                .foregroundColor(VAGTheme.textMuted)
                            Spacer()

                            if isCharging {
                                HStack(spacing: 3) {
                                    Image(systemName: "bolt.fill")
                                        .font(.system(size: 11, weight: .black))
                                        .foregroundColor(VAGTheme.skodaGreen)
                                    Text("ГЕНЕРАТОР")
                                        .font(.system(size: 9, weight: .bold))
                                        .foregroundColor(VAGTheme.skodaGreen)
                                }
                                .padding(.horizontal, 6)
                                .padding(.vertical, 2)
                                .background(VAGTheme.skodaGreen.opacity(0.15))
                                .cornerRadius(4)
                            }
                        }

                        Text(hasVoltage ? String(format: "%.2f В", volts) : "— В")
                            .font(.system(size: 26, weight: .black, design: .rounded))
                            .monospacedDigit()
                            .foregroundColor(isLowBatt ? VAGTheme.criticalRed : VAGTheme.instrumentWhite)

                        GeometryReader { geo in
                            ZStack(alignment: .leading) {
                                RoundedRectangle(cornerRadius: 3)
                                    .fill(VAGTheme.gaugeTrack)
                                    .frame(height: 6)

                                let progress = max(0.0, min((volts - 10.0) / 6.0, 1.0))
                                RoundedRectangle(cornerRadius: 3)
                                    .fill(isLowBatt ? VAGTheme.criticalRed : (isCharging ? VAGTheme.skodaGreen : VAGTheme.warningAmber))
                                    .frame(width: geo.size.width * CGFloat(progress), height: 6)
                            }
                        }
                        .frame(height: 6)

                        HStack {
                            Text("10.0 В")
                                .font(.system(size: 9, weight: .semibold))
                                .foregroundColor(VAGTheme.textMuted)
                            Spacer()
                            Text("16.0 В")
                                .font(.system(size: 9, weight: .semibold))
                                .foregroundColor(VAGTheme.textMuted)
                        }
                        if bluetooth.supportsAuxiliarySlots {
                            let soc = bluetooth.auxiliaryTelemetry?.batterySOCPercent.map { "\($0)%" } ?? "—"
                            Text("Заряд АКБ: \(soc)")
                                .font(.system(size: 11, weight: .semibold))
                                .foregroundColor(VAGTheme.textMuted)
                        }
                    }
                    .vagCard()

                    // Fuel Tank & Intake Temp
                    VStack(alignment: .leading, spacing: 10) {
                        HStack {
                            Image(systemName: "fuelpump.fill")
                                .foregroundColor(VAGTheme.warningAmber)
                            Text("ТОПЛИВО")
                                .font(.system(size: 11, weight: .bold, design: .rounded))
                                .foregroundColor(VAGTheme.textMuted)
                            Spacer()
                        }

                        let hasFuel = bluetooth.telemetry?.validFlags.contains(.fuelLevel) == true
                        let fuel = hasFuel ? bluetooth.telemetry?.fuelLiters ?? 0.0 : 0.0
                        Text(hasFuel ? String(format: "%.1f Л", fuel) : "— Л")
                            .font(.system(size: 26, weight: .black, design: .rounded))
                            .monospacedDigit()
                            .foregroundColor(VAGTheme.instrumentWhite)

                        GeometryReader { geo in
                            ZStack(alignment: .leading) {
                                RoundedRectangle(cornerRadius: 3)
                                    .fill(VAGTheme.gaugeTrack)
                                    .frame(height: 6)

                                let progress = max(0.0, min(fuel / 50.0, 1.0))
                                RoundedRectangle(cornerRadius: 3)
                                    .fill(fuel < 7.0 ? VAGTheme.criticalRed : VAGTheme.warningAmber)
                                    .frame(width: geo.size.width * CGFloat(progress), height: 6)
                            }
                        }
                        .frame(height: 6)

                        HStack {
                            let intake = bluetooth.telemetry?.intakeTempC ?? 0
                            let hasIntake = bluetooth.telemetry?.validFlags.contains(.intakeTemp) == true
                            Text(hasIntake ? "Впуск: \(intake) °C" : "Впуск: —")
                                .font(.system(size: 10, weight: .medium, design: .rounded))
                                .foregroundColor(VAGTheme.textMuted)
                            Spacer()
                            Text("Бак 50 л")
                                .font(.system(size: 9, weight: .semibold))
                                .foregroundColor(VAGTheme.textMuted)
                        }
                    }
                    .vagCard()
                }
                .padding(.horizontal)

                // MARK: - Warning Banners
                if let alert = bluetooth.telemetry?.alertFlags, alert.hasAnyAlert {
                    VStack(spacing: 6) {
                        if bluetooth.telemetry?.isOilOverheat == true {
                            AlertBanner(title: "Внимание: Высокая температура масла (>108 °C)", icon: "exclamationmark.triangle.fill")
                        }
                        if alert.contains(.coolantHigh) {
                            AlertBanner(title: "Внимание: Перегрев охлаждающей жидкости (>105 °C)", icon: "thermometer.high")
                        }
                        if alert.contains(.battLow) {
                            AlertBanner(title: "Внимание: Низкое напряжение бортовой сети (<11.9 В)", icon: "bolt.slash.fill")
                        }
                        if alert.contains(.dtcPresent) {
                            AlertBanner(title: "Внимание: В блоке ME17.5.26 зарегистрированы ошибки DTC", icon: "wrench.fill")
                        }
                    }
                    .padding(.horizontal)
                }
            }
            .padding(.vertical)
        }
        .background(VAGTheme.background.ignoresSafeArea())
    }

    private func calculateOilProgress(_ temp: Int16) -> Double {
        let clamped = max(50.0, min(Double(temp), 150.0))
        return (clamped - 50.0) / 100.0
    }

    private func calculateCoolantProgress(_ temp: Int16) -> Double {
        let clamped = max(50.0, min(Double(temp), 130.0))
        return (clamped - 50.0) / 80.0
    }
}

// MARK: - Reusable Temperature Card Component

private struct TemperatureCard: View {
    let title: String
    let value: String
    let subtitle: String
    let icon: String
    let progress: Double
    let accentColor: Color
    let isAlert: Bool

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            HStack {
                Image(systemName: icon)
                    .foregroundColor(accentColor)
                Text(title)
                    .font(.system(size: 11, weight: .bold, design: .rounded))
                    .foregroundColor(VAGTheme.textMuted)
                Spacer()
                if isAlert {
                    Image(systemName: "exclamationmark.circle.fill")
                        .foregroundColor(VAGTheme.criticalRed)
                        .font(.system(size: 12))
                }
            }

            Text(value)
                .font(.system(size: 26, weight: .black, design: .rounded))
                .monospacedDigit()
                .foregroundColor(isAlert ? VAGTheme.criticalRed : VAGTheme.instrumentWhite)

            GeometryReader { geo in
                ZStack(alignment: .leading) {
                    RoundedRectangle(cornerRadius: 3)
                        .fill(VAGTheme.gaugeTrack)
                        .frame(height: 6)

                    RoundedRectangle(cornerRadius: 3)
                        .fill(accentColor)
                        .frame(width: geo.size.width * CGFloat(progress), height: 6)
                }
            }
            .frame(height: 6)

            Text(subtitle)
                .font(.system(size: 10, weight: .medium, design: .rounded))
                .foregroundColor(isAlert ? VAGTheme.criticalRed : VAGTheme.textMuted)
        }
        .vagCard()
    }
}

private struct AlertBanner: View {
    let title: String
    let icon: String

    var body: some View {
        HStack(spacing: 10) {
            Image(systemName: icon)
                .foregroundColor(VAGTheme.criticalRed)
            Text(title)
                .font(.system(size: 11, weight: .semibold, design: .rounded))
                .foregroundColor(VAGTheme.instrumentWhite)
            Spacer()
        }
        .padding(12)
        .background(VAGTheme.criticalRed.opacity(0.18))
        .overlay(
            RoundedRectangle(cornerRadius: 8)
                .stroke(VAGTheme.criticalRed.opacity(0.4), lineWidth: 1)
        )
        .cornerRadius(8)
    }
}
