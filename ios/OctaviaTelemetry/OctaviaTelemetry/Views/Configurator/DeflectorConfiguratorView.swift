//
//  DeflectorConfiguratorView.swift
//  OctaviaTelemetry
//
//  2x2 Air Vent OLED HUD Quadrant Configurator
//  Škoda Octavia A7 Central Air Vent Deflector Display
//

import SwiftUI
import UIKit

public struct DeflectorConfiguratorView: View {
    @EnvironmentObject private var bluetooth: BluetoothManager

    private let hapticFeedback = UIImpactFeedbackGenerator(style: .light)

    public init() {}

    public var body: some View {
        ScrollView {
            VStack(spacing: 24) {
                // MARK: - Air Vent Deflector Visual Bezel
                VStack(spacing: 12) {
                    HStack {
                        Image(systemName: "air.purifier")
                            .foregroundColor(VAGTheme.skodaGreen)
                        Text("ШТАТНЫЙ ДЕФЛЕКТОР OCTAVIA A7")
                            .font(.system(size: 11, weight: .bold, design: .rounded))
                            .foregroundColor(VAGTheme.textMuted)
                            .tracking(1.0)
                        Spacer()
                        Text("OLED 128x64")
                            .font(.system(size: 10, weight: .semibold, design: .monospaced))
                            .foregroundColor(VAGTheme.skodaGreen)
                    }

                    // Physical 2x2 Screen Replica
                    ZStack {
                        RoundedRectangle(cornerRadius: 12, style: .continuous)
                            .fill(Color.black)
                            .overlay(
                                RoundedRectangle(cornerRadius: 12, style: .continuous)
                                    .stroke(Color(white: 0.25), lineWidth: 1.5)
                            )

                        VStack(spacing: 8) {
                            HStack(spacing: 8) {
                                QuadrantOLEDPreview(slotIndex: 0, sensor: bluetooth.slotConfig.slot0)
                                Divider().background(Color(white: 0.2))
                                QuadrantOLEDPreview(slotIndex: 1, sensor: bluetooth.slotConfig.slot1)
                            }
                            Divider().background(Color(white: 0.2))
                            HStack(spacing: 8) {
                                QuadrantOLEDPreview(slotIndex: 2, sensor: bluetooth.slotConfig.slot2)
                                Divider().background(Color(white: 0.2))
                                QuadrantOLEDPreview(slotIndex: 3, sensor: bluetooth.slotConfig.slot3)
                            }
                        }
                        .padding(12)
                    }
                    .frame(height: 180)
                }
                .vagCard()
                .padding(.horizontal)

                // MARK: - Quadrant Assignment Pickers
                VStack(alignment: .leading, spacing: 16) {
                    Text("НАСТРОЙКА КВАДРАНТОВ ЭКРАНА")
                        .font(.system(size: 12, weight: .bold, design: .rounded))
                        .foregroundColor(VAGTheme.textMuted)
                        .tracking(1.2)
                        .padding(.horizontal)

                    if !bluetooth.supportsAuxiliarySlots {
                        Text("Масло АКПП и заряд АКБ доступны после подключения ESP32 с обновлённой прошивкой.")
                            .font(.footnote)
                            .foregroundColor(VAGTheme.textMuted)
                            .padding(.horizontal)
                    }

                    VStack(spacing: 12) {
                        SlotPickerRow(
                            label: "Квадрант 1 (Верхний левый)",
                            selection: Binding(
                                get: { bluetooth.slotConfig.slot0 },
                                set: { updateSlot(0, sensor: $0) }
                            )
                        )

                        SlotPickerRow(
                            label: "Квадрант 2 (Верхний правый)",
                            selection: Binding(
                                get: { bluetooth.slotConfig.slot1 },
                                set: { updateSlot(1, sensor: $0) }
                            )
                        )

                        SlotPickerRow(
                            label: "Квадрант 3 (Нижний левый)",
                            selection: Binding(
                                get: { bluetooth.slotConfig.slot2 },
                                set: { updateSlot(2, sensor: $0) }
                            )
                        )

                        SlotPickerRow(
                            label: "Квадрант 4 (Нижний правый)",
                            selection: Binding(
                                get: { bluetooth.slotConfig.slot3 },
                                set: { updateSlot(3, sensor: $0) }
                            )
                        )
                    }
                    .padding(.horizontal)
                }

                // MARK: - Quick Presets
                VStack(alignment: .leading, spacing: 12) {
                    Text("ПРЕСЕТЫ ДИСПЛЕЯ")
                        .font(.system(size: 12, weight: .bold, design: .rounded))
                        .foregroundColor(VAGTheme.textMuted)
                        .tracking(1.2)
                        .padding(.horizontal)

                    HStack(spacing: 12) {
                        Button {
                            applyPreset(SlotConfig(slot0: .oilTemp, slot1: .coolantTemp, slot2: .batteryVolt, slot3: .fuelLevel))
                        } label: {
                            Text("Классика VAG")
                                .font(.system(size: 13, weight: .bold, design: .rounded))
                                .foregroundColor(VAGTheme.skodaGreen)
                                .frame(maxWidth: .infinity)
                                .padding(.vertical, 12)
                                .background(VAGTheme.cardBackground)
                                .cornerRadius(10)
                                .overlay(RoundedRectangle(cornerRadius: 10).stroke(VAGTheme.skodaGreen.opacity(0.4), lineWidth: 1))
                        }

                        Button {
                            applyPreset(SlotConfig(slot0: .oilTemp, slot1: .engineRPM100, slot2: .intakeTemp, slot3: .vehicleSpeed))
                        } label: {
                            Text("Спорт / Динамика")
                                .font(.system(size: 13, weight: .bold, design: .rounded))
                                .foregroundColor(VAGTheme.instrumentWhite)
                                .frame(maxWidth: .infinity)
                                .padding(.vertical, 12)
                                .background(VAGTheme.cardBackground)
                                .cornerRadius(10)
                                .overlay(RoundedRectangle(cornerRadius: 10).stroke(VAGTheme.cardBorder, lineWidth: 1))
                        }
                    }
                    .padding(.horizontal)
                }
            }
            .padding(.vertical)
        }
        .background(VAGTheme.background.ignoresSafeArea())
    }

    private func updateSlot(_ index: Int, sensor: SlotSensor) {
        guard !sensor.requiresAuxiliaryTelemetry || bluetooth.supportsAuxiliarySlots else { return }
        hapticFeedback.prepare()
        hapticFeedback.impactOccurred()

        var newConfig = bluetooth.slotConfig
        switch index {
        case 0: newConfig.slot0 = sensor
        case 1: newConfig.slot1 = sensor
        case 2: newConfig.slot2 = sensor
        case 3: newConfig.slot3 = sensor
        default: break
        }
        bluetooth.writeSlotConfig(newConfig)
    }

    private func applyPreset(_ config: SlotConfig) {
        hapticFeedback.prepare()
        hapticFeedback.impactOccurred()
        bluetooth.writeSlotConfig(config)
    }
}

// MARK: - Quadrant OLED Simulation Cell

private struct QuadrantOLEDPreview: View {
    @EnvironmentObject private var bluetooth: BluetoothManager

    let slotIndex: Int
    let sensor: SlotSensor

    var body: some View {
        VStack(spacing: 4) {
            HStack {
                Text(sensorLabel)
                    .font(.system(size: 10, weight: .bold, design: .monospaced))
                    .foregroundColor(VAGTheme.skodaGreen)
                Spacer()
                Image(systemName: sensor.systemIcon)
                    .font(.system(size: 9))
                    .foregroundColor(VAGTheme.textMuted)
            }

            Spacer()

            Text(sensorValueString)
                .font(.system(size: sensor == .atfTemp && bluetooth.atfTemperatureC == nil ? 12 : 20,
                              weight: .heavy, design: .monospaced))
                .foregroundColor(sensor == .disabled ? Color.gray : Color.white)

            Text(sensor == .atfTemp && bluetooth.atfOutdated ?
                 (bluetooth.atfTemperatureC == nil ? "" : "Устаревший") : sensor.unit)
                .font(.system(size: 9, weight: .bold, design: .monospaced))
                .foregroundColor(VAGTheme.textMuted)
        }
        .frame(maxWidth: .infinity, maxHeight: .infinity)
        .padding(6)
    }

    private var sensorLabel: String {
        guard sensor == .oilTemp, let source = bluetooth.telemetry?.oilSource else { return sensor.shortSymbol }
        switch source {
        case .estimate, .limitedEstimate: return "OIL EST"
        case .startingEstimate: return "OIL EST*"
        case .ecu: return "OIL ECU"
        case .unspecified: return "OIL"
        }
    }

    private var sensorValueString: String {
        if sensor == .atfTemp {
            guard let atf = bluetooth.atfTemperatureC else { return "Устаревший" }
            return bluetooth.atfOutdated ? "\(atf) °C" : String(atf)
        }
        if sensor == .batterySOC {
            return bluetooth.auxiliaryTelemetry?.batterySOCPercent.map { String($0) } ?? "--"
        }
        guard let telem = bluetooth.telemetry else { return "--" }
        switch sensor {
        case .oilTemp:      return telem.validFlags.contains(.oilTemp) ? "\(telem.oilTempC)" : "--"
        case .coolantTemp:  return telem.validFlags.contains(.coolantTemp) ? "\(telem.coolantTempC)" : "--"
        case .batteryVolt:  return telem.validFlags.contains(.batteryVolt) ? String(format: "%.1f", telem.batteryVolts) : "--"
        case .fuelLevel:    return telem.validFlags.contains(.fuelLevel) ? String(format: "%.0f", telem.fuelLiters) : "--"
        case .intakeTemp:   return telem.validFlags.contains(.intakeTemp) ? "\(telem.intakeTempC)" : "--"
        case .vehicleSpeed: return telem.validFlags.contains(.vehicleSpeed) ? "\(telem.vehicleSpeedKmh)" : "--"
        case .engineRPM100: return telem.validFlags.contains(.engineRPM) ? "\(telem.engineRPM / 100)" : "--"
        case .disabled:     return "OFF"
        case .atfTemp, .batterySOC: return "--"
        }
    }
}

// MARK: - Slot Picker Row

private struct SlotPickerRow: View {
    @EnvironmentObject private var bluetooth: BluetoothManager
    let label: String
    @Binding var selection: SlotSensor

    var body: some View {
        HStack {
            Image(systemName: selection.systemIcon)
                .foregroundColor(selection == .disabled ? VAGTheme.textMuted : VAGTheme.skodaGreen)
                .frame(width: 24)

            Text(label)
                .font(.system(size: 13, weight: .semibold, design: .rounded))
                .foregroundColor(VAGTheme.instrumentWhite)

            Spacer()

            Picker("", selection: $selection) {
                ForEach(SlotSensor.allCases) { sensor in
                    Text(sensor.displayName)
                        .tag(sensor)
                        .disabled(sensor.requiresAuxiliaryTelemetry && !bluetooth.supportsAuxiliarySlots)
                }
            }
            .pickerStyle(.menu)
            .tint(VAGTheme.skodaGreen)
        }
        .vagCard()
    }
}
