//
//  TelemetryPacket.swift
//  OctaviaTelemetry
//
//  Authoritative Swift 6 BLE GATT Binary Decoding & Domain Models
//  Škoda Octavia A7 1.6 MPI CWVA (EA211, MQB Architecture)
//
//  Strict Little-Endian binary unpacking matching ble_protocol.h wire ABI.
//

import Foundation
import CoreBluetooth

// MARK: - BLE GATT UUID Specifications

public enum OctaviaGATT: Sendable {
    /// Device Name broadcasted in BLE advertising beacons
    public static let deviceName = "OCTAVIA-A7-HUD"

    /// Primary Service UUID (128-bit / 16-bit alias 0xA700)
    public static var serviceUUID: CBUUID { CBUUID(string: "0000A700-0000-1000-8000-00805F9B34FB") }
    public static var serviceUUID16: CBUUID { CBUUID(string: "A700") }

    /// Characteristic 1: Live Telemetry (Read, Notify, 5..10 Hz)
    public static var liveTelemetryUUID: CBUUID { CBUUID(string: "0000A701-0000-1000-8000-00805F9B34FB") }
    public static var liveTelemetryUUID16: CBUUID { CBUUID(string: "A701") }

    /// Characteristic 2: Slot Configuration (Read, Write)
    public static var slotConfigUUID: CBUUID { CBUUID(string: "0000A702-0000-1000-8000-00805F9B34FB") }
    public static var slotConfigUUID16: CBUUID { CBUUID(string: "A702") }

    /// Characteristic 3: Service Commands (Write, Notify)
    public static var serviceCommandUUID: CBUUID { CBUUID(string: "0000A703-0000-1000-8000-00805F9B34FB") }
    public static var serviceCommandUUID16: CBUUID { CBUUID(string: "A703") }

    /// Characteristic 4: Diagnostic Log Stream (Notify)
    public static var logStreamUUID: CBUUID { CBUUID(string: "0000A704-0000-1000-8000-00805F9B34FB") }
    public static var logStreamUUID16: CBUUID { CBUUID(string: "A704") }

    public static var auxiliaryTelemetryUUID: CBUUID { CBUUID(string: "0000A705-0000-1000-8000-00805F9B34FB") }
    public static var auxiliaryTelemetryUUID16: CBUUID { CBUUID(string: "A705") }
    public static var diagnosticUUID: CBUUID { CBUUID(string: "0000A706-0000-1000-8000-00805F9B34FB") }
    public static var diagnosticUUID16: CBUUID { CBUUID(string: "A706") }
}

// MARK: - Valid Flags OptionSet

public struct TelemetryValidFlags: OptionSet, Sendable, Equatable, Hashable {
    public let rawValue: UInt8
    public init(rawValue: UInt8) { self.rawValue = rawValue }

    public static let oilTemp      = TelemetryValidFlags(rawValue: 1 << 0) // 0x01
    public static let coolantTemp  = TelemetryValidFlags(rawValue: 1 << 1) // 0x02
    public static let batteryVolt  = TelemetryValidFlags(rawValue: 1 << 2) // 0x04
    public static let engineRPM    = TelemetryValidFlags(rawValue: 1 << 3) // 0x08
    public static let vehicleSpeed = TelemetryValidFlags(rawValue: 1 << 4) // 0x10
    public static let fuelLevel    = TelemetryValidFlags(rawValue: 1 << 5) // 0x20
    public static let intakeTemp   = TelemetryValidFlags(rawValue: 1 << 6) // 0x40
    public static let canConnected = TelemetryValidFlags(rawValue: 1 << 7) // 0x80

    public static let allSensors: TelemetryValidFlags = [
        .oilTemp, .coolantTemp, .batteryVolt, .engineRPM, .vehicleSpeed, .fuelLevel, .intakeTemp, .canConnected
    ]
}

// MARK: - Alert Flags OptionSet

public struct TelemetryAlertFlags: OptionSet, Sendable, Equatable, Hashable {
    public let rawValue: UInt8
    public init(rawValue: UInt8) { self.rawValue = rawValue }

    public static let oilHigh      = TelemetryAlertFlags(rawValue: 1 << 0) // 0x01: > 108 °C
    public static let coolantHigh  = TelemetryAlertFlags(rawValue: 1 << 1) // 0x02: > 105 °C
    public static let battLow      = TelemetryAlertFlags(rawValue: 1 << 2) // 0x04: < 11.9 V
    public static let battHigh     = TelemetryAlertFlags(rawValue: 1 << 3) // 0x08: > 15.0 V
    public static let fuelLow      = TelemetryAlertFlags(rawValue: 1 << 4) // 0x10: < 7.0 L
    public static let rpmRedline   = TelemetryAlertFlags(rawValue: 1 << 5) // 0x20: > 5500 RPM
    public static let dtcPresent   = TelemetryAlertFlags(rawValue: 1 << 6) // 0x40: Active DTCs
    public static let commTimeout  = TelemetryAlertFlags(rawValue: 1 << 7) // 0x80: ECU Timeout

    public var hasAnyAlert: Bool {
        return !isEmpty
    }
}

// MARK: - Live Telemetry Model (20-byte Wire Unpacking)

public struct TelemetryPacket: Sendable, Equatable, Identifiable {
    public var id: UInt16 { sequenceId }

    public let sequenceId: UInt16
    public let timestampMs: UInt16
    public let oilTempC: Int16
    public let coolantTempC: Int16
    public let batteryMilliVolts: UInt16
    public let engineRPM: UInt16
    public let vehicleSpeedKmh: UInt16
    public let fuelLevelTenthsL: UInt16
    public let intakeTempC: Int8
    public let validFlags: TelemetryValidFlags
    public let alertFlags: TelemetryAlertFlags
    public let reserved: UInt8

    /// Wire byte size matching ble_protocol.h BLE_TELEMETRY_PACKET_SIZE
    public static let packetLength = 20

    // MARK: - Convenient Domain Properties

    /// Battery voltage in standard Volts (e.g. 14.216 V)
    public var batteryVolts: Double {
        Double(batteryMilliVolts) / 1000.0
    }

    /// Battery voltage alias
    public var batteryVoltage: Double {
        batteryVolts
    }

    /// Fuel level in standard Liters (e.g. 45.0 L)
    public var fuelLiters: Double {
        Double(fuelLevelTenthsL) / 10.0
    }

    /// True if alternator is actively charging (terminal 30 >= 13.2 V)
    public var isAlternatorCharging: Bool {
        validFlags.contains(.batteryVolt) && batteryMilliVolts >= 13200
    }

    /// True if CAN connection to Octavia A7 gateway/ECU is alive
    public var isCANOnline: Bool {
        validFlags.contains(.canConnected)
    }

    public enum OilSource: UInt8, Sendable {
        case unspecified = 0
        case estimate = 1
        case ecu = 2
        case limitedEstimate = 3
        case startingEstimate = 4
    }

    public var oilSource: OilSource? {
        guard validFlags.contains(.oilTemp) else { return nil }
        return OilSource(rawValue: reserved) ?? .unspecified
    }

    public var oilSourceLabel: String {
        switch oilSource {
        case .estimate: return "РАСЧЁТ"
        case .limitedEstimate: return "РАСЧЁТ · НЕПОЛНЫЕ ДАННЫЕ"
        case .startingEstimate: return "ПРЕДВАРИТЕЛЬНЫЙ РАСЧЁТ"
        case .ecu: return "ДАННЫЕ ЭБУ"
        case .unspecified: return "ИСТОЧНИК НЕ УКАЗАН"
        case nil: return "НЕТ ДАННЫХ"
        }
    }

    // Alert flag evaluations (matching thresholds and bitmasks)
    public var isOilOverheat: Bool {
        guard oilSource == .ecu || oilSource == .unspecified else { return false }
        return alertFlags.contains(.oilHigh) || oilTempC > 108
    }

    public var isCoolantOverheat: Bool {
        validFlags.contains(.coolantTemp) && ((alertFlags.rawValue & (1 << 1)) != 0 || coolantTempC > 105)
    }

    public var isBatteryLow: Bool {
        validFlags.contains(.batteryVolt) && (alertFlags.contains(.battLow) || batteryMilliVolts < 11900)
    }

    public var isBatteryHigh: Bool {
        validFlags.contains(.batteryVolt) && (alertFlags.contains(.battHigh) || batteryMilliVolts > 15000)
    }

    public var isFuelLow: Bool {
        validFlags.contains(.fuelLevel) && ((alertFlags.rawValue & (1 << 4)) != 0 || fuelLevelTenthsL < 70)
    }

    public var isRPMRedline: Bool {
        validFlags.contains(.engineRPM) && ((alertFlags.rawValue & (1 << 5)) != 0 || engineRPM >= 5500)
    }

    public var isDTCPresent: Bool {
        (alertFlags.rawValue & (1 << 6)) != 0
    }

    public var isCommTimeout: Bool {
        (alertFlags.rawValue & (1 << 7)) != 0
    }

    // MARK: - Binary Unpacking Initializer

    public init?(data: Data) {
        guard data.count >= Self.packetLength else { return nil }

        self.sequenceId = data.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: 0, as: UInt16.self) }.littleEndian
        self.timestampMs = data.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: 2, as: UInt16.self) }.littleEndian
        self.oilTempC = Int16(littleEndian: data.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: 4, as: Int16.self) })
        self.coolantTempC = Int16(littleEndian: data.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: 6, as: Int16.self) })
        self.batteryMilliVolts = data.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: 8, as: UInt16.self) }.littleEndian
        self.engineRPM = data.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: 10, as: UInt16.self) }.littleEndian
        self.vehicleSpeedKmh = data.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: 12, as: UInt16.self) }.littleEndian
        self.fuelLevelTenthsL = data.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: 14, as: UInt16.self) }.littleEndian
        self.intakeTempC = Int8(bitPattern: data[16])
        self.validFlags = TelemetryValidFlags(rawValue: data[17])
        self.alertFlags = TelemetryAlertFlags(rawValue: data[18])
        self.reserved = data[19]
    }

    /// Static decode helper for parity with decoder tests
    public static func decode(from data: Data) -> TelemetryPacket? {
        return TelemetryPacket(data: data)
    }

    // MARK: - Direct Memberwise Initializer

    public init(
        sequenceId: UInt16,
        timestampMs: UInt16,
        oilTempC: Int16,
        coolantTempC: Int16,
        batteryMilliVolts: UInt16,
        engineRPM: UInt16,
        vehicleSpeedKmh: UInt16,
        fuelLevelTenthsL: UInt16,
        intakeTempC: Int8,
        validFlags: TelemetryValidFlags,
        alertFlags: TelemetryAlertFlags,
        reserved: UInt8 = 0
    ) {
        self.sequenceId = sequenceId
        self.timestampMs = timestampMs
        self.oilTempC = oilTempC
        self.coolantTempC = coolantTempC
        self.batteryMilliVolts = batteryMilliVolts
        self.engineRPM = engineRPM
        self.vehicleSpeedKmh = vehicleSpeedKmh
        self.fuelLevelTenthsL = fuelLevelTenthsL
        self.intakeTempC = intakeTempC
        self.validFlags = validFlags
        self.alertFlags = alertFlags
        self.reserved = reserved
    }

    // MARK: - Binary Serialization

    public func serialize() -> Data {
        var data = Data(count: Self.packetLength)
        data.withUnsafeMutableBytes { ptr in
            let seq = sequenceId.littleEndian
            let ts = timestampMs.littleEndian
            let oil = oilTempC.littleEndian
            let cool = coolantTempC.littleEndian
            let batt = batteryMilliVolts.littleEndian
            let rpm = engineRPM.littleEndian
            let spd = vehicleSpeedKmh.littleEndian
            let fuel = fuelLevelTenthsL.littleEndian

            ptr.storeBytes(of: seq, toByteOffset: 0, as: UInt16.self)
            ptr.storeBytes(of: ts, toByteOffset: 2, as: UInt16.self)
            ptr.storeBytes(of: oil, toByteOffset: 4, as: Int16.self)
            ptr.storeBytes(of: cool, toByteOffset: 6, as: Int16.self)
            ptr.storeBytes(of: batt, toByteOffset: 8, as: UInt16.self)
            ptr.storeBytes(of: rpm, toByteOffset: 10, as: UInt16.self)
            ptr.storeBytes(of: spd, toByteOffset: 12, as: UInt16.self)
            ptr.storeBytes(of: fuel, toByteOffset: 14, as: UInt16.self)
            ptr.storeBytes(of: UInt8(bitPattern: intakeTempC), toByteOffset: 16, as: UInt8.self)
            ptr.storeBytes(of: validFlags.rawValue, toByteOffset: 17, as: UInt8.self)
            ptr.storeBytes(of: alertFlags.rawValue, toByteOffset: 18, as: UInt8.self)
            ptr.storeBytes(of: reserved, toByteOffset: 19, as: UInt8.self)
        }
        return data
    }
}

public struct AuxiliaryTelemetryPacket: Sendable, Equatable {
    public let atfTemperatureC: Int16?
    public let atfOutdated: Bool
    public let batterySOCPercent: UInt8?

    public init(atfTemperatureC: Int16?, batterySOCPercent: UInt8?) {
        self.atfTemperatureC = atfTemperatureC
        self.atfOutdated = atfTemperatureC == nil
        self.batterySOCPercent = batterySOCPercent
    }

    public init?(data: Data) {
        guard data.count == 4 else { return nil }
        let start = data.startIndex
        let flags = data[start]
        let temperature = UInt16(data[start + 1]) | (UInt16(data[start + 2]) << 8)
        let soc = data[start + 3]
        self.atfTemperatureC = flags & 0x01 != 0 ? Int16(bitPattern: temperature) : nil
        self.atfOutdated = flags & 0x04 != 0 || atfTemperatureC == nil
        self.batterySOCPercent = flags & 0x02 != 0 && soc <= 100 ? soc : nil
    }
}

// MARK: - Slot Configuration Domain Model (4-byte Wire Format)

public enum SlotSensor: UInt8, CaseIterable, Identifiable, Sendable {
    case oilTemp       = 0x00
    case coolantTemp   = 0x01
    case batteryVolt   = 0x02
    case fuelLevel     = 0x03
    case intakeTemp    = 0x04
    case vehicleSpeed  = 0x05
    case engineRPM100  = 0x06
    case atfTemp       = 0x07
    case batterySOC    = 0x08
    case disabled      = 0xFF

    public var id: UInt8 { rawValue }

    public var requiresAuxiliaryTelemetry: Bool {
        self == .atfTemp || self == .batterySOC
    }

    public var displayName: String {
        switch self {
        case .oilTemp:      return "Масло (°C)"
        case .coolantTemp:  return "ОЖ (°C)"
        case .batteryVolt:  return "АКБ (В)"
        case .fuelLevel:    return "Топливо (л)"
        case .intakeTemp:   return "Впуск (°C)"
        case .vehicleSpeed: return "Скорость (км/ч)"
        case .engineRPM100: return "Обороты (x100)"
        case .atfTemp:      return "Масло АКПП (°C)"
        case .batterySOC:   return "Заряд АКБ (%)"
        case .disabled:     return "Выключен"
        }
    }

    public var title: String {
        switch self {
        case .oilTemp:      return "Oil Temp"
        case .coolantTemp:  return "Coolant"
        case .batteryVolt:  return "Battery"
        case .fuelLevel:    return "Fuel"
        case .intakeTemp:   return "Intake"
        case .vehicleSpeed: return "Speed"
        case .engineRPM100: return "RPM / 100"
        case .atfTemp:      return "Transmission Oil"
        case .batterySOC:   return "Battery Charge"
        case .disabled:     return "Disabled"
        }
    }

    public var shortSymbol: String {
        switch self {
        case .oilTemp:      return "OIL"
        case .coolantTemp:  return "COOL"
        case .batteryVolt:  return "BAT"
        case .fuelLevel:    return "FUEL"
        case .intakeTemp:   return "IAT"
        case .vehicleSpeed: return "SPD"
        case .engineRPM100: return "RPM"
        case .atfTemp:      return "ATF"
        case .batterySOC:   return "SOC"
        case .disabled:     return "OFF"
        }
    }

    public var unit: String {
        switch self {
        case .oilTemp, .coolantTemp, .intakeTemp, .atfTemp: return "°C"
        case .batterySOC:                         return "%"
        case .batteryVolt:                        return "V"
        case .fuelLevel:                          return "L"
        case .vehicleSpeed:                       return "km/h"
        case .engineRPM100:                       return "x100"
        case .disabled:                           return ""
        }
    }

    public var systemIcon: String {
        switch self {
        case .oilTemp:      return "drop.fill"
        case .coolantTemp:  return "thermometer.medium"
        case .batteryVolt:  return "bolt.car.fill"
        case .fuelLevel:    return "fuelpump.fill"
        case .intakeTemp:   return "wind"
        case .vehicleSpeed: return "speedometer"
        case .engineRPM100: return "gauge.with.needle.fill"
        case .atfTemp:      return "thermometer.medium"
        case .batterySOC:   return "battery.75percent"
        case .disabled:     return "slash.circle"
        }
    }
}

public typealias SlotParameter = SlotSensor

public struct SlotConfig: Sendable, Equatable {
    public static let slotCount = 4
    public static let packetLength = 4

    public var slot0: SlotSensor
    public var slot1: SlotSensor
    public var slot2: SlotSensor
    public var slot3: SlotSensor

    public static let `default` = SlotConfig(
        slot0: .oilTemp,
        slot1: .coolantTemp,
        slot2: .batteryVolt,
        slot3: .fuelLevel
    )

    public init(
        slot0: SlotSensor = .oilTemp,
        slot1: SlotSensor = .coolantTemp,
        slot2: SlotSensor = .batteryVolt,
        slot3: SlotSensor = .fuelLevel
    ) {
        self.slot0 = slot0
        self.slot1 = slot1
        self.slot2 = slot2
        self.slot3 = slot3
    }

    public init?(data: Data) {
        guard data.count >= Self.packetLength else { return nil }
        self.slot0 = SlotSensor(rawValue: data[0]) ?? .disabled
        self.slot1 = SlotSensor(rawValue: data[1]) ?? .disabled
        self.slot2 = SlotSensor(rawValue: data[2]) ?? .disabled
        self.slot3 = SlotSensor(rawValue: data[3]) ?? .disabled
    }

    public static func decode(from data: Data) -> SlotConfig? {
        return SlotConfig(data: data)
    }

    public func encode() -> Data {
        return Data([slot0.rawValue, slot1.rawValue, slot2.rawValue, slot3.rawValue])
    }

    public func serialize() -> Data {
        return encode()
    }

    public subscript(index: Int) -> SlotSensor {
        get {
            switch index {
            case 0: return slot0
            case 1: return slot1
            case 2: return slot2
            case 3: return slot3
            default: return .disabled
            }
        }
        set {
            switch index {
            case 0: slot0 = newValue
            case 1: slot1 = newValue
            case 2: slot2 = newValue
            case 3: slot3 = newValue
            default: break
            }
        }
    }
}

public typealias SlotConfiguration = SlotConfig

// MARK: - Service Commands Domain Models (4-byte Wire Format)

public enum ServiceCommandId: UInt8, Sendable {
    case ping          = 0x00
    case clearDTC      = 0x01
    case readDTC       = 0x02
    case setBrightness = 0x03
    case rebootESP32   = 0x04
    case setDiagMode   = 0x05
}

/// Operational Diagnostic Modes supported by ESP32-C3 Firmware
public enum DiagMode: UInt8, CaseIterable, Identifiable, Sendable {
    case obd2Std     = 0x00
    case udsExtended = 0x01
    case udsDefault  = 0x02
    case sniffer     = 0x03

    public var id: UInt8 { rawValue }

    public var title: String {
        switch self {
        case .obd2Std:     return "OBD-II (0x7DF)"
        case .udsExtended: return "VAG UDS Ext"
        case .udsDefault:  return "VAG UDS Def"
        case .sniffer:     return "Sniffer"
        }
    }

    public var shortTitle: String {
        switch self {
        case .obd2Std:     return "OBD-II"
        case .udsExtended: return "UDS Ext"
        case .udsDefault:  return "UDS Def"
        case .sniffer:     return "Sniffer"
        }
    }

    public var description: String {
        switch self {
        case .obd2Std:     return "SAE J1979 OBD-II (0x7DF broadcast -> 0x7E8)"
        case .udsExtended: return "ISO 14229 UDS (0x7E0 Extended Session 0x10 0x03)"
        case .udsDefault:  return "ISO 14229 UDS (0x7E0 Default Session raw fallback)"
        case .sniffer:     return "Passive CAN Sniffer (Listen-only 500 kbps)"
        }
    }
}

public enum ServiceCommandStatus: UInt8, Sendable {
    case success      = 0x00
    case busy         = 0x01
    case failedNRC    = 0x02
    case timeout      = 0x03
    case errTransport = 0x04
    case invalidParam = 0x05
    case readOnly     = 0x06
    case conditions   = 0x07
    case badResponse  = 0x08

    public var isSuccess: Bool { self == .success }
}

public struct ServiceCommandRequest: Sendable, Equatable {
    public static let packetLength = 4

    public let commandId: ServiceCommandId
    public let paramHigh: UInt8
    public let paramMid: UInt8
    public let paramLow: UInt8

    public init(commandId: ServiceCommandId, paramHigh: UInt8 = 0, paramMid: UInt8 = 0, paramLow: UInt8 = 0) {
        self.commandId = commandId
        self.paramHigh = paramHigh
        self.paramMid = paramMid
        self.paramLow = paramLow
    }

    /// Pre-configured request to clear all ECU fault codes via UDS 0x14 / OBD Mode 04
    public static func clearAllDTCs() -> ServiceCommandRequest {
        return ServiceCommandRequest(commandId: .clearDTC, paramHigh: 0xFF, paramMid: 0xFF, paramLow: 0xFF)
    }

    /// Pre-configured request to switch diagnostic engine operational mode (0..3)
    public static func setDiagnosticMode(_ mode: DiagMode) -> ServiceCommandRequest {
        return ServiceCommandRequest(commandId: .setDiagMode, paramHigh: mode.rawValue, paramMid: 0x00, paramLow: 0x00)
    }

    public func serialize() -> Data {
        return Data([commandId.rawValue, paramHigh, paramMid, paramLow])
    }
}

public struct ServiceCommandResponse: Sendable, Equatable {
    public static let packetLength = 4

    public let commandId: UInt8
    public let status: ServiceCommandStatus
    public let errorCode: UInt8
    public let reserved: UInt8

    public var isSuccess: Bool {
        return status.isSuccess
    }

    public init?(data: Data) {
        guard data.count >= Self.packetLength else { return nil }
        self.commandId = data[0]
        self.status = ServiceCommandStatus(rawValue: data[1]) ?? .errTransport
        self.errorCode = data[2]
        self.reserved = data[3]
    }
}

public enum DiagnosticModule: UInt8, CaseIterable, Identifiable, Sendable {
    case engine = 0x01
    case transmission = 0x02
    case centralElectrics = 0x09
    case instruments = 0x17
    case gateway = 0x19

    public var id: UInt8 { rawValue }

    public var title: String {
        switch self {
        case .engine: "01 · Двигатель"
        case .transmission: "02 · АКПП"
        case .centralElectrics: "09 · Бортовая сеть и свет"
        case .instruments: "17 · Панель приборов"
        case .gateway: "19 · CAN-шлюз"
        }
    }
}

public struct DiagnosticFault: Equatable, Sendable {
    public let rawCode: UInt32
    public let status: UInt8

    public var code: String {
        let high = (rawCode >> 16) & 0xFF
        let category = ["P", "C", "B", "U"][Int(high >> 6)]
        return category + String(format: "%01X%01X%02X %02X", (high >> 4) & 3, high & 0xF,
                                (rawCode >> 8) & 0xFF, rawCode & 0xFF)
    }

    public var description: String? {
        rawCode >> 8 == 0x926A ? "Переключатель света" : nil
    }

    public var statusText: String {
        if status & 0x01 != 0 { return "Активная" }
        if status & 0x08 != 0 { return "Подтверждённая в памяти" }
        if status & 0x04 != 0 { return "Ожидающая подтверждения" }
        return "Статус " + String(format: "0x%02X", status)
    }
}

public struct DiagnosticReport: Sendable {
    public let token: UInt8
    public let module: DiagnosticModule
    public let operation: ServiceCommandId
    public let status: ServiceCommandStatus
    public let detail: UInt8
    public let faults: [DiagnosticFault]
    public var truncated: Bool { status == .success && operation == .readDTC && detail & 1 != 0 }

    public init?(data: Data) {
        let bytes = Array(data)
        guard bytes.count >= 6, let module = DiagnosticModule(rawValue: bytes[1]),
              let operation = ServiceCommandId(rawValue: bytes[2]),
              operation == .readDTC || operation == .clearDTC,
              let status = ServiceCommandStatus(rawValue: bytes[3]),
              bytes[5] <= 32, bytes.count == 6 + Int(bytes[5]) * 4,
              bytes[5] == 0 || (operation == .readDTC && status == .success)
        else { return nil }
        self.token = bytes[0]
        self.module = module
        self.operation = operation
        self.status = status
        self.detail = bytes[4]
        var faults: [DiagnosticFault] = []
        for i in stride(from: 6, to: bytes.count, by: 4) {
            let high = UInt32(bytes[i]) << 16
            let middle = UInt32(bytes[i + 1]) << 8
            let low = UInt32(bytes[i + 2])
            faults.append(DiagnosticFault(rawCode: high | middle | low, status: bytes[i + 3]))
        }
        self.faults = faults
    }
}
