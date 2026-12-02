//
//  BluetoothManager.swift
//  OctaviaTelemetry
//
//  CoreBluetooth connection, reconnects and GATT messages
//  Škoda Octavia A7 1.6 MPI Telemetry & UDS Diagnostic Interface
//

import Foundation
import CoreBluetooth
import Combine

public enum ConnectionStatus: Equatable, Sendable {
    case disconnected
    case scanning
    case connecting
    case connected
    case error(String)

    public var displayText: String {
        switch self {
        case .disconnected: return "Отключено"
        case .scanning:     return "Поиск OCTAVIA-A7-HUD..."
        case .connecting:   return "Подключение к ЭБУ..."
        case .connected:    return "Связь с ЭБУ установлена"
        case .error(let e): return "Ошибка: \(e)"
        }
    }
}

@MainActor
public final class BluetoothManager: NSObject, ObservableObject {
    @Published public private(set) var connectionStatus: ConnectionStatus = .disconnected
    @Published public private(set) var telemetry: TelemetryPacket? = nil
    @Published public private(set) var auxiliaryTelemetry: AuxiliaryTelemetryPacket?
    @Published public private(set) var hasAuxiliaryTelemetry = false
    @Published public private(set) var slotConfig: SlotConfig = .default
    @Published public private(set) var isClearingDTC: Bool = false
    @Published public private(set) var lastDTCResult: String? = nil
    @Published public private(set) var lastError: String? = nil
    @Published public private(set) var logs: [String] = []
    @Published public private(set) var logText: String = ""
    @Published public private(set) var currentDiagMode: DiagMode = .obd2Std
    @Published public var isDemoMode: Bool = false {
        didSet {
            if isDemoMode {
                startDemoSimulation()
            } else {
                stopDemoSimulation()
            }
        }
    }

    private var centralManager: CBCentralManager?
    private var peripheral: CBPeripheral?
    private var telemetryChar: CBCharacteristic?
    private var slotConfigChar: CBCharacteristic?
    private var commandChar: CBCharacteristic?
    private var logStreamChar: CBCharacteristic?
    private var pendingLogBuffer: String = ""
    private var pendingClearDTCCompletion: (@MainActor @Sendable (Bool, String) -> Void)?

    private var reconnectAttempt: Int = 0
    private var reconnectTask: Task<Void, Never>?
    private var demoTimer: Timer?
    private var demoTick: Double = 0

    public var supportsAuxiliarySlots: Bool { hasAuxiliaryTelemetry || isDemoMode }

    override public init() {
        super.init()
        self.centralManager = CBCentralManager(delegate: self, queue: nil)

        #if targetEnvironment(simulator)
        Task { @MainActor [weak self] in
            try? await Task.sleep(nanoseconds: 1_000_000_000)
            guard let self = self else { return }
            if self.connectionStatus == .disconnected {
                self.isDemoMode = true
            }
        }
        #endif
    }

    // MARK: - Public Control API

    public func connect() {
        reconnectTask?.cancel()
        reconnectTask = nil
        guard let central = centralManager, central.state == .poweredOn else {
            self.connectionStatus = .error("Bluetooth выключен")
            return
        }

        self.connectionStatus = .scanning
        central.scanForPeripherals(
            withServices: [OctaviaGATT.serviceUUID, OctaviaGATT.serviceUUID16],
            options: [CBCentralManagerScanOptionAllowDuplicatesKey: false]
        )
    }

    public func disconnect() {
        reconnectTask?.cancel()
        reconnectTask = nil
        reconnectAttempt = 0
        if let p = peripheral, let central = centralManager {
            central.cancelPeripheralConnection(p)
        }
        self.connectionStatus = .disconnected
        self.peripheral = nil
        self.telemetryChar = nil
        self.slotConfigChar = nil
        self.commandChar = nil
        self.logStreamChar = nil
        self.hasAuxiliaryTelemetry = false
        self.auxiliaryTelemetry = nil

        if let completion = self.pendingClearDTCCompletion {
            self.pendingClearDTCCompletion = nil
            self.isClearingDTC = false
            completion(false, "Связь с устройством потеряна")
        }
    }

    public func writeSlotConfig(_ config: SlotConfig) {
        self.slotConfig = config
        guard let p = peripheral, let char = slotConfigChar else { return }
        p.writeValue(config.encode(), for: char, type: .withResponse)
    }

    public func sendClearDTC(completion: (@MainActor @Sendable (Bool, String) -> Void)? = nil) {
        self.isClearingDTC = true
        self.lastDTCResult = nil

        if let p = peripheral, let char = commandChar {
            self.pendingClearDTCCompletion = completion
            let request = ServiceCommandRequest.clearAllDTCs()
            p.writeValue(request.serialize(), for: char, type: .withResponse)
        } else if isDemoMode {
            // Emulate sample UDS 0x14 exchange in Demo Mode
            Task { @MainActor [weak self] in
                try? await Task.sleep(nanoseconds: 1_200_000_000)
                guard let self = self else { return }
                self.isClearingDTC = false
                let result = "Ошибки успешно удалены (UDS 0x54: All Groups Clear OK)"
                self.lastDTCResult = result
                completion?(true, result)
            }
        } else {
            self.isClearingDTC = false
            let err = "Нет подключения к блоку управления"
            self.lastDTCResult = err
            completion?(false, err)
        }
    }

    public func setDiagnosticMode(_ mode: DiagMode) {
        self.currentDiagMode = mode
        if let p = peripheral, let char = commandChar {
            let req = ServiceCommandRequest.setDiagnosticMode(mode)
            p.writeValue(req.serialize(), for: char, type: .withResponse)
            appendLogLine("[APP] Switch mode command sent: \(mode.title)")
        } else if isDemoMode {
            appendLogLine("[APP] Switch mode (Demo): \(mode.title)")
            appendLogLine("[MODE] Active: MODE \(mode.rawValue) (\(mode.title))")
            if mode == .obd2Std {
                appendLogLine("[OBD TX] 0x7DF Mode 01 PID 0x0C (RPM)")
                appendLogLine("[OBD RX] 0x7E8 PID 0x0C RPM: 840 rpm")
            } else if mode == .udsExtended {
                appendLogLine("[UDS TX] 0x7E0 DiagnosticSessionControl(ExtendedSession 0x03)")
                appendLogLine("[UDS RX] 0x7E8 SessionControl (0x50 0x03) Extended Session ACTIVE")
                appendLogLine("[UDS TX] 0x7E0 TesterPresent (0x3E 0x80)")
            } else if mode == .udsDefault {
                appendLogLine("[UDS TX] 0x7E0 ReadDID 0x202F (Default Session)")
                appendLogLine("[UDS NRC] SID: 0x22 DID: 0x202F NRC: 0x7E (SubFunctionNotSupportedInActiveSession)")
            } else if mode == .sniffer {
                appendLogLine("[SNIFF] Passive sniffer active (Pins 6/14 GPIO 4 TX OFF)")
                appendLogLine("[SNIFF] 0x280 DLC:8 [49 0E 00 28 0E 00 1B 00]")
            }
        }
    }

    public func clearLogs() {
        self.logs.removeAll()
        self.logText = ""
        self.pendingLogBuffer = ""
    }

    public func appendLogLine(_ line: String) {
        let trimmed = line.trimmingCharacters(in: .newlines)
        guard !trimmed.isEmpty else { return }
        if logs.count >= 2000 {
            logs.removeFirst(100)
        }
        logs.append(trimmed)
        if logText.count > 100000 {
            logText = logs.joined(separator: "\n") + "\n"
        } else {
            logText += trimmed + "\n"
        }
    }

    public func appendLogStreamData(_ data: Data) {
        guard let chunk = String(data: data, encoding: .utf8) ?? String(data: data, encoding: .ascii) else { return }
        pendingLogBuffer += chunk
        while let newlineRange = pendingLogBuffer.range(of: "\n") {
            let line = String(pendingLogBuffer[..<newlineRange.lowerBound])
            pendingLogBuffer.removeSubrange(..<newlineRange.upperBound)
            appendLogLine(line)
        }
    }

    public var exportLogContent: String {
        if logs.isEmpty {
            return "--- Škoda Octavia A7 (MQB CWVA) Diagnostic Session Log ---\nNo entries recorded.\n"
        }
        let header = """
        ================================================================================
          ŠKODA OCTAVIA A7 (MQB EA211 1.6 MPI CWVA) DIAGNOSTIC LOG
          Export Time: \(ISO8601DateFormatter().string(from: Date()))
          Active Mode: \(currentDiagMode.title)
          Total Log Entries: \(logs.count)
        ================================================================================

        """
        return header + logs.joined(separator: "\n") + "\n"
    }

    // MARK: - Demo Simulation Mode

    private func startDemoSimulation() {
        stopDemoSimulation()
        demoTimer = Timer.scheduledTimer(withTimeInterval: 0.1, repeats: true) { [weak self] _ in
            MainActor.assumeIsolated { self?.publishDemoTick() }
        }
    }

    private func publishDemoTick() {
        demoTick += 0.1

        let baseRPM: Double = 820.0 + 800.0 * (1.0 + sin(demoTick * 0.8))
        let baseSpeed: Double = 40.0 + 35.0 * (1.0 + sin(demoTick * 0.4))
        let oilTemp: Int16 = Int16(92.0 + 3.0 * sin(demoTick * 0.05))
        let coolantTemp: Int16 = 90
        let voltageMV: UInt16 = UInt16(14150.0 + 150.0 * sin(demoTick * 0.3))

        let packet = TelemetryPacket(
            sequenceId: UInt16(fmod(demoTick * 10, 65535)),
            timestampMs: UInt16(fmod(demoTick * 1000, 65535)),
            oilTempC: oilTemp,
            coolantTempC: coolantTemp,
            batteryMilliVolts: voltageMV,
            engineRPM: UInt16(baseRPM),
            vehicleSpeedKmh: UInt16(baseSpeed),
            fuelLevelTenthsL: 450,
            intakeTempC: 22,
            validFlags: .allSensors,
            alertFlags: TelemetryAlertFlags(rawValue: 0),
            reserved: 0
        )

        if connectionStatus != .connected {
            connectionStatus = .connected
        }
        telemetry = packet
        auxiliaryTelemetry = AuxiliaryTelemetryPacket(
            atfTemperatureC: currentDiagMode == .sniffer ? nil : 84,
            batterySOCPercent: currentDiagMode == .sniffer ? nil : 78
        )

        // Periodic diagnostic log stream simulation in Demo Mode (1 Hz)
        if Int(demoTick * 10) % 10 == 0 {
            switch currentDiagMode {
            case .obd2Std:
                appendLogLine("[OBD TX] 0x7DF Mode 01 PID 0x0C (RPM)")
                appendLogLine(String(format: "[OBD RX] 0x7E8 PID 0x0C RPM: %u rpm", UInt16(baseRPM)))
                appendLogLine("[OBD TX] 0x7DF Mode 01 PID 0x05 (Coolant)")
                appendLogLine("[OBD RX] 0x7E8 PID 0x05 Coolant: 90 C")
            case .udsExtended:
                appendLogLine("[UDS TX] 0x7E0 ReadDID 0x202F")
                appendLogLine(String(format: "[UDS RX] 0x7E8 DID 0x202F -> Oil Temp: %d C", oilTemp))
                appendLogLine("[UDS TX] 0x7E0 ReadDID 0x2012")
                appendLogLine(String(format: "[UDS RX] 0x7E8 DID 0x2012 -> Battery: %u mV", voltageMV))
            case .udsDefault:
                appendLogLine("[UDS TX] 0x7E0 ReadDID 0x202F (Default Session)")
                appendLogLine("[UDS NRC] SID: 0x22 DID: 0x202F NRC: 0x7E (SubFunctionNotSupportedInActiveSession)")
            case .sniffer:
                let sniffIds = [0x280, 0x0FD, 0x120, 0x320, 0x570]
                let randId = sniffIds[Int(demoTick) % sniffIds.count]
                appendLogLine(String(format: "[SNIFF] 0x%03X DLC:8 [49 0E 00 28 0E 00 1B 00]", randId))
            }
        }
    }

    private func stopDemoSimulation() {
        if demoTimer != nil { auxiliaryTelemetry = nil }
        demoTimer?.invalidate()
        demoTimer = nil
    }

    // MARK: - Exponential Backoff Reconnect

    private func scheduleReconnect() {
        reconnectTask?.cancel()
        let delaySec = min(pow(2.0, Double(reconnectAttempt)), 16.0)
        reconnectAttempt += 1

        reconnectTask = Task { @MainActor [weak self] in
            try? await Task.sleep(nanoseconds: UInt64(delaySec * 1_000_000_000))
            guard !Task.isCancelled, let self = self else { return }
            self.connect()
        }
    }
}

// MARK: - CBCentralManagerDelegate

extension BluetoothManager: @preconcurrency CBCentralManagerDelegate {
    public func centralManagerDidUpdateState(_ central: CBCentralManager) {
        switch central.state {
        case .poweredOn:
            connect()
        case .poweredOff:
            self.connectionStatus = .disconnected
            self.lastError = "Bluetooth выключен"
        case .unauthorized:
            self.connectionStatus = .error("Нет доступа к Bluetooth")
        case .unsupported:
            self.connectionStatus = .error("Bluetooth LE не поддерживается")
        default:
            self.connectionStatus = .disconnected
        }
    }

    public func centralManager(
        _ central: CBCentralManager,
        didDiscover peripheral: CBPeripheral,
        advertisementData: [String: Any],
        rssi RSSI: NSNumber
    ) {
        let name = advertisementData[CBAdvertisementDataLocalNameKey] as? String ?? peripheral.name ?? ""
        if name.contains("OCTAVIA") || name.contains("HUD") {
            self.peripheral = peripheral
            self.peripheral?.delegate = self
            central.stopScan()

            self.connectionStatus = .connecting
            central.connect(peripheral, options: nil)
        }
    }

    public func centralManager(_ central: CBCentralManager, didConnect peripheral: CBPeripheral) {
        self.connectionStatus = .connected
        self.reconnectAttempt = 0
        if self.isDemoMode {
            self.stopDemoSimulation()
        }

        peripheral.discoverServices([OctaviaGATT.serviceUUID, OctaviaGATT.serviceUUID16])
    }

    public func centralManager(_ central: CBCentralManager, didFailToConnect peripheral: CBPeripheral, error: Error?) {
        self.connectionStatus = .disconnected
        self.lastError = error?.localizedDescription
        if let completion = self.pendingClearDTCCompletion {
            self.pendingClearDTCCompletion = nil
            self.isClearingDTC = false
            completion(false, error?.localizedDescription ?? "Не удалось подключиться к ЭБУ")
        }
        scheduleReconnect()
    }

    public func centralManager(
        _ central: CBCentralManager,
        didDisconnectPeripheral peripheral: CBPeripheral,
        error: Error?
    ) {
        self.connectionStatus = .disconnected
        self.telemetryChar = nil
        self.slotConfigChar = nil
        self.commandChar = nil
        self.logStreamChar = nil
        self.hasAuxiliaryTelemetry = false
        self.auxiliaryTelemetry = nil
        if let completion = self.pendingClearDTCCompletion {
            self.pendingClearDTCCompletion = nil
            self.isClearingDTC = false
            completion(false, error?.localizedDescription ?? "Связь с устройством потеряна")
        }
        scheduleReconnect()
    }
}

// MARK: - CBPeripheralDelegate

extension BluetoothManager: @preconcurrency CBPeripheralDelegate {
    public func peripheral(_ peripheral: CBPeripheral, didDiscoverServices error: Error?) {
        guard let services = peripheral.services else { return }

        for service in services {
            if service.uuid == OctaviaGATT.serviceUUID || service.uuid == OctaviaGATT.serviceUUID16 {
                peripheral.discoverCharacteristics([
                    OctaviaGATT.liveTelemetryUUID,
                    OctaviaGATT.liveTelemetryUUID16,
                    OctaviaGATT.slotConfigUUID,
                    OctaviaGATT.slotConfigUUID16,
                    OctaviaGATT.serviceCommandUUID,
                    OctaviaGATT.serviceCommandUUID16,
                    OctaviaGATT.logStreamUUID,
                    OctaviaGATT.logStreamUUID16,
                    OctaviaGATT.auxiliaryTelemetryUUID,
                    OctaviaGATT.auxiliaryTelemetryUUID16
                ], for: service)
            }
        }
    }

    public func peripheral(
        _ peripheral: CBPeripheral,
        didDiscoverCharacteristicsFor service: CBService,
        error: Error?
    ) {
        guard let characteristics = service.characteristics else { return }

        for char in characteristics {
            if char.uuid == OctaviaGATT.liveTelemetryUUID || char.uuid == OctaviaGATT.liveTelemetryUUID16 {
                self.telemetryChar = char
                peripheral.setNotifyValue(true, for: char)
            } else if char.uuid == OctaviaGATT.slotConfigUUID || char.uuid == OctaviaGATT.slotConfigUUID16 {
                self.slotConfigChar = char
                peripheral.readValue(for: char)
            } else if char.uuid == OctaviaGATT.serviceCommandUUID || char.uuid == OctaviaGATT.serviceCommandUUID16 {
                self.commandChar = char
                peripheral.setNotifyValue(true, for: char)
            } else if char.uuid == OctaviaGATT.logStreamUUID || char.uuid == OctaviaGATT.logStreamUUID16 {
                self.logStreamChar = char
                peripheral.setNotifyValue(true, for: char)
                appendLogLine("[BLE] Subscribed to Live Log Stream (0xA704)")
            } else if char.uuid == OctaviaGATT.auxiliaryTelemetryUUID ||
                        char.uuid == OctaviaGATT.auxiliaryTelemetryUUID16 {
                self.hasAuxiliaryTelemetry = true
                peripheral.setNotifyValue(true, for: char)
                peripheral.readValue(for: char)
            }
        }
    }

    public func peripheral(
        _ peripheral: CBPeripheral,
        didUpdateValueFor characteristic: CBCharacteristic,
        error: Error?
    ) {
        guard let data = characteristic.value else { return }

        if characteristic.uuid == OctaviaGATT.liveTelemetryUUID || characteristic.uuid == OctaviaGATT.liveTelemetryUUID16 {
            if let packet = TelemetryPacket.decode(from: data) {
                self.telemetry = packet
            }
        } else if characteristic.uuid == OctaviaGATT.slotConfigUUID || characteristic.uuid == OctaviaGATT.slotConfigUUID16 {
            if let config = SlotConfig.decode(from: data) {
                self.slotConfig = config
            }
        } else if characteristic.uuid == OctaviaGATT.serviceCommandUUID || characteristic.uuid == OctaviaGATT.serviceCommandUUID16 {
            if let response = ServiceCommandResponse(data: data) {
                self.isClearingDTC = false
                if response.commandId == ServiceCommandId.setDiagMode.rawValue {
                    if response.isSuccess {
                        appendLogLine("[BLE] Diagnostic mode confirmed by firmware: Mode \(response.reserved)")
                    } else {
                        appendLogLine("[BLE] Diagnostic mode switch rejected by firmware!")
                    }
                } else if response.commandId == ServiceCommandId.clearDTC.rawValue {
                    let isSuccess = response.isSuccess
                    let resultMsg: String
                    if isSuccess {
                        resultMsg = "Ошибки успешно удалены (UDS 0x54: All Groups Clear OK)"
                    } else if response.status == .failedNRC {
                        resultMsg = String(format: "Отказ ЭБУ: NRC 0x%02X", response.errorCode)
                    } else if response.status == .busy {
                        resultMsg = "ЭБУ занят выполнением другой операции"
                    } else {
                        resultMsg = "Таймаут или ошибка шлюза"
                    }
                    self.lastDTCResult = resultMsg
                    appendLogLine("[BLE] " + resultMsg)

                    let completion = self.pendingClearDTCCompletion
                    self.pendingClearDTCCompletion = nil
                    completion?(isSuccess, resultMsg)
                }
            }
        } else if characteristic.uuid == OctaviaGATT.logStreamUUID || characteristic.uuid == OctaviaGATT.logStreamUUID16 {
            appendLogStreamData(data)
        } else if characteristic.uuid == OctaviaGATT.auxiliaryTelemetryUUID ||
                    characteristic.uuid == OctaviaGATT.auxiliaryTelemetryUUID16 {
            if let packet = AuxiliaryTelemetryPacket(data: data) {
                self.auxiliaryTelemetry = packet
            }
        }
    }

    public func peripheral(_ peripheral: CBPeripheral, didWriteValueFor characteristic: CBCharacteristic, error: Error?) {
        guard let error,
              characteristic.uuid == OctaviaGATT.slotConfigUUID || characteristic.uuid == OctaviaGATT.slotConfigUUID16
        else { return }
        appendLogLine("[BLE] Slot configuration write failed: \(error.localizedDescription)")
        peripheral.readValue(for: characteristic)
    }
}
