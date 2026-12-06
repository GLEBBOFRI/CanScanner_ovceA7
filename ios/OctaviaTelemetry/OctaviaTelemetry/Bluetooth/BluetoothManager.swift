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
    @Published private var lastKnownATF: Int16?
    @Published public private(set) var hasAuxiliaryTelemetry = false
    @Published public private(set) var slotConfig: SlotConfig = .default
    @Published public private(set) var isClearingDTC: Bool = false
    @Published public private(set) var dtcInProgress = false
    @Published public private(set) var supportsDTC = false
    @Published public private(set) var dtcReport: DiagnosticReport?
    @Published public private(set) var lastDTCResult: String? = nil
    @Published public private(set) var lastError: String? = nil
    @Published public private(set) var logs: [String] = []
    @Published public private(set) var logText: String = ""
    @Published public private(set) var currentDiagMode: DiagMode = .obd2Std

    private var centralManager: CBCentralManager?
    private var peripheral: CBPeripheral?
    private var telemetryChar: CBCharacteristic?
    private var slotConfigChar: CBCharacteristic?
    private var commandChar: CBCharacteristic?
    private var dtcChar: CBCharacteristic?
    private var dtcTask: Task<Void, Never>?
    private var dtcToken: UInt8 = 0
    private var dtcWriteAcknowledged = false
    private var dtcReadOutstanding = false
    private var dtcRequestedModule: DiagnosticModule?
    private var dtcRequestedOperation: ServiceCommandId?
    private var logStreamChar: CBCharacteristic?
    private var pendingLogBuffer: String = ""

    private var reconnectAttempt: Int = 0
    private var reconnectTask: Task<Void, Never>?
    private var liveExpiryTask: Task<Void, Never>?
    private var lastTelemetryAt: ContinuousClock.Instant?
    private var lastAuxiliaryAt: ContinuousClock.Instant?
    private var atfPeripheralID: UUID?

    public var supportsAuxiliarySlots: Bool { hasAuxiliaryTelemetry }
    public var atfTemperatureC: Int16? { auxiliaryTelemetry?.atfTemperatureC ?? lastKnownATF }
    public var atfOutdated: Bool { auxiliaryTelemetry?.atfOutdated ?? true }

    override public init() {
        super.init()
        self.centralManager = CBCentralManager(delegate: self, queue: nil)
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
        liveExpiryTask?.cancel()
        liveExpiryTask = nil
        self.telemetry = nil
        self.telemetryChar = nil
        self.slotConfigChar = nil
        self.commandChar = nil
        resetFaultRequest()
        dtcChar = nil
        supportsDTC = false
        dtcReport = nil
        lastDTCResult = nil
        self.logStreamChar = nil
        self.hasAuxiliaryTelemetry = false
        self.auxiliaryTelemetry = nil

    }

    public func writeSlotConfig(_ config: SlotConfig) {
        self.slotConfig = config
        guard let p = peripheral, let char = slotConfigChar else { return }
        p.writeValue(config.encode(), for: char, type: .withResponse)
    }

    public func readFaultCodes(_ module: DiagnosticModule) {
        lastDTCResult = nil
        requestFaultCodes(.readDTC, module: module)
    }

    public func sendClearDTC(module: DiagnosticModule = .centralElectrics,
                             completion: (@MainActor @Sendable (Bool, String) -> Void)? = nil) {
        lastDTCResult = nil
        if dtcChar == nil {
            let message = connectionStatus == .connected ? "Обнови прошивку для чтения и очистки ошибок" :
                          "Нет подключения к блоку управления"
            self.lastDTCResult = message
            completion?(false, message)
        } else {
            requestFaultCodes(.clearDTC, module: module)
        }
    }

    private func requestFaultCodes(_ operation: ServiceCommandId, module: DiagnosticModule) {
        guard !dtcInProgress else { return }
        dtcReport = nil
        guard let peripheral, let characteristic = dtcChar, peripheral.state == .connected else {
            lastDTCResult = "Для диагностики нужна плата с новой прошивкой"
            return
        }
        dtcToken &+= 1
        let token = dtcToken
        dtcRequestedModule = module
        dtcRequestedOperation = operation
        dtcInProgress = true
        isClearingDTC = operation == .clearDTC
        dtcWriteAcknowledged = false
        dtcReadOutstanding = false
        peripheral.writeValue(Data([operation.rawValue, module.rawValue, token,
                                    operation == .clearDTC ? 0xA5 : 0]), for: characteristic, type: .withResponse)
        dtcTask = Task { @MainActor [weak self] in
            let deadline = ContinuousClock.now + .seconds(15)
            while ContinuousClock.now < deadline {
                do { try await Task.sleep(for: .milliseconds(300)) } catch { return }
                guard let self, self.dtcInProgress, self.dtcToken == token else { return }
                if self.dtcWriteAcknowledged && !self.dtcReadOutstanding {
                    self.dtcReadOutstanding = true
                    peripheral.readValue(for: characteristic)
                }
            }
            self?.resetFaultRequest()
            self?.lastDTCResult = "Результат диагностики не получен"
        }
    }

    private func resetFaultRequest() {
        dtcTask?.cancel()
        dtcTask = nil
        dtcInProgress = false
        isClearingDTC = false
        dtcReadOutstanding = false
    }

    private func receiveFaultReport(_ data: Data) {
        guard dtcInProgress, let report = DiagnosticReport(data: data), report.token == dtcToken,
              report.module == dtcRequestedModule, report.operation == dtcRequestedOperation,
              report.status != .busy else { return }
        resetFaultRequest()
        switch report.status {
        case .success:
            if report.operation == .clearDTC {
                lastDTCResult = "Блок подтвердил очистку. Проверяю память повторно."
                requestFaultCodes(.readDTC, module: report.module)
            } else {
                dtcReport = report
                if lastDTCResult != nil {
                    lastDTCResult = report.faults.isEmpty ? "Очистка подтверждена. Память блока пуста." :
                        "Очистка подтверждена, но после неё блок снова сообщает коды."
                }
            }
        case .failedNRC:
            let nrc = String(format: "0x%02X", report.detail)
            lastDTCResult = "Блок отклонил запрос (NRC \(nrc))"
        case .conditions:
            lastDTCResult = "Прочитай коды этого блока, остановись и заглуши двигатель при включённом зажигании"
        case .timeout:
            lastDTCResult = "Блок не ответил вовремя"
        case .badResponse:
            lastDTCResult = "Блок прислал неполный или неожиданный ответ"
        case .errTransport:
            lastDTCResult = "CAN недоступен или ответ не удалось собрать"
        case .readOnly, .invalidParam:
            lastDTCResult = "Плата отклонила команду"
        case .busy:
            break
        }
    }

    public func setDiagnosticMode(_ mode: DiagMode) {
        if let p = peripheral, let char = commandChar {
            let req = ServiceCommandRequest.setDiagnosticMode(mode)
            p.writeValue(req.serialize(), for: char, type: .withResponse)
            appendLogLine("[APP] Switch mode command sent: \(mode.title)")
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

        self.telemetry = nil
        self.auxiliaryTelemetry = nil
        if atfPeripheralID != peripheral.identifier {
            lastKnownATF = nil
            atfPeripheralID = peripheral.identifier
        }
        lastTelemetryAt = nil
        lastAuxiliaryAt = nil
        liveExpiryTask?.cancel()
        liveExpiryTask = Task { @MainActor [weak self] in
            while !Task.isCancelled {
                do { try await Task.sleep(for: .seconds(1)) } catch { return }
                guard let self else { return }
                let now = ContinuousClock.now
                if let time = self.lastTelemetryAt, time.duration(to: now) >= .seconds(3) {
                    self.telemetry = nil
                    self.lastTelemetryAt = nil
                }
                if let time = self.lastAuxiliaryAt, time.duration(to: now) >= .seconds(4) {
                    self.auxiliaryTelemetry = nil
                    self.lastAuxiliaryAt = nil
                }
            }
        }
        peripheral.discoverServices([OctaviaGATT.serviceUUID, OctaviaGATT.serviceUUID16])
    }

    public func centralManager(_ central: CBCentralManager, didFailToConnect peripheral: CBPeripheral, error: Error?) {
        self.connectionStatus = .disconnected
        self.lastError = error?.localizedDescription
        scheduleReconnect()
    }

    public func centralManager(
        _ central: CBCentralManager,
        didDisconnectPeripheral peripheral: CBPeripheral,
        error: Error?
    ) {
        self.connectionStatus = .disconnected
        liveExpiryTask?.cancel()
        liveExpiryTask = nil
        self.telemetry = nil
        self.telemetryChar = nil
        self.slotConfigChar = nil
        self.commandChar = nil
        resetFaultRequest()
        dtcChar = nil
        supportsDTC = false
        dtcReport = nil
        lastDTCResult = nil
        self.logStreamChar = nil
        self.hasAuxiliaryTelemetry = false
        self.auxiliaryTelemetry = nil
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
                    OctaviaGATT.auxiliaryTelemetryUUID16,
                    OctaviaGATT.diagnosticUUID,
                    OctaviaGATT.diagnosticUUID16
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
            } else if char.uuid == OctaviaGATT.diagnosticUUID || char.uuid == OctaviaGATT.diagnosticUUID16 {
                dtcChar = char
                supportsDTC = true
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
        if characteristic == dtcChar {
            dtcReadOutstanding = false
            if error == nil, let data = characteristic.value { receiveFaultReport(data) }
            return
        }
        guard let data = characteristic.value else { return }

        if characteristic.uuid == OctaviaGATT.liveTelemetryUUID || characteristic.uuid == OctaviaGATT.liveTelemetryUUID16 {
            if let packet = TelemetryPacket.decode(from: data) {
                self.telemetry = packet
                lastTelemetryAt = .now
            }
        } else if characteristic.uuid == OctaviaGATT.slotConfigUUID || characteristic.uuid == OctaviaGATT.slotConfigUUID16 {
            if let config = SlotConfig.decode(from: data) {
                self.slotConfig = config
            }
        } else if characteristic.uuid == OctaviaGATT.serviceCommandUUID || characteristic.uuid == OctaviaGATT.serviceCommandUUID16 {
            if let response = ServiceCommandResponse(data: data) {
                if response.commandId == ServiceCommandId.setDiagMode.rawValue {
                    if response.isSuccess {
                        if let mode = DiagMode(rawValue: response.reserved) { self.currentDiagMode = mode }
                        appendLogLine("[BLE] Diagnostic mode confirmed by firmware: Mode \(response.reserved)")
                    } else {
                        appendLogLine("[BLE] Diagnostic mode switch rejected by firmware!")
                    }
                }
            }
        } else if characteristic.uuid == OctaviaGATT.logStreamUUID || characteristic.uuid == OctaviaGATT.logStreamUUID16 {
            appendLogStreamData(data)
        } else if characteristic.uuid == OctaviaGATT.auxiliaryTelemetryUUID ||
                    characteristic.uuid == OctaviaGATT.auxiliaryTelemetryUUID16 {
            if let packet = AuxiliaryTelemetryPacket(data: data) {
                self.auxiliaryTelemetry = packet
                lastAuxiliaryAt = .now
                if let value = packet.atfTemperatureC { lastKnownATF = value }
            }
        }
    }

    public func peripheral(_ peripheral: CBPeripheral, didWriteValueFor characteristic: CBCharacteristic, error: Error?) {
        if characteristic == dtcChar && dtcInProgress {
            if let error {
                let operation = dtcRequestedOperation
                resetFaultRequest()
                let attError = error as NSError
                if attError.domain == CBATTErrorDomain &&
                   [CBATTError.Code.insufficientAuthentication.rawValue,
                    CBATTError.Code.insufficientEncryption.rawValue].contains(attError.code) {
                    lastDTCResult = operation == .clearDTC ?
                        "Для очистки нужно завершить сопряжение с ESP32" :
                        "Обнови прошивку ESP32. Чтение кодов должно работать без сопряжения."
                } else {
                    lastDTCResult = "Bluetooth: " + error.localizedDescription
                }
            } else {
                dtcWriteAcknowledged = true
            }
            return
        }
        guard let error,
              characteristic.uuid == OctaviaGATT.slotConfigUUID || characteristic.uuid == OctaviaGATT.slotConfigUUID16
        else { return }
        appendLogLine("[BLE] Slot configuration write failed: \(error.localizedDescription)")
        peripheral.readValue(for: characteristic)
    }
}
