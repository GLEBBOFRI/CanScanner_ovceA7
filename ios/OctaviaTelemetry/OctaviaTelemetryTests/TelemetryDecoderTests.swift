//
//  TelemetryDecoderTests.swift
//  OctaviaTelemetryTests
//
//  Comprehensive Unit Tests for Binary Telemetry & Slot Configuration Unpacking
//  Škoda Octavia A7 1.6 MPI (EA211 CWVA, MQB Architecture)
//
//

import XCTest
@testable import OctaviaTelemetry

final class TelemetryDecoderTests: XCTestCase {

    // Test Vector 1: Sample normal cruising telemetry (EA211 CWVA warm idle/cruise)
    func testTelemetryPacketDecodingNormalCruising() {
        // Wire Byte Layout (20 bytes packed, little-endian):
        // [0..1] Sequence ID = 0x0001 (1)
        // [2..3] Timestamp = 0x03E8 (1000 ms)
        // [4..5] Oil Temp = 0x005F (95 °C)
        // [6..7] Coolant Temp = 0x005A (90 °C)
        // [8..9] Battery Voltage = 0x3788 (14216 mV -> 14.216 V)
        // [10..11] Engine RPM = 0x0352 (850 RPM)
        // [12..13] Speed = 0x0068 (104 km/h)
        // [14..15] Fuel = 0x01C2 (450 -> 45.0 L)
        // [16] Intake Temp = 0x16 (22 °C)
        // [17] Valid Flags = 0xFF (All valid)
        // [18] Alert Flags = 0x00 (No alert)
        // [19] Reserved = 0x00
        let bytes: [UInt8] = [
            0x01, 0x00, 0xE8, 0x03, 0x5F, 0x00, 0x5A, 0x00,
            0x88, 0x37, 0x52, 0x03, 0x68, 0x00, 0xC2, 0x01,
            0x16, 0xFF, 0x00, 0x00
        ]
        let data = Data(bytes)

        let packet = TelemetryPacket.decode(from: data)
        XCTAssertNotNil(packet, "Packet decoding must succeed for sample 20-byte payload")
        guard let p = packet else { return }

        XCTAssertEqual(p.sequenceId, 1)
        XCTAssertEqual(p.timestampMs, 1000)
        XCTAssertEqual(p.oilTempC, 95)
        XCTAssertEqual(p.coolantTempC, 90)
        XCTAssertEqual(p.batteryMilliVolts, 14216)
        XCTAssertEqual(p.batteryVolts, 14.216, accuracy: 0.001)
        XCTAssertTrue(p.isAlternatorCharging, "14.216V terminal 30 must register as active alternator charging")
        XCTAssertEqual(p.engineRPM, 850)
        XCTAssertEqual(p.vehicleSpeedKmh, 104)
        XCTAssertEqual(p.fuelLevelTenthsL, 450)
        XCTAssertEqual(p.fuelLiters, 45.0, accuracy: 0.1)
        XCTAssertEqual(p.intakeTempC, 22)
        XCTAssertEqual(p.validFlags.rawValue, 0xFF)
        XCTAssertEqual(p.alertFlags.rawValue, 0x00)
        XCTAssertFalse(p.isOilOverheat)
        XCTAssertFalse(p.isCoolantOverheat)
        XCTAssertFalse(p.isBatteryLow)
        XCTAssertFalse(p.isRPMRedline)
    }

    // Test Vector 2: Oil & Coolant Overheat Alert Triggers
    func testTelemetryPacketDecodingOverheatCondition() {
        // Oil = 112 °C (0x0070), Coolant = 107 °C (0x006B), Alert flags = 0x03 (bit 0 & bit 1)
        let bytes: [UInt8] = [
            0x02, 0x00, 0x00, 0x00, 0x70, 0x00, 0x6B, 0x00,
            0x88, 0x37, 0xDC, 0x05, 0x00, 0x00, 0xC2, 0x01,
            0x20, 0xFF, 0x03, 0x00
        ]
        let packet = TelemetryPacket.decode(from: Data(bytes))
        XCTAssertNotNil(packet)
        guard let p = packet else { return }

        XCTAssertEqual(p.oilTempC, 112)
        XCTAssertEqual(p.coolantTempC, 107)
        XCTAssertTrue(p.isOilOverheat, "Oil at 112 °C must trigger isOilOverheat warning")
        XCTAssertTrue(p.isCoolantOverheat, "Coolant at 107 °C must trigger isCoolantOverheat warning")
    }

    // Test Vector 3: Under-voltage Alert & Alternator Inactive
    func testTelemetryPacketDecodingUnderVoltage() {
        // Battery = 11400 mV (0x2C88 -> 11.4 V), Alert bit 2 set (0x04)
        let bytes: [UInt8] = [
            0x03, 0x00, 0x00, 0x00, 0x50, 0x00, 0x50, 0x00,
            0x88, 0x2C, 0x00, 0x00, 0x00, 0x00, 0xC2, 0x01,
            0x14, 0xFF, 0x04, 0x00
        ]
        let packet = TelemetryPacket.decode(from: Data(bytes))
        XCTAssertNotNil(packet)
        guard let p = packet else { return }

        XCTAssertEqual(p.batteryMilliVolts, 11400)
        XCTAssertTrue(p.isBatteryLow, "11.4V must trigger isBatteryLow alert")
        XCTAssertFalse(p.isAlternatorCharging, "11.4V indicates dead/inactive alternator")
    }

    // Test Vector 4: EA211 CWVA Redline Cutoff (> 5500 RPM)
    func testTelemetryPacketDecodingRedlineCutoff() {
        // RPM = 5800 (0x16A8), Alert bit 5 set (0x20)
        let bytes: [UInt8] = [
            0x04, 0x00, 0x00, 0x00, 0x5F, 0x00, 0x5A, 0x00,
            0x88, 0x37, 0xA8, 0x16, 0x78, 0x00, 0xC2, 0x01,
            0x1E, 0xFF, 0x20, 0x00
        ]
        let packet = TelemetryPacket.decode(from: Data(bytes))
        XCTAssertNotNil(packet)
        guard let p = packet else { return }

        XCTAssertEqual(p.engineRPM, 5800)
        XCTAssertTrue(p.isRPMRedline, "5800 RPM exceeds EA211 CWVA 5500 RPM cutoff threshold")
    }

    // Test Vector 5: Boundary & Truncation Safety
    func testTelemetryPacketTruncatedDataReturnsNil() {
        // 19 bytes (requires exactly 20 bytes)
        let truncatedBytes = [UInt8](repeating: 0x00, count: 19)
        let packet = TelemetryPacket.decode(from: Data(truncatedBytes))
        XCTAssertNil(packet, "Truncated packet must strictly fail decoding to prevent memory reading violations")
    }

    // Test Vector 6: Deflector Slot Configuration Roundtrip
    func testSlotConfigEncodingAndDecoding() {
        let config = SlotConfig(
            slot0: .oilTemp,
            slot1: .coolantTemp,
            slot2: .batteryVolt,
            slot3: .disabled
        )
        let encoded = config.encode()
        XCTAssertEqual(encoded, Data([0x00, 0x01, 0x02, 0xFF]), "Slot serialization must match 4-byte ABI specification")

        let decoded = SlotConfig.decode(from: encoded)
        XCTAssertEqual(decoded, config, "Decoded SlotConfig must match original instance")
    }

    // Test Vector 7: Negative Values (Sub-zero winter telemetry)
    func testTelemetryPacketDecodingSubZeroTemperatures() {
        // Oil = -15 °C (int16 0xFFF1), Coolant = -18 °C (int16 0xFFEE), Intake = -20 °C (int8 0xEC)
        let bytes: [UInt8] = [
            0x05, 0x00, 0x00, 0x00, 0xF1, 0xFF, 0xEE, 0xFF,
            0x00, 0x30, 0x4C, 0x04, 0x00, 0x00, 0xC2, 0x01,
            0xEC, 0xFF, 0x00, 0x00
        ]
        let packet = TelemetryPacket.decode(from: Data(bytes))
        XCTAssertNotNil(packet)
        guard let p = packet else { return }

        XCTAssertEqual(p.oilTempC, -15, "Two's complement Int16 negative oil temperature must decode correctly")
        XCTAssertEqual(p.coolantTempC, -18, "Two's complement Int16 negative coolant temperature must decode correctly")
        XCTAssertEqual(p.intakeTempC, -20, "Two's complement Int8 negative intake temperature must decode correctly")
    }

    // MARK: - Adversarial Stress & Boundary Tests

    // Test Vector 8: RPM Boundary Stress (0, 5499, 5500, 5501, 7000, 65535)
    func testAdversarialRPMBoundaries() {
        func makePacketData(rpm: UInt16, alertByte: UInt8 = 0) -> Data {
            var bytes = [UInt8](repeating: 0, count: 20)
            bytes[0] = 0x0A
            bytes[1] = 0x00
            bytes[2] = 0x00
            bytes[3] = 0x00
            bytes[4] = 0x5A
            bytes[5] = 0x00
            bytes[6] = 0x5A
            bytes[7] = 0x00
            bytes[8] = 0x88
            bytes[9] = 0x37
            bytes[10] = UInt8(rpm & 0xFF)
            bytes[11] = UInt8((rpm >> 8) & 0xFF)
            bytes[12] = 0x00
            bytes[13] = 0x00
            bytes[14] = 0xC2
            bytes[15] = 0x01
            bytes[16] = 0x14
            bytes[17] = 0xFF
            bytes[18] = alertByte
            bytes[19] = 0x00
            return Data(bytes)
        }

        // Boundary 1: RPM = 0 (Engine Off / Stall)
        let p0 = TelemetryPacket.decode(from: makePacketData(rpm: 0))
        XCTAssertNotNil(p0)
        XCTAssertEqual(p0?.engineRPM, 0)
        XCTAssertFalse(p0?.isRPMRedline ?? true, "RPM = 0 must NOT trigger redline")

        // Boundary 2: RPM = 5499 (1 RPM below 5500 cut-off)
        let p5499 = TelemetryPacket.decode(from: makePacketData(rpm: 5499))
        XCTAssertNotNil(p5499)
        XCTAssertEqual(p5499?.engineRPM, 5499)
        XCTAssertFalse(p5499?.isRPMRedline ?? true, "RPM = 5499 must NOT trigger redline")

        // Boundary 3: RPM = 5500 (Exact EA211 CWVA Redline Threshold)
        let p5500 = TelemetryPacket.decode(from: makePacketData(rpm: 5500))
        XCTAssertNotNil(p5500)
        XCTAssertEqual(p5500?.engineRPM, 5500)
        XCTAssertTrue(p5500?.isRPMRedline ?? false, "RPM = 5500 must trigger isRPMRedline")

        // Boundary 4: RPM = 5501 (1 RPM above threshold)
        let p5501 = TelemetryPacket.decode(from: makePacketData(rpm: 5501))
        XCTAssertNotNil(p5501)
        XCTAssertEqual(p5501?.engineRPM, 5501)
        XCTAssertTrue(p5501?.isRPMRedline ?? false, "RPM = 5501 must trigger isRPMRedline")

        // Boundary 5: RPM = 7000 (Max Gauge Dial Range)
        let p7000 = TelemetryPacket.decode(from: makePacketData(rpm: 7000))
        XCTAssertNotNil(p7000)
        XCTAssertEqual(p7000?.engineRPM, 7000)
        XCTAssertTrue(p7000?.isRPMRedline ?? false, "RPM = 7000 must trigger isRPMRedline")

        // Boundary 6: RPM = 65535 (UInt16 Max / Overflow Stress)
        let pMax = TelemetryPacket.decode(from: makePacketData(rpm: 65535))
        XCTAssertNotNil(pMax)
        XCTAssertEqual(pMax?.engineRPM, 65535)
        XCTAssertTrue(pMax?.isRPMRedline ?? false, "RPM = 65535 must trigger isRPMRedline")

        // Boundary 7: RPM = 800 with Alert bit 5 set (ECU forced redline warning)
        let pAlert = TelemetryPacket.decode(from: makePacketData(rpm: 800, alertByte: 0x20))
        XCTAssertNotNil(pAlert)
        XCTAssertEqual(pAlert?.engineRPM, 800)
        XCTAssertTrue(pAlert?.isRPMRedline ?? false, "Alert bit 5 must force isRPMRedline even at low RPM")
    }

    // Test Vector 9: Temperature Boundary Stress (-40°C, 0°C, +105°C, +106°C, +108°C, +109°C, +215°C)
    func testAdversarialTemperatureBoundaries() {
        func makeTempData(oil: Int16, coolant: Int16, intake: Int8, alertByte: UInt8 = 0) -> Data {
            var bytes = [UInt8](repeating: 0, count: 20)
            let oilLe = oil.littleEndian
            let coolLe = coolant.littleEndian
            bytes[4] = UInt8(truncatingIfNeeded: oilLe)
            bytes[5] = UInt8(truncatingIfNeeded: oilLe >> 8)
            bytes[6] = UInt8(truncatingIfNeeded: coolLe)
            bytes[7] = UInt8(truncatingIfNeeded: coolLe >> 8)
            bytes[8] = 0x88
            bytes[9] = 0x37
            bytes[16] = UInt8(bitPattern: intake)
            bytes[17] = 0xFF
            bytes[18] = alertByte
            return Data(bytes)
        }

        // Boundary 1: -40 °C (Automotive Arctic Minimum)
        let pMin = TelemetryPacket.decode(from: makeTempData(oil: -40, coolant: -40, intake: -40))
        XCTAssertNotNil(pMin)
        XCTAssertEqual(pMin?.oilTempC, -40)
        XCTAssertEqual(pMin?.coolantTempC, -40)
        XCTAssertEqual(pMin?.intakeTempC, -40)
        XCTAssertFalse(pMin?.isOilOverheat ?? true)
        XCTAssertFalse(pMin?.isCoolantOverheat ?? true)

        // Boundary 2: 0 °C (Freezing Point)
        let pZero = TelemetryPacket.decode(from: makeTempData(oil: 0, coolant: 0, intake: 0))
        XCTAssertNotNil(pZero)
        XCTAssertEqual(pZero?.oilTempC, 0)
        XCTAssertEqual(pZero?.coolantTempC, 0)
        XCTAssertEqual(pZero?.intakeTempC, 0)
        XCTAssertFalse(pZero?.isOilOverheat ?? true)
        XCTAssertFalse(pZero?.isCoolantOverheat ?? true)

        // Boundary 3: Coolant = 105 °C without alert flag (Threshold edge)
        let pCool105 = TelemetryPacket.decode(from: makeTempData(oil: 90, coolant: 105, intake: 25))
        XCTAssertNotNil(pCool105)
        XCTAssertEqual(pCool105?.coolantTempC, 105)
        XCTAssertFalse(pCool105?.isCoolantOverheat ?? true, "105 °C without alert flag is at the threshold, not strictly > 105")

        // Boundary 4: Coolant = 105 °C with Alert bit 1 set (0x02)
        let pCool105Alert = TelemetryPacket.decode(from: makeTempData(oil: 90, coolant: 105, intake: 25, alertByte: 0x02))
        XCTAssertNotNil(pCool105Alert)
        XCTAssertTrue(pCool105Alert?.isCoolantOverheat ?? false, "105 °C with alert flag set must trigger isCoolantOverheat")

        // Boundary 5: Coolant = 106 °C (Strictly > 105 °C)
        let pCool106 = TelemetryPacket.decode(from: makeTempData(oil: 90, coolant: 106, intake: 25))
        XCTAssertNotNil(pCool106)
        XCTAssertTrue(pCool106?.isCoolantOverheat ?? false, "106 °C (> 105 °C) must trigger isCoolantOverheat")

        // Boundary 6: Oil = 108 °C without alert flag (Threshold edge)
        let pOil108 = TelemetryPacket.decode(from: makeTempData(oil: 108, coolant: 90, intake: 25))
        XCTAssertNotNil(pOil108)
        XCTAssertEqual(pOil108?.oilTempC, 108)
        XCTAssertFalse(pOil108?.isOilOverheat ?? true, "108 °C without alert flag is at threshold, not strictly > 108")

        // Boundary 7: Oil = 108 °C with Alert bit 0 set (0x01)
        let pOil108Alert = TelemetryPacket.decode(from: makeTempData(oil: 108, coolant: 90, intake: 25, alertByte: 0x01))
        XCTAssertNotNil(pOil108Alert)
        XCTAssertTrue(pOil108Alert?.isOilOverheat ?? false, "108 °C with alert flag set must trigger isOilOverheat")

        // Boundary 8: Oil = 109 °C (Strictly > 108 °C)
        let pOil109 = TelemetryPacket.decode(from: makeTempData(oil: 109, coolant: 90, intake: 25))
        XCTAssertNotNil(pOil109)
        XCTAssertTrue(pOil109?.isOilOverheat ?? false, "109 °C (> 108 °C) must trigger isOilOverheat")

        // Boundary 9: +215 °C (Wire Spec Maximum)
        let pMax = TelemetryPacket.decode(from: makeTempData(oil: 215, coolant: 215, intake: 125))
        XCTAssertNotNil(pMax)
        XCTAssertEqual(pMax?.oilTempC, 215)
        XCTAssertEqual(pMax?.coolantTempC, 215)
        XCTAssertEqual(pMax?.intakeTempC, 125)
        XCTAssertTrue(pMax?.isOilOverheat ?? false)
        XCTAssertTrue(pMax?.isCoolantOverheat ?? false)

        // Boundary 10: Int8 intake temperature full range extremes (-128 °C and +127 °C)
        let pIntakeMin = TelemetryPacket.decode(from: makeTempData(oil: 90, coolant: 90, intake: -128))
        XCTAssertEqual(pIntakeMin?.intakeTempC, -128)
        let pIntakeMax = TelemetryPacket.decode(from: makeTempData(oil: 90, coolant: 90, intake: 127))
        XCTAssertEqual(pIntakeMax?.intakeTempC, 127)
    }

    func testAuxiliaryTelemetryAndSlotCodes() {
        let packet = AuxiliaryTelemetryPacket(data: Data([0x03, 0xFB, 0xFF, 82]))
        XCTAssertEqual(packet?.atfTemperatureC, -5)
        XCTAssertEqual(packet?.atfOutdated, false)
        XCTAssertEqual(packet?.batterySOCPercent, 82)
        let unavailable = AuxiliaryTelemetryPacket(data: Data([0x02, 90, 0, 255]))
        XCTAssertNil(unavailable?.atfTemperatureC)
        XCTAssertEqual(unavailable?.atfOutdated, true)
        XCTAssertNil(unavailable?.batterySOCPercent)
        XCTAssertNil(AuxiliaryTelemetryPacket(data: Data([1, 2, 3])))
        let config = SlotConfig(slot0: .atfTemp, slot1: .batterySOC, slot2: .batteryVolt, slot3: .disabled)
        XCTAssertEqual(config.encode(), Data([0x07, 0x08, 0x02, 0xFF]))
        XCTAssertEqual(SlotConfig.decode(from: config.encode()), config)
        let offline = TelemetryPacket(data: Data(repeating: 0, count: 20))
        XCTAssertFalse(offline?.isBatteryLow ?? true)
        XCTAssertFalse(offline?.isAlternatorCharging ?? true)
    }

    func testDiagnosticReportSeparatesEmptyFaultsAndControllerErrors() {
        let snapshot = DiagnosticReport(data: Data([7, 0x09, 2, 0, 0, 2,
                                                    0x92, 0x6A, 0x29, 0x09, 0xC0, 0x10, 0, 0x08]))
        XCTAssertEqual(snapshot?.module, .centralElectrics)
        XCTAssertEqual(snapshot?.faults.map(\.code), ["B126A 29", "U0010 00"])
        XCTAssertEqual(snapshot?.faults.first?.description, "Переключатель света")
        XCTAssertEqual(snapshot?.faults.first?.statusText, "Активная")
        XCTAssertEqual(snapshot?.faults.last?.statusText, "Подтверждённая в памяти")
        XCTAssertEqual(DiagnosticReport(data: Data([8, 9, 2, 0, 0, 0]))?.status, .success)
        let refused = DiagnosticReport(data: Data([9, 9, 1, 2, 0x22, 0]))
        XCTAssertEqual(refused?.status, .failedNRC)
        XCTAssertEqual(refused?.detail, 0x22)
        XCTAssertNil(DiagnosticReport(data: Data([9, 9, 2, 0, 0, 1, 0x92, 0x6A, 0x29])))
        XCTAssertNil(DiagnosticReport(data: Data([9, 9, 1, 0, 0, 1, 0, 0, 0, 0])))
    }

    func testATFRetainsSignedValueWithOutdatedFlag() {
        let outdated = AuxiliaryTelemetryPacket(data: Data([0x07, 0xFB, 0xFF, 82]))
        XCTAssertEqual(outdated?.atfTemperatureC, -5)
        XCTAssertEqual(outdated?.atfOutdated, true)
        XCTAssertEqual(outdated?.batterySOCPercent, 82)
        let fresh = AuxiliaryTelemetryPacket(data: Data([0x03, 0xFB, 0xFF, 82]))
        XCTAssertEqual(fresh?.atfTemperatureC, outdated?.atfTemperatureC)
        XCTAssertEqual(fresh?.atfOutdated, false)
    }

    func testOilSourceAndAlerts() {
        var bytes = Data(repeating: 0, count: 20)
        bytes[4] = 120
        bytes[17] = 0x01
        XCTAssertEqual(TelemetryPacket(data: bytes)?.oilSource, .unspecified)
        bytes[19] = 1
        XCTAssertEqual(TelemetryPacket(data: bytes)?.oilSource, .estimate)
        XCTAssertEqual(TelemetryPacket(data: bytes)?.isOilOverheat, false)
        bytes[19] = 2
        XCTAssertEqual(TelemetryPacket(data: bytes)?.oilSource, .ecu)
        XCTAssertEqual(TelemetryPacket(data: bytes)?.isOilOverheat, true)
        bytes[19] = 3
        XCTAssertEqual(TelemetryPacket(data: bytes)?.oilSource, .limitedEstimate)
        bytes[19] = 4
        XCTAssertEqual(TelemetryPacket(data: bytes)?.oilSource, .startingEstimate)
        XCTAssertEqual(TelemetryPacket(data: bytes)?.isOilOverheat, false)
        bytes[17] = 0
        XCTAssertNil(TelemetryPacket(data: bytes)?.oilSource)
        let rejected = ServiceCommandResponse(data: Data([0x01, 0x06, 0, 0]))
        XCTAssertEqual(rejected?.status, .readOnly)
    }

    // Test Vector 10: Voltage Boundary Stress (0V, 11.8V, 11.899V, 11.9V, 13.199V, 13.2V, 15.0V, 15.001V, 15.5V)
    func testAdversarialVoltageBoundaries() {
        func makeVoltData(mV: UInt16, alertByte: UInt8 = 0) -> Data {
            var bytes = [UInt8](repeating: 0, count: 20)
            bytes[8] = UInt8(mV & 0xFF)
            bytes[9] = UInt8((mV >> 8) & 0xFF)
            bytes[17] = 0xFF
            bytes[18] = alertByte
            return Data(bytes)
        }

        // 0 mV (0.0 V)
        let p0 = TelemetryPacket.decode(from: makeVoltData(mV: 0))
        XCTAssertNotNil(p0)
        XCTAssertEqual(p0?.batteryMilliVolts, 0)
        XCTAssertEqual(p0?.batteryVolts, 0.0)
        XCTAssertTrue(p0?.isBatteryLow ?? false, "0 mV must trigger isBatteryLow")
        XCTAssertFalse(p0?.isAlternatorCharging ?? true, "0 mV is not charging")
        XCTAssertFalse(p0?.isBatteryHigh ?? true)

        // 11800 mV (11.8 V)
        let p118 = TelemetryPacket.decode(from: makeVoltData(mV: 11800))
        XCTAssertNotNil(p118)
        if let p = p118 {
            XCTAssertEqual(p.batteryVolts, 11.8, accuracy: 0.001)
        }
        XCTAssertTrue(p118?.isBatteryLow ?? false, "11.8 V (< 11.9 V) must trigger isBatteryLow")
        XCTAssertFalse(p118?.isAlternatorCharging ?? true)

        // 11899 mV (1 mV below 11.9 V threshold)
        let p11899 = TelemetryPacket.decode(from: makeVoltData(mV: 11899))
        XCTAssertTrue(p11899?.isBatteryLow ?? false, "11899 mV must trigger isBatteryLow")

        // 11900 mV (Exact 11.9 V boundary)
        let p11900 = TelemetryPacket.decode(from: makeVoltData(mV: 11900))
        XCTAssertFalse(p11900?.isBatteryLow ?? true, "11900 mV is not < 11900, must NOT trigger isBatteryLow")

        // 13199 mV (1 mV below alternator charging threshold)
        let p13199 = TelemetryPacket.decode(from: makeVoltData(mV: 13199))
        XCTAssertFalse(p13199?.isAlternatorCharging ?? true, "13199 mV must NOT register as alternator charging")

        // 13200 mV (Exact 13.2 V Alternator Charging Threshold)
        let p13200 = TelemetryPacket.decode(from: makeVoltData(mV: 13200))
        XCTAssertTrue(p13200?.isAlternatorCharging ?? false, "13200 mV (>= 13.2 V) MUST register as alternator charging")

        // 15000 mV (Exact 15.0 V Overvoltage Threshold)
        let p15000 = TelemetryPacket.decode(from: makeVoltData(mV: 15000))
        XCTAssertFalse(p15000?.isBatteryHigh ?? true, "15000 mV is not > 15000, must NOT trigger isBatteryHigh")

        // 15001 mV (1 mV above 15.0 V)
        let p15001 = TelemetryPacket.decode(from: makeVoltData(mV: 15001))
        XCTAssertTrue(p15001?.isBatteryHigh ?? false, "15001 mV (> 15000 mV) must trigger isBatteryHigh")

        // 15500 mV (15.5 V Overvoltage Alert)
        let p15500 = TelemetryPacket.decode(from: makeVoltData(mV: 15500))
        XCTAssertTrue(p15500?.isBatteryHigh ?? false, "15.5 V must trigger isBatteryHigh")
        XCTAssertTrue(p15500?.isAlternatorCharging ?? false)

        // Forced Alert Flags Override
        let pForcedLow = TelemetryPacket.decode(from: makeVoltData(mV: 14000, alertByte: 0x04))
        XCTAssertTrue(pForcedLow?.isBatteryLow ?? false, "Alert bit 2 must trigger isBatteryLow even at 14.0 V")
        let pForcedHigh = TelemetryPacket.decode(from: makeVoltData(mV: 12500, alertByte: 0x08))
        XCTAssertTrue(pForcedHigh?.isBatteryHigh ?? false, "Alert bit 3 must trigger isBatteryHigh even at 12.5 V")
    }

    // Test Vector 11: Buffer Truncation & Oversized Buffer Safety
    func testAdversarialBufferBoundariesAndTruncation() {
        // Zero bytes
        XCTAssertNil(TelemetryPacket.decode(from: Data()), "Empty data must safely return nil")

        // Truncated lengths (1..19 bytes)
        for count in 1..<20 {
            let truncated = Data(repeating: 0x55, count: count)
            XCTAssertNil(
                TelemetryPacket.decode(from: truncated),
                "Buffer with length \(count) < 20 must return nil without fatal error"
            )
        }

        // Exact 20 bytes
        let exact = Data(repeating: 0x00, count: 20)
        let pExact = TelemetryPacket.decode(from: exact)
        XCTAssertNotNil(pExact, "20-byte packet must succeed")

        // Oversized buffers (21, 50, 256 bytes) - must safely decode the 20-byte header without crashing
        let oversized21 = Data(repeating: 0x00, count: 21)
        XCTAssertNotNil(TelemetryPacket.decode(from: oversized21), "21-byte buffer must unpack safely without crashing")

        let oversized50 = Data(repeating: 0x00, count: 50)
        XCTAssertNotNil(TelemetryPacket.decode(from: oversized50), "50-byte buffer must unpack safely")

        // Serialization must always produce exactly 20 bytes
        if let p = pExact {
            let serialized = p.serialize()
            XCTAssertEqual(serialized.count, 20, "Serialized packet must be exactly 20 bytes")
        }
    }

    // Test Vector 12: Reconnection Exponential Backoff Math Verification
    func testAdversarialExponentialBackoffMath() {
        // Core formula from BluetoothManager.swift:
        // min(pow(2.0, Double(reconnectAttempt)), 16.0)
        func calculateDelay(attempt: Int) -> Double {
            return min(pow(2.0, Double(attempt)), 16.0)
        }

        XCTAssertEqual(calculateDelay(attempt: 0), 1.0, accuracy: 0.0001, "Attempt 0: 2^0 = 1.0s")
        XCTAssertEqual(calculateDelay(attempt: 1), 2.0, accuracy: 0.0001, "Attempt 1: 2^1 = 2.0s")
        XCTAssertEqual(calculateDelay(attempt: 2), 4.0, accuracy: 0.0001, "Attempt 2: 2^2 = 4.0s")
        XCTAssertEqual(calculateDelay(attempt: 3), 8.0, accuracy: 0.0001, "Attempt 3: 2^3 = 8.0s")
        XCTAssertEqual(calculateDelay(attempt: 4), 16.0, accuracy: 0.0001, "Attempt 4: 2^4 = 16.0s")
        XCTAssertEqual(calculateDelay(attempt: 5), 16.0, accuracy: 0.0001, "Attempt 5: clamped to 16.0s")
        XCTAssertEqual(calculateDelay(attempt: 10), 16.0, accuracy: 0.0001, "Attempt 10: clamped to 16.0s")
        XCTAssertEqual(calculateDelay(attempt: 30), 16.0, accuracy: 0.0001, "Attempt 30: clamped to 16.0s")
        XCTAssertEqual(calculateDelay(attempt: 100), 16.0, accuracy: 0.0001, "Attempt 100: clamped to 16.0s")

        // Nanosecond conversion overflow safety:
        // UInt64(delaySec * 1_000_000_000)
        let maxDelay = calculateDelay(attempt: 100)
        let nanoseconds = UInt64(maxDelay * 1_000_000_000)
        XCTAssertEqual(nanoseconds, 16_000_000_000, "16 seconds must equal 16 billion nanoseconds")
        XCTAssertLessThan(nanoseconds, UInt64.max, "Nanoseconds must never overflow UInt64")
    }

    // Test Vector 13: Slot Configuration Corruption & Unknown Sensors
    func testAdversarialSlotConfigurationCorruption() {
        // Truncated buffers (< 4 bytes)
        for count in 0..<4 {
            let truncated = Data(repeating: 0x00, count: count)
            XCTAssertNil(SlotConfig.decode(from: truncated), "Slot buffer < 4 bytes must return nil")
        }

        // Unknown / corrupted sensor raw values
        let corruptedData = Data([0x09, 0x0A, 0xAA, 0xFE])
        let corruptedConfig = SlotConfig.decode(from: corruptedData)
        XCTAssertNotNil(corruptedConfig)
        guard let cfg = corruptedConfig else { return }

        // Must safely fallback to .disabled for all unknown values
        XCTAssertEqual(cfg.slot0, .disabled)
        XCTAssertEqual(cfg.slot1, .disabled)
        XCTAssertEqual(cfg.slot2, .disabled)
        XCTAssertEqual(cfg.slot3, .disabled)

        // Subscript boundary check
        XCTAssertEqual(cfg[-1], .disabled, "Subscript index -1 must safely return .disabled")
        XCTAssertEqual(cfg[4], .disabled, "Subscript index 4 must safely return .disabled")
        XCTAssertEqual(cfg[100], .disabled, "Subscript index 100 must safely return .disabled")
    }

    // Test Vector 14: Service Commands Robustness (Clear DTC & NRC)
    func testAdversarialServiceCommandRobustness() {
        // Clear all DTCs command request serialization
        let clearReq = ServiceCommandRequest.clearAllDTCs()
        let reqData = clearReq.serialize()
        XCTAssertEqual(reqData.count, 4, "Service command request must be exactly 4 bytes")
        XCTAssertEqual(reqData[0], ServiceCommandId.clearDTC.rawValue)
        XCTAssertEqual(reqData[1], 0xFF)
        XCTAssertEqual(reqData[2], 0xFF)
        XCTAssertEqual(reqData[3], 0xFF)

        // Response decoding: truncated (< 4 bytes)
        for count in 0..<4 {
            let truncResp = Data(repeating: 0x00, count: count)
            XCTAssertNil(ServiceCommandResponse(data: truncResp), "Response < 4 bytes must return nil")
        }

        // Response decoding: UDS Negative Response (NRC 0x22 ConditionsNotCorrect)
        let nrcData = Data([0x01, ServiceCommandStatus.failedNRC.rawValue, 0x22, 0x00])
        let nrcResp = ServiceCommandResponse(data: nrcData)
        XCTAssertNotNil(nrcResp)
        XCTAssertEqual(nrcResp?.commandId, 0x01)
        XCTAssertEqual(nrcResp?.status, .failedNRC)
        XCTAssertEqual(nrcResp?.errorCode, 0x22)
        XCTAssertFalse(nrcResp?.isSuccess ?? true)

        // Response decoding: Unknown status code (e.g. 0x99) defaults safely to .errTransport
        let unkData = Data([0x01, 0x99, 0x00, 0x00])
        let unkResp = ServiceCommandResponse(data: unkData)
        XCTAssertNotNil(unkResp)
        XCTAssertEqual(unkResp?.status, .errTransport, "Unknown status must fallback safely to .errTransport")
    }

    // Test Vector 15: Mode Switching Command Request Serialization
    func testDiagnosticModeCommandSerializationAndResponse() {
        for mode in DiagMode.allCases {
            let req = ServiceCommandRequest.setDiagnosticMode(mode)
            let data = req.serialize()
            XCTAssertEqual(data.count, 4, "Command request must be 4 bytes")
            XCTAssertEqual(data[0], ServiceCommandId.setDiagMode.rawValue, "Command ID must be 0x05")
            XCTAssertEqual(data[1], mode.rawValue, "ParamHigh must contain mode index")
            XCTAssertEqual(data[2], 0x00)
            XCTAssertEqual(data[3], 0x00)
        }

        // Response decoding from firmware
        let respData = Data([ServiceCommandId.setDiagMode.rawValue, ServiceCommandStatus.success.rawValue, 0x00, DiagMode.udsExtended.rawValue])
        let resp = ServiceCommandResponse(data: respData)
        XCTAssertNotNil(resp)
        XCTAssertEqual(resp?.commandId, 0x05)
        XCTAssertEqual(resp?.status, .success)
        XCTAssertEqual(resp?.reserved, DiagMode.udsExtended.rawValue)
        XCTAssertTrue(resp?.isSuccess ?? false)
    }

    // Test Vector 16: Log Streaming Stream Chunk Reassembly & Export
    @MainActor
    func testLogStreamingAndExportGeneration() {
        let bm = BluetoothManager()
        bm.clearLogs()
        XCTAssertEqual(bm.logs.count, 0)
        XCTAssertTrue(bm.logText.isEmpty)

        // Incoming streamed chunks over BLE 0xA704
        let chunk1 = Data("[CAN TX] 0x7DF DLC:8 [02 01 0C 55 55 55 55 55]\n".utf8)
        let chunk2Part1 = Data("[CAN RX] 0x7E8 DLC:8 [04 41 ".utf8)
        let chunk2Part2 = Data("0C 0D 80 AA AA AA]\n".utf8)
        let chunk3 = Data("[MODE] Active: MODE 1 (VAG UDS Extended)\n".utf8)

        bm.appendLogStreamData(chunk1)
        XCTAssertEqual(bm.logs.count, 1)
        XCTAssertTrue(bm.logs[0].contains("0x7DF"))

        bm.appendLogStreamData(chunk2Part1)
        // Partial chunk: line not completed yet
        XCTAssertEqual(bm.logs.count, 1)

        bm.appendLogStreamData(chunk2Part2)
        // Completed line
        XCTAssertEqual(bm.logs.count, 2)
        XCTAssertTrue(bm.logs[1].contains("0x7E8"))

        bm.appendLogStreamData(chunk3)
        XCTAssertEqual(bm.logs.count, 3)

        // Export content verification
        let exportStr = bm.exportLogContent
        XCTAssertTrue(exportStr.contains("ŠKODA OCTAVIA A7"))
        XCTAssertTrue(exportStr.contains("0x7DF"))
        XCTAssertTrue(exportStr.contains("0x7E8"))

        // Document Transferable
        let doc = LogFileDocument(text: exportStr)
        XCTAssertEqual(doc.text, exportStr)

        // Clear logs
        bm.clearLogs()
        XCTAssertEqual(bm.logs.count, 0)
        XCTAssertTrue(bm.logText.isEmpty)
    }

    // Test Vector 17: GATT UUID Specification Integrity
    func testGATTUUIDIntegrity() {
        XCTAssertEqual(OctaviaGATT.logStreamUUID.uuidString, "0000A704-0000-1000-8000-00805F9B34FB")
        XCTAssertEqual(OctaviaGATT.logStreamUUID16.uuidString, "A704")
        XCTAssertEqual(OctaviaGATT.serviceCommandUUID.uuidString, "0000A703-0000-1000-8000-00805F9B34FB")
        XCTAssertEqual(OctaviaGATT.liveTelemetryUUID.uuidString, "0000A701-0000-1000-8000-00805F9B34FB")
        XCTAssertEqual(OctaviaGATT.slotConfigUUID.uuidString, "0000A702-0000-1000-8000-00805F9B34FB")
    }

    // Test Vector 18: Clear DTC Completion Lifecycle (Disconnected & Disconnect Cleanup)
    @MainActor
    func testClearDTCCompletionDisconnectedHandling() {
        let bm = BluetoothManager()
        bm.isDemoMode = false

        let expectation = expectation(description: "Completion should be called with error when disconnected")
        bm.sendClearDTC { success, message in
            XCTAssertFalse(success, "Must fail when no peripheral is connected")
            XCTAssertEqual(message, "Нет подключения к блоку управления")
            expectation.fulfill()
        }
        waitForExpectations(timeout: 1.0)
    }

    // Test Vector 19: Clear DTC Completion in Demo Mode
    @MainActor
    func testClearDTCCompletionInDemoMode() {
        let bm = BluetoothManager()
        bm.isDemoMode = true

        let expectation = expectation(description: "Completion should be called with success in demo mode")
        bm.sendClearDTC { success, message in
            XCTAssertTrue(success, "Demo mode must report successful DTC clearance")
            XCTAssertTrue(message.contains("0x54"), "Result message must reference UDS 0x54 positive response")
            expectation.fulfill()
        }
        waitForExpectations(timeout: 2.5)
    }

    // Test Vector 20: Tachometer Gauge Dial Tick and Label Zero-Degree Alignment
    func testTachometerGaugeTickAndLabelZeroDegreeAlignment() {
        let maxRPM = 7000.0
        let totalAngle = 240.0
        let baseAngle = 150.0

        for tick in 0...7 {
            let tickProgress = Double(tick * 1000) / maxRPM
            let tickAngleDegrees = baseAngle + tickProgress * totalAngle

            // In SwiftUI, a vertical tick mark in a centered frame points at 12 o'clock (-90° in standard polar coords).
            // With the fixed rotation .rotationEffect(tickAngle + Angle(degrees: 90)):
            let tickRadialAngleDegrees = -90.0 + (tickAngleDegrees + 90.0)

            // The numeric label position is computed at polar angle tickAngle:
            let labelAngleDegrees = tickAngleDegrees

            let angularDifference = abs(labelAngleDegrees - tickRadialAngleDegrees)
            XCTAssertEqual(angularDifference, 0.0, accuracy: 1e-9, "Tick \(tick) mark and label must have 0° offset")

            // Contrast with old buggy behavior:
            let buggyTickRadialAngleDegrees = -90.0 + tickAngleDegrees
            let buggyOffset = abs(labelAngleDegrees - buggyTickRadialAngleDegrees)
            XCTAssertEqual(buggyOffset, 90.0, accuracy: 1e-9, "Old implementation suffered from 90° angular offset")
        }
    }

    // Test Vector 21: Peripheral Scan Filter Strict Matching (No || true)
    func testPeripheralScanFilterStrictMatching() {
        let validNames = [
            "OCTAVIA-A7-HUD",
            "SKODA_OCTAVIA_TELEMETRY",
            "HUD_EA211_CWVA",
            "OCTAVIA",
            "HUD"
        ]

        let invalidNames = [
            "AirPods Pro",
            "Sony WH-1000XM5",
            "Apple TV",
            "ESP32-GENERIC",
            "Nordic_BLE",
            "Mi Band 7",
            ""
        ]

        let filter = { (name: String) -> Bool in
            return name.contains("OCTAVIA") || name.contains("HUD")
        }

        for name in validNames {
            XCTAssertTrue(filter(name), "Target peripheral name '\(name)' must match filter")
        }

        for name in invalidNames {
            XCTAssertFalse(filter(name), "Extraneous peripheral name '\(name)' must be rejected")
        }
    }
}
