//
//  OctaviaTelemetryApp.swift
//  OctaviaTelemetry
//
//  Application Lifecycle Entry Point
//  Škoda Octavia A7 1.6 MPI Automotive Telemetry & Diagnostics
//

import SwiftUI

@main
struct OctaviaTelemetryApp: App {
    @StateObject private var bluetoothManager = BluetoothManager()

    var body: some Scene {
        WindowGroup {
            MainTabView()
                .environmentObject(bluetoothManager)
        }
    }
}
