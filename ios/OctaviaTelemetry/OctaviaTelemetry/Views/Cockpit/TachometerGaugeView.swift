//
//  TachometerGaugeView.swift
//  OctaviaTelemetry
//
//  Swept Analog-Digital Tachometer Gauge (0..7000 RPM)
//  Calibrated for EA211 CWVA 1.6 MPI engine with 5500 RPM Redline Cutoff.
//

import SwiftUI

public struct TachometerGaugeView: View {
    public let rpm: UInt16
    public let maxRPM: Double = 7000.0
    public let redlineRPM: Double = 5500.0

    @State private var pulseAlert: Bool = false

    private var currentRPM: Double {
        min(Double(rpm), maxRPM)
    }

    private var isRedline: Bool {
        currentRPM >= redlineRPM
    }

    private var progress: Double {
        currentRPM / maxRPM
    }

    private var redlineProgress: Double {
        redlineRPM / maxRPM
    }

    // Gauge sweep angles: 150° to 390° (240° total sweep)
    private let startAngle = Angle(degrees: 150)
    private let totalAngle: Double = 240.0

    public init(rpm: UInt16) {
        self.rpm = rpm
    }

    public var body: some View {
        ZStack {
            // Background Dial Track
            Circle()
                .trim(from: 0, to: totalAngle / 360.0)
                .stroke(
                    VAGTheme.gaugeTrack,
                    style: StrokeStyle(lineWidth: 18, lineCap: .round)
                )
                .rotationEffect(startAngle)

            // Redline Zone Track (5500..7000 RPM)
            Circle()
                .trim(
                    from: (redlineProgress * totalAngle) / 360.0,
                    to: totalAngle / 360.0
                )
                .stroke(
                    VAGTheme.criticalRed.opacity(0.4),
                    style: StrokeStyle(lineWidth: 18, lineCap: .round)
                )
                .rotationEffect(startAngle)

            // Active RPM Sweep Arc
            Circle()
                .trim(from: 0, to: (progress * totalAngle) / 360.0)
                .stroke(
                    isRedline ? VAGTheme.criticalRed : VAGTheme.skodaGreen,
                    style: StrokeStyle(lineWidth: 18, lineCap: .round)
                )
                .rotationEffect(startAngle)
                .shadow(
                    color: isRedline ? VAGTheme.criticalRed.opacity(pulseAlert ? 0.9 : 0.4) : VAGTheme.skodaGreen.opacity(0.3),
                    radius: isRedline ? 16 : 6
                )
                .animation(.easeOut(duration: 0.15), value: currentRPM)

            // Dial Tick Marks & Labels
            ForEach(0...7, id: \.self) { tick in
                let tickProgress = Double(tick * 1000) / maxRPM
                let tickAngle = Angle(degrees: 150 + tickProgress * totalAngle)
                let isTickRedline = Double(tick * 1000) >= redlineRPM

                VStack {
                    Rectangle()
                        .fill(isTickRedline ? VAGTheme.criticalRed : VAGTheme.textMuted)
                        .frame(width: 2, height: 10)
                    Spacer()
                }
                .rotationEffect(tickAngle + Angle(degrees: 90))
                .frame(width: 210, height: 210)

                // Number labels (0, 1, 2, ..., 7)
                Text("\(tick)")
                    .font(.system(size: 13, weight: .bold, design: .rounded))
                    .foregroundColor(isTickRedline ? VAGTheme.criticalRed : VAGTheme.instrumentWhite)
                    .position(
                        x: 120 + 82 * cos(tickAngle.radians),
                        y: 120 + 82 * sin(tickAngle.radians)
                    )
            }

            // Center Digital Readout & Status
            VStack(spacing: 2) {
                Text("\(rpm)")
                    .font(.system(size: 44, weight: .black, design: .rounded))
                    .monospacedDigit()
                    .foregroundColor(isRedline ? VAGTheme.criticalRed : VAGTheme.instrumentWhite)
                    .contentTransition(.numericText())

                Text("ОБ/МИН")
                    .font(.system(size: 11, weight: .heavy, design: .rounded))
                    .foregroundColor(isRedline ? VAGTheme.criticalRed : VAGTheme.textMuted)
                    .tracking(1.5)

                if isRedline {
                    Text("ОТСЕЧКА 5500")
                        .font(.system(size: 9, weight: .bold, design: .rounded))
                        .foregroundColor(VAGTheme.criticalRed)
                        .padding(.horizontal, 6)
                        .padding(.vertical, 2)
                        .background(VAGTheme.criticalRed.opacity(0.18))
                        .cornerRadius(4)
                        .opacity(pulseAlert ? 1.0 : 0.6)
                } else {
                    Text("EA211 1.6 MPI")
                        .font(.system(size: 9, weight: .medium, design: .monospaced))
                        .foregroundColor(VAGTheme.textMuted)
                }
            }
        }
        .frame(width: 240, height: 240)
        .onAppear {
            withAnimation(.easeInOut(duration: 0.6).repeatForever(autoreverses: true)) {
                pulseAlert = true
            }
        }
    }
}
