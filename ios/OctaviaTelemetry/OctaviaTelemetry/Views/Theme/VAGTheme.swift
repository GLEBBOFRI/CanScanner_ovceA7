//
//  VAGTheme.swift
//  OctaviaTelemetry
//
//  Design System & Styling for Škoda Octavia A7 Cockpit Interface
//  Obsidian dark aesthetic with Škoda Motorsport green accents.
//

import SwiftUI

public struct VAGTheme {
    // MARK: - Color Palette
    public static let background        = Color(red: 0.039, green: 0.051, blue: 0.055) // #0A0D0E
    public static let cardBackground    = Color(red: 0.078, green: 0.090, blue: 0.110) // #14171C
    public static let cardBorder        = Color(white: 0.20)
    public static let skodaGreen        = Color(red: 0.471, green: 0.745, blue: 0.125) // #78BE20
    public static let instrumentWhite   = Color(red: 0.941, green: 0.957, blue: 0.973) // #F0F4F8
    public static let textMuted         = Color(white: 0.55)
    public static let warningAmber      = Color(red: 1.000, green: 0.624, blue: 0.039) // #FF9F0A
    public static let criticalRed       = Color(red: 1.000, green: 0.231, blue: 0.188) // #FF3B30
    public static let coolantBlue       = Color(red: 0.039, green: 0.518, blue: 1.000) // #0A84FF
    public static let gaugeTrack        = Color(white: 0.15)
}

public struct VAGCardModifier: ViewModifier {
    public func body(content: Content) -> some View {
        content
            .padding(16)
            .background(
                RoundedRectangle(cornerRadius: 16, style: .continuous)
                    .fill(VAGTheme.cardBackground)
            )
            .overlay(
                RoundedRectangle(cornerRadius: 16, style: .continuous)
                    .stroke(VAGTheme.cardBorder, lineWidth: 1)
            )
    }
}

public extension View {
    func vagCard() -> some View {
        self.modifier(VAGCardModifier())
    }
}
