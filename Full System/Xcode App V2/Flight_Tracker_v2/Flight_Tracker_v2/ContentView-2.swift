//
//  ContentView.swift
//  Flight Tracker
//
//  Three-panel app:
//    1. ScanView      — lists found FlightBase devices; user taps to connect
//    2. ConnectingView— shown while pairing
//    3. MapView       — live map + telemetry once connected
//
//  Map shows three pins:
//    📡 Base Station  (blue)  — GPS from Arduino base station
//    ✈️ Flight Logger (red)   — GPS received via LoRa → BLE
//    📍 iPhone        (purple)— device CoreLocation
//
//  Navigation panel shows distance, bearing, step estimate, and direction.
//

import SwiftUI
import MapKit
import CoreLocation
import Combine

// ─────────────────────────────────────────────────────────────────────
// MARK: - ContentView (root switcher)
// ─────────────────────────────────────────────────────────────────────

struct ContentView: View {
    @StateObject private var ble = BLEManager()
    @StateObject private var loc = LocationManager()

    var body: some View {
        Group {
            switch ble.scanState {
            case .idle, .scanning:
                ScanView(ble: ble)
            case .connecting:
                ConnectingView(ble: ble)
            case .connected:
                MapDashboardView(ble: ble, loc: loc)
            }
        }
        .animation(.easeInOut(duration: 0.3), value: ble.scanState)
    }
}

// ─────────────────────────────────────────────────────────────────────
// MARK: - ScanView
// ─────────────────────────────────────────────────────────────────────

struct ScanView: View {
    @ObservedObject var ble: BLEManager

    var body: some View {
        NavigationView {
            VStack(spacing: 0) {

                // ── Status header ────────────────────────────────────
                VStack(spacing: 8) {
                    Image(systemName: "antenna.radiowaves.left.and.right")
                        .font(.system(size: 48))
                        .foregroundColor(.blue)
                        .padding(.top, 32)

                    Text("Flight Tracker")
                        .font(.largeTitle).fontWeight(.bold)

                    Text("Connect to your base station")
                        .font(.subheadline)
                        .foregroundColor(.secondary)
                        .padding(.bottom, 16)

                    // Scanning indicator
                    HStack(spacing: 8) {
                        if ble.scanState == .scanning {
                            ProgressView()
                                .scaleEffect(0.8)
                        } else {
                            Circle()
                                .fill(Color.gray)
                                .frame(width: 8, height: 8)
                        }
                        Text(ble.scanState == .scanning ? "Scanning for FlightBase…" : "Bluetooth not ready")
                            .font(.caption)
                            .foregroundColor(.secondary)
                    }
                    .padding(.bottom, 8)
                }
                .frame(maxWidth: .infinity)
                .background(Color(.systemGroupedBackground))

                Divider()

                // ── Device list ──────────────────────────────────────
                if ble.discovered.isEmpty {
                    VStack(spacing: 16) {
                        Spacer()
                        Image(systemName: "magnifyingglass.circle")
                            .font(.system(size: 60))
                            .foregroundColor(.secondary.opacity(0.5))
                        Text("No devices found")
                            .font(.title3)
                            .foregroundColor(.secondary)
                        Text("Make sure the base station is powered on\nand within Bluetooth range (~10 m).")
                            .font(.caption)
                            .multilineTextAlignment(.center)
                            .foregroundColor(.secondary)
                        Spacer()
                    }
                    .padding()
                } else {
                    List(ble.discovered) { device in
                        DeviceRow(device: device) {
                            ble.connect(to: device)
                        }
                    }
                    .listStyle(.insetGrouped)
                }

                // ── Error banner ─────────────────────────────────────
                if let err = ble.connectionError {
                    Text(err)
                        .font(.caption)
                        .foregroundColor(.white)
                        .padding(10)
                        .frame(maxWidth: .infinity)
                        .background(Color.red.opacity(0.85))
                }
            }
            .navigationBarHidden(true)
        }
        .navigationViewStyle(.stack)
    }
}

// ── Row in the device scan list ───────────────────────────────────────

struct DeviceRow: View {
    let device: DiscoveredPeripheral
    let onConnect: () -> Void

    private var signalImage: String {
        switch device.rssi {
        case ..<(-90): return "wifi.exclamationmark"
        case -90..<(-70): return "wifi.slash"
        case -70..<(-50): return "wifi"
        default: return "wifi"
        }
    }

    var body: some View {
        HStack(spacing: 12) {
            Image(systemName: "antenna.radiowaves.left.and.right")
                .font(.title2)
                .foregroundColor(.blue)
                .frame(width: 44, height: 44)
                .background(Color.blue.opacity(0.1))
                .clipShape(RoundedRectangle(cornerRadius: 10))

            VStack(alignment: .leading, spacing: 4) {
                Text(device.name)
                    .font(.headline)
                HStack(spacing: 6) {
                    Image(systemName: signalImage)
                        .font(.caption2)
                        .foregroundColor(.secondary)
                    Text("\(device.rssi) dBm")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
            }

            Spacer()

            Button(action: onConnect) {
                Text("Connect")
                    .font(.subheadline).fontWeight(.semibold)
                    .padding(.horizontal, 16)
                    .padding(.vertical, 8)
                    .background(Color.blue)
                    .foregroundColor(.white)
                    .clipShape(Capsule())
            }
            .buttonStyle(.plain)
        }
        .padding(.vertical, 4)
    }
}

// ─────────────────────────────────────────────────────────────────────
// MARK: - ConnectingView
// ─────────────────────────────────────────────────────────────────────

struct ConnectingView: View {
    @ObservedObject var ble: BLEManager

    var body: some View {
        VStack(spacing: 24) {
            Spacer()

            ProgressView()
                .scaleEffect(2)

            Text("Connecting to FlightBase…")
                .font(.title3)
                .fontWeight(.medium)

            Text("Discovering navigation service")
                .font(.subheadline)
                .foregroundColor(.secondary)

            Spacer()

            Button("Cancel") {
                ble.rescan()
            }
            .foregroundColor(.red)
            .padding(.bottom, 40)
        }
    }
}

// ─────────────────────────────────────────────────────────────────────
// MARK: - MapDashboardView (main connected view)
// ─────────────────────────────────────────────────────────────────────

struct MapDashboardView: View {
    @ObservedObject var ble: BLEManager
    @ObservedObject var loc: LocationManager

    @State private var region = MKCoordinateRegion(
        center: CLLocationCoordinate2D(latitude: 37.290894, longitude: -77.267678),
        span: MKCoordinateSpan(latitudeDelta: 0.01, longitudeDelta: 0.01)
    )
    @State private var regionSet = false
    @State private var showDisconnectAlert = false

    var body: some View {
        ZStack(alignment: .top) {

            // ── Full-screen map ──────────────────────────────────────
            Map(position: .constant(.region(region))) {
                // Show user's current location
                UserAnnotation()

                // Custom annotations from BLE
                ForEach(ble.annotations, id: \.title) { ann in
                    Annotation(ann.title, coordinate: ann.coordinate) {
                        PinView(title: ann.title, icon: ann.systemIcon, tint: ann.tint)
                    }
                }
            }
            .edgesIgnoringSafeArea(.all)
            .onMapCameraChange(frequency: .continuous) { context in
                region = context.region
            }

            // ── Overlays ─────────────────────────────────────────────
            VStack(spacing: 0) {
                // Top connection bar
                ConnectionBar(ble: ble, onDisconnect: { showDisconnectAlert = true })
                    .padding(.horizontal, 12)
                    .padding(.top, 56)

                Spacer()

                // Bottom telemetry panel
                if ble.hasData {
                    TelemetryPanel(ble: ble, loc: loc)
                        .padding(.horizontal, 12)
                        .padding(.bottom, 36)
                } else {
                    WaitingPanel()
                        .padding(.horizontal, 12)
                        .padding(.bottom, 36)
                }
            }
        }
        .alert("Disconnect?", isPresented: $showDisconnectAlert) {
            Button("Disconnect", role: .destructive) { ble.rescan() }
            Button("Cancel", role: .cancel) {}
        } message: {
            Text("You will return to the device scan screen.")
        }
        // Update map region when new data arrives
        .onChange(of: ble.hasData) { oldValue, newValue in
            if newValue { fitMapToLocations() }
        }
        .onChange(of: ble.loggerLat) { _, _ in
            if !regionSet { fitMapToLocations() }
        }
    }

    /// Pan and zoom the map to show all three points: base, logger, iPhone.
    private func fitMapToLocations() {
        var lats: [Double] = []
        var lons: [Double] = []

        if ble.baseLat != 0   { lats.append(ble.baseLat);   lons.append(ble.baseLon) }
        if ble.loggerLat != 0 { lats.append(ble.loggerLat); lons.append(ble.loggerLon) }
        if let userLoc = loc.location {
            lats.append(userLoc.coordinate.latitude)
            lons.append(userLoc.coordinate.longitude)
        }

        guard lats.count >= 1 else { return }

        let minLat = lats.min()!, maxLat = lats.max()!
        let minLon = lons.min()!, maxLon = lons.max()!
        let centerLat = (minLat + maxLat) / 2
        let centerLon = (minLon + maxLon) / 2
        let latSpan = max((maxLat - minLat) * 1.5, 0.004)
        let lonSpan = max((maxLon - minLon) * 1.5, 0.004)

        withAnimation(.easeInOut(duration: 0.6)) {
            region = MKCoordinateRegion(
                center: CLLocationCoordinate2D(latitude: centerLat, longitude: centerLon),
                span: MKCoordinateSpan(latitudeDelta: latSpan, longitudeDelta: lonSpan)
            )
        }
        regionSet = true
    }
}

// ── Map pin view ──────────────────────────────────────────────────────

struct PinView: View {
    let title: String
    let icon: String
    let tint: Color

    var body: some View {
        VStack(spacing: 2) {
            ZStack {
                Circle()
                    .fill(Color.white)
                    .frame(width: 38, height: 38)
                    .shadow(color: .black.opacity(0.25), radius: 3, x: 0, y: 2)
                Image(systemName: icon)
                    .font(.system(size: 18, weight: .semibold))
                    .foregroundColor(tint)
            }
            Text(title)
                .font(.system(size: 10, weight: .bold))
                .padding(.horizontal, 5)
                .padding(.vertical, 2)
                .background(Color.white.opacity(0.92))
                .clipShape(Capsule())
                .shadow(color: .black.opacity(0.15), radius: 2, x: 0, y: 1)
        }
    }
}

// ── Connection status bar ─────────────────────────────────────────────

struct ConnectionBar: View {
    @ObservedObject var ble: BLEManager
    let onDisconnect: () -> Void

    var body: some View {
        HStack(spacing: 10) {
            Circle()
                .fill(ble.isConnected ? Color.green : Color.red)
                .frame(width: 10, height: 10)

            Text(ble.isConnected ? "FlightBase Connected" : "Disconnected")
                .font(.subheadline).fontWeight(.semibold)

            if ble.signalRSSI != 0 {
                Text("\(ble.signalRSSI) dBm")
                    .font(.caption)
                    .foregroundColor(.secondary)
            }

            Spacer()

            Button(action: onDisconnect) {
                Image(systemName: "xmark.circle.fill")
                    .font(.title3)
                    .foregroundColor(.secondary)
            }
        }
        .padding(10)
        .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 14))
        .shadow(color: .black.opacity(0.1), radius: 4, x: 0, y: 2)
    }
}

// ── Waiting-for-data placeholder ─────────────────────────────────────

struct WaitingPanel: View {
    var body: some View {
        HStack(spacing: 16) {
            ProgressView().scaleEffect(1.3)
            Text("Waiting for flight logger data…")
                .font(.subheadline)
                .foregroundColor(.secondary)
        }
        .padding(16)
        .frame(maxWidth: .infinity)
        .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 16))
        .shadow(color: .black.opacity(0.1), radius: 5, x: 0, y: 3)
    }
}

// ─────────────────────────────────────────────────────────────────────
// MARK: - TelemetryPanel
// ─────────────────────────────────────────────────────────────────────

struct TelemetryPanel: View {
    @ObservedObject var ble: BLEManager
    @ObservedObject var loc: LocationManager

    /// Distance from iPhone to logger, calculated here (not from BLE).
    private var iPhoneToLoggerDist: Double? {
        guard let userLoc = loc.location,
              ble.loggerLat != 0 || ble.loggerLon != 0 else { return nil }
        let loggerLocation = CLLocation(latitude: ble.loggerLat, longitude: ble.loggerLon)
        return userLoc.distance(from: loggerLocation)
    }

    /// Steps from iPhone to logger (76.2 cm per step).
    private var iPhoneSteps: Int? {
        guard let d = iPhoneToLoggerDist else { return nil }
        return Int((d / 0.762).rounded())
    }

    private var iPhoneBearing: Double? {
        guard let userLoc = loc.location,
              ble.loggerLat != 0 else { return nil }
        return haversineForwardBearing(
            lat1: userLoc.coordinate.latitude,
            lon1: userLoc.coordinate.longitude,
            lat2: ble.loggerLat,
            lon2: ble.loggerLon
        )
    }

    private var iPhoneCardinal: String {
        guard let b = iPhoneBearing else { return "--" }
        return toCardinal(b)
    }

    var body: some View {
        VStack(spacing: 14) {

            // ── Coordinates row ──────────────────────────────────────
            HStack(alignment: .top) {
                CoordLabel(icon: "antenna.radiowaves.left.and.right",
                           title: "Base Station",
                           lat: ble.baseLat, lon: ble.baseLon,
                           color: .blue)
                Spacer()
                CoordLabel(icon: "airplane",
                           title: "Flight Logger",
                           lat: ble.loggerLat, lon: ble.loggerLon,
                           color: .red,
                           suffix: " · \(Int(ble.loggerAGL)) m AGL")
            }

            Divider()

            // ── Navigation metrics (Base → Logger) ───────────────────
            VStack(spacing: 6) {
                Text("BASE → LOGGER")
                    .font(.caption2).fontWeight(.semibold)
                    .foregroundColor(.secondary)
                    .frame(maxWidth: .infinity, alignment: .leading)

                HStack(spacing: 0) {
                    MetricCell(label: "DISTANCE",
                               value: formatDistance(ble.distanceMetres))
                    Divider().frame(height: 50)
                    MetricCell(label: "BEARING",
                               value: String(format: "%.0f°", ble.bearingDeg),
                               subtitle: ble.cardinalDirection)
                    Divider().frame(height: 50)
                    MetricCell(label: "STEPS",
                               value: "\(ble.steps)",
                               icon: "figure.walk")
                }
            }

            // ── Direction instruction (base → logger) ────────────────
            DirectionBanner(
                label: "Base Station",
                direction: ble.cardinalDirection,
                bearing: ble.bearingDeg,
                color: .blue
            )

            // ── Navigation metrics (iPhone → Logger) ─────────────────
            if let dist = iPhoneToLoggerDist, let stp = iPhoneSteps {
                Divider()

                VStack(spacing: 6) {
                    Text("YOUR PHONE → LOGGER")
                        .font(.caption2).fontWeight(.semibold)
                        .foregroundColor(.secondary)
                        .frame(maxWidth: .infinity, alignment: .leading)

                    HStack(spacing: 0) {
                        MetricCell(label: "DISTANCE",
                                   value: formatDistance(dist))
                        Divider().frame(height: 50)
                        MetricCell(label: "BEARING",
                                   value: iPhoneBearing.map { String(format: "%.0f°", $0) } ?? "--",
                                   subtitle: iPhoneCardinal)
                        Divider().frame(height: 50)
                        MetricCell(label: "STEPS",
                                   value: "\(stp)",
                                   icon: "figure.walk")
                    }

                    DirectionBanner(
                        label: "Your Phone",
                        direction: iPhoneCardinal,
                        bearing: iPhoneBearing ?? 0,
                        color: .purple
                    )
                }
            }
        }
        .padding(14)
        .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 18))
        .shadow(color: .black.opacity(0.12), radius: 6, x: 0, y: 3)
    }

    private func formatDistance(_ metres: Double) -> String {
        metres < 1000
            ? String(format: "%.0f m", metres)
            : String(format: "%.2f km", metres / 1000)
    }
}

// ── Coordinate label widget ───────────────────────────────────────────

struct CoordLabel: View {
    let icon: String
    let title: String
    let lat: Double
    let lon: Double
    let color: Color
    var suffix: String = ""

    var body: some View {
        VStack(alignment: .leading, spacing: 3) {
            HStack(spacing: 5) {
                Image(systemName: icon)
                    .font(.caption)
                    .foregroundColor(color)
                Text(title)
                    .font(.caption)
                    .fontWeight(.semibold)
                    .foregroundColor(color)
            }
            Text(lat == 0 && lon == 0
                 ? "Waiting…"
                 : String(format: "%.5f, %.5f", lat, lon) + suffix)
                .font(.system(.caption2, design: .monospaced))
                .foregroundColor(.primary)
        }
    }
}

// ── Individual metric cell ────────────────────────────────────────────

struct MetricCell: View {
    let label: String
    let value: String
    var subtitle: String? = nil
    var icon: String? = nil

    var body: some View {
        VStack(spacing: 3) {
            Text(label)
                .font(.system(size: 9, weight: .semibold))
                .foregroundColor(.secondary)
            Text(value)
                .font(.system(.title3, design: .rounded))
                .fontWeight(.bold)
            if let sub = subtitle {
                Text(sub)
                    .font(.caption2)
                    .foregroundColor(.secondary)
            }
            if let ic = icon {
                Image(systemName: ic)
                    .font(.caption2)
                    .foregroundColor(.secondary)
            }
        }
        .frame(maxWidth: .infinity)
    }
}

// ── "Walk NE to reach logger" direction banner ───────────────────────

struct DirectionBanner: View {
    let label: String
    let direction: String
    let bearing: Double
    let color: Color

    var body: some View {
        HStack(spacing: 10) {
            Image(systemName: "arrow.up.circle.fill")
                .rotationEffect(.degrees(bearing))
                .font(.title2)
                .foregroundColor(color)
            Text("Walk \(direction) from \(label) to reach logger")
                .font(.subheadline)
                .fontWeight(.medium)
                .foregroundColor(.primary)
            Spacer()
        }
        .padding(.horizontal, 12)
        .padding(.vertical, 8)
        .background(color.opacity(0.08))
        .clipShape(RoundedRectangle(cornerRadius: 10))
    }
}

// ─────────────────────────────────────────────────────────────────────
// MARK: - LocationManager (iPhone GPS)
// ─────────────────────────────────────────────────────────────────────

class LocationManager: NSObject, ObservableObject, CLLocationManagerDelegate {
    @Published var location: CLLocation? = nil

    private let manager = CLLocationManager()

    override init() {
        super.init()
        manager.delegate = self
        manager.desiredAccuracy = kCLLocationAccuracyBest
        manager.requestWhenInUseAuthorization()
        manager.startUpdatingLocation()
    }

    func locationManager(_ manager: CLLocationManager, didUpdateLocations locations: [CLLocation]) {
        location = locations.last
    }

    func locationManagerDidChangeAuthorization(_ manager: CLLocationManager) {
        if manager.authorizationStatus == .authorizedWhenInUse ||
           manager.authorizationStatus == .authorizedAlways {
            manager.startUpdatingLocation()
        }
    }
}

// ─────────────────────────────────────────────────────────────────────
// MARK: - Geographic helpers (for iPhone → Logger calculation)
// ─────────────────────────────────────────────────────────────────────

private func haversineForwardBearing(lat1: Double, lon1: Double,
                                     lat2: Double, lon2: Double) -> Double {
    let dLon = (lon2 - lon1) * .pi / 180
    let rl1  = lat1 * .pi / 180
    let rl2  = lat2 * .pi / 180
    let y = sin(dLon) * cos(rl2)
    let x = cos(rl1) * sin(rl2) - sin(rl1) * cos(rl2) * cos(dLon)
    let brg = atan2(y, x) * 180 / .pi
    return (brg + 360).truncatingRemainder(dividingBy: 360)
}

private func toCardinal(_ deg: Double) -> String {
    let dirs = ["N","NE","E","SE","S","SW","W","NW"]
    let idx  = Int((deg + 22.5) / 45) % 8
    return dirs[idx]
}

// ─────────────────────────────────────────────────────────────────────
// MARK: - Preview
// ─────────────────────────────────────────────────────────────────────

struct ContentView_Previews: PreviewProvider {
    static var previews: some View {
        ContentView()
    }
}

