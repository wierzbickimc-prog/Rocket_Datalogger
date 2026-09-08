//
//  ContentView.swift
//  Flight Tracker
//
//  Main UI: Map view showing base station and flight logger positions,
//  plus navigation information (distance, bearing, steps)
//
//  Required iOS: 15.0+
//  Required frameworks: SwiftUI, MapKit
//

import SwiftUI
import MapKit

struct ContentView: View {
    @StateObject private var bleManager = BLEManager()
    @State private var region = MKCoordinateRegion(
        center: CLLocationCoordinate2D(latitude: 37.7749, longitude: -122.4194),
        span: MKCoordinateSpan(latitudeDelta: 0.01, longitudeDelta: 0.01)
    )
    
    var body: some View {
        ZStack {
            // ── Map Layer ────────────────────────────────────
            Map(coordinateRegion: $region, annotationItems: bleManager.mapAnnotations) { annotation in
                MapAnnotation(coordinate: annotation.coordinate) {
                    VStack {
                        Image(systemName: annotation.icon)
                            .font(.title)
                            .foregroundColor(annotation.color)
                            .background(
                                Circle()
                                    .fill(Color.white)
                                    .frame(width: 40, height: 40)
                            )
                        Text(annotation.title)
                            .font(.caption)
                            .fontWeight(.bold)
                            .padding(4)
                            .background(Color.white.opacity(0.8))
                            .cornerRadius(4)
                    }
                }
            }
            .edgesIgnoringSafeArea(.all)
            
            // ── Top Info Panel ───────────────────────────────
            VStack {
                // Connection status bar
                HStack {
                    Circle()
                        .fill(bleManager.isConnected ? Color.green : Color.red)
                        .frame(width: 12, height: 12)
                    Text(bleManager.isConnected ? "Connected to FlightBase" : "Searching...")
                        .font(.subheadline)
                        .fontWeight(.medium)
                    Spacer()
                    if bleManager.rssi != 0 {
                        Text("\(bleManager.rssi) dBm")
                            .font(.caption)
                            .foregroundColor(.secondary)
                    }
                }
                .padding()
                .background(Color.white.opacity(0.95))
                .cornerRadius(12)
                .shadow(radius: 3)
                .padding(.horizontal)
                .padding(.top, 60)
                
                Spacer()
                
                // ── Bottom Navigation Panel ──────────────────
                if bleManager.hasFlightLoggerData {
                    VStack(spacing: 12) {
                        // Logger GPS coordinates
                        HStack {
                            VStack(alignment: .leading, spacing: 4) {
                                Text("Logger Position")
                                    .font(.caption)
                                    .foregroundColor(.secondary)
                                Text(String(format: "%.5f, %.5f", bleManager.loggerLat, bleManager.loggerLon))
                                    .font(.system(.body, design: .monospaced))
                                    .fontWeight(.medium)
                            }
                            Spacer()
                            VStack(alignment: .trailing, spacing: 4) {
                                Text("AGL")
                                    .font(.caption)
                                    .foregroundColor(.secondary)
                                Text(String(format: "%.1f m", bleManager.loggerAGL))
                                    .font(.system(.body, design: .monospaced))
                                    .fontWeight(.medium)
                            }
                        }
                        
                        Divider()
                        
                        // Distance and Bearing
                        HStack(spacing: 24) {
                            // Distance
                            VStack(spacing: 4) {
                                Text("DISTANCE")
                                    .font(.caption)
                                    .foregroundColor(.secondary)
                                if bleManager.distance < 1000 {
                                    Text(String(format: "%.0f m", bleManager.distance))
                                        .font(.system(.title2, design: .rounded))
                                        .fontWeight(.bold)
                                } else {
                                    Text(String(format: "%.2f km", bleManager.distance / 1000))
                                        .font(.system(.title2, design: .rounded))
                                        .fontWeight(.bold)
                                }
                            }
                            
                            Divider()
                                .frame(height: 50)
                            
                            // Bearing with compass icon
                            VStack(spacing: 4) {
                                Text("BEARING")
                                    .font(.caption)
                                    .foregroundColor(.secondary)
                                HStack(spacing: 8) {
                                    Image(systemName: "location.north.fill")
                                        .rotationEffect(.degrees(bleManager.bearing))
                                        .font(.title2)
                                        .foregroundColor(.blue)
                                    VStack(alignment: .leading, spacing: 2) {
                                        Text(String(format: "%.0f°", bleManager.bearing))
                                            .font(.system(.title2, design: .rounded))
                                            .fontWeight(.bold)
                                        Text(bleManager.cardinalDirection)
                                            .font(.caption)
                                            .foregroundColor(.secondary)
                                    }
                                }
                            }
                            
                            Divider()
                                .frame(height: 50)
                            
                            // Steps
                            VStack(spacing: 4) {
                                Text("STEPS")
                                    .font(.caption)
                                    .foregroundColor(.secondary)
                                Text("\(bleManager.steps)")
                                    .font(.system(.title2, design: .rounded))
                                    .fontWeight(.bold)
                                Image(systemName: "figure.walk")
                                    .font(.caption)
                                    .foregroundColor(.secondary)
                            }
                        }
                        
                        // Direction instruction
                        HStack {
                            Image(systemName: "arrow.right")
                                .rotationEffect(.degrees(bleManager.bearing))
                                .font(.title)
                                .foregroundColor(.blue)
                            Text("Walk \(bleManager.cardinalDirection) to reach logger")
                                .font(.headline)
                        }
                        .padding(.vertical, 8)
                        .padding(.horizontal)
                        .background(Color.blue.opacity(0.1))
                        .cornerRadius(8)
                    }
                    .padding()
                    .background(Color.white.opacity(0.95))
                    .cornerRadius(16)
                    .shadow(radius: 5)
                    .padding(.horizontal)
                    .padding(.bottom, 40)
                } else {
                    // Waiting for data
                    VStack {
                        ProgressView()
                            .scaleEffect(1.5)
                            .padding()
                        Text("Waiting for flight logger data...")
                            .font(.subheadline)
                            .foregroundColor(.secondary)
                    }
                    .padding()
                    .background(Color.white.opacity(0.95))
                    .cornerRadius(16)
                    .shadow(radius: 5)
                    .padding(.horizontal)
                    .padding(.bottom, 40)
                }
            }
        }
        .onReceive(bleManager.$hasFlightLoggerData) { _ in
            updateMapRegion()
        }
        .onAppear {
            bleManager.startScanning()
        }
    }
    
    /// Update map region to show both positions
    private func updateMapRegion() {
        guard bleManager.hasFlightLoggerData else { return }
        
        // Calculate center point between base and logger
        let centerLat = (bleManager.baseLat + bleManager.loggerLat) / 2
        let centerLon = (bleManager.baseLon + bleManager.loggerLon) / 2
        
        // Calculate span to fit both points with padding
        let latDelta = abs(bleManager.baseLat - bleManager.loggerLat) * 1.5
        let lonDelta = abs(bleManager.baseLon - bleManager.loggerLon) * 1.5
        
        // Minimum span for close positions
        let minSpan = 0.005  // ~500m at equator
        let finalLatDelta = max(latDelta, minSpan)
        let finalLonDelta = max(lonDelta, minSpan)
        
        withAnimation {
            region = MKCoordinateRegion(
                center: CLLocationCoordinate2D(latitude: centerLat, longitude: centerLon),
                span: MKCoordinateSpan(latitudeDelta: finalLatDelta, longitudeDelta: finalLonDelta)
            )
        }
    }
}

// ── Map Annotation Model ─────────────────────────────────────
struct MapAnnotationData: Identifiable {
    let id = UUID()
    let coordinate: CLLocationCoordinate2D
    let title: String
    let icon: String
    let color: Color
}

struct ContentView_Previews: PreviewProvider {
    static var previews: some View {
        ContentView()
    }
}
