//
//  BLEManager.swift
//  Flight Tracker
//
//  Handles all Bluetooth LE communication with the FlightBase device
//  using Core Bluetooth framework.
//
//  Responsibilities:
//    - Scan for and connect to "FlightBase" device
//    - Subscribe to Nordic UART Service TX characteristic
//    - Parse incoming BLE notification messages
//    - Calculate distance, bearing, and steps
//    - Provide map annotations for SwiftUI view
//

import Foundation
import CoreBluetooth
import MapKit
import Combine
import SwiftUI

class BLEManager: NSObject, ObservableObject {
    // ── Published State (SwiftUI observes these) ─────────────
    @Published var isConnected = false
    @Published var hasFlightLoggerData = false
    
    // Base station GPS
    @Published var baseLat: Double = 0.0
    @Published var baseLon: Double = 0.0
    
    // Flight logger GPS and telemetry
    @Published var loggerLat: Double = 0.0
    @Published var loggerLon: Double = 0.0
    @Published var loggerAGL: Double = 0.0
    @Published var loggerHeading: Double = 0.0
    
    // Calculated navigation
    @Published var distance: Double = 0.0       // metres
    @Published var bearing: Double = 0.0        // degrees
    @Published var steps: Int = 0
    @Published var cardinalDirection: String = ""
    @Published var rssi: Int = 0
    
    // Map annotations
    @Published var mapAnnotations: [MapAnnotationData] = []
    
    // ── Core Bluetooth Objects ───────────────────────────────
    private var centralManager: CBCentralManager!
    private var baseStationPeripheral: CBPeripheral?
    private var txCharacteristic: CBCharacteristic?
    
    // Nordic UART Service UUIDs
    private let uartServiceUUID = CBUUID(string: "6E400001-B5A3-F393-E0A9-E50E24DCCA9E")
    private let txCharUUID      = CBUUID(string: "6E400003-B5A3-F393-E0A9-E50E24DCCA9E")
    private let rxCharUUID      = CBUUID(string: "6E400002-B5A3-F393-E0A9-E50E24DCCA9E")
    
    // ── Message Parsing State ────────────────────────────────
    private var messageBuffer: String = ""
    private let stepLength: Double = 0.762  // metres (average adult stride)
    
    // ── Constants ─────────────────────────────────────────────
    private let earthRadiusKm: Double = 6371.0
    
    override init() {
        super.init()
        centralManager = CBCentralManager(delegate: self, queue: nil)
    }
    
    // ── Public Methods ────────────────────────────────────────
    
    /// Start scanning for FlightBase device
    func startScanning() {
        guard centralManager.state == .poweredOn else {
            print("[BLE] Bluetooth not ready. Current state: \(centralManager.state.rawValue)")
            return
        }
        print("[BLE] Scanning for FlightBase...")
        centralManager.scanForPeripherals(withServices: [uartServiceUUID], options: nil)
    }
    
    /// Disconnect from current peripheral
    func disconnect() {
        guard let peripheral = baseStationPeripheral else { return }
        centralManager.cancelPeripheralConnection(peripheral)
    }
    
    // ── Private Methods ───────────────────────────────────────
    
    /// Parse received BLE message line
    private func parseMessage(_ line: String) {
        let trimmed = line.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmed.isEmpty else { return }
        
        // Parse each type of message
        if trimmed.hasPrefix("Lat:") {
            if let val = Double(trimmed.dropFirst(4)) {
                loggerLat = val
            }
        } else if trimmed.hasPrefix("Lon:") {
            if let val = Double(trimmed.dropFirst(4)) {
                loggerLon = val
                // When we have both lat and lon, calculate navigation
                calculateNavigation()
            }
        } else if trimmed.hasPrefix("AGL:") {
            let numStr = trimmed.dropFirst(4).replacingOccurrences(of: "m", with: "")
            if let val = Double(numStr) {
                loggerAGL = val
            }
        } else if trimmed.hasPrefix("Hdg:") {
            // Parse "Hdg:274(W)" → extract the number
            let parts = trimmed.dropFirst(4).split(separator: "(")
            if let heading = Double(parts.first ?? "") {
                loggerHeading = heading
            }
        } else if trimmed.hasPrefix("Dist:") {
            // Distance line from base station — parse to get base GPS indirectly
            // (Not directly used since we calculate it ourselves)
        } else if trimmed.hasPrefix("RSSI:") {
            let numStr = trimmed.dropFirst(5).replacingOccurrences(of: "dBm", with: "")
            if let val = Int(numStr) {
                rssi = val
            }
        }
    }
    
    /// Calculate navigation from base to logger using Haversine
    private func calculateNavigation() {
        guard baseLat != 0.0, baseLon != 0.0, loggerLat != 0.0, loggerLon != 0.0 else {
            return
        }
        
        // Haversine distance (metres)
        let distKm = haversineDistance(lat1: baseLat, lon1: baseLon,
                                       lat2: loggerLat, lon2: loggerLon)
        distance = distKm * 1000.0
        
        // Forward bearing (degrees)
        bearing = forwardBearing(lat1: baseLat, lon1: baseLon,
                                lat2: loggerLat, lon2: loggerLon)
        
        // Cardinal direction
        cardinalDirection = toCardinal(degrees: bearing)
        
        // Steps estimate
        steps = Int((distance / stepLength).rounded())
        
        // Update map annotations
        updateMapAnnotations()
        
        // Mark that we have valid flight logger data
        if !hasFlightLoggerData {
            hasFlightLoggerData = true
        }
    }
    
    /// Update map annotation array
    private func updateMapAnnotations() {
        mapAnnotations = [
            MapAnnotationData(
                coordinate: CLLocationCoordinate2D(latitude: baseLat, longitude: baseLon),
                title: "Base",
                icon: "antenna.radiowaves.left.and.right",
                color: .blue
            ),
            MapAnnotationData(
                coordinate: CLLocationCoordinate2D(latitude: loggerLat, longitude: loggerLon),
                title: "Logger",
                icon: "airplane",
                color: .red
            )
        ]
    }
    
    // ── Geographic Calculations ──────────────────────────────
    
    /// Haversine distance in kilometres
    private func haversineDistance(lat1: Double, lon1: Double, lat2: Double, lon2: Double) -> Double {
        let dLat = (lat2 - lat1) * .pi / 180.0
        let dLon = (lon2 - lon1) * .pi / 180.0
        let rlat1 = lat1 * .pi / 180.0
        let rlat2 = lat2 * .pi / 180.0
        
        let a = sin(dLat / 2) * sin(dLat / 2) +
                cos(rlat1) * cos(rlat2) *
                sin(dLon / 2) * sin(dLon / 2)
        let c = 2 * atan2(sqrt(a), sqrt(1 - a))
        return earthRadiusKm * c
    }
    
    /// Forward bearing in degrees (0 = North, clockwise)
    private func forwardBearing(lat1: Double, lon1: Double, lat2: Double, lon2: Double) -> Double {
        let dLon = (lon2 - lon1) * .pi / 180.0
        let rlat1 = lat1 * .pi / 180.0
        let rlat2 = lat2 * .pi / 180.0
        
        let y = sin(dLon) * cos(rlat2)
        let x = cos(rlat1) * sin(rlat2) - sin(rlat1) * cos(rlat2) * cos(dLon)
        let bearing = atan2(y, x) * 180.0 / .pi
        return (bearing + 360.0).truncatingRemainder(dividingBy: 360.0)
    }
    
    /// Convert bearing to 8-point cardinal direction
    private func toCardinal(degrees: Double) -> String {
        let directions = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]
        let index = Int((degrees + 22.5) / 45.0) % 8
        return directions[index]
    }
}

// ══════════════════════════════════════════════════════════════
// MARK: - CBCentralManagerDelegate
// ══════════════════════════════════════════════════════════════

extension BLEManager: CBCentralManagerDelegate {
    
    func centralManagerDidUpdateState(_ central: CBCentralManager) {
        switch central.state {
        case .poweredOn:
            print("[BLE] Bluetooth powered on")
            startScanning()
        case .poweredOff:
            print("[BLE] Bluetooth powered off")
        case .unauthorized:
            print("[BLE] Bluetooth unauthorized - check Settings > Privacy")
        case .unsupported:
            print("[BLE] Bluetooth not supported on this device")
        default:
            print("[BLE] Bluetooth state: \(central.state.rawValue)")
        }
    }
    
    func centralManager(_ central: CBCentralManager,
                       didDiscover peripheral: CBPeripheral,
                       advertisementData: [String : Any],
                       rssi RSSI: NSNumber) {
        
        // Look for "FlightBase" in advertisement
        if let name = peripheral.name, name == "FlightBase" {
            print("[BLE] Found FlightBase: \(peripheral.identifier)")
            
            // Stop scanning and connect
            centralManager.stopScan()
            baseStationPeripheral = peripheral
            peripheral.delegate = self
            centralManager.connect(peripheral, options: nil)
        }
    }
    
    func centralManager(_ central: CBCentralManager,
                       didConnect peripheral: CBPeripheral) {
        print("[BLE] Connected to \(peripheral.name ?? "unknown")")
        DispatchQueue.main.async {
            self.isConnected = true
        }
        
        // Discover services
        peripheral.discoverServices([uartServiceUUID])
    }
    
    func centralManager(_ central: CBCentralManager,
                       didDisconnectPeripheral peripheral: CBPeripheral,
                       error: Error?) {
        print("[BLE] Disconnected from \(peripheral.name ?? "unknown")")
        DispatchQueue.main.async {
            self.isConnected = false
            self.hasFlightLoggerData = false
        }
        
        // Auto-reconnect after 2 seconds
        DispatchQueue.main.asyncAfter(deadline: .now() + 2.0) {
            self.startScanning()
        }
    }
    
    func centralManager(_ central: CBCentralManager,
                       didFailToConnect peripheral: CBPeripheral,
                       error: Error?) {
        print("[BLE] Failed to connect: \(error?.localizedDescription ?? "unknown")")
        
        // Retry after delay
        DispatchQueue.main.asyncAfter(deadline: .now() + 3.0) {
            self.startScanning()
        }
    }
}

// ══════════════════════════════════════════════════════════════
// MARK: - CBPeripheralDelegate
// ══════════════════════════════════════════════════════════════

extension BLEManager: CBPeripheralDelegate {
    
    func peripheral(_ peripheral: CBPeripheral,
                   didDiscoverServices error: Error?) {
        guard error == nil else {
            print("[BLE] Error discovering services: \(error!.localizedDescription)")
            return
        }
        
        // Find UART service and discover characteristics
        if let uartService = peripheral.services?.first(where: { $0.uuid == uartServiceUUID }) {
            print("[BLE] Found Nordic UART Service")
            peripheral.discoverCharacteristics([txCharUUID, rxCharUUID], for: uartService)
        }
    }
    
    func peripheral(_ peripheral: CBPeripheral,
                   didDiscoverCharacteristicsFor service: CBService,
                   error: Error?) {
        guard error == nil else {
            print("[BLE] Error discovering characteristics: \(error!.localizedDescription)")
            return
        }
        
        // Find TX characteristic and subscribe to notifications
        for characteristic in service.characteristics ?? [] {
            if characteristic.uuid == txCharUUID {
                print("[BLE] Found TX characteristic - subscribing to notifications")
                txCharacteristic = characteristic
                peripheral.setNotifyValue(true, for: characteristic)
            }
        }
    }
    
    func peripheral(_ peripheral: CBPeripheral,
                   didUpdateNotificationStateFor characteristic: CBCharacteristic,
                   error: Error?) {
        if error != nil {
            print("[BLE] Error subscribing: \(error!.localizedDescription)")
        } else {
            print("[BLE] Subscribed to TX notifications successfully")
        }
    }
    
    func peripheral(_ peripheral: CBPeripheral,
                   didUpdateValueFor characteristic: CBCharacteristic,
                   error: Error?) {
        guard error == nil, let data = characteristic.value else {
            return
        }
        
        // Convert data to string
        if let message = String(data: data, encoding: .utf8) {
            // Append to buffer
            messageBuffer += message
            
            // Process complete lines
            let lines = messageBuffer.components(separatedBy: "\n")
            
            // Keep last incomplete line in buffer
            if messageBuffer.hasSuffix("\n") {
                messageBuffer = ""
            } else {
                messageBuffer = lines.last ?? ""
            }
            
            // Parse each complete line
            for line in lines.dropLast() {
                parseMessage(line)
            }
        }
    }
    
    func peripheral(_ peripheral: CBPeripheral,
                   didReadRSSI RSSI: NSNumber,
                   error: Error?) {
        if error == nil {
            DispatchQueue.main.async {
                self.rssi = RSSI.intValue
            }
        }
    }
}
