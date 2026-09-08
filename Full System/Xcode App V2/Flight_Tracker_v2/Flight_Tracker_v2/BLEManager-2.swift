//
//  BLEManager.swift
//  Flight Tracker
//
//  Handles all Bluetooth LE communication with the FlightBase device.
//  Connects to the custom Flight Navigation Service and subscribes to
//  the navigation characteristic, which delivers a CSV payload on
//  every update (approximately 1 Hz from the base station).
//
//  Characteristic CSV format (11 fields):
//    baseLat,baseLon,logLat,logLon,distMetres,bearingDeg,steps,cardinal,AGL,logHdg,RSSI
//
//  BLE Service UUID : A1B2C3D4-0000-1000-8000-00805F9B3401
//  Nav Char UUID    : A1B2C3D4-0000-1000-8000-00805F9B3402
//

import Foundation
import CoreBluetooth
import MapKit
import Combine

// ── BLE UUIDs — must match base_station_v7.ino exactly ───────────────
private let kFlightServiceUUID = CBUUID(string: "A1B2C3D4-0000-1000-8000-00805F9B3401")
private let kNavCharUUID       = CBUUID(string: "A1B2C3D4-0000-1000-8000-00805F9B3402")

// ── Model for a discovered (not yet connected) peripheral ─────────────
struct DiscoveredPeripheral: Identifiable {
    let id: UUID
    let peripheral: CBPeripheral
    let name: String
    var rssi: Int
}

// ── Model for map annotations ─────────────────────────────────────────
struct MapAnnotationData: Identifiable {
    let id = UUID()
    let coordinate: CLLocationCoordinate2D
    let title: String
    let systemIcon: String   // SF Symbol name
    let tint: Color
}

import SwiftUI

// ─────────────────────────────────────────────────────────────────────
// MARK: - BLEManager
// ─────────────────────────────────────────────────────────────────────

class BLEManager: NSObject, ObservableObject {

    // ── Connection state ─────────────────────────────────────────────
    @Published var scanState: ScanState = .idle
    @Published var isConnected = false
    @Published var connectionError: String? = nil

    enum ScanState {
        case idle
        case scanning
        case connecting
        case connected
    }

    // ── Discovered peripherals (shown in scan list) ───────────────────
    @Published var discovered: [DiscoveredPeripheral] = []

    // ── Telemetry — set after first valid BLE packet ──────────────────
    @Published var hasData = false

    // Base station GPS (from Arduino base station)
    @Published var baseLat: Double = 0
    @Published var baseLon: Double = 0

    // Flight logger GPS and telemetry
    @Published var loggerLat: Double = 0
    @Published var loggerLon: Double = 0
    @Published var loggerAGL: Double = 0
    @Published var loggerHeading: Double = 0

    // Calculated navigation (computed on Arduino, transmitted over BLE)
    @Published var distanceMetres: Double = 0
    @Published var bearingDeg: Double = 0
    @Published var steps: Int = 0
    @Published var cardinalDirection: String = "--"
    @Published var signalRSSI: Int = 0

    // Map annotations (base + logger; iPhone pin is driven by CoreLocation)
    @Published var annotations: [MapAnnotationData] = []

    // ── Core Bluetooth ────────────────────────────────────────────────
    private var central: CBCentralManager!
    private var connectedPeripheral: CBPeripheral?
    private var navCharacteristic: CBCharacteristic?

    override init() {
        super.init()
        // queue: nil → callbacks on main thread, safe for @Published updates
        central = CBCentralManager(delegate: self, queue: nil)
    }

    // ─────────────────────────────────────────────────────────────────
    // MARK: Public API
    // ─────────────────────────────────────────────────────────────────

    /// Begin scanning; called automatically when Bluetooth powers on.
    func startScanning() {
        guard central.state == .poweredOn else { return }
        discovered.removeAll()
        scanState = .scanning
        // Scan for any peripheral — user picks FlightBase from the list
        central.scanForPeripherals(withServices: [kFlightServiceUUID], options: [
            CBCentralManagerScanOptionAllowDuplicatesKey: false
        ])
        print("[BLE] Scanning for FlightBase…")
    }

    /// Connect to a peripheral the user selected from the scan list.
    func connect(to item: DiscoveredPeripheral) {
        central.stopScan()
        scanState = .connecting
        connectedPeripheral = item.peripheral
        item.peripheral.delegate = self
        central.connect(item.peripheral, options: nil)
        print("[BLE] Connecting to \(item.name)…")
    }

    /// Disconnect and return to idle.
    func disconnect() {
        guard let p = connectedPeripheral else { return }
        central.cancelPeripheralConnection(p)
    }

    /// Re-start the scan cycle from scratch.
    func rescan() {
        disconnect()
        discovered.removeAll()
        hasData = false
        isConnected = false
        scanState = .idle
        startScanning()
    }

    // ─────────────────────────────────────────────────────────────────
    // MARK: Private — CSV Parser
    // ─────────────────────────────────────────────────────────────────

    /// Parse the 11-field CSV characteristic value and update @Published state.
    /// Format: baseLat,baseLon,logLat,logLon,distM,bearing,steps,cardinal,AGL,logHdg,RSSI
    private func parseNavCSV(_ csv: String) {
        let fields = csv.trimmingCharacters(in: .whitespacesAndNewlines)
                        .components(separatedBy: ",")
        guard fields.count >= 11 else {
            print("[BLE] Unexpected CSV field count: \(fields.count) — \(csv)")
            return
        }

        let bLat  = Double(fields[0]) ?? 0
        let bLon  = Double(fields[1]) ?? 0
        let lLat  = Double(fields[2]) ?? 0
        let lLon  = Double(fields[3]) ?? 0
        let dist  = Double(fields[4]) ?? 0
        let brg   = Double(fields[5]) ?? 0
        let stp   = Int(fields[6])    ?? 0
        let card  = fields[7]
        let agl   = Double(fields[8]) ?? 0
        let hdg   = Double(fields[9]) ?? 0
        let rssi  = Int(fields[10])   ?? 0

        // All updates on main thread (CBCentralManager queue is main when queue:nil)
        baseLat           = bLat
        baseLon           = bLon
        loggerLat         = lLat
        loggerLon         = lLon
        distanceMetres    = dist
        bearingDeg        = brg
        steps             = stp
        cardinalDirection = card.isEmpty ? "--" : card
        loggerAGL         = agl
        loggerHeading     = hdg
        signalRSSI        = rssi

        updateAnnotations()

        if !hasData && lLat != 0 && lLon != 0 {
            hasData = true
        }

        print("[BLE] CSV parsed: base(\(bLat),\(bLon)) log(\(lLat),\(lLon)) dist=\(dist)m brg=\(brg)° \(stp)steps \(card)")
    }

    /// Rebuild the map annotation array (base + logger).
    private func updateAnnotations() {
        var result: [MapAnnotationData] = []

        if baseLat != 0 || baseLon != 0 {
            result.append(MapAnnotationData(
                coordinate: CLLocationCoordinate2D(latitude: baseLat, longitude: baseLon),
                title: "Base Station",
                systemIcon: "antenna.radiowaves.left.and.right",
                tint: .blue
            ))
        }

        if loggerLat != 0 || loggerLon != 0 {
            result.append(MapAnnotationData(
                coordinate: CLLocationCoordinate2D(latitude: loggerLat, longitude: loggerLon),
                title: "Flight Logger",
                systemIcon: "airplane",
                tint: .red
            ))
        }

        annotations = result
    }
}

// ─────────────────────────────────────────────────────────────────────
// MARK: - CBCentralManagerDelegate
// ─────────────────────────────────────────────────────────────────────

extension BLEManager: CBCentralManagerDelegate {

    func centralManagerDidUpdateState(_ central: CBCentralManager) {
        switch central.state {
        case .poweredOn:
            print("[BLE] Bluetooth powered on — starting scan")
            startScanning()
        case .poweredOff:
            print("[BLE] Bluetooth powered off")
            scanState = .idle
            connectionError = "Bluetooth is turned off. Enable it in Settings."
        case .unauthorized:
            print("[BLE] Bluetooth unauthorized")
            connectionError = "Bluetooth access denied. Go to Settings → Privacy → Bluetooth."
        case .unsupported:
            print("[BLE] Bluetooth not supported")
            connectionError = "Bluetooth LE is not supported on this device."
        default:
            print("[BLE] Bluetooth state: \(central.state.rawValue)")
        }
    }

    func centralManager(_ central: CBCentralManager,
                        didDiscover peripheral: CBPeripheral,
                        advertisementData: [String: Any],
                        rssi RSSI: NSNumber) {

        let name = peripheral.name ?? advertisementData[CBAdvertisementDataLocalNameKey] as? String ?? "Unknown"

        // Only list FlightBase devices
        guard name == "FlightBase" else { return }

        // De-duplicate by UUID
        if let idx = discovered.firstIndex(where: { $0.id == peripheral.identifier }) {
            discovered[idx].rssi = RSSI.intValue
        } else {
            let item = DiscoveredPeripheral(
                id: peripheral.identifier,
                peripheral: peripheral,
                name: name,
                rssi: RSSI.intValue
            )
            discovered.append(item)
            print("[BLE] Found: \(name)  UUID: \(peripheral.identifier)  RSSI: \(RSSI) dBm")
        }
    }

    func centralManager(_ central: CBCentralManager,
                        didConnect peripheral: CBPeripheral) {
        print("[BLE] Connected to \(peripheral.name ?? "unknown")")
        isConnected = true
        scanState = .connected
        connectionError = nil
        peripheral.discoverServices([kFlightServiceUUID])
    }

    func centralManager(_ central: CBCentralManager,
                        didFailToConnect peripheral: CBPeripheral,
                        error: Error?) {
        print("[BLE] Failed to connect: \(error?.localizedDescription ?? "unknown")")
        connectionError = "Connection failed: \(error?.localizedDescription ?? "unknown")"
        scanState = .idle
    }

    func centralManager(_ central: CBCentralManager,
                        didDisconnectPeripheral peripheral: CBPeripheral,
                        error: Error?) {
        print("[BLE] Disconnected from \(peripheral.name ?? "unknown")")
        isConnected = false
        hasData = false
        navCharacteristic = nil
        connectedPeripheral = nil
        scanState = .idle

        if let err = error {
            connectionError = "Disconnected: \(err.localizedDescription)"
            // Auto-rescan after unexpected disconnect
            DispatchQueue.main.asyncAfter(deadline: .now() + 2) {
                self.startScanning()
            }
        }
    }
}

// ─────────────────────────────────────────────────────────────────────
// MARK: - CBPeripheralDelegate
// ─────────────────────────────────────────────────────────────────────

extension BLEManager: CBPeripheralDelegate {

    func peripheral(_ peripheral: CBPeripheral,
                    didDiscoverServices error: Error?) {
        if let err = error {
            print("[BLE] Service discovery error: \(err.localizedDescription)")
            return
        }

        guard let service = peripheral.services?.first(where: { $0.uuid == kFlightServiceUUID }) else {
            print("[BLE] Flight Navigation Service not found")
            return
        }

        print("[BLE] Found Flight Navigation Service")
        peripheral.discoverCharacteristics([kNavCharUUID], for: service)
    }

    func peripheral(_ peripheral: CBPeripheral,
                    didDiscoverCharacteristicsFor service: CBService,
                    error: Error?) {
        if let err = error {
            print("[BLE] Characteristic discovery error: \(err.localizedDescription)")
            return
        }

        guard let navChar = service.characteristics?.first(where: { $0.uuid == kNavCharUUID }) else {
            print("[BLE] Navigation characteristic not found")
            return
        }

        print("[BLE] Found Nav characteristic — subscribing to notifications")
        navCharacteristic = navChar

        // Subscribe: the peripheral will now push updates without polling
        peripheral.setNotifyValue(true, for: navChar)

        // Also do an immediate read to get the current value right away
        peripheral.readValue(for: navChar)
    }

    func peripheral(_ peripheral: CBPeripheral,
                    didUpdateNotificationStateFor characteristic: CBCharacteristic,
                    error: Error?) {
        if let err = error {
            print("[BLE] Notification subscribe error: \(err.localizedDescription)")
            connectionError = "Failed to subscribe: \(err.localizedDescription)"
        } else {
            print("[BLE] Notifications enabled for nav characteristic ✓")
        }
    }

    func peripheral(_ peripheral: CBPeripheral,
                    didUpdateValueFor characteristic: CBCharacteristic,
                    error: Error?) {
        guard error == nil, let data = characteristic.value else { return }
        guard let csv = String(data: data, encoding: .utf8) else {
            print("[BLE] Could not decode characteristic value as UTF-8")
            return
        }
        parseNavCSV(csv)
    }
}
