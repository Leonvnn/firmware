#pragma once

// LVNRF24 SCANNER - a BLE detector for trackers, drones and Apple devices.
//
// This only listens (passive/active BLE scanning for advertisements). It
// never connects to, pairs with, or transmits anything at a found device.
//
// Categories (see scanner_detect.cpp for exact match rules and sources):
//  - Tracker   : Apple AirTag, Samsung SmartTag, Tile, Google/Find Hub tag
//  - Drone     : BLE Remote ID broadcast (ASTM F3411), best-effort
//  - Apple dev : an Apple device that isn't an AirTag (iPhone/iPad/MacBook/
//                Watch/AirPods all look the same over BLE, so they're shown
//                as one "Apple device" entry rather than guessed apart)
//  - Flipper   : Flipper Zero's default BLE advertisement
//
// No logbook: everything here lives in RAM for the current session only.
void scanner_detect_setup();
