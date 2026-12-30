#include "scanner_detect.h"

#include "core/display.h"
#include "core/mykeyboard.h"
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <globals.h>

#include <vector>

// ---------------------------------------------------------------------------
// Categories
// ---------------------------------------------------------------------------
enum ScannerCat { CAT_TRACKER = 0, CAT_DRONE, CAT_APPLE, CAT_FLIPPER, CAT_COUNT };
static const char *CAT_NAME[CAT_COUNT] = {"Trackers", "Drones", "Apple devices", "Flipper/pentest"};
// One color per category so the radar dots and lists are easy to tell apart.
static uint16_t catColor(int8_t cat) {
    switch (cat) {
        case CAT_TRACKER: return TFT_YELLOW;
        case CAT_DRONE: return TFT_CYAN;
        case CAT_APPLE: return TFT_WHITE;
        case CAT_FLIPPER: return TFT_RED;
        default: return TFT_WHITE;
    }
}

struct ScannerHit {
    std::string addr;
    std::string label; // e.g. "AirTag / Find My", "Tile", "Apple device", "Drone (Remote ID)"
    int8_t cat;
    int rssi;
    uint16_t angleDeg; // stable per-address position on the radar (0-359)
    uint32_t lastSeenMs;
};

static std::vector<ScannerHit> g_hits;

// ---------------------------------------------------------------------------
// Classification
// ---------------------------------------------------------------------------
static bool containsU16(const std::string &uuidStr, const char *needle) {
    return uuidStr.find(needle) != std::string::npos;
}

// Stable 0-359 angle from a BSSID/BLE address string, so a device's dot stays
// in roughly the same spot on the radar between scans instead of jumping
// around. This is NOT a real compass bearing - the boards here have a single
// antenna, so there is no way to tell what direction a signal is really
// coming from. It's purely so multiple devices are visually spread out.
static uint16_t stableAngle(const std::string &addr) {
    uint32_t h = 2166136261u; // FNV-1a
    for (char c : addr) {
        h ^= (uint8_t)c;
        h *= 16777619u;
    }
    return (uint16_t)(h % 360);
}

// Classify one advertisement. Returns true + fills cat/label if it matched a
// category we care about; false for anything else (plain phones, earbuds,
// random IoT gadgets - the scanner stays quiet about those on purpose, this
// is a detector, not a general BLE scanner).
static bool classify(const NimBLEAdvertisedDevice *d, int8_t &cat, std::string &label) {
    // Service-UUID based trackers: each of these uses one well-known 16-bit
    // BLE service UUID in its advertisement.
    if (d->haveServiceUUID()) {
        std::string uuid = d->getServiceUUID().toString();
        if (containsU16(uuid, "fd5a")) {
            cat = CAT_TRACKER;
            label = "Samsung SmartTag";
            return true;
        }
        if (containsU16(uuid, "feed") || containsU16(uuid, "feec")) {
            cat = CAT_TRACKER;
            label = "Tile";
            return true;
        }
        if (containsU16(uuid, "feaa")) {
            cat = CAT_TRACKER;
            label = "Google tracker? (best-effort)";
            return true;
        }
        if (containsU16(uuid, "fffa")) {
            cat = CAT_DRONE;
            label = "Drone (Remote ID)";
            return true;
        }
    }

    // Apple manufacturer data: company ID 0x004C, little-endian so the first
    // two bytes are 0x4C 0x00.
    if (d->haveManufacturerData()) {
        std::string m = d->getManufacturerData();
        if (m.length() >= 2) {
            const uint8_t *b = (const uint8_t *)m.data();
            if (b[0] == 0x4C && b[1] == 0x00) {
                // AirTag / Find My network: subtype byte right after the
                // company ID is 0x12 (nearby owner) or 0x1E (separated /
                // lost mode broadcast).
                bool isAirTag = (m.length() >= 3 && (b[2] == 0x12 || b[2] == 0x1E));
                if (isAirTag) {
                    cat = CAT_TRACKER;
                    label = "AirTag / Find My";
                } else {
                    // iPhone, iPad, MacBook, Apple Watch and AirPods all
                    // advertise the same Apple company ID over BLE with no
                    // reliable way to tell them apart - so rather than
                    // guess, every one of them shows up as one bucket.
                    cat = CAT_APPLE;
                    label = "Apple device";
                }
                return true;
            }
        }
    }

    // Flipper Zero's default advertised name.
    std::string name = d->getName();
    if (name.rfind("Flipper", 0) == 0 || name.rfind("Flip_", 0) == 0) {
        cat = CAT_FLIPPER;
        label = "Flipper Zero";
        return true;
    }

    return false;
}

static void onFoundOne(const NimBLEAdvertisedDevice *d) {
    int8_t cat;
    std::string label;
    if (!classify(d, cat, label)) return;

    std::string addr = d->getAddress().toString();
    int rssi = d->getRSSI();
    for (auto &h : g_hits) {
        if (h.addr == addr) {
            h.rssi = rssi;
            h.lastSeenMs = millis();
            return;
        }
    }
    if (g_hits.size() >= 64) return; // bounded; no logbook, RAM only
    ScannerHit h;
    h.addr = addr;
    h.label = label;
    h.cat = cat;
    h.rssi = rssi;
    h.angleDeg = stableAngle(addr);
    h.lastSeenMs = millis();
    g_hits.push_back(h);
}

static void doOneScan(uint32_t ms) {
    if (!NimBLEDevice::isInitialized()) NimBLEDevice::init("LVNRF24-SCANNER");
    NimBLEScan *scan = NimBLEDevice::getScan();
    if (!scan) return;
    scan->setActiveScan(true);
    scan->setInterval(97);
    scan->setWindow(67);
    NimBLEScanResults results = scan->getResults(ms, false);
    for (int i = 0; i < results.getCount(); i++) onFoundOne(results.getDevice(i));
    scan->clearResults();
}

// Drop hits we haven't seen in a while so a tracker that was only passing by
// doesn't sit in the list forever.
static void expireStale(uint32_t maxAgeMs) {
    uint32_t now = millis();
    for (size_t i = 0; i < g_hits.size();) {
        if (now - g_hits[i].lastSeenMs > maxAgeMs) g_hits.erase(g_hits.begin() + i);
        else i++;
    }
}

// ---------------------------------------------------------------------------
// Drawing helpers
// ---------------------------------------------------------------------------
static int radarCx, radarCy, radarR;

static void drawRadarRings() {
    tft.drawCircle(radarCx, radarCy, radarR, bruceConfig.priColor);
    tft.drawCircle(radarCx, radarCy, radarR * 2 / 3, bruceConfig.priColor);
    tft.drawCircle(radarCx, radarCy, radarR / 3, bruceConfig.priColor);
    tft.drawFastHLine(radarCx - radarR, radarCy, radarR * 2, bruceConfig.priColor);
    tft.drawFastVLine(radarCx, radarCy - radarR, radarR * 2, bruceConfig.priColor);
}

// Map RSSI to a 0..radarR distance from center. Strong signal (close to 0,
// e.g. -40) sits near the middle; weak signal (e.g. -90 or worse) sits near
// the edge. This is the same rough dBm scale used on the hunt screen.
static int rssiToRadius(int rssi) {
    int clamped = rssi;
    if (clamped > -35) clamped = -35;
    if (clamped < -95) clamped = -95;
    float t = (float)(clamped - (-35)) / (float)(-95 - (-35)); // 0..1, 0=close
    return (int)(t * radarR);
}

static void drawSweepAndDots(uint32_t sweepAngle, int8_t highlightCat) {
    tft.fillCircle(radarCx, radarCy, radarR - 1, bruceConfig.bgColor);
    drawRadarRings();

    // Sweep line
    float rad = sweepAngle * DEG_TO_RAD;
    int sx = radarCx + (int)(cosf(rad) * radarR);
    int sy = radarCy + (int)(sinf(rad) * radarR);
    tft.drawLine(radarCx, radarCy, sx, sy, bruceConfig.priColor);

    for (auto &h : g_hits) {
        int r = rssiToRadius(h.rssi);
        float a = h.angleDeg * DEG_TO_RAD;
        int x = radarCx + (int)(cosf(a) * r);
        int y = radarCy + (int)(sinf(a) * r);
        bool dim = (highlightCat != -1 && h.cat != highlightCat);
        uint16_t col = dim ? bruceConfig.priColor : catColor(h.cat);
        tft.fillCircle(x, y, dim ? 2 : 3, col);
    }
}

// ---------------------------------------------------------------------------
// Hunt mode: pick one device, show a big dBm readout + a cold/warm/hot bar.
// ---------------------------------------------------------------------------
static void huntMode(ScannerHit target) {
    tft.fillScreen(bruceConfig.bgColor);
    drawMainBorderWithTitle("Hunt: " + String(target.label.c_str()));
    int lastRssi = -127;
    uint32_t lastDraw = 0;

    while (true) {
        if (check(EscPress)) return;

        // Pull current RSSI for this one address from a fresh short scan.
        doOneScan(600);
        int rssi = lastRssi;
        for (auto &h : g_hits) {
            if (h.addr == target.addr) {
                rssi = h.rssi;
                break;
            }
        }

        if (millis() - lastDraw > 150) {
            lastDraw = millis();
            int y = 40;
            tft.fillRect(10, y, tftWidth - 20, 90, bruceConfig.bgColor);

            tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
            tft.setTextSize(2);
            String txt = (rssi <= -127) ? "no signal" : (String(rssi) + " dBm");
            tft.drawCentreString(txt, tftWidth / 2, y, 1);

            // cold -> hot bar, clamp -40..-95
            int clamped = rssi;
            if (clamped > -40) clamped = -40;
            if (clamped < -95) clamped = -95;
            float t = 1.0f - (float)(clamped - (-40)) / (float)(-95 - (-40)); // 1=hot/close
            int barW = tftWidth - 40;
            int fillW = (int)(barW * t);
            int barY = y + 45;
            tft.drawRect(20, barY, barW, 20, bruceConfig.priColor);
            uint16_t barCol = (t > 0.66f) ? TFT_RED : (t > 0.33f ? TFT_YELLOW : TFT_CYAN);
            tft.fillRect(21, barY + 1, fillW, 18, barCol);

            tft.setTextSize(1);
            const char *hint = (t > 0.8f)   ? "VERY CLOSE"
                                : (t > 0.5f) ? "getting warmer"
                                : (t > 0.2f) ? "cold"
                                             : "very cold / out of range";
            tft.drawCentreString(hint, tftWidth / 2, barY + 28, 1);
            tft.drawCentreString("ESC: back", tftWidth / 2, tftHeight - 12, 1);
        }

        if (rssi > -127) lastRssi = rssi;
    }
}

// ---------------------------------------------------------------------------
// Device list for one category
// ---------------------------------------------------------------------------
static void categoryList(int8_t cat) {
    int sel = 0;
    while (true) {
        std::vector<ScannerHit *> inCat;
        for (auto &h : g_hits)
            if (h.cat == cat) inCat.push_back(&h);

        tft.fillScreen(bruceConfig.bgColor);
        drawMainBorderWithTitle(String(CAT_NAME[cat]));

        if (inCat.empty()) {
            tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
            tft.drawCentreString("Nothing here yet...", tftWidth / 2, tftHeight / 2, 1);
            tft.drawCentreString("ESC: back", tftWidth / 2, tftHeight - 12, 1);
            doOneScan(1200);
            expireStale(60000);
            if (check(EscPress)) return;
            continue;
        }

        if (sel >= (int)inCat.size()) sel = inCat.size() - 1;
        if (sel < 0) sel = 0;

        int y = 40; // leave room for the title bar drawn by drawMainBorderWithTitle()
        for (size_t i = 0; i < inCat.size() && i < 8; i++) {
            bool isSel = ((int)i == sel);
            if (isSel) tft.fillRect(0, y, tftWidth, 16, bruceConfig.priColor);
            tft.setTextColor(isSel ? bruceConfig.bgColor : bruceConfig.priColor, isSel ? bruceConfig.priColor : bruceConfig.bgColor);
            String line = String(inCat[i]->label.c_str()) + "  " + String(inCat[i]->rssi) + "dBm";
            tft.drawString(line, 4, y + 2, 1);
            y += 16;
        }
        tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
        tft.drawCentreString("SEL: hunt   ESC: back", tftWidth / 2, tftHeight - 12, 1);

        doOneScan(400);
        expireStale(60000);

        if (check(EscPress)) return;
        // On touch boards (CYD) the only labeled footer buttons are
        // PREV/SEL/NEXT, so treat Prev/Next the same as Up/Down (this
        // matches how Bruce's own menus behave - see loopOptions()).
        if ((check(PrevPress) || check(UpPress)) && sel > 0) sel--;
        if ((check(NextPress) || check(DownPress)) && sel < (int)inCat.size() - 1) sel++;
        if (check(SelPress)) huntMode(*inCat[sel]);
    }
}

// ---------------------------------------------------------------------------
// Main radar screen
// ---------------------------------------------------------------------------
void scanner_detect_setup() {
    tft.fillScreen(bruceConfig.bgColor);
    drawMainBorderWithTitle("LVNRF24 SCANNER");

    // Reserve a fixed header below the title for the 4 category/count lines,
    // then size+place the radar circle in whatever space is left - rather
    // than sizing the radar first and hoping the header fits around it
    // (that was the cause of the header text overlapping/garbling into the
    // title and the radar on real hardware).
    const int headerTop = 40; // just below the title bar drawn by drawMainBorderWithTitle()
    const int headerH = CAT_COUNT * 12 + 6;
    const int footerH = 14; // "UP/DN..." hint line at the bottom
    int radarTop = headerTop + headerH;
    int radarBottom = tftHeight - footerH;
    int availH = radarBottom - radarTop;
    radarCx = tftWidth / 2;
    radarR = min(availH, (int)tftWidth) / 2 - 4; // tftWidth is `volatile int`, min() needs matching types
    if (radarR < 10) radarR = 10; // guard against tiny/odd screens
    radarCy = radarTop + radarR + 4;

    int8_t selCat = 0;
    uint32_t sweepAngle = 0;
    uint32_t lastScan = 0;

    while (true) {
        if (check(EscPress)) {
            if (NimBLEDevice::isInitialized()) NimBLEDevice::deinit();
            return;
        }
        // Prev/Next are the only labeled buttons on touch boards (CYD) -
        // treat them the same as Up/Down.
        if (check(PrevPress) || check(UpPress)) selCat = (selCat + CAT_COUNT - 1) % CAT_COUNT;
        if (check(NextPress) || check(DownPress)) selCat = (selCat + 1) % CAT_COUNT;
        if (check(SelPress)) {
            categoryList(selCat);
            tft.fillScreen(bruceConfig.bgColor);
            drawMainBorderWithTitle("LVNRF24 SCANNER");
        }

        sweepAngle = (sweepAngle + 6) % 360;
        drawSweepAndDots(sweepAngle, selCat);

        // Count readout between the title and the radar (see headerTop/headerH above)
        int counts[CAT_COUNT] = {0, 0, 0, 0};
        for (auto &h : g_hits) counts[h.cat]++;
        tft.fillRect(0, headerTop, tftWidth, headerH, bruceConfig.bgColor);
        for (int c = 0; c < CAT_COUNT; c++) {
            bool isSel = (c == selCat);
            tft.setTextColor(isSel ? catColor(c) : bruceConfig.priColor, bruceConfig.bgColor);
            String line = String(isSel ? "> " : "  ") + CAT_NAME[c] + ": " + String(counts[c]);
            tft.drawString(line, 6, headerTop + c * 12, 1);
        }
        tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
        tft.drawCentreString("PREV/NEXT: pick  SEL: list  ESC: exit", tftWidth / 2, tftHeight - 10, 1);

        if (millis() - lastScan > 1500) {
            lastScan = millis();
            doOneScan(350);
            expireStale(90000);
        }
        delay(30);
    }
}
