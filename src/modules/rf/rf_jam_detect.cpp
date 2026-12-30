#include "rf_jam_detect.h"
#include "core/display.h"
#include "core/mykeyboard.h"
#include "protocols/rf_config.h"
#include "rf_utils.h"
#include "structs.h"

// How many consecutive sweeps a frequency must read "loud" before we call it
// jammed. Adjustable on screen with UP/DOWN.
static uint16_t rjd_threshold = 15;
// RSSI (dBm) above which a reading counts as "loud" for this detector. CC1101
// noise floor is usually around -90..-95dBm; real nearby transmissions spike
// well above that but only for the length of their burst. -60dBm sustained
// sweep after sweep is a reasonable default for "something is parked on this
// frequency continuously", i.e. a jammer rather than a normal remote/sensor.
static int rjd_rssiThreshold = -60;

static void rjd_draw(
    const uint16_t *streak, int count, int attackIdx, uint16_t thr, bool fixedFreq, float curFreq
) {
    drawMainBorderWithTitle("RF Jam Detect");
    tft.setTextSize(1);

    bool attack = (attackIdx >= 0);
    uint16_t sc = attack ? TFT_RED : TFT_GREEN;
    // Starts below the title bar drawn by drawMainBorderWithTitle() just above
    // (that title sits roughly y=28..44) - at y=26 this banner used to print
    // right on top of/under the title text.
    tft.fillRect(8, 46, tftWidth - 16, 18, sc);
    tft.setTextColor(TFT_BLACK, sc);
    String banner;
    if (attack) {
        float f = fixedFreq ? curFreq : subghz_frequency_list[range_limits[bruceConfigPins.rfScanRange][0] +
                                                               attackIdx];
        banner = "JAMMING " + String(f, 2) + "Mhz (" + String(streak[attackIdx]) + ")";
    } else {
        banner = "scanning... no jamming";
    }
    tft.drawCentreString(banner, tftWidth / 2, 49, 1);

    int top = 68;
    int bottom = tftHeight - 22;
    int barArea = bottom - top;
    int bw = (tftWidth - 4) / (count > 0 ? count : 1);
    if (bw < 1) bw = 1;
    uint16_t scale = thr * 2;
    if (scale < 4) scale = 4;

    for (int i = 0; i < count; i++) {
        int x = 2 + i * bw;
        bool over = streak[i] >= thr;
        int h = (int)((uint32_t)barArea * (streak[i] > scale ? scale : streak[i]) / scale);
        if (h < 1 && streak[i] > 0) h = 1;
        tft.fillRect(x, bottom - h, bw, h, over ? TFT_RED : bruceConfig.priColor);
        if (h < barArea) tft.fillRect(x, top, bw, barArea - h, bruceConfig.bgColor);
    }
    tft.drawFastHLine(2, bottom, tftWidth - 4, TFT_DARKGREY);

    tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
    if (fixedFreq) {
        tft.drawCentreString(String(curFreq, 2) + "Mhz (fixed)", tftWidth / 2, bottom + 2, 1);
    } else {
        char lo[8], hi[8];
        snprintf(
            lo, sizeof(lo), "%.2f",
            subghz_frequency_list[range_limits[bruceConfigPins.rfScanRange][0]]
        );
        snprintf(
            hi, sizeof(hi), "%.2f",
            subghz_frequency_list[range_limits[bruceConfigPins.rfScanRange][1]]
        );
        tft.drawString(lo, 2, bottom + 2, 1);
        tft.drawRightString(hi, tftWidth - 2, bottom + 2, 1);
    }
    tft.drawCentreString(
        "thr " + String(thr) + "  PREV/NEXT  ESC", tftWidth / 2, tftHeight - 11, 1
    );
}

void rf_jam_detect() {
    if (bruceConfigPins.rfModule != CC1101_SPI_MODULE) {
        // Bruce only knows a CC1101 is wired up once you've told it to, via
        // RF menu > RF Module > CC1101 (this persists, so it's a one-time
        // step) - it isn't auto-detected just because the chip is on the bus.
        displayError("Set RF Module to CC1101 first (RF menu > RF Module)", true);
        return;
    }

    bool fixedFreq = bruceConfigPins.rfFxdFreq;
    int count;
    if (fixedFreq) {
        count = 32; // a rolling window of samples at the one fixed frequency
        if (!initRfModule("rx", bruceConfigPins.rfFreq)) {
            displayError("Error setting frequency", true);
            return;
        }
    } else {
        count = range_limits[bruceConfigPins.rfScanRange][1] -
                range_limits[bruceConfigPins.rfScanRange][0] + 1;
        if (!initRfModule("rx", bruceConfigPins.rfFreq)) {
            displayError("Error starting module", true);
            return;
        }
    }
    if (count > 64) count = 64; // keep the bar/streak arrays small & the sweep fast

    std::vector<uint16_t> streak(count, 0);
    tft.fillScreen(bruceConfig.bgColor);
    int fixedIdx = 0;

    while (!check(EscPress)) {
        // PREV/NEXT are the only labeled buttons on touch boards (CYD) -
        // treat them the same as Up/Down.
        if ((check(PrevPress) || check(UpPress)) && rjd_threshold < 250) rjd_threshold += 5;
        if ((check(NextPress) || check(DownPress)) && rjd_threshold > 5) rjd_threshold -= 5;

        for (int i = 0; i < count; i++) {
            if (!fixedFreq) setMHZ(subghz_frequency_list[range_limits[bruceConfigPins.rfScanRange][0] + i]);
            vTaskDelay(pdMS_TO_TICKS(5));
            tft.drawPixel(0, 0, 0); // keep CC1101/TFT SPI sharing happy, as the spectrum view does
            int rssi = ELECHOUSE_cc1101.getRssi();
            bool loud = rssi >= rjd_rssiThreshold;
            if (loud) {
                if (streak[i] < 65535) streak[i]++;
            } else {
                streak[i] = (streak[i] > 2) ? streak[i] - 2 : 0;
            }
        }
        if (fixedFreq) fixedIdx = (fixedIdx + 1) % count;

        int attackIdx = -1;
        uint16_t worst = 0;
        for (int i = 0; i < count; i++) {
            if (streak[i] >= rjd_threshold && streak[i] >= worst) {
                worst = streak[i];
                attackIdx = i;
            }
        }

        rjd_draw(streak.data(), count, attackIdx, rjd_threshold, fixedFreq, bruceConfigPins.rfFreq);
        if (check(EscPress)) break;
    }

    deinitRfModule();
}
