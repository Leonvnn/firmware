#if !defined(LITE_VERSION)
#include "nrf_jam_detect.h"
#include "core/display.h"
#include "core/mykeyboard.h"
#include "nrf_common.h"
#include "nrf_spectrum.h" // scanChannels() reuses the same CHANNELS constant via this header

#define ND_CHANNELS 80

// How many consecutive sweeps a channel must stay "busy" (RPD high) before we
// call it jammed. Legit 2.4GHz traffic (WiFi/BLE/USB dongles) is bursty, so it
// comes and goes between sweeps; a jammer/continuous-carrier holds the
// channel busy sweep after sweep. Adjustable with UP/DOWN on the screen.
static uint16_t nd_threshold = 25;

static void nd_draw(const uint16_t *streak, int attackCh, uint16_t thr) {
    drawMainBorderWithTitle("NRF24 Jam Detect");
    tft.setTextSize(1);

    bool attack = (attackCh >= 0);
    uint16_t sc = attack ? TFT_RED : TFT_GREEN;
    // Starts below the title bar drawn by drawMainBorderWithTitle() just above
    // (that title sits roughly y=28..44) - at y=26 this banner used to print
    // right on top of/under the title text.
    tft.fillRect(8, 46, tftWidth - 16, 18, sc);
    tft.setTextColor(TFT_BLACK, sc);
    String banner = attack ? ("JAMMING ch" + String(attackCh) + " (" + String(streak[attackCh]) + " sweeps)")
                            : "scanning... no jamming";
    tft.drawCentreString(banner, tftWidth / 2, 49, 1);

    // one bar per channel across the width, height = how long it's been busy
    int top = 68;
    int bottom = tftHeight - 14;
    int barArea = bottom - top;
    int bw = (tftWidth - 4) / ND_CHANNELS;
    if (bw < 1) bw = 1;
    uint16_t scale = thr * 2;
    if (scale < 4) scale = 4;

    for (int i = 0; i < ND_CHANNELS; i++) {
        int x = 2 + i * bw;
        bool over = streak[i] >= thr;
        int h = (int)((uint32_t)barArea * (streak[i] > scale ? scale : streak[i]) / scale);
        if (h < 1 && streak[i] > 0) h = 1;
        tft.fillRect(x, bottom - h, bw, h, over ? TFT_RED : bruceConfig.priColor);
        if (h < barArea) tft.fillRect(x, top, bw, barArea - h, bruceConfig.bgColor);
    }
    tft.drawFastHLine(2, bottom, tftWidth - 4, TFT_DARKGREY);

    tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
    tft.drawString("2.400", 0, bottom + 2, 1);
    tft.drawRightString("2.479GHz", tftWidth, bottom + 2, 1);
    tft.drawCentreString("thr " + String(thr) + " sweeps  PREV/NEXT  ESC", tftWidth / 2, tftHeight - 11, 1);
}

void nrf_jam_detect() {
    if (!nrf_start(NRF_MODE_SPI)) { // jamming detection needs direct RPD reads, SPI only
        Serial.println("Fail Starting radio");
        displayError("NRF24 not found");
        delay(800);
        return;
    }

    // Same noise-tolerant radio config as the spectrum view: no ack/CRC and a
    // handful of dummy pipes open so we pick up raw carrier energy rather than
    // only frames addressed to us.
    NRFradio.setAutoAck(false);
    NRFradio.disableCRC();
    NRFradio.setAddressWidth(2);
    const uint8_t noiseAddress[][2] = {
        {0x55, 0x55},
        {0xAA, 0xAA},
        {0xA0, 0xAA},
        {0xAB, 0xAA},
        {0xAC, 0xAA},
        {0xAD, 0xAA}
    };
    for (uint8_t i = 0; i < 6; ++i) NRFradio.openReadingPipe(i, noiseAddress[i]);
    NRFradio.setDataRate(RF24_1MBPS);

    uint16_t streak[ND_CHANNELS] = {0};
    tft.fillScreen(bruceConfig.bgColor);

    while (!check(EscPress)) {
        // PREV/NEXT are the only labeled buttons on touch boards (CYD) -
        // treat them the same as Up/Down.
        if ((check(PrevPress) || check(UpPress)) && nd_threshold < 250) nd_threshold += 5;
        if ((check(NextPress) || check(DownPress)) && nd_threshold > 5) nd_threshold -= 5;

        for (int i = 0; i < ND_CHANNELS; i++) {
            NRFradio.setChannel(i);
            NRFradio.startListening();
            delayMicroseconds(128);
            NRFradio.stopListening();
            bool busy = NRFradio.testRPD();
            if (busy) {
                if (streak[i] < 65535) streak[i]++;
            } else {
                // decay instead of an instant reset so one missed sample
                // doesn't hide a real jammer that's busy almost every sweep
                streak[i] = (streak[i] > 2) ? streak[i] - 2 : 0;
            }
        }

        int attackCh = -1;
        uint16_t worst = 0;
        for (int i = 0; i < ND_CHANNELS; i++) {
            if (streak[i] >= nd_threshold && streak[i] >= worst) {
                worst = streak[i];
                attackCh = i;
            }
        }

        nd_draw(streak, attackCh, nd_threshold);
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    NRFradio.stopListening();
    NRFradio.powerDown();
    delay(100);
}

#endif
