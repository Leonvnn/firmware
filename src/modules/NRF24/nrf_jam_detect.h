#pragma once

#if !defined(LITE_VERSION)

// 2.4GHz jammer/noise detector for the nRF24 module.
// Sweeps all 80 nRF24 channels (2.400-2.479GHz) using the radio's RPD
// (Received Power Detector) and flags a channel as "jammed" once it stays
// continuously busy for many sweeps in a row - normal WiFi/BLE traffic is
// bursty, a jammer/continuous-carrier is not.
void nrf_jam_detect();

#endif
