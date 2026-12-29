#pragma once

// Sub-GHz (CC1101) jammer/noise detector.
// Sweeps the currently configured frequency range (Settings > RF > Range,
// same one the RSSI spectrum view uses) and flags a frequency as "jammed"
// once its RSSI stays above a threshold for many sweeps in a row - a real
// signal is bursty, a jammer/continuous carrier holds the channel loud.
void rf_jam_detect();
