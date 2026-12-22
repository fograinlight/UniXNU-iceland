// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) WCD9395 + SoundWire swr2 + LPASS TX/VA Macro Microphone Hardware Driver.
#ifndef ICELAND_MIC_HW_H
#define ICELAND_MIC_HW_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Bring up WCD9395 supplies (L15B_E0, B1B_E0, L1G_E0), GPIO161 reset, VA/TX macros, LPI TLMM swr_tx pins,
// SoundWire v2 master (swr2), WCD9395 AMIC1 -> ADC1 (+21 dB analog) + TX_DEC0 (+14 dB digital), and enable
// the SoundWire capture stream (WCD TX DP1 -> swr2 port 2, lane 2).
// Caller MUST already hold ADSP PRM votes: AR_HW_MACRO, AR_HW_DCODEC, and AR_CLK_TX_CORE_MCLK (19.2 MHz).
// Returns 0 on success, negative error code on failure.
int iceland_mic_hw_prepare(void);

// Enable TX macro decimator DEC0 + SoundWire TX clock rate + unmute (call AFTER ADSP capture BE prepare).
int iceland_mic_hw_start_dec(void);

// Restore HPF corner frequency ~300 ms after decimator enable (matches Linux tx_macro_tx_hpf_corner_freq_callback).
void iceland_mic_hw_hpf_settle(void);

// Mute/unmute TX macro DEC0 digital PGA while keeping SoundWire bus alive.
void iceland_mic_hw_set_mute(int muted);

#ifdef __cplusplus
}
#endif

#endif // ICELAND_MIC_HW_H
