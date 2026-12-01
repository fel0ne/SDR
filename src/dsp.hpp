#pragma once

#include "app_state.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

std::vector<int16_t> build_tx_signal(const std::string &msg,
                                     int use_qpsk,
                                     int sps,
                                     int gap_symbols,
                                     int amplitude,
                                     int preamble_mode,
                                     size_t &msg_len_out);

void estimate_peak_and_cfo(const int16_t *iq,
                           size_t num_samples,
                           int &peak_out,
                           Complex &rot_out);

void process_symbol_sync(SharedState &state,
                         const int16_t *rx_buffer,
                         size_t num_samples,
                         int sps,
                         bool replace_constellation = false);
