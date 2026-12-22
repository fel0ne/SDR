#pragma once

#include "app_state.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

enum class PacketType : uint8_t {
    Text  = 0,
    File  = 1,
    Image = 2,
};

std::vector<std::vector<int16_t>> build_tx_chunks(PacketType type,
                                                  const std::string &name,
                                                  const std::vector<uint8_t> &payload,
                                                  int use_qpsk,
                                                  int sps,
                                                  int amplitude,
                                                  int preamble_mode,
                                                  size_t max_chunk_samples = 1880);

std::vector<std::vector<int16_t>> build_tx_chunks_from_file(PacketType type,
                                                            const std::string &file_path,
                                                            int use_qpsk,
                                                            int sps,
                                                            int amplitude,
                                                            int preamble_mode,
                                                            size_t max_chunk_samples = 1880);

std::vector<int16_t> build_tx_packet(PacketType type,
                                     const std::string &name,
                                     const std::vector<uint8_t> &payload,
                                     int use_qpsk,
                                     int sps,
                                     int gap_symbols,
                                     int amplitude,
                                     int preamble_mode,
                                     size_t &msg_len_out);

std::vector<int16_t> build_tx_from_file(PacketType type,
                                        const std::string &file_path,
                                        int use_qpsk,
                                        int sps,
                                        int gap_symbols,
                                        int amplitude,
                                        int preamble_mode,
                                        size_t &msg_len_out);

std::vector<int16_t> build_tx_signal(const std::string &msg,
                                     int use_qpsk,
                                     int sps,
                                     int gap_symbols,
                                     int amplitude,
                                     int preamble_mode,
                                     size_t &msg_len_out);

void reset_rx_decoder(SharedState &state);

void estimate_peak_and_cfo(const int16_t *iq,
                           size_t num_samples,
                           int &peak_out,
                           Complex &rot_out);

void process_symbol_sync(SharedState &state,
                         const int16_t *rx_buffer,
                         size_t num_samples,
                         int sps,
                         bool replace_constellation = false,
                         bool update_plots = true);
