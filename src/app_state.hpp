#pragma once

#include <atomic>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

using Complex = std::complex<double>;

// Параметры по умолчанию
constexpr double SAMPLE_RATE     = 1e6;

constexpr float TX_MODE_TX_FREQ  = 800.0f; // МГц
constexpr float TX_MODE_RX_FREQ  = 840.0f; // МГц
constexpr const char *TX_MODE_MSG = "Hello from TX";

constexpr float RX_MODE_TX_FREQ  = 840.0f; // МГц
constexpr float RX_MODE_RX_FREQ  = 800.0f; // МГц
constexpr const char *RX_MODE_MSG = "Hello from RX";

struct SharedState {
    std::atomic<bool> app_running{true};
    std::atomic<bool> want_connected{false};
    std::atomic<bool> sdr_connected{false};

    // Источник данных: 0 = PlutoSDR, 1 = Файл .pcm
    std::atomic<int>  source_mode{0};

    std::atomic<bool> tx_enabled{true};
    std::atomic<bool> record_pcm{false};

    // Параметры подключения и сообщение
    std::mutex cfg_mutex;
    std::string device_uri = "ip:192.168.2.1";
    std::string mode_tag   = "tx";
    std::string tx_message = TX_MODE_MSG;
    std::string tx_file_path;
    std::string rx_output_dir = "received";
    std::string pcm_path   = "../recorded_data/QPSK/rx_recv.pcm";

    // Тип передаваемых данных (End2end): 0 = Текст, 1 = Файл, 2 = Изображение
    std::atomic<int> tx_payload_type{0};

    // Параметры модуляции и TX DSP
    std::atomic<int>  use_qpsk{0};       // 0 = BPSK, 1 = QPSK
    std::atomic<int>  amplitude{2000};   // 0..2047
    std::atomic<int>  sps{10};           // 2..32
    std::atomic<int>  gap_symbols{32};   // 0..128
    std::atomic<bool> rebuild_tx{true};

    // Параметры преамбулы Баркера и частотной синхронизации
    std::atomic<bool> cfo_sync_enabled{true};     // Включить частотную синхронизацию по Баркеру
    std::atomic<int>  preamble_mode{0};           // 0 = 2 преамбулы в начале, 1 = по 1 преамбуле в каждом буфере
    std::atomic<int>  sync_interval_buffers{1};   // Спустя сколько буферов обновлять оценку CFO
    std::atomic<int>  barker_skip_L{1};           // Параметр L (пропуск первых L символов МСИ канала)
    std::atomic<bool> cfo_sync_reset{false};      // Сброс накопленного состояния частотной синхры

    // Параметры петли Костаса (2-й порядок)
    std::atomic<bool>  costas_enabled{true};
    std::atomic<float> costas_alpha{0.06f};
    std::atomic<float> costas_beta{0.0003f};
    double costas_phase = 0.0;
    double costas_freq  = 0.0;

    // Состояние частотной синхронизации между буферами
    double cfo_eps_sample = 0.0;
    double cfo_phase_acc  = 0.0;
    size_t buffer_counter = 0;
    size_t samples_since_prev_preamble = 0;
    size_t prev_preamble_offset = 0;
    std::vector<Complex> prev_preamble;

    // Параметры RF (PlutoSDR)
    std::atomic<float> rx_gain{30.0f};      // 0..70 дБ
    std::atomic<float> tx_gain{-40.0f};     // -89..0 дБ
    std::atomic<float> rx_freq_mhz{840.0f}; // МГц
    std::atomic<float> tx_freq_mhz{800.0f}; // МГц

    // Параметры символьной синхронизации и созвездия
    std::atomic<int>   constellation_pts{1000};
    std::atomic<bool>  coarse_cfo_comp{false}; // Грубый снос CFO (опционально)
    std::atomic<bool>  auto_symbol_sync{true}; // Автовыбор фазы по Гарднеру
    std::atomic<int>   strobe_phase{5};        // 0 .. sps-1
    std::atomic<bool>  decimate_by_sps{true};
    std::atomic<float> phase_rot_deg{0.0f};    // Ручной доворот фазы (-180..180)
    std::atomic<float> plot_scale{1500.0f};    // Предел осей I/Q

    // Данные и состояние плеера файлов (.pcm)
    std::mutex file_mutex;
    std::vector<int16_t> file_iq;          // Чередующиеся I, Q
    std::vector<double>  timeline_x_ms;    // Время (мс) для обзорного графика таймлайна
    std::vector<double>  timeline_env;     // Огибающая амплитуды для таймлайна
    std::atomic<size_t>  file_total_samples{0};
    std::atomic<size_t>  play_pos{0};      // Текущая позиция (в отсчётах)
    std::atomic<size_t>  loop_start{0};    // Начало зацикленного фрагмента
    std::atomic<size_t>  loop_end{0};      // Конец зацикленного фрагмента
    std::atomic<bool>    file_playing{false};
    std::atomic<bool>    loop_enabled{true};
    std::atomic<int>     file_chunk_size{10000}; // Размер блока обработки (отсчётов)
    std::atomic<float>   playback_speed{1.0f};   // Множитель скорости (0.05x .. 5.0x)
    std::atomic<bool>    scrub_dirty{false};     // Пересчитать кадр при ручной перемотке на паузе

    // Телеметрия -> GUI
    std::atomic<int>    rx_peak{0};
    std::atomic<double> cfo_khz{0.0};
    std::atomic<double> barker_cfo_hz{0.0};
    std::atomic<double> costas_cfo_hz{0.0};

    // Буфер символов и результаты End2end-декодирования (почанковая сборка)
    size_t rx_sample_pos = 0;
    std::vector<Complex> rx_mf_tail;
    std::vector<Complex> rx_sym_buf;
    std::vector<Complex> rx_prev_window;

    uint8_t  rx_active_transfer_id = 0;
    uint8_t  rx_active_type = 0;
    bool     rx_has_active_transfer = false;
    bool     rx_transfer_complete = false;
    std::vector<std::vector<uint8_t>> rx_chunk_slots;
    std::vector<uint8_t> rx_chunk_got;

    std::atomic<int> rx_chunks_done{0};
    std::atomic<int> rx_chunks_total{0};
    std::atomic<int> rx_crc_errors{0};

    std::mutex rx_data_mutex;
    std::string rx_decoded_text;
    std::string rx_decoded_file_info;
    std::string rx_decoded_file_preview;
    std::vector<uint8_t> rx_image_rgba;
    int rx_image_w = 0;
    int rx_image_h = 0;
    uint64_t rx_image_gen = 0;
    std::atomic<int> rx_packet_count{0};

    std::mutex status_mutex;
    std::string status_text = "Отключено. Выберите PlutoSDR или загрузите .pcm файл";

    // Буферы для графиков
    std::mutex iq_mutex;
    std::vector<double> iq_i;
    std::vector<double> iq_q;
    std::vector<double> wave_i;
    std::vector<double> wave_q;
    std::vector<double> gardner_phases;
    std::vector<double> gardner_errors;
    std::vector<double> cfo_freq_log;
};

void clear_iq_buffers(SharedState &state);
void set_status(SharedState &state, const std::string &text);
void mark_scrub_dirty_if_paused(SharedState &state);
