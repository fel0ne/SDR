#include "sdr_worker.hpp"
#include "dsp.hpp"
#include "pcm_player.hpp"

#include <SoapySDR/Device.h>
#include <SoapySDR/Formats.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace {

struct AppliedRfState {
    float rx_gain;
    float tx_gain;
    float rx_freq;
    float tx_freq;
};

void sync_rf_settings(SoapySDRDevice *sdr, const SharedState &state, AppliedRfState &applied)
{
    float req_rx_gain = state.rx_gain.load();
    if (std::fabs(req_rx_gain - applied.rx_gain) > 0.05f)
    {
        SoapySDRDevice_setGain(sdr, SOAPY_SDR_RX, 0, req_rx_gain);
        applied.rx_gain = req_rx_gain;
    }

    float req_tx_gain = state.tx_gain.load();
    if (std::fabs(req_tx_gain - applied.tx_gain) > 0.05f)
    {
        SoapySDRDevice_setGain(sdr, SOAPY_SDR_TX, 0, req_tx_gain);
        applied.tx_gain = req_tx_gain;
    }

    float req_rx_freq = state.rx_freq_mhz.load();
    if (std::fabs(req_rx_freq - applied.rx_freq) > 0.001f)
    {
        SoapySDRDevice_setFrequency(sdr, SOAPY_SDR_RX, 0, req_rx_freq * 1e6, NULL);
        applied.rx_freq = req_rx_freq;
    }

    float req_tx_freq = state.tx_freq_mhz.load();
    if (std::fabs(req_tx_freq - applied.tx_freq) > 0.001f)
    {
        SoapySDRDevice_setFrequency(sdr, SOAPY_SDR_TX, 0, req_tx_freq * 1e6, NULL);
        applied.tx_freq = req_tx_freq;
    }
}

void update_pcm_recording(const SharedState &state,
                          const std::string &mode,
                          bool &was_recording,
                          FILE *&sent_file,
                          FILE *&recv_file)
{
    bool rec = state.record_pcm.load();
    if (rec && !was_recording)
    {
        sent_file = std::fopen((mode + "_sent.pcm").c_str(), "wb");
        recv_file = std::fopen((mode + "_recv.pcm").c_str(), "wb");
        was_recording = true;
    }
    else if (!rec && was_recording)
    {
        if (sent_file) { std::fclose(sent_file); sent_file = nullptr; }
        if (recv_file) { std::fclose(recv_file); recv_file = nullptr; }
        was_recording = false;
    }
}

void fill_tx_buffer(const SharedState &state,
                    std::vector<int16_t> &tx_buff,
                    size_t tx_mtu,
                    long long tx_time,
                    const std::vector<int16_t> &tx_signal,
                    size_t msg_len,
                    int cur_sps,
                    int cur_gap,
                    size_t &sig_pos)
{
    for (size_t i = 0; i < 8; i++)
    {
        uint8_t tx_time_byte = (tx_time >> (i * 8)) & 0xff;
        tx_buff[2 + i] = tx_time_byte << 4;
    }

    size_t payload = tx_mtu - 6;
    size_t sig_len = tx_signal.size() / 2;
    bool one_per_buffer = (msg_len + (size_t)cur_gap * cur_sps <= payload);
    bool tx_on = state.tx_enabled.load();

    for (size_t i = 12, j = 0; i < 2 * tx_mtu; i += 2, j++)
    {
        int16_t v_i = 0;
        int16_t v_q = 0;

        if (tx_on && sig_len > 0)
        {
            if (one_per_buffer)
            {
                if (j < msg_len)
                {
                    v_i = tx_signal[2 * j];
                    v_q = tx_signal[2 * j + 1];
                }
            }
            else
            {
                v_i = tx_signal[2 * sig_pos];
                v_q = tx_signal[2 * sig_pos + 1];
                sig_pos = (sig_pos + 1) % sig_len;
            }
        }

        tx_buff[i]     = (int16_t)(v_i * 16);
        tx_buff[i + 1] = (int16_t)(v_q * 16);
    }
}

void run_pluto_session(SharedState &state)
{
    std::string uri, mode;
    {
        std::lock_guard<std::mutex> lock(state.cfg_mutex);
        uri = state.device_uri;
        mode = state.mode_tag;
    }

    set_status(state, "Подключение к " + uri + "...");

    SoapySDRKwargs args = {};
    SoapySDRKwargs_set(&args, "driver", "plutosdr");
    SoapySDRKwargs_set(&args, "uri", uri.c_str());
    SoapySDRKwargs_set(&args, "direct", "1");
    SoapySDRKwargs_set(&args, "timestamp_every", "1920");
    SoapySDRKwargs_set(&args, "loopback", "0");

    SoapySDRDevice *sdr = SoapySDRDevice_make(&args);
    SoapySDRKwargs_clear(&args);

    if (sdr == NULL)
    {
        state.sdr_connected = false;
        state.want_connected = false;
        clear_iq_buffers(state);
        set_status(state, std::string("Ошибка подключения (") + uri + "): " + SoapySDRDevice_lastError());
        return;
    }

    AppliedRfState applied = {
        state.rx_gain.load(),
        state.tx_gain.load(),
        state.rx_freq_mhz.load(),
        state.tx_freq_mhz.load()
    };

    SoapySDRDevice_setSampleRate(sdr, SOAPY_SDR_RX, 0, SAMPLE_RATE);
    SoapySDRDevice_setFrequency(sdr, SOAPY_SDR_RX, 0, applied.rx_freq * 1e6, NULL);
    SoapySDRDevice_setSampleRate(sdr, SOAPY_SDR_TX, 0, SAMPLE_RATE);
    SoapySDRDevice_setFrequency(sdr, SOAPY_SDR_TX, 0, applied.tx_freq * 1e6, NULL);

    size_t channels[] = {0};
    SoapySDRStream *rxStream = SoapySDRDevice_setupStream(sdr, SOAPY_SDR_RX, SOAPY_SDR_CS16, channels, 1, NULL);
    SoapySDRStream *txStream = SoapySDRDevice_setupStream(sdr, SOAPY_SDR_TX, SOAPY_SDR_CS16, channels, 1, NULL);

    if (!rxStream || !txStream)
    {
        if (rxStream) SoapySDRDevice_closeStream(sdr, rxStream);
        if (txStream) SoapySDRDevice_closeStream(sdr, txStream);
        SoapySDRDevice_unmake(sdr);
        state.sdr_connected = false;
        state.want_connected = false;
        clear_iq_buffers(state);
        set_status(state, std::string("Ошибка создания потоков RX/TX: ") + SoapySDRDevice_lastError());
        return;
    }

    SoapySDRDevice_setGain(sdr, SOAPY_SDR_RX, 0, applied.rx_gain);
    SoapySDRDevice_setGain(sdr, SOAPY_SDR_TX, 0, applied.tx_gain);

    size_t rx_mtu = SoapySDRDevice_getStreamMTU(sdr, rxStream);
    size_t tx_mtu = SoapySDRDevice_getStreamMTU(sdr, txStream);

    std::vector<int16_t> tx_buff(2 * tx_mtu, 0);
    std::vector<int16_t> rx_buffer(2 * rx_mtu, 0);
    std::vector<int16_t> sent_buff(2 * tx_mtu, 0);

    for (size_t i = 0; i < 2; i++)
    {
        tx_buff[0 + i]  = (int16_t)0xffff;
        tx_buff[10 + i] = (int16_t)0xffff;
    }

    SoapySDRDevice_activateStream(sdr, rxStream, 0, 0, 0);
    SoapySDRDevice_activateStream(sdr, txStream, 0, 0, 0);

    state.sdr_connected = true;
    state.rebuild_tx = true;
    clear_iq_buffers(state);
    set_status(state, "Подключено: " + uri);

    const long timeoutUs = 400000;
    for (size_t i = 0; i < 64 && state.app_running && state.want_connected;)
    {
        void *buffs[] = {rx_buffer.data()};
        int flags;
        long long timeNs;
        if (SoapySDRDevice_readStream(sdr, rxStream, buffs, rx_mtu, &flags, &timeNs, timeoutUs) >= 0)
            i++;
    }

    FILE *sent_file = nullptr;
    FILE *recv_file = nullptr;
    bool was_recording = false;

    std::vector<int16_t> tx_signal;
    size_t msg_len = 0;
    size_t sig_pos = 0;
    int cur_sps = state.sps.load();
    int cur_gap = state.gap_symbols.load();

    int peak = 0;
    Complex rot(0.0, 0.0);

    for (size_t buffers_read = 0; state.app_running && state.want_connected && state.source_mode.load() == 0; buffers_read++)
    {
        sync_rf_settings(sdr, state, applied);

        if (state.rebuild_tx.exchange(false))
        {
            std::string msg_copy, file_copy;
            {
                std::lock_guard<std::mutex> lock(state.cfg_mutex);
                msg_copy = state.tx_message;
                file_copy = state.tx_file_path;
            }
            cur_sps = state.sps.load();
            cur_gap = state.gap_symbols.load();
            int ptype = state.tx_payload_type.load();
            if (ptype == 0)
            {
                tx_signal = build_tx_signal(msg_copy, state.use_qpsk.load(), cur_sps, cur_gap,
                                            state.amplitude.load(), state.preamble_mode.load(), msg_len);
            }
            else
            {
                PacketType pt = (ptype == 2) ? PacketType::Image : PacketType::File;
                tx_signal = build_tx_from_file(pt, file_copy, state.use_qpsk.load(), cur_sps, cur_gap,
                                               state.amplitude.load(), state.preamble_mode.load(), msg_len);
                if (msg_len == 0)
                    set_status(state, "Ошибка чтения файла для TX: " + file_copy);
                else
                    set_status(state, "TX файл загружен: " + file_copy + " (" + std::to_string(msg_len) + " сэмплов)");
            }
            sig_pos = 0;
        }

        update_pcm_recording(state, mode, was_recording, sent_file, recv_file);

        void *rx_buffs[] = {rx_buffer.data()};
        int flags;
        long long timeNs;
        int sr = SoapySDRDevice_readStream(sdr, rxStream, rx_buffs, rx_mtu, &flags, &timeNs, timeoutUs);
        if (sr < 0)
            continue;

        if (recv_file)
            std::fwrite(rx_buffer.data(), 2 * sizeof(int16_t), sr, recv_file);

        estimate_peak_and_cfo(rx_buffer.data(), (size_t)sr, peak, rot);

        process_symbol_sync(state, rx_buffer.data(), (size_t)sr, cur_sps, false, (buffers_read % 4 == 0));

        if (buffers_read % 50 == 0)
        {
            state.rx_peak = peak;
            state.cfo_khz = std::arg(rot) * SAMPLE_RATE / (2.0 * M_PI) / 1e3;
            peak = 0;
            rot = Complex(0.0, 0.0);
        }

        long long tx_time = timeNs + (4 * 1000 * 1000);
        fill_tx_buffer(state, tx_buff, tx_mtu, tx_time, tx_signal, msg_len, cur_sps, cur_gap, sig_pos);

        if (sent_file)
        {
            size_t cnt = 0;
            for (size_t i = 12; i < 2 * tx_mtu; i++)
                sent_buff[cnt++] = tx_buff[i] / 16;
            std::fwrite(sent_buff.data(), sizeof(int16_t), cnt, sent_file);
        }

        void *tx_buffs[] = {tx_buff.data()};
        flags = SOAPY_SDR_HAS_TIME;
        SoapySDRDevice_writeStream(sdr, txStream, (const void *const *)tx_buffs, tx_mtu, &flags, tx_time, timeoutUs);
    }

    if (sent_file) std::fclose(sent_file);
    if (recv_file) std::fclose(recv_file);

    SoapySDRDevice_deactivateStream(sdr, rxStream, 0, 0);
    SoapySDRDevice_deactivateStream(sdr, txStream, 0, 0);
    SoapySDRDevice_closeStream(sdr, rxStream);
    SoapySDRDevice_closeStream(sdr, txStream);
    SoapySDRDevice_unmake(sdr);

    state.sdr_connected = false;
    clear_iq_buffers(state);
    if (state.source_mode.load() == 0)
        set_status(state, "Отключено от " + uri);
}

} // namespace

void sdr_worker(SharedState &state)
{
    while (state.app_running)
    {
        if (state.source_mode.load() == 1)
        {
            run_file_player_step(state);
            continue;
        }

        if (!state.want_connected)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }

        run_pluto_session(state);
    }
}
