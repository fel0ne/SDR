#include "pcm_player.hpp"
#include "dsp.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <thread>
#include <vector>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace {

void build_timeline_envelope(const std::vector<int16_t> &raw,
                             size_t num_samples,
                             std::vector<double> &t_ms,
                             std::vector<double> &env)
{
    const size_t max_bins = 2000;
    size_t bin_size = std::max<size_t>(1, num_samples / max_bins);
    size_t num_bins = (num_samples + bin_size - 1) / bin_size;

    t_ms.resize(num_bins);
    env.resize(num_bins);

    for (size_t b = 0; b < num_bins; b++)
    {
        size_t s0 = b * bin_size;
        size_t s1 = std::min(num_samples, s0 + bin_size);
        double max_mag = 0.0;
        for (size_t i = s0; i < s1; i++)
        {
            double vi = (double)raw[2 * i];
            double vq = (double)raw[2 * i + 1];
            double mag = std::sqrt(vi * vi + vq * vq);
            if (mag > max_mag)
                max_mag = mag;
        }
        t_ms[b] = ((double)s0 / SAMPLE_RATE) * 1000.0;
        env[b]  = max_mag;
    }
}

void process_file_step(SharedState &state, bool is_scrubbing)
{
    size_t total = state.file_total_samples.load();
    if (total == 0)
        return;

    size_t l_start = std::min(state.loop_start.load(), total - 1);
    size_t l_end   = std::clamp(state.loop_end.load(), l_start + 1, total);
    size_t pos     = state.play_pos.load();

    if (pos < l_start || pos >= l_end)
        pos = l_start;

    size_t chunk = (size_t)std::max(64, state.file_chunk_size.load());
    size_t avail = l_end - pos;
    size_t count = std::min(chunk, avail);

    std::vector<int16_t> slice_buf;
    {
        std::lock_guard<std::mutex> lock(state.file_mutex);
        if (state.file_iq.size() < total * 2)
            return;

        slice_buf.reserve(chunk * 2);
        slice_buf.insert(slice_buf.end(),
                         state.file_iq.begin() + pos * 2,
                         state.file_iq.begin() + (pos + count) * 2);

        if (count < chunk && state.loop_enabled.load() && (l_end - l_start) > 0)
        {
            size_t rem = chunk - count;
            size_t loop_len = l_end - l_start;
            while (rem > 0)
            {
                size_t take = std::min(rem, loop_len);
                slice_buf.insert(slice_buf.end(),
                                 state.file_iq.begin() + l_start * 2,
                                 state.file_iq.begin() + (l_start + take) * 2);
                rem -= take;
            }
        }
    }

    size_t actual_samples = slice_buf.size() / 2;
    if (actual_samples > 0)
    {
        process_symbol_sync(state, slice_buf.data(), actual_samples, state.sps.load(), is_scrubbing);

        if (!is_scrubbing)
        {
            int peak = 0;
            Complex rot(0.0, 0.0);
            estimate_peak_and_cfo(slice_buf.data(), actual_samples, peak, rot);
            state.rx_peak = peak;
            state.cfo_khz = std::arg(rot) * SAMPLE_RATE / (2.0 * M_PI) / 1e3;
        }
    }

    if (!is_scrubbing)
    {
        size_t next_pos = pos + chunk;
        if (next_pos >= l_end)
        {
            if (state.loop_enabled.load())
            {
                size_t loop_len = std::max<size_t>(1, l_end - l_start);
                next_pos = l_start + ((next_pos - l_start) % loop_len);
            }
            else
            {
                next_pos = l_end;
                state.file_playing = false;
            }
        }
        state.play_pos = next_pos;
    }
}

} // namespace

bool load_pcm_file(SharedState &state, const std::string &path)
{
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f.is_open())
    {
        set_status(state, "Ошибка: не удалось открыть файл " + path);
        return false;
    }

    std::streamsize byte_size = f.tellg();
    f.seekg(0, std::ios::beg);

    size_t total_i16 = (size_t)(byte_size / sizeof(int16_t));
    total_i16 = (total_i16 / 2) * 2;

    if (total_i16 < 4)
    {
        set_status(state, "Ошибка: файл слишком короткий или пустой");
        return false;
    }

    std::vector<int16_t> raw(total_i16);
    if (!f.read(reinterpret_cast<char *>(raw.data()), total_i16 * sizeof(int16_t)))
    {
        set_status(state, "Ошибка чтения данных из " + path);
        return false;
    }

    size_t num_samples = total_i16 / 2;

    std::vector<double> t_ms;
    std::vector<double> env;
    build_timeline_envelope(raw, num_samples, t_ms, env);

    state.want_connected = false;
    state.source_mode = 1;

    {
        std::lock_guard<std::mutex> lock(state.file_mutex);
        state.file_iq = std::move(raw);
        state.timeline_x_ms = std::move(t_ms);
        state.timeline_env = std::move(env);
    }
    {
        std::lock_guard<std::mutex> lock(state.cfg_mutex);
        state.pcm_path = path;
    }

    state.file_total_samples = num_samples;
    state.loop_start = 0;
    state.loop_end   = num_samples;
    state.play_pos   = 0;
    state.file_playing = true;
    state.scrub_dirty  = true;

    clear_iq_buffers(state);

    char buf[256];
    std::snprintf(buf, sizeof(buf), "Файл загружен: %zu отсчётов (%.2f мс)",
                  num_samples, ((double)num_samples / SAMPLE_RATE) * 1000.0);
    set_status(state, std::string(buf) + " — " + path);

    return true;
}

void run_file_player_step(SharedState &state)
{
    bool playing = state.file_playing.load();
    bool dirty   = state.scrub_dirty.exchange(false);

    if (playing)
    {
        auto t0 = std::chrono::steady_clock::now();
        process_file_step(state, false);

        float speed = std::max(0.05f, state.playback_speed.load());
        double chunk_sec = (double)state.file_chunk_size.load() / SAMPLE_RATE;
        auto target_dur = std::chrono::microseconds((int64_t)((chunk_sec / speed) * 1e6));
        auto elapsed = std::chrono::steady_clock::now() - t0;
        if (target_dur > elapsed)
            std::this_thread::sleep_for(target_dur - elapsed);
    }
    else if (dirty)
    {
        process_file_step(state, true);
        std::this_thread::sleep_for(std::chrono::milliseconds(16));
    }
    else
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}
