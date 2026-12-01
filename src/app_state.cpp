#include "app_state.hpp"

void clear_iq_buffers(SharedState &state)
{
    std::lock_guard<std::mutex> lock(state.iq_mutex);
    state.iq_i.clear();
    state.iq_q.clear();
    state.wave_i.clear();
    state.wave_q.clear();
    state.gardner_phases.clear();
    state.gardner_errors.clear();
    state.cfo_freq_log.clear();
    state.rx_peak = 0;
    state.cfo_khz = 0.0;
    state.barker_cfo_hz = 0.0;
    state.cfo_sync_reset = true;
}

void set_status(SharedState &state, const std::string &text)
{
    std::lock_guard<std::mutex> lock(state.status_mutex);
    state.status_text = text;
}

void mark_scrub_dirty_if_paused(SharedState &state)
{
    if (state.source_mode.load() == 1 && !state.file_playing.load())
        state.scrub_dirty = true;
}
