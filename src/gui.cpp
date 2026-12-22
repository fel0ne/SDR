#include "gui.hpp"
#include "pcm_player.hpp"

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"

#include <algorithm>
#include <cstring>
#include <GLFW/glfw3.h>

namespace {

void glfw_drop_callback(GLFWwindow *window, int count, const char **paths)
{
    auto *ctx = static_cast<GuiContext *>(glfwGetWindowUserPointer(window));
    if (ctx && ctx->state && count > 0 && paths[0])
    {
        std::strncpy(ctx->pcm_path_input, paths[0], sizeof(ctx->pcm_path_input) - 1);
        ctx->pcm_path_input[sizeof(ctx->pcm_path_input) - 1] = '\0';
        load_pcm_file(*ctx->state, ctx->pcm_path_input);
    }
}

void ApplyModernDarkTheme()
{
    ImGuiStyle &style = ImGui::GetStyle();
    style.WindowRounding    = 8.0f;
    style.ChildRounding     = 8.0f;
    style.FrameRounding     = 6.0f;
    style.GrabRounding      = 6.0f;
    style.PopupRounding     = 6.0f;
    style.ScrollbarRounding = 6.0f;
    style.WindowPadding     = ImVec2(14, 14);
    style.FramePadding      = ImVec2(10, 6);
    style.ItemSpacing       = ImVec2(10, 8);
    style.GrabMinSize       = 14.0f;

    ImVec4 *colors = style.Colors;
    colors[ImGuiCol_WindowBg]             = ImVec4(0.08f, 0.09f, 0.11f, 1.00f);
    colors[ImGuiCol_ChildBg]              = ImVec4(0.11f, 0.13f, 0.16f, 1.00f);
    colors[ImGuiCol_Border]               = ImVec4(0.20f, 0.24f, 0.30f, 0.60f);
    colors[ImGuiCol_FrameBg]              = ImVec4(0.15f, 0.18f, 0.23f, 1.00f);
    colors[ImGuiCol_FrameBgHovered]       = ImVec4(0.20f, 0.25f, 0.32f, 1.00f);
    colors[ImGuiCol_FrameBgActive]        = ImVec4(0.24f, 0.30f, 0.39f, 1.00f);
    colors[ImGuiCol_TitleBg]              = ImVec4(0.08f, 0.09f, 0.11f, 1.00f);
    colors[ImGuiCol_TitleBgActive]        = ImVec4(0.10f, 0.12f, 0.15f, 1.00f);
    colors[ImGuiCol_SliderGrab]           = ImVec4(0.00f, 0.72f, 0.85f, 1.00f);
    colors[ImGuiCol_SliderGrabActive]     = ImVec4(0.15f, 0.85f, 0.98f, 1.00f);
    colors[ImGuiCol_Button]               = ImVec4(0.16f, 0.22f, 0.29f, 1.00f);
    colors[ImGuiCol_ButtonHovered]        = ImVec4(0.00f, 0.60f, 0.72f, 1.00f);
    colors[ImGuiCol_ButtonActive]         = ImVec4(0.00f, 0.75f, 0.88f, 1.00f);
    colors[ImGuiCol_CheckMark]            = ImVec4(0.00f, 0.82f, 0.95f, 1.00f);
    colors[ImGuiCol_Header]               = ImVec4(0.16f, 0.22f, 0.29f, 1.00f);
    colors[ImGuiCol_HeaderHovered]        = ImVec4(0.00f, 0.55f, 0.68f, 0.80f);
    colors[ImGuiCol_Separator]            = ImVec4(0.20f, 0.24f, 0.30f, 1.00f);
}

void render_status_bar(SharedState &state, int win_w)
{
    std::string st;
    {
        std::lock_guard<std::mutex> lock(state.status_mutex);
        st = state.status_text;
    }
    int src_mode = state.source_mode.load();
    bool active = (src_mode == 0) ? state.sdr_connected.load() : (state.file_total_samples.load() > 0);
    ImVec4 led_col = active ? ImVec4(0.15f, 0.90f, 0.45f, 1.0f) : ImVec4(0.90f, 0.25f, 0.25f, 1.0f);

    ImGui::TextColored(led_col, "●");
    ImGui::SameLine();
    ImGui::Text("%s", st.c_str());

    ImGui::SameLine(win_w - 560.0f);
    int peak = state.rx_peak.load();
    double barker_hz = state.barker_cfo_hz.load();
    double costas_hz = state.costas_cfo_hz.load();
    ImGui::Text("Пик RX: %4d / 2047 | Баркер: %+.1f Гц | Костас: %+.1f Гц", peak, barker_hz, costas_hz);
}

void render_source_selector(SharedState &state, GuiContext &ctx)
{
    ImGui::TextColored(ImVec4(0.0f, 0.82f, 0.95f, 1.0f), "ИСТОЧНИК СИГНАЛА");
    ImGui::Spacing();

    int src_mode = state.source_mode.load();
    if (ImGui::RadioButton("PlutoSDR (Эфир)", &src_mode, 0))
    {
        state.source_mode = 0;
        state.file_playing = false;
        clear_iq_buffers(state);
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("Файл отсчётов (.pcm)", &src_mode, 1))
    {
        state.want_connected = false;
        state.source_mode = 1;
        if (state.file_total_samples.load() == 0)
            load_pcm_file(state, ctx.pcm_path_input);
        else
            state.scrub_dirty = true;
    }
}

void render_pcm_controls(SharedState &state, GuiContext &ctx)
{
    ImGui::TextColored(ImVec4(0.0f, 0.82f, 0.95f, 1.0f), "ИМПОРТ ФАЙЛА (.PCM INT16 I/Q)");
    ImGui::Spacing();

    ImGui::Text("Путь к файлу (или перетащите в окно):");
    ImGui::SetNextItemWidth(-1);
    ImGui::InputText("##pcm_path", ctx.pcm_path_input, sizeof(ctx.pcm_path_input));

    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.10f, 0.55f, 0.30f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.15f, 0.70f, 0.38f, 1.0f));
    if (ImGui::Button("Загрузить .pcm файл", ImVec2(-1, 32)))
    {
        load_pcm_file(state, ctx.pcm_path_input);
    }
    ImGui::PopStyleColor(2);

    size_t total_samp = state.file_total_samples.load();
    if (total_samp > 0)
    {
        ImGui::Spacing();
        int chunk = state.file_chunk_size.load();
        if (ImGui::SliderInt("Окно анализа (отсч.)", &chunk, 512, 50000))
        {
            state.file_chunk_size = chunk;
            mark_scrub_dirty_if_paused(state);
        }

        float spd = state.playback_speed.load();
        if (ImGui::SliderFloat("Скорость воспроизв.", &spd, 0.05f, 5.0f, "%.2fx"))
            state.playback_speed = spd;
    }
}

void apply_preset(SharedState &state,
                  GuiContext &ctx,
                  float tx_freq,
                  float rx_freq,
                  const char *mode_tag,
                  const char *msg)
{
    state.tx_freq_mhz = tx_freq;
    state.rx_freq_mhz = rx_freq;
    std::strncpy(ctx.msg_input, msg, sizeof(ctx.msg_input) - 1);
    ctx.msg_input[sizeof(ctx.msg_input) - 1] = '\0';
    {
        std::lock_guard<std::mutex> lock(state.cfg_mutex);
        state.mode_tag = mode_tag;
        state.tx_message = ctx.msg_input;
    }
    state.rebuild_tx = true;
}

void render_pluto_controls(SharedState &state, GuiContext &ctx, float left_width)
{
    ImGui::TextColored(ImVec4(0.0f, 0.82f, 0.95f, 1.0f), "ПОДКЛЮЧЕНИЕ PLUTOSDR И СООБЩЕНИЕ");
    ImGui::Spacing();

    bool is_connected = state.sdr_connected.load();
    bool want_conn    = state.want_connected.load();

    ImGui::Text("Адрес PlutoSDR (URI):");
    ImGui::SetNextItemWidth(-1);
    if (is_connected) ImGui::BeginDisabled();
    if (ImGui::InputText("##uri_input", ctx.uri_input, sizeof(ctx.uri_input)))
    {
        std::lock_guard<std::mutex> lock(state.cfg_mutex);
        state.device_uri = ctx.uri_input;
    }
    if (is_connected) ImGui::EndDisabled();

    if (ImGui::Button("Пресет TX (800/840 МГц)", ImVec2((left_width - 34) * 0.5f, 0)))
        apply_preset(state, ctx, TX_MODE_TX_FREQ, TX_MODE_RX_FREQ, "tx", TX_MODE_MSG);

    ImGui::SameLine();
    if (ImGui::Button("Пресет RX (840/800 МГц)", ImVec2(-1, 0)))
        apply_preset(state, ctx, RX_MODE_TX_FREQ, RX_MODE_RX_FREQ, "rx", RX_MODE_MSG);

    if (!want_conn)
    {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.10f, 0.55f, 0.30f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.15f, 0.70f, 0.38f, 1.0f));
        if (ImGui::Button("Подключиться к PlutoSDR", ImVec2(-1, 34)))
        {
            std::lock_guard<std::mutex> lock(state.cfg_mutex);
            state.device_uri = ctx.uri_input;
            state.want_connected = true;
        }
        ImGui::PopStyleColor(2);
    }
    else
    {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.65f, 0.18f, 0.18f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.80f, 0.22f, 0.22f, 1.0f));
        if (ImGui::Button("Отключиться", ImVec2(-1, 34)))
            state.want_connected = false;
        ImGui::PopStyleColor(2);
    }

    ImGui::Spacing();
    int p_type = state.tx_payload_type.load();
    if (ImGui::RadioButton("Текст", &p_type, 0))
    {
        state.tx_payload_type = 0;
        state.rebuild_tx = true;
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("Файл", &p_type, 1))
    {
        state.tx_payload_type = 1;
        state.rebuild_tx = true;
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("Изображение", &p_type, 2))
    {
        state.tx_payload_type = 2;
        state.rebuild_tx = true;
    }

    if (p_type == 0)
    {
        ImGui::Text("Сообщение для передачи:");
        ImGui::SetNextItemWidth(-1);
        if (ImGui::InputText("##txmsg", ctx.msg_input, sizeof(ctx.msg_input)))
        {
            std::lock_guard<std::mutex> lock(state.cfg_mutex);
            state.tx_message = ctx.msg_input;
            state.rebuild_tx = true;
        }
    }
    else
    {
        ImGui::Text(p_type == 2 ? "Путь к изображению:" : "Путь к файлу:");
        ImGui::SetNextItemWidth(-1);
        ImGui::InputText("##txfile", ctx.tx_file_input, sizeof(ctx.tx_file_input));
        if (ImGui::Button("Загрузить и передать", ImVec2(-1, 0)))
        {
            std::lock_guard<std::mutex> lock(state.cfg_mutex);
            state.tx_file_path = ctx.tx_file_input;
            state.rebuild_tx = true;
        }
    }

    bool tx_en = state.tx_enabled.load();
    if (ImGui::Checkbox("Передача TX активна", &tx_en))
        state.tx_enabled = tx_en;

    ImGui::SameLine();
    bool rec_pcm = state.record_pcm.load();
    if (ImGui::Checkbox("Писать .pcm", &rec_pcm))
        state.record_pcm = rec_pcm;
}

void render_rf_and_modulation_controls(SharedState &state)
{
    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    // 2. РАДИОТРАКТ
    ImGui::TextColored(ImVec4(0.0f, 0.82f, 0.95f, 1.0f), "РАДИОТРАКТ (RF)");
    ImGui::Spacing();

    float rx_gain = state.rx_gain.load();
    if (ImGui::SliderFloat("Усиление RX (дБ)", &rx_gain, 0.0f, 70.0f, "%.1f дБ"))
        state.rx_gain = rx_gain;

    float tx_gain = state.tx_gain.load();
    if (ImGui::SliderFloat("Усиление TX (дБ)", &tx_gain, -89.0f, 0.0f, "%.1f дБ"))
        state.tx_gain = tx_gain;

    float rx_freq = state.rx_freq_mhz.load();
    if (ImGui::SliderFloat("Частота RX (МГц)", &rx_freq, 70.0f, 3000.0f, "%.2f МГц"))
        state.rx_freq_mhz = rx_freq;

    float tx_freq = state.tx_freq_mhz.load();
    if (ImGui::SliderFloat("Частота TX (МГц)", &tx_freq, 70.0f, 3000.0f, "%.2f МГц"))
        state.tx_freq_mhz = tx_freq;

    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    // 3. МОДУЛЯЦИЯ
    ImGui::TextColored(ImVec4(0.0f, 0.82f, 0.95f, 1.0f), "МОДУЛЯЦИЯ");
    ImGui::Spacing();

    int mod_type = state.use_qpsk.load();
    if (ImGui::RadioButton("BPSK", &mod_type, 0))
    {
        state.use_qpsk = 0;
        state.rebuild_tx = true;
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("QPSK", &mod_type, 1))
    {
        state.use_qpsk = 1;
        state.rebuild_tx = true;
    }

    int amp = state.amplitude.load();
    if (ImGui::SliderInt("Амплитуда ЦАП", &amp, 0, 2047))
    {
        state.amplitude = amp;
        state.rebuild_tx = true;
    }

    int gap = state.gap_symbols.load();
    if (ImGui::SliderInt("Пауза (символов)", &gap, 0, 128))
    {
        state.gap_symbols = gap;
        state.rebuild_tx = true;
    }
}

void render_sync_and_constellation_controls(SharedState &state)
{
    ImGui::TextColored(ImVec4(0.0f, 0.82f, 0.95f, 1.0f), "СИНХРОНИЗАЦИЯ И СОЗВЕЗДИЕ");
    ImGui::Spacing();

    int sps = state.sps.load();
    if (ImGui::SliderInt("Отсчетов на символ (SPS)", &sps, 2, 32))
    {
        state.sps = sps;
        if (state.strobe_phase >= sps)
            state.strobe_phase = sps - 1;
        state.rebuild_tx = true;
        mark_scrub_dirty_if_paused(state);
    }

    int pts = state.constellation_pts.load();
    if (ImGui::SliderInt("Точек на графике", &pts, 100, 4000))
    {
        state.constellation_pts = pts;
        mark_scrub_dirty_if_paused(state);
    }

    bool coarse_cfo = state.coarse_cfo_comp.load();
    if (ImGui::Checkbox("Грубый снос CFO", &coarse_cfo))
    {
        state.coarse_cfo_comp = coarse_cfo;
        state.cfo_sync_reset = true;
        mark_scrub_dirty_if_paused(state);
    }
    ImGui::SameLine();
    bool decimate = state.decimate_by_sps.load();
    if (ImGui::Checkbox("Децимация SPS", &decimate))
    {
        state.decimate_by_sps = decimate;
        mark_scrub_dirty_if_paused(state);
    }

    bool auto_sync = state.auto_symbol_sync.load();
    if (ImGui::Checkbox("Авто Гарднер", &auto_sync))
    {
        state.auto_symbol_sync = auto_sync;
        mark_scrub_dirty_if_paused(state);
    }

    int strobe = state.strobe_phase.load();
    int max_strobe = std::max(0, state.sps.load() - 1);
    if (auto_sync) ImGui::BeginDisabled();
    if (ImGui::SliderInt("Фаза строба", &strobe, 0, max_strobe))
    {
        state.strobe_phase = strobe;
        mark_scrub_dirty_if_paused(state);
    }
    if (auto_sync) ImGui::EndDisabled();

    // Частотная синхронизация по преамбуле Баркера
    bool cfo_sync_on = state.cfo_sync_enabled.load();
    if (ImGui::Checkbox("Частотная синхра (Баркер)", &cfo_sync_on))
    {
        state.cfo_sync_enabled = cfo_sync_on;
        state.cfo_sync_reset = true;
        mark_scrub_dirty_if_paused(state);
    }

    int p_mode = state.preamble_mode.load();
    if (ImGui::RadioButton("2 преамбулы в начале", &p_mode, 0))
    {
        state.preamble_mode = 0;
        state.rebuild_tx = true;
        state.cfo_sync_reset = true;
        mark_scrub_dirty_if_paused(state);
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("1 преамбула в буфере", &p_mode, 1))
    {
        state.preamble_mode = 1;
        state.rebuild_tx = true;
        state.cfo_sync_reset = true;
        mark_scrub_dirty_if_paused(state);
    }

    int sync_interval = state.sync_interval_buffers.load();
    if (ImGui::SliderInt("Интервал синхры (буф.)", &sync_interval, 1, 100))
    {
        state.sync_interval_buffers = sync_interval;
        state.cfo_sync_reset = true;
        mark_scrub_dirty_if_paused(state);
    }

    int skip_l = state.barker_skip_L.load();
    if (ImGui::SliderInt("Пропуск L (МСИ)", &skip_l, 0, 4))
    {
        state.barker_skip_L = skip_l;
        mark_scrub_dirty_if_paused(state);
    }

    if (ImGui::Button("Сброс CFO Баркера", ImVec2(-1, 0)))
    {
        state.cfo_sync_reset = true;
        mark_scrub_dirty_if_paused(state);
    }

    // Петля Костаса 2-го порядка
    bool costas_on = state.costas_enabled.load();
    if (ImGui::Checkbox("Петля Костаса (PLL)", &costas_on))
    {
        state.costas_enabled = costas_on;
        mark_scrub_dirty_if_paused(state);
    }

    float c_alpha = state.costas_alpha.load();
    if (ImGui::SliderFloat("Костас Alpha", &c_alpha, 0.001f, 0.300f, "%.3f"))
    {
        state.costas_alpha = c_alpha;
        mark_scrub_dirty_if_paused(state);
    }

    float c_beta = state.costas_beta.load();
    if (ImGui::SliderFloat("Костас Beta", &c_beta, 0.0001f, 0.0500f, "%.4f"))
    {
        state.costas_beta = c_beta;
        mark_scrub_dirty_if_paused(state);
    }

    float phase_rot = state.phase_rot_deg.load();
    if (ImGui::SliderFloat("Поворот фазы (°)", &phase_rot, -180.0f, 180.0f, "%.1f°"))
    {
        state.phase_rot_deg = phase_rot;
        mark_scrub_dirty_if_paused(state);
    }

    float scale = state.plot_scale.load();
    if (ImGui::SliderFloat("Масштаб осей I/Q", &scale, 100.0f, 3000.0f, "%.0f"))
        state.plot_scale = scale;

    if (ImGui::Button("Очистить график", ImVec2(-1, 0)))
        clear_iq_buffers(state);
}

void render_timeline_panel(SharedState &state, GuiContext &ctx)
{
    size_t total_samp = state.file_total_samples.load();
    ImGui::BeginChild("TimelinePanel", ImVec2(-1, 225.0f), true);

    if (total_samp == 0)
    {
        ImGui::TextDisabled("Файл .pcm не загружен. Укажите путь слева или перетащите файл в окно.");
        ImGui::EndChild();
        return;
    }

    {
        std::lock_guard<std::mutex> lock(state.file_mutex);
        ctx.local_tl_ms  = state.timeline_x_ms;
        ctx.local_tl_env = state.timeline_env;
    }

    bool playing = state.file_playing.load();
    if (ImGui::Button(playing ? "Пауза" : "Пуск", ImVec2(75, 0)))
    {
        if (!playing && state.play_pos.load() >= state.loop_end.load())
            state.play_pos = state.loop_start.load();
        state.file_playing = !playing;
    }
    ImGui::SameLine();
    if (ImGui::Button("|< В начало", ImVec2(90, 0)))
    {
        state.play_pos = state.loop_start.load();
        state.scrub_dirty = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("< Шаг", ImVec2(60, 0)))
    {
        state.file_playing = false;
        size_t step = (size_t)std::max(1, state.file_chunk_size.load() / 4);
        size_t cur  = state.play_pos.load();
        size_t ls   = state.loop_start.load();
        state.play_pos = (cur > ls + step) ? (cur - step) : ls;
        state.scrub_dirty = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("Шаг >", ImVec2(60, 0)))
    {
        state.file_playing = false;
        size_t step = (size_t)std::max(1, state.file_chunk_size.load() / 4);
        size_t cur  = state.play_pos.load();
        size_t le   = state.loop_end.load();
        state.play_pos = std::min(le > 1 ? le - 1 : 0, cur + step);
        state.scrub_dirty = true;
    }
    ImGui::SameLine();
    bool loop_on = state.loop_enabled.load();
    if (ImGui::Checkbox("Зациклить", &loop_on))
        state.loop_enabled = loop_on;

    ImGui::SameLine();
    if (ImGui::Button("Весь файл"))
    {
        state.loop_start = 0;
        state.loop_end   = total_samp;
        state.scrub_dirty = true;
    }

    size_t cur_pos = state.play_pos.load();
    size_t l_start = state.loop_start.load();
    size_t l_end   = state.loop_end.load();

    ImGui::Text("Позиция: %zu / %zu (%.2f мс)   |   Зелёная (начало): %zu   |   Оранжевая (конец): %zu",
                cur_pos, total_samp, (cur_pos / SAMPLE_RATE) * 1000.0, l_start, l_end);

    double total_ms = (total_samp / SAMPLE_RATE) * 1000.0;
    double pos_ms   = (cur_pos / SAMPLE_RATE) * 1000.0;
    double start_ms = (l_start / SAMPLE_RATE) * 1000.0;
    double end_ms   = (l_end / SAMPLE_RATE) * 1000.0;

    if (ImPlot::BeginPlot("##TimelinePlot", ImVec2(-1, -1), ImPlotFlags_NoTitle | ImPlotFlags_NoMenus))
    {
        double pad = std::max(0.01, total_ms * 0.03);
        ImPlot::SetupAxes("Время (мс)", "Амплитуда", ImPlotAxisFlags_None, ImPlotAxisFlags_AutoFit);
        ImPlot::SetupAxisLimits(ImAxis_X1, -pad, total_ms + pad, ImGuiCond_Once);

        if (!ctx.local_tl_ms.empty())
            ImPlot::PlotLine("Огибающая сигнала", ctx.local_tl_ms.data(), ctx.local_tl_env.data(), (int)ctx.local_tl_ms.size());

        // 1. Зелёная линия — начало цикла (Loop Start)
        if (ImPlot::DragLineX(1, &start_ms, ImVec4(0.15f, 0.90f, 0.40f, 1.0f), 2.5f))
        {
            size_t new_start = (size_t)std::clamp(start_ms * 1e-3 * SAMPLE_RATE, 0.0, (double)(total_samp - 1));
            if (new_start >= l_end)
                new_start = (l_end > 1) ? (l_end - 1) : 0;
            state.loop_start = new_start;
            if (state.play_pos.load() < new_start)
                state.play_pos = new_start;
            state.scrub_dirty = true;
        }

        // 2. Оранжевая линия — конец цикла (Loop End)
        if (ImPlot::DragLineX(2, &end_ms, ImVec4(0.98f, 0.55f, 0.12f, 1.0f), 2.5f))
        {
            size_t new_end = (size_t)std::clamp(end_ms * 1e-3 * SAMPLE_RATE, 1.0, (double)total_samp);
            if (new_end <= l_start)
                new_end = std::min(total_samp, l_start + 1);
            state.loop_end = new_end;
            if (state.play_pos.load() >= new_end)
                state.play_pos = l_start;
            state.scrub_dirty = true;
        }

        // 3. Голубая линия — текущая позиция воспроизведения (Playhead)
        if (ImPlot::DragLineX(0, &pos_ms, ImVec4(0.00f, 0.88f, 1.00f, 1.0f), 2.5f))
        {
            size_t new_pos = (size_t)std::clamp(pos_ms * 1e-3 * SAMPLE_RATE, 0.0, (double)(total_samp - 1));
            state.play_pos = new_pos;
            state.scrub_dirty = true;
        }

        ImPlot::EndPlot();
    }

    ImGui::EndChild();
}

void render_constellation_plot(const GuiContext &ctx, double lim, float height)
{
    if (ImPlot::BeginPlot("Сигнальное созвездие после согласованного фильтра (I / Q)", ImVec2(-1, height), ImPlotFlags_Equal))
    {
        ImPlot::SetupAxes("Синфазная составляющая I (Re)", "Квадратурная составляющая Q (Im)");
        ImPlot::SetupAxisLimits(ImAxis_X1, -lim, lim, ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -lim, lim, ImGuiCond_Always);

        double zero_line[2] = {-lim * 2.0, lim * 2.0};
        double zeros[2]     = {0.0, 0.0};
        ImPlot::PlotLine("##xaxis", zero_line, zeros, 2);
        ImPlot::PlotLine("##yaxis", zeros, zero_line, 2);

        if (!ctx.local_i.empty())
            ImPlot::PlotScatter("Символы", ctx.local_i.data(), ctx.local_q.data(), (int)ctx.local_i.size());

        ImPlot::EndPlot();
    }
}

void render_bottom_tabs(const SharedState &state, const GuiContext &ctx, double lim)
{
    if (!ImGui::BeginTabBar("BottomPlotsTabs"))
        return;

    if (ImGui::BeginTabItem("Частотная синхра Баркера (Гц)"))
    {
        if (ImPlot::BeginPlot("Оценка частотного сдвига по преамбуле Баркера (Гц)", ImVec2(-1, -1)))
        {
            ImPlot::SetupAxes("Буфер", "Частота (Гц)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);

            if (!ctx.local_cfo_freq.empty())
                ImPlot::PlotLine("CFO (Гц)", ctx.local_cfo_freq.data(), (int)ctx.local_cfo_freq.size());

            ImPlot::EndPlot();
        }
        ImGui::EndTabItem();
    }

    if (ImGui::BeginTabItem("S-кривая Гарднера (символьная синхра)"))
    {
        if (ImPlot::BeginPlot("Ошибка Гарднера от фазы стробирования", ImVec2(-1, -1)))
        {
            int cur_sps = state.sps.load();
            ImPlot::SetupAxes("Фаза (сдвиг отсчёта)", "Средняя ошибка e", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            ImPlot::SetupAxisLimits(ImAxis_X1, 0, std::max(1, cur_sps - 1), ImGuiCond_Always);

            double x_zero[2] = {0.0, (double)std::max(1, cur_sps - 1)};
            double y_zero[2] = {0.0, 0.0};
            ImPlot::PlotLine("##zeroline", x_zero, y_zero, 2);

            if (!ctx.local_g_phases.empty())
                ImPlot::PlotLine("S-кривая e(tau)", ctx.local_g_phases.data(), ctx.local_g_errors.data(), (int)ctx.local_g_phases.size());

            ImPlot::EndPlot();
        }
        ImGui::EndTabItem();
    }

    if (ImGui::BeginTabItem("Сигнал после фильтра во времени"))
    {
        if (ImPlot::BeginPlot("Принятый сигнал во времени (первые 250 отсчётов)", ImVec2(-1, -1)))
        {
            ImPlot::SetupAxes("Отсчёт (n)", "Амплитуда");
            ImPlot::SetupAxisLimits(ImAxis_X1, 0, 250, ImGuiCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, -lim, lim, ImGuiCond_Always);

            if (!ctx.local_wi.empty())
            {
                ImPlot::PlotLine("I (Re)", ctx.local_wi.data(), (int)ctx.local_wi.size());
                ImPlot::PlotLine("Q (Im)", ctx.local_wq.data(), (int)ctx.local_wq.size());
            }

            ImPlot::EndPlot();
        }
        ImGui::EndTabItem();
    }

    ImGui::EndTabBar();
}

void copy_plot_buffers(SharedState &state, GuiContext &ctx)
{
    std::lock_guard<std::mutex> lock(state.iq_mutex);
    ctx.local_i           = state.iq_i;
    ctx.local_q           = state.iq_q;
    ctx.local_wi          = state.wave_i;
    ctx.local_wq          = state.wave_q;
    ctx.local_g_phases = state.gardner_phases;
    ctx.local_g_errors = state.gardner_errors;
    ctx.local_cfo_freq = state.cfo_freq_log;
}

} // namespace

bool init_gui(GuiContext &ctx, SharedState &state, const std::string &init_uri, const std::string &init_msg)
{
    ctx.state = &state;
    std::strncpy(ctx.uri_input, init_uri.c_str(), sizeof(ctx.uri_input) - 1);
    ctx.uri_input[sizeof(ctx.uri_input) - 1] = '\0';
    std::strncpy(ctx.msg_input, init_msg.c_str(), sizeof(ctx.msg_input) - 1);
    ctx.msg_input[sizeof(ctx.msg_input) - 1] = '\0';

    if (!glfwInit())
        return false;

    ctx.window = glfwCreateWindow(1420, 920, "PlutoSDR BPSK / QPSK Трансивер & Анализатор .PCM", nullptr, nullptr);
    if (!ctx.window)
    {
        glfwTerminate();
        return false;
    }

    glfwMakeContextCurrent(ctx.window);
    glfwSwapInterval(1);
    glfwSetWindowUserPointer(ctx.window, &ctx);
    glfwSetDropCallback(ctx.window, glfw_drop_callback);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();

    ImGuiIO &io = ImGui::GetIO();
    const ImWchar *cyrillic_ranges = io.Fonts->GetGlyphRangesCyrillic();
    ImFont *font = io.Fonts->AddFontFromFileTTF("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 16.0f, nullptr, cyrillic_ranges);
    if (!font)
        io.Fonts->AddFontFromFileTTF("/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf", 16.0f, nullptr, cyrillic_ranges);

    ApplyModernDarkTheme();

    ImGui_ImplGlfw_InitForOpenGL(ctx.window, true);
    ImGui_ImplOpenGL3_Init("#version 130");
    return true;
}

void render_gui_frame(GuiContext &ctx, SharedState &state)
{
    glfwPollEvents();

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    int win_w, win_h;
    glfwGetWindowSize(ctx.window, &win_w, &win_h);

    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2((float)win_w, (float)win_h));
    ImGui::Begin("MainDock", nullptr,
                 ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
                 ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar);

    render_status_bar(state, win_w);
    ImGui::Separator();

    const float left_width = 400.0f;
    ImGui::BeginChild("ControlsPanel", ImVec2(left_width, 0), true);

    render_source_selector(state, ctx);
    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    if (state.source_mode.load() == 1)
    {
        render_pcm_controls(state, ctx);
    }
    else
    {
        render_pluto_controls(state, ctx, left_width);
        render_rf_and_modulation_controls(state);
    }

    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    render_sync_and_constellation_controls(state);

    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.0f, 0.82f, 0.95f, 1.0f), "ПРИНЯТЫЕ ДАННЫЕ (END2END)");
    ImGui::Text("Принято пакетов: %d  |  Ошибок CRC: %d",
                state.rx_packet_count.load(), state.rx_crc_errors.load());

    int c_done  = state.rx_chunks_done.load();
    int c_total = state.rx_chunks_total.load();
    if (c_total > 1)
    {
        float frac = (float)c_done / (float)c_total;
        char prog_buf[64];
        std::snprintf(prog_buf, sizeof(prog_buf), "Чанки: %d / %d (%.0f%%)", c_done, c_total, frac * 100.0f);
        ImGui::ProgressBar(frac, ImVec2(-1, 0), prog_buf);
    }
    {
        std::lock_guard<std::mutex> lock(state.rx_data_mutex);
        if (!state.rx_decoded_text.empty())
            ImGui::TextWrapped("Текст: %s", state.rx_decoded_text.c_str());
        if (!state.rx_decoded_file_info.empty())
            ImGui::TextWrapped("%s", state.rx_decoded_file_info.c_str());
        if (!state.rx_decoded_file_preview.empty())
            ImGui::TextWrapped("%s", state.rx_decoded_file_preview.c_str());

        if (state.rx_image_gen != ctx.rx_tex_gen && !state.rx_image_rgba.empty() &&
            state.rx_image_w > 0 && state.rx_image_h > 0)
        {
            if (ctx.rx_tex_id == 0)
                glGenTextures(1, &ctx.rx_tex_id);
            glBindTexture(GL_TEXTURE_2D, ctx.rx_tex_id);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, state.rx_image_w, state.rx_image_h, 0,
                         GL_RGBA, GL_UNSIGNED_BYTE, state.rx_image_rgba.data());
            glBindTexture(GL_TEXTURE_2D, 0);
            ctx.rx_tex_w = state.rx_image_w;
            ctx.rx_tex_h = state.rx_image_h;
            ctx.rx_tex_gen = state.rx_image_gen;
        }
    }
    if (ctx.rx_tex_id != 0 && ctx.rx_tex_w > 0 && ctx.rx_tex_h > 0)
    {
        float max_w = ImGui::GetContentRegionAvail().x;
        float scale = std::min(1.0f, max_w / (float)ctx.rx_tex_w);
        float disp_w = (float)ctx.rx_tex_w * scale;
        float disp_h = (float)ctx.rx_tex_h * scale;
        if (disp_h > 260.0f)
        {
            disp_w *= (260.0f / disp_h);
            disp_h = 260.0f;
        }
        ImGui::Spacing();
        ImGui::Image((ImTextureID)(intptr_t)ctx.rx_tex_id, ImVec2(disp_w, disp_h));
    }
    ImGui::EndChild();

    ImGui::SameLine();

    ImGui::BeginChild("PlotsPanel", ImVec2(0, 0), true);
    copy_plot_buffers(state, ctx);

    if (state.source_mode.load() == 1)
        render_timeline_panel(state, ctx);

    float avail_h = ImGui::GetContentRegionAvail().y;
    float const_h = avail_h * 0.65f;
    double lim = (double)state.plot_scale.load();

    render_constellation_plot(ctx, lim, const_h);
    render_bottom_tabs(state, ctx, lim);

    ImGui::EndChild();
    ImGui::End();

    ImGui::Render();
    glViewport(0, 0, win_w, win_h);
    glClearColor(0.08f, 0.09f, 0.11f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    glfwSwapBuffers(ctx.window);
}

void shutdown_gui(GuiContext &ctx)
{
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    if (ctx.window)
        glfwDestroyWindow(ctx.window);
    glfwTerminate();
}
