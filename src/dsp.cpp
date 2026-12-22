#include "dsp.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace {

constexpr std::array<int, 13> BARKER13 = {1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1};

size_t message_to_bits(const char *msg, std::vector<int> &bits)
{
    size_t len = strlen(msg);
    bits.resize(len * 8);
    for (size_t c = 0; c < len; c++)
        for (int b = 7; b >= 0; b--)
            bits[c * 8 + (7 - b)] = ((unsigned char)msg[c] >> b) & 1;
    return len * 8;
}

void append_barker_preamble(std::vector<Complex> &symbols, int copies)
{
    for (int c = 0; c < copies; c++)
    {
        for (int b : BARKER13)
            symbols.emplace_back((double)b, 0.0);
    }
}

void modulate_bpsk(const std::vector<int> &bits, std::vector<Complex> &symbols)
{
    for (int bit : bits)
        symbols.emplace_back(bit ? +1.0 : -1.0, 0.0);
}

void modulate_qpsk(const std::vector<int> &bits, std::vector<Complex> &symbols)
{
    size_t n_symbols = bits.size() / 2;
    for (size_t i = 0; i < n_symbols; i++)
    {
        double re = bits[2 * i]     ? +1.0 : -1.0;
        double im = bits[2 * i + 1] ? +1.0 : -1.0;
        symbols.emplace_back(re, im);
    }
}

void upsample(const std::vector<Complex> &symbols, int sps, std::vector<Complex> &out)
{
    out.assign(symbols.size() * sps, Complex(0.0, 0.0));
    for (size_t i = 0; i < symbols.size(); i++)
        out[i * sps] = symbols[i];
}

void convolve(const std::vector<Complex> &x, const std::vector<double> &h, std::vector<Complex> &y)
{
    size_t len_x = x.size();
    size_t len_h = h.size();
    size_t len_y = len_x + len_h - 1;
    y.assign(len_y, Complex(0.0, 0.0));

    for (size_t n = 0; n < len_y; n++)
    {
        Complex acc(0.0, 0.0);
        for (size_t k = 0; k < len_x; k++)
        {
            if (n >= k && n - k < len_h)
                acc += x[k] * h[n - k];
        }
        y[n] = acc;
    }
}

std::vector<Complex> apply_matched_filter(const std::vector<Complex> &rx, int sps)
{
    size_t n_samples = rx.size();
    std::vector<Complex> filt(n_samples, Complex(0.0, 0.0));
    Complex acc(0.0, 0.0);
    for (size_t n = 0; n < n_samples; n++)
    {
        acc += rx[n];
        if (n >= (size_t)sps)
            acc -= rx[n - sps];
        filt[n] = acc / (double)sps;
    }
    return filt;
}

// Формирует эталон преамбулы в том же виде, в каком она выходит из согласованного фильтра
std::vector<double> build_barker_pattern(int sps, int copies)
{
    size_t n_pre = BARKER13.size() * (size_t)sps;
    size_t pat_len = n_pre * (size_t)copies;

    std::vector<Complex> syms;
    append_barker_preamble(syms, copies);

    std::vector<Complex> up;
    upsample(syms, sps, up);

    std::vector<double> h(sps, 1.0);
    std::vector<Complex> tx_shaped;
    convolve(up, h, tx_shaped);
    tx_shaped.resize(pat_len);

    std::vector<Complex> mf = apply_matched_filter(tx_shaped, sps);

    std::vector<double> pat(pat_len);
    for (size_t i = 0; i < pat_len; i++)
        pat[i] = mf[i].real();

    return pat;
}

// Дифференциальный поиск преамбулы: устойчив к большому CFO и произвольной начальной фазе
size_t find_barker_preamble(const std::vector<Complex> &filt,
                            const std::vector<double> &pat,
                            int sps,
                            double &best_score_out)
{
    size_t pat_len = pat.size();
    best_score_out = 0.0;
    if (filt.size() < pat_len || pat_len <= (size_t)sps)
        return 0;

    std::vector<double> diff_pat(pat_len, 0.0);
    double pat_diff_energy = 0.0;
    for (size_t k = (size_t)sps; k < pat_len; k++)
    {
        diff_pat[k] = pat[k] * pat[k - (size_t)sps];
        pat_diff_energy += diff_pat[k] * diff_pat[k];
    }
    if (pat_diff_energy <= 1e-12)
        return 0;

    size_t search_limit = filt.size() - pat_len;
    size_t best_idx = 0;
    double best_score = -1.0;

    for (size_t i = 0; i <= search_limit; i++)
    {
        Complex diff_corr(0.0, 0.0);
        double sig_diff_energy = 0.0;

        for (size_t k = (size_t)sps; k < pat_len; k++)
        {
            Complex d = filt[i + k] * std::conj(filt[i + k - (size_t)sps]);
            diff_corr += d * diff_pat[k];
            sig_diff_energy += std::norm(d);
        }

        double denom = std::sqrt(sig_diff_energy * pat_diff_energy) + 1e-9;
        double score = std::abs(diff_corr) / denom;
        if (score > best_score)
        {
            best_score = score;
            best_idx = i;
        }
    }

    best_score_out = best_score;
    return best_idx;
}

void run_barker_cfo_sync(SharedState &state,
                         std::vector<Complex> &filt,
                         int sps,
                         bool reset_state,
                         double &est_hz_out)
{
    size_t N = filt.size();
    size_t n_pre = BARKER13.size() * (size_t)sps;
    if (N == 0 || n_pre == 0)
        return;

    if (reset_state || state.cfo_sync_reset.exchange(false))
    {
        state.cfo_eps_sample = 0.0;
        state.cfo_phase_acc  = 0.0;
        state.buffer_counter = 0;
        state.samples_since_prev_preamble = 0;
        state.prev_preamble_offset = 0;
        state.prev_preamble.clear();
    }

    int mode = state.preamble_mode.load();
    int copies = (mode == 0) ? 2 : 1;
    size_t pat_len = n_pre * (size_t)copies;

    int interval = std::max(1, state.sync_interval_buffers.load());
    size_t skip_L = (size_t)std::clamp(state.barker_skip_L.load(), 0, (int)BARKER13.size() - 1);
    size_t start_l = std::min(skip_L * (size_t)sps, n_pre - 1);

    bool should_sync = (state.buffer_counter % (size_t)interval == 0);
    size_t pre_idx = 0;
    bool found_preamble = false;
    std::vector<double> pat;

    if (N >= pat_len)
    {
        pat = build_barker_pattern(sps, copies);
        double score = 0.0;
        pre_idx = find_barker_preamble(filt, pat, sps, score);
        found_preamble = (score > 0.20 && pre_idx + pat_len <= N);
    }

    if (should_sync && found_preamble)
    {
        // Шаг 1: Грубая оценка CFO по соседним отсчётам внутри найденной преамбулы
        // (однозначный диапазон до +-Fs/2 = +-500 кГц без заворота фазы +-pi)
        Complex step_sum(0.0, 0.0);
        for (size_t k = std::max<size_t>(1, start_l); k < pat_len; k++)
        {
            double weight = pat[k] * pat[k - 1];
            step_sum += filt[pre_idx + k] * std::conj(filt[pre_idx + k - 1]) * weight;
        }

        double eps_est = state.cfo_eps_sample;
        if (std::abs(step_sum) > 1e-9)
            eps_est = std::arg(step_sum) / (2.0 * M_PI);

        // Шаг 2: Точное уточнение остаточного CFO после грубой компенсации
        if (mode == 0)
        {
            Complex fine_sum(0.0, 0.0);
            for (size_t l = start_l; l < n_pre; l++)
            {
                Complex c1 = filt[pre_idx + l] *
                             std::exp(Complex(0.0, -2.0 * M_PI * eps_est * (double)l));
                Complex c2 = filt[pre_idx + l + n_pre] *
                             std::exp(Complex(0.0, -2.0 * M_PI * eps_est * (double)(l + n_pre)));
                fine_sum += c2 * std::conj(c1);
            }

            if (std::abs(fine_sum) > 1e-9)
                eps_est += std::arg(fine_sum) / (2.0 * M_PI * (double)n_pre);
        }
        else
        {
            std::vector<Complex> curr_pre(filt.begin() + pre_idx, filt.begin() + pre_idx + n_pre);

            if (state.prev_preamble.size() == n_pre && state.samples_since_prev_preamble > 0)
            {
                long long delta_signed = (long long)state.samples_since_prev_preamble +
                                         (long long)pre_idx -
                                         (long long)state.prev_preamble_offset;
                if (delta_signed > 0)
                {
                    Complex fine_sum(0.0, 0.0);
                    double predicted_rot = 2.0 * M_PI * eps_est * (double)delta_signed;
                    Complex derot_delta = std::exp(Complex(0.0, -predicted_rot));

                    for (size_t l = start_l; l < n_pre; l++)
                        fine_sum += (curr_pre[l] * derot_delta) * std::conj(state.prev_preamble[l]);

                    if (std::abs(fine_sum) > 1e-9)
                        eps_est += std::arg(fine_sum) / (2.0 * M_PI * (double)delta_signed);
                }
            }

            state.prev_preamble = std::move(curr_pre);
            state.prev_preamble_offset = pre_idx;
            state.samples_since_prev_preamble = 0;
        }

        state.cfo_eps_sample = eps_est;
    }

    state.samples_since_prev_preamble += N;
    state.buffer_counter++;

    // Шаг 3: Компенсация сдвига частоты по всему буферу
    double dphi = 2.0 * M_PI * state.cfo_eps_sample;
    if (found_preamble)
    {
        // Привязываем фазу к началу найденной преамбулы и сразу снимаем начальный угол theta_0
        for (size_t i = 0; i < N; i++)
        {
            double dt = (double)((long long)i - (long long)pre_idx);
            filt[i] *= std::exp(Complex(0.0, -dphi * dt));
        }

        Complex ph_sum(0.0, 0.0);
        for (size_t k = start_l; k < pat_len; k++)
            ph_sum += filt[pre_idx + k] * pat[k];

        if (std::abs(ph_sum) > 1e-9)
        {
            double phi0 = std::arg(ph_sum);
            Complex derot0 = std::exp(Complex(0.0, -phi0));
            for (size_t i = 0; i < N; i++)
                filt[i] *= derot0;

            state.cfo_phase_acc = std::fmod(phi0 + dphi * (double)(N - pre_idx), 2.0 * M_PI);
            if (state.cfo_phase_acc < 0.0)
                state.cfo_phase_acc += 2.0 * M_PI;
        }
    }
    else
    {
        double phase = state.cfo_phase_acc;
        for (size_t i = 0; i < N; i++)
        {
            filt[i] *= std::exp(Complex(0.0, -phase));
            phase += dphi;
        }
        phase = std::fmod(phase, 2.0 * M_PI);
        if (phase < 0.0)
            phase += 2.0 * M_PI;
        state.cfo_phase_acc = phase;
    }

    est_hz_out = state.cfo_eps_sample * SAMPLE_RATE;
    state.barker_cfo_hz = est_hz_out;
}

// Петля Костаса 2-го порядка для доводки остаточного CFO и фазы (BPSK / QPSK)
void run_costas_loop(SharedState &state,
                     std::vector<Complex> &filt,
                     int use_qpsk,
                     bool reset_state,
                     double &freq_hz_out)
{
    if (reset_state)
    {
        state.costas_phase = 0.0;
        state.costas_freq  = 0.0;
    }

    double alpha = (double)state.costas_alpha.load();
    double beta  = (double)state.costas_beta.load();
    double phase = state.costas_phase;
    double freq  = state.costas_freq;

    const double two_pi = 2.0 * M_PI;
    for (size_t i = 0; i < filt.size(); i++)
    {
        Complex sample = filt[i] * std::exp(Complex(0.0, -phase));
        filt[i] = sample;

        double re = sample.real();
        double im = sample.imag();
        double pwr = re * re + im * im;
        if (pwr < 1e-6)
            continue;

        double error = 0.0;
        if (use_qpsk)
        {
            double s_re = (re >= 0.0) ? 1.0 : -1.0;
            double s_im = (im >= 0.0) ? 1.0 : -1.0;
            error = (s_re * im - s_im * re) / (std::sqrt(pwr) + 1e-9);
        }
        else
        {
            error = (re * im) / (pwr + 1e-9);
        }

        freq  += beta * error;
        phase += freq + alpha * error;

        if (phase >= two_pi || phase < 0.0)
        {
            phase = std::fmod(phase, two_pi);
            if (phase < 0.0)
                phase += two_pi;
        }
    }

    state.costas_phase = phase;
    state.costas_freq  = freq;

    freq_hz_out = freq * SAMPLE_RATE / two_pi;
    state.costas_cfo_hz = freq_hz_out;
}

inline double gardner_ted(const std::vector<double> &x, const std::vector<double> &y, int k, int Ts, int tau_hat)
{
    int prev = (int)((k - 1) * Ts + tau_hat);
    int mid  = (int)((k - 0.5) * Ts + tau_hat);
    int curr = (int)(k * Ts + tau_hat);

    return x[mid] * (x[prev] - x[curr]) + y[mid] * (y[prev] - y[curr]);
}

void compute_gardner_s_curve(const std::vector<double> &filt_i,
                             const std::vector<double> &filt_q,
                             int sps,
                             std::vector<double> &phases,
                             std::vector<double> &s_curve)
{
    size_t num_samples = filt_i.size();
    phases.resize(sps);
    s_curve.assign(sps, 0.0);
    int num_symbols = (int)(num_samples / sps) - 1;

    if (num_symbols <= 2)
        return;

    for (int phase = 0; phase < sps; phase++)
    {
        phases[phase] = (double)phase;
        double sum_err = 0.0;
        int count = 0;
        for (int k = 1; k < num_symbols; k++)
        {
            int curr_idx = k * sps + phase;
            if (curr_idx < (int)num_samples)
            {
                sum_err += gardner_ted(filt_i, filt_q, k, sps, phase);
                count++;
            }
        }
        s_curve[phase] = (count > 0) ? (sum_err / count) : 0.0;
    }
}

int find_best_strobe_phase(SharedState &state, const std::vector<double> &s_curve, int sps, int num_symbols)
{
    int best_phase = state.strobe_phase.load() % sps;
    if (!state.auto_symbol_sync.load() || num_symbols <= 2)
        return best_phase;

    int zero_cross_phase = -1;
    for (int p = 0; p < sps; p++)
    {
        int p_next = (p + 1) % sps;
        if (s_curve[p] >= 0.0 && s_curve[p_next] <= 0.0)
        {
            zero_cross_phase = (std::fabs(s_curve[p]) < std::fabs(s_curve[p_next])) ? p : p_next;
            break;
        }
    }

    if (zero_cross_phase >= 0)
    {
        best_phase = zero_cross_phase;
    }
    else
    {
        double min_abs = std::fabs(s_curve[0]);
        best_phase = 0;
        for (int p = 1; p < sps; p++)
        {
            if (std::fabs(s_curve[p]) < min_abs)
            {
                min_abs = std::fabs(s_curve[p]);
                best_phase = p;
            }
        }
    }

    state.strobe_phase = best_phase;
    return best_phase;
}

void update_constellation_and_plots(SharedState &state,
                                    const std::vector<double> &filt_i,
                                    const std::vector<double> &filt_q,
                                    const std::vector<double> &phases,
                                    const std::vector<double> &s_curve,
                                    bool has_cfo_est,
                                    double cfo_est_hz,
                                    int sps,
                                    int best_phase,
                                    bool replace_constellation)
{
    size_t num_samples = filt_i.size();
    int max_pts  = state.constellation_pts.load();
    bool decimate = state.decimate_by_sps.load();
    int step   = (decimate && sps > 1) ? sps : 1;
    int offset = (decimate && sps > 1) ? (best_phase % sps) : 0;

    float rot_rad = state.phase_rot_deg.load() * (float)M_PI / 180.0f;
    double cos_r = std::cos(rot_rad);
    double sin_r = std::sin(rot_rad);

    std::lock_guard<std::mutex> lock(state.iq_mutex);

    if (replace_constellation)
    {
        state.iq_i.clear();
        state.iq_q.clear();
    }

    for (size_t i = offset; i < num_samples; i += step)
    {
        double rot_i = filt_i[i] * cos_r - filt_q[i] * sin_r;
        double rot_q = filt_i[i] * sin_r + filt_q[i] * cos_r;

        state.iq_i.push_back(rot_i);
        state.iq_q.push_back(rot_q);
    }

    if ((int)state.iq_i.size() > max_pts)
    {
        size_t excess = state.iq_i.size() - max_pts;
        state.iq_i.erase(state.iq_i.begin(), state.iq_i.begin() + excess);
        state.iq_q.erase(state.iq_q.begin(), state.iq_q.begin() + excess);
    }

    state.gardner_phases = phases;
    state.gardner_errors = s_curve;

    if (has_cfo_est)
    {
        state.cfo_freq_log.push_back(cfo_est_hz);
        if (state.cfo_freq_log.size() > 500)
            state.cfo_freq_log.erase(state.cfo_freq_log.begin(),
                                     state.cfo_freq_log.begin() + (state.cfo_freq_log.size() - 500));
    }

    size_t wave_len = std::min<size_t>(num_samples, 250);
    state.wave_i.assign(filt_i.begin(), filt_i.begin() + wave_len);
    state.wave_q.assign(filt_q.begin(), filt_q.begin() + wave_len);
}

} // namespace

std::vector<int16_t> build_tx_signal(const std::string &msg,
                                     int use_qpsk,
                                     int sps,
                                     int gap_symbols,
                                     int amplitude,
                                     int preamble_mode,
                                     size_t &msg_len_out)
{
    if (msg.empty())
    {
        msg_len_out = 0;
        return std::vector<int16_t>(2 * sps, 0);
    }

    std::vector<int> bits;
    message_to_bits(msg.c_str(), bits);

    std::vector<Complex> symbols;
    int copies = (preamble_mode == 0) ? 2 : 1;
    append_barker_preamble(symbols, copies);

    if (use_qpsk)
        modulate_qpsk(bits, symbols);
    else
        modulate_bpsk(bits, symbols);

    if (symbols.empty())
    {
        msg_len_out = 0;
        return std::vector<int16_t>(2 * sps, 0);
    }

    std::vector<Complex> up;
    upsample(symbols, sps, up);

    std::vector<double> h(sps, 1.0);
    std::vector<Complex> y;
    convolve(up, h, y);

    msg_len_out = y.size();
    size_t gap = (size_t)gap_symbols * sps;
    size_t total_samples = y.size() + gap;

    std::vector<int16_t> signal_out(2 * total_samples, 0);
    for (size_t i = 0; i < y.size(); i++)
    {
        signal_out[2 * i]     = (int16_t)(amplitude * y[i].real());
        signal_out[2 * i + 1] = (int16_t)(amplitude * y[i].imag());
    }
    return signal_out;
}

void estimate_peak_and_cfo(const int16_t *iq,
                           size_t num_samples,
                           int &peak_out,
                           Complex &rot_out)
{
    for (size_t i = 0; i < num_samples; i++)
    {
        int vi = std::abs((int)iq[2 * i]);
        int vq = std::abs((int)iq[2 * i + 1]);
        if (vi > peak_out) peak_out = vi;
        if (vq > peak_out) peak_out = vq;
        if (i > 0)
        {
            Complex cur((double)iq[2 * i], (double)iq[2 * i + 1]);
            Complex prev((double)iq[2 * (i - 1)], (double)iq[2 * (i - 1) + 1]);
            rot_out += cur * std::conj(prev);
        }
    }
}

void process_symbol_sync(SharedState &state,
                         const int16_t *rx_buffer,
                         size_t num_samples,
                         int sps,
                         bool replace_constellation)
{
    if (num_samples == 0 || sps < 2)
        return;

    // 1. Входной комплексный буфер + оценка пика
    std::vector<Complex> rx(num_samples);
    int local_peak = 0;
    Complex rot(0.0, 0.0);

    for (size_t i = 0; i < num_samples; i++)
    {
        int16_t vi = rx_buffer[2 * i];
        int16_t vq = rx_buffer[2 * i + 1];
        if (std::abs((int)vi) > local_peak) local_peak = std::abs((int)vi);
        if (std::abs((int)vq) > local_peak) local_peak = std::abs((int)vq);
        rx[i] = Complex((double)vi, (double)vq);
        if (i > 0)
            rot += rx[i] * std::conj(rx[i - 1]);
    }

    double cfo_rad = (num_samples > 1 && std::abs(rot) > 0.0) ? std::arg(rot) : 0.0;
    if (replace_constellation)
    {
        state.rx_peak = local_peak;
        state.cfo_khz = cfo_rad * SAMPLE_RATE / (2.0 * M_PI) / 1e3;
    }

    // 2. Согласованный фильтр: скользящее среднее длины sps
    std::vector<Complex> filt = apply_matched_filter(rx, sps);

    // 3. Частотная и фазовая синхронизация по преамбуле Баркера + петля Костаса
    bool has_cfo_est = false;
    double cfo_est_hz = 0.0;
    if (state.cfo_sync_enabled.load())
    {
        run_barker_cfo_sync(state, filt, sps, replace_constellation, cfo_est_hz);
        has_cfo_est = true;
    }

    if (state.costas_enabled.load())
    {
        double costas_hz = 0.0;
        run_costas_loop(state, filt, state.use_qpsk.load(), replace_constellation, costas_hz);
        if (!has_cfo_est)
        {
            cfo_est_hz = costas_hz;
            has_cfo_est = true;
        }
        else
        {
            cfo_est_hz += costas_hz;
        }
    }

    std::vector<double> filt_i(num_samples);
    std::vector<double> filt_q(num_samples);
    for (size_t n = 0; n < num_samples; n++)
    {
        filt_i[n] = filt[n].real();
        filt_q[n] = filt[n].imag();
    }

    // 4. Символьная синхронизация (S-кривая Гарднера и выбор фазы строба)
    std::vector<double> phases;
    std::vector<double> s_curve;
    compute_gardner_s_curve(filt_i, filt_q, sps, phases, s_curve);

    int num_symbols = (int)(num_samples / sps) - 1;
    int best_phase = find_best_strobe_phase(state, s_curve, sps, num_symbols);

    // 5. Прореживание и обновление графиков
    update_constellation_and_plots(state, filt_i, filt_q, phases, s_curve,
                                   has_cfo_est, cfo_est_hz,
                                   sps, best_phase, replace_constellation);
}