#include "dsp.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>

#ifdef HAS_LIBPNG
#include <png.h>
#endif

#ifdef HAS_LIBJPEG
#include <jpeglib.h>
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace {

constexpr std::array<int, 13> BARKER13 = {1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1};

uint16_t crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

void bytes_to_bits(const std::vector<uint8_t> &bytes, std::vector<int> &bits)
{
    bits.resize(bytes.size() * 8);
    for (size_t c = 0; c < bytes.size(); c++)
        for (int b = 7; b >= 0; b--)
            bits[c * 8 + (7 - b)] = (bytes[c] >> b) & 1;
}

std::vector<uint8_t> bits_to_bytes(const std::vector<int> &bits, size_t num_bytes)
{
    std::vector<uint8_t> out(num_bytes, 0);
    for (size_t c = 0; c < num_bytes; c++)
    {
        uint8_t val = 0;
        for (int b = 0; b < 8; b++)
        {
            size_t idx = c * 8 + (size_t)b;
            val = (uint8_t)((val << 1) | ((idx < bits.size() && bits[idx]) ? 1 : 0));
        }
        out[c] = val;
    }
    return out;
}

std::vector<uint8_t> pack_transfer_stream(const std::string &name,
                                          const std::vector<uint8_t> &payload,
                                          uint8_t &transfer_id_out)
{
    std::string base_name = name.empty() ? "" : std::filesystem::path(name).filename().string();
    if (base_name.size() > 255)
        base_name.resize(255);

    uint32_t plen = (uint32_t)payload.size();
    std::vector<uint8_t> stream;
    stream.reserve(1 + base_name.size() + 4 + payload.size());
    stream.push_back((uint8_t)base_name.size());
    stream.insert(stream.end(), base_name.begin(), base_name.end());
    stream.push_back((uint8_t)(plen & 0xFF));
    stream.push_back((uint8_t)((plen >> 8) & 0xFF));
    stream.push_back((uint8_t)((plen >> 16) & 0xFF));
    stream.push_back((uint8_t)((plen >> 24) & 0xFF));
    stream.insert(stream.end(), payload.begin(), payload.end());

    uint16_t h = crc16_ccitt(stream.data(), stream.size());
    transfer_id_out = (uint8_t)(((h ^ (h >> 6)) & 0x3E) | 0x01); // 6 бит (ненулевой хеш)
    return stream;
}

std::vector<uint8_t> build_chunk_frame(PacketType type,
                                       uint8_t transfer_id,
                                       uint16_t chunk_idx,
                                       uint16_t total_chunks,
                                       const uint8_t *data,
                                       uint8_t chunk_len)
{
    std::vector<uint8_t> frame;
    frame.reserve(9 + chunk_len);
    frame.push_back(0xA5);
    frame.push_back((uint8_t)(((transfer_id & 0x3F) << 2) | ((uint8_t)type & 0x03)));
    frame.push_back((uint8_t)(chunk_idx & 0xFF));
    frame.push_back((uint8_t)((chunk_idx >> 8) & 0xFF));
    frame.push_back((uint8_t)(total_chunks & 0xFF));
    frame.push_back((uint8_t)((total_chunks >> 8) & 0xFF));
    frame.push_back(chunk_len);
    frame.insert(frame.end(), data, data + chunk_len);

    uint16_t crc = crc16_ccitt(frame.data(), frame.size());
    frame.push_back((uint8_t)(crc & 0xFF));
    frame.push_back((uint8_t)((crc >> 8) & 0xFF));
    return frame;
}

std::string expand_user_path(const std::string &p)
{
    if (!p.empty() && p[0] == '~' && (p.size() == 1 || p[1] == '/'))
    {
        const char *home = std::getenv("HOME");
        if (home)
            return std::string(home) + p.substr(1);
    }
    return p;
}

bool decode_image_rgba(const std::vector<uint8_t> &bytes,
                       std::vector<uint8_t> &rgba_out,
                       int &w_out,
                       int &h_out)
{
    rgba_out.clear();
    w_out = 0;
    h_out = 0;

#ifdef HAS_LIBPNG
    if (bytes.size() >= 8 && png_sig_cmp(bytes.data(), 0, 8) == 0)
    {
        png_structp png_ptr = png_create_read_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
        if (!png_ptr)
            return false;
        png_infop info_ptr = png_create_info_struct(png_ptr);
        if (!info_ptr)
        {
            png_destroy_read_struct(&png_ptr, nullptr, nullptr);
            return false;
        }
        if (setjmp(png_jmpbuf(png_ptr)))
        {
            png_destroy_read_struct(&png_ptr, &info_ptr, nullptr);
            return false;
        }

        struct MemReader {
            const uint8_t *data;
            size_t size;
            size_t offset;
        } reader{bytes.data(), bytes.size(), 0};

        png_set_read_fn(png_ptr, &reader, [](png_structp p, png_bytep out, size_t len) {
            auto *r = static_cast<MemReader *>(png_get_io_ptr(p));
            if (r->offset + len > r->size)
                png_error(p, "EOF");
            std::memcpy(out, r->data + r->offset, len);
            r->offset += len;
        });

        png_read_info(png_ptr, info_ptr);
        png_uint_32 w = png_get_image_width(png_ptr, info_ptr);
        png_uint_32 h = png_get_image_height(png_ptr, info_ptr);
        png_byte color_type = png_get_color_type(png_ptr, info_ptr);
        png_byte bit_depth = png_get_bit_depth(png_ptr, info_ptr);

        if (bit_depth == 16)
            png_set_strip_16(png_ptr);
        if (color_type == PNG_COLOR_TYPE_PALETTE)
            png_set_palette_to_rgb(png_ptr);
        if (color_type == PNG_COLOR_TYPE_GRAY && bit_depth < 8)
            png_set_expand_gray_1_2_4_to_8(png_ptr);
        if (png_get_valid(png_ptr, info_ptr, PNG_INFO_tRNS))
            png_set_tRNS_to_alpha(png_ptr);
        if (color_type == PNG_COLOR_TYPE_RGB || color_type == PNG_COLOR_TYPE_GRAY || color_type == PNG_COLOR_TYPE_PALETTE)
            png_set_filler(png_ptr, 0xFF, PNG_FILLER_AFTER);
        if (color_type == PNG_COLOR_TYPE_GRAY || color_type == PNG_COLOR_TYPE_GRAY_ALPHA)
            png_set_gray_to_rgb(png_ptr);

        png_read_update_info(png_ptr, info_ptr);
        rgba_out.resize((size_t)w * (size_t)h * 4);
        std::vector<png_bytep> rows(h);
        for (png_uint_32 y = 0; y < h; y++)
            rows[y] = rgba_out.data() + (size_t)y * (size_t)w * 4;

        png_read_image(png_ptr, rows.data());
        png_destroy_read_struct(&png_ptr, &info_ptr, nullptr);
        w_out = (int)w;
        h_out = (int)h;
        return (w > 0 && h > 0);
    }
#endif

#ifdef HAS_LIBJPEG
    if (bytes.size() >= 3 && bytes[0] == 0xFF && bytes[1] == 0xD8 && bytes[2] == 0xFF)
    {
        struct jpeg_decompress_struct cinfo;
        struct jpeg_error_mgr jerr;
        cinfo.err = jpeg_std_error(&jerr);
        jpeg_create_decompress(&cinfo);
        jpeg_mem_src(&cinfo, bytes.data(), (unsigned long)bytes.size());
        if (jpeg_read_header(&cinfo, TRUE) != JPEG_HEADER_OK)
        {
            jpeg_destroy_decompress(&cinfo);
            return false;
        }
        cinfo.out_color_space = JCS_RGB;
        jpeg_start_decompress(&cinfo);
        int w = (int)cinfo.output_width;
        int h = (int)cinfo.output_height;
        rgba_out.resize((size_t)w * (size_t)h * 4);
        std::vector<uint8_t> row((size_t)w * 3);
        while (cinfo.output_scanline < cinfo.output_height)
        {
            uint8_t *rp = row.data();
            int y = (int)cinfo.output_scanline;
            jpeg_read_scanlines(&cinfo, &rp, 1);
            for (int x = 0; x < w; x++)
            {
                size_t dst = ((size_t)y * (size_t)w + (size_t)x) * 4;
                rgba_out[dst + 0] = row[(size_t)x * 3 + 0];
                rgba_out[dst + 1] = row[(size_t)x * 3 + 1];
                rgba_out[dst + 2] = row[(size_t)x * 3 + 2];
                rgba_out[dst + 3] = 255;
            }
        }
        jpeg_finish_decompress(&cinfo);
        jpeg_destroy_decompress(&cinfo);
        w_out = w;
        h_out = h;
        return (w > 0 && h > 0);
    }
#endif

    return false;
}

void save_received_file(SharedState &state,
                        PacketType type,
                        const std::string &name,
                        const std::vector<uint8_t> &payload)
{
    std::string out_dir;
    {
        std::lock_guard<std::mutex> lock(state.cfg_mutex);
        out_dir = state.rx_output_dir.empty() ? "received" : state.rx_output_dir;
    }

    std::error_code ec;
    std::filesystem::create_directories(out_dir, ec);

    std::string clean_name = name.empty() ? (type == PacketType::Image ? "rx_image.bin" : "rx_file.bin")
                                          : std::filesystem::path(name).filename().string();
    std::filesystem::path out_path = std::filesystem::path(out_dir) / clean_name;

    std::ofstream ofs(out_path, std::ios::binary | std::ios::trunc);
    if (ofs)
    {
        ofs.write(reinterpret_cast<const char *>(payload.data()), (std::streamsize)payload.size());
        ofs.close();

        std::vector<uint8_t> rgba;
        int img_w = 0, img_h = 0;
        bool is_img = decode_image_rgba(payload, rgba, img_w, img_h);

        std::string preview;
        if (!is_img && !payload.empty())
        {
            size_t n = std::min<size_t>(payload.size(), 400);
            bool printable = true;
            for (size_t i = 0; i < n; i++)
            {
                uint8_t c = payload[i];
                if (c < 9 || (c > 13 && c < 32))
                {
                    printable = false;
                    break;
                }
            }
            if (printable)
                preview.assign(payload.begin(), payload.begin() + n);
        }

        std::lock_guard<std::mutex> lock(state.rx_data_mutex);
        state.rx_decoded_file_info = (type == PacketType::Image ? "[Изображение] " : "[Файл] ") +
                                     out_path.string() + " (" + std::to_string(payload.size()) + " байт)";
        state.rx_decoded_file_preview = std::move(preview);
        if (is_img)
        {
            state.rx_image_rgba = std::move(rgba);
            state.rx_image_w = img_w;
            state.rx_image_h = img_h;
            state.rx_image_gen++;
        }
    }
}

void on_valid_chunk_received(SharedState &state,
                             PacketType ptype,
                             uint8_t transfer_id,
                             uint16_t chunk_idx,
                             uint16_t total_chunks,
                             const uint8_t *chunk_data,
                             size_t chunk_len)
{
    if (total_chunks == 0 || chunk_idx >= total_chunks)
        return;

    if (!state.rx_has_active_transfer ||
        state.rx_active_transfer_id != transfer_id ||
        state.rx_active_type != (uint8_t)ptype ||
        state.rx_chunk_slots.size() != total_chunks)
    {
        state.rx_has_active_transfer = true;
        state.rx_active_transfer_id = transfer_id;
        state.rx_active_type = (uint8_t)ptype;
        state.rx_transfer_complete = false;
        state.rx_chunk_slots.assign(total_chunks, {});
        state.rx_chunk_got.assign(total_chunks, 0);
        state.rx_chunks_done = 0;
        state.rx_chunks_total = (int)total_chunks;
    }

    if (!state.rx_chunk_got[chunk_idx])
    {
        state.rx_chunk_got[chunk_idx] = 1;
        state.rx_chunk_slots[chunk_idx].assign(chunk_data, chunk_data + chunk_len);
        int done = ++state.rx_chunks_done;

        if (done == (int)total_chunks && !state.rx_transfer_complete)
        {
            state.rx_transfer_complete = true;
            std::vector<uint8_t> full_stream;
            for (const auto &slot : state.rx_chunk_slots)
                full_stream.insert(full_stream.end(), slot.begin(), slot.end());

            if (full_stream.size() < 5)
                return;

            size_t name_len = full_stream[0];
            if (full_stream.size() < 1 + name_len + 4)
                return;

            std::string pkt_name(full_stream.begin() + 1, full_stream.begin() + 1 + name_len);
            size_t loff = 1 + name_len;
            uint32_t plen = (uint32_t)full_stream[loff] |
                            ((uint32_t)full_stream[loff + 1] << 8) |
                            ((uint32_t)full_stream[loff + 2] << 16) |
                            ((uint32_t)full_stream[loff + 3] << 24);

            if (full_stream.size() < loff + 4 + (size_t)plen)
                return;

            std::vector<uint8_t> payload(full_stream.begin() + loff + 4,
                                         full_stream.begin() + loff + 4 + (size_t)plen);

            state.rx_packet_count++;
            if (ptype == PacketType::Text)
            {
                std::lock_guard<std::mutex> lock(state.rx_data_mutex);
                state.rx_decoded_text.assign(payload.begin(), payload.end());
            }
            else
            {
                save_received_file(state, ptype, pkt_name, payload);
            }
        }
    }
}

void demodulate_window_syms(const std::vector<Complex> &mf,
                            size_t pos0,
                            int sps,
                            size_t start_sym,
                            size_t sym_count,
                            double phi0,
                            double dphi,
                            int use_qpsk,
                            std::vector<int> &bits_out)
{
    bits_out.clear();
    bits_out.reserve(sym_count * (use_qpsk ? 2 : 1));
    double track_phi = 0.0;

    for (size_t k = 0; k < sym_count; k++)
    {
        size_t idx = pos0 + (size_t)(sps - 1) + (start_sym + k) * (size_t)sps;
        double total_phi = phi0 + dphi * (double)(idx - pos0) + track_phi;
        Complex s = mf[idx] * std::exp(Complex(0.0, -total_phi));

        double re = s.real();
        double im = s.imag();
        double mag = std::abs(s);

        if (use_qpsk)
        {
            bits_out.push_back(re >= 0.0 ? 1 : 0);
            bits_out.push_back(im >= 0.0 ? 1 : 0);
            if (mag > 1e-6)
            {
                Complex ideal(re >= 0.0 ? 0.70710678 : -0.70710678,
                              im >= 0.0 ? 0.70710678 : -0.70710678);
                double err = std::arg(s * std::conj(ideal));
                track_phi += 0.06 * err;
            }
        }
        else
        {
            bits_out.push_back(re >= 0.0 ? 1 : 0);
            if (mag > 1e-6)
            {
                Complex ideal(re >= 0.0 ? 1.0 : -1.0, 0.0);
                double err = std::arg(s * std::conj(ideal));
                track_phi += 0.06 * err;
            }
        }
    }
}

std::vector<double> build_barker_pattern(int sps, int copies);

void decode_chunks_from_window(SharedState &state,
                               const std::vector<Complex> &rx,
                               int sps,
                               int use_qpsk)
{
    if (rx.empty() || sps < 2)
        return;

    std::vector<Complex> window;
    window.reserve(state.rx_prev_window.size() + rx.size());
    window.insert(window.end(), state.rx_prev_window.begin(), state.rx_prev_window.end());
    window.insert(window.end(), rx.begin(), rx.end());

    const size_t keep_overlap = 4200;
    if (window.size() > keep_overlap)
        state.rx_prev_window.assign(window.end() - keep_overlap, window.end());
    else
        state.rx_prev_window = window;

    std::vector<Complex> mf;
    {
        size_t n_samples = window.size();
        mf.assign(n_samples, Complex(0.0, 0.0));
        Complex acc(0.0, 0.0);
        for (size_t n = 0; n < n_samples; n++)
        {
            acc += window[n];
            if (n >= (size_t)sps)
                acc -= window[n - (size_t)sps];
            mf[n] = acc / (double)sps;
        }
    }

    int copies = (state.preamble_mode.load() == 0) ? 2 : 1;
    size_t pre_syms = BARKER13.size() * (size_t)copies;
    size_t pat_len = pre_syms * (size_t)sps;
    size_t syms_per_byte = use_qpsk ? 4 : 8;
    size_t min_total_syms = pre_syms + 9 * syms_per_byte;
    size_t min_samples = (size_t)(sps - 1) + (min_total_syms - 1) * (size_t)sps + 1;

    if (mf.size() < min_samples)
        return;

    std::vector<double> pat = build_barker_pattern(sps, copies);
    std::vector<double> diff_w(pre_syms, 0.0);
    for (size_t m = 1; m < pre_syms; m++)
        diff_w[m] = (double)(BARKER13[m % BARKER13.size()] * BARKER13[(m - 1) % BARKER13.size()]);

    auto eval_preamble_score = [&](size_t idx, Complex &dsum_out) -> double {
        dsum_out = Complex(0.0, 0.0);
        double d_norm_sum = 0.0;
        double e_sum = 0.0;
        size_t base = idx + (size_t)(sps - 1);
        Complex prev_s = mf[base];
        e_sum += std::norm(prev_s);
        for (size_t m = 1; m < pre_syms; m++)
        {
            Complex cur_s = mf[base + m * (size_t)sps];
            e_sum += std::norm(cur_s);
            Complex d = cur_s * std::conj(prev_s);
            dsum_out += d * diff_w[m];
            d_norm_sum += std::norm(d);
            prev_s = cur_s;
        }
        if (e_sum < 1e-3)
            return 0.0;
        double denom = std::sqrt(d_norm_sum * (double)(pre_syms - 1)) + 1e-9;
        return std::abs(dsum_out) / denom;
    };

    size_t search_limit = mf.size() - min_samples;
    for (size_t i = 0; i <= search_limit; i++)
    {
        Complex dsum;
        double score = eval_preamble_score(i, dsum);
        if (score < 0.56)
            continue;

        // Находим локальный максимум корреляции в окрестности одного символа
        size_t best_i = i;
        double best_sc = score;
        Complex best_dsum = dsum;
        size_t look_ahead = std::min(search_limit, i + (size_t)sps);
        for (size_t j = i + 1; j <= look_ahead; j++)
        {
            Complex ds;
            double sc = eval_preamble_score(j, ds);
            if (sc > best_sc)
            {
                best_sc = sc;
                best_i = j;
                best_dsum = ds;
            }
        }

        // Шаг 1: Грубая оценка CFO с шагом 1 отсчёт (диапазон до +-500 кГц без заворота)
        double dphi = 0.0;
        if (best_i + pat_len <= mf.size())
        {
            Complex step1(0.0, 0.0);
            for (size_t k = (size_t)sps; k < pat_len; k++)
                step1 += mf[best_i + k] * std::conj(mf[best_i + k - 1]) * (pat[k] * pat[k - 1]);
            if (std::abs(step1) > 1e-9)
                dphi = std::arg(step1);
        }

        // Шаг 2: Уточнение по символьным пикам преамбулы (шаг sps, +-50 кГц вокруг грубой оценки)
        {
            Complex sym_fine(0.0, 0.0);
            size_t base = best_i + (size_t)(sps - 1);
            Complex prev_c = mf[base] * std::exp(Complex(0.0, -dphi * (double)(sps - 1)));
            for (size_t m = 1; m < pre_syms; m++)
            {
                size_t off = (size_t)(sps - 1) + m * (size_t)sps;
                Complex cur_c = mf[best_i + off] * std::exp(Complex(0.0, -dphi * (double)off));
                sym_fine += (cur_c * std::conj(prev_c)) * diff_w[m];
                prev_c = cur_c;
            }
            if (std::abs(sym_fine) > 1e-9)
                dphi += std::arg(sym_fine) / (double)sps;
        }

        // Шаг 3: Точное уточнение между двумя копиями Баркера-13 (шаг 13*sps)
        if (copies == 2)
        {
            Complex fine(0.0, 0.0);
            size_t lag = BARKER13.size() * (size_t)sps;
            for (size_t m = 0; m < BARKER13.size(); m++)
            {
                size_t idx1 = best_i + (size_t)(sps - 1) + m * (size_t)sps;
                size_t idx2 = idx1 + lag;
                Complex c1 = mf[idx1] * std::exp(Complex(0.0, -dphi * (double)(idx1 - best_i)));
                Complex c2 = mf[idx2] * std::exp(Complex(0.0, -dphi * (double)(idx2 - best_i)));
                fine += c2 * std::conj(c1);
            }
            if (std::abs(fine) > 1e-9)
                dphi += std::arg(fine) / (double)lag;
        }

        bool decoded_ok = false;
        size_t consumed_end = best_i + (size_t)sps;
        const int offsets[3] = {0, -1, 1};

        for (int dt : offsets)
        {
            long long cand = (long long)best_i + dt;
            if (cand < 0)
                continue;
            size_t pos0 = (size_t)cand;
            if (pos0 > search_limit)
                continue;

            Complex ph_corr(0.0, 0.0);
            for (size_t m = 0; m < pre_syms; m++)
            {
                size_t idx = pos0 + (size_t)(sps - 1) + m * (size_t)sps;
                Complex s = mf[idx] * std::exp(Complex(0.0, -dphi * (double)(idx - pos0)));
                ph_corr += s * (double)BARKER13[m % BARKER13.size()];
            }
            double phi0 = std::arg(ph_corr);

            std::vector<int> hdr_bits;
            demodulate_window_syms(mf, pos0, sps, pre_syms, 7 * syms_per_byte, phi0, dphi, use_qpsk, hdr_bits);
            std::vector<uint8_t> hdr = bits_to_bytes(hdr_bits, 7);

            if (hdr[0] != 0xA5)
                continue;

            uint8_t ptype = hdr[1] & 0x03;
            uint8_t transfer_id = (hdr[1] >> 2) & 0x3F;
            uint16_t chunk_idx = (uint16_t)hdr[2] | ((uint16_t)hdr[3] << 8);
            uint16_t total_chunks = (uint16_t)hdr[4] | ((uint16_t)hdr[5] << 8);
            uint8_t chunk_len = hdr[6];

            if (ptype > 2 || total_chunks == 0 || chunk_idx >= total_chunks || chunk_len == 0 || chunk_len > 240)
                continue;

            size_t total_bytes = 7 + (size_t)chunk_len + 2;
            size_t total_syms = pre_syms + total_bytes * syms_per_byte;
            size_t last_idx = pos0 + (size_t)(sps - 1) + (total_syms - 1) * (size_t)sps;
            if (last_idx >= mf.size())
                continue; // Полный чанк попадёт в следующее скользящее окно

            std::vector<int> pkt_bits;
            demodulate_window_syms(mf, pos0, sps, pre_syms, total_bytes * syms_per_byte, phi0, dphi, use_qpsk, pkt_bits);
            std::vector<uint8_t> pkt = bits_to_bytes(pkt_bits, total_bytes);

            uint16_t rx_crc = (uint16_t)pkt[total_bytes - 2] | ((uint16_t)pkt[total_bytes - 1] << 8);
            uint16_t calc_crc = crc16_ccitt(pkt.data(), total_bytes - 2);
            if (rx_crc != calc_crc)
            {
                if (dt == 0)
                    state.rx_crc_errors++;
                continue;
            }

            on_valid_chunk_received(state, (PacketType)ptype, transfer_id, chunk_idx, total_chunks,
                                    pkt.data() + 7, chunk_len);
            decoded_ok = true;
            consumed_end = last_idx;
            break;
        }

        if (decoded_ok)
            i = consumed_end;
        else
            i = best_i + (size_t)(sps / 2);
    }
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
        size_t k_start = (n >= len_h) ? (n - len_h + 1) : 0;
        size_t k_end   = std::min(n, len_x - 1);
        for (size_t k = k_start; k <= k_end; k++)
            acc += x[k] * h[n - k];
        y[n] = acc;
    }
}

std::vector<Complex> apply_matched_filter(const std::vector<Complex> &rx, int sps, std::vector<Complex> *tail = nullptr)
{
    size_t n_samples = rx.size();
    std::vector<Complex> filt(n_samples, Complex(0.0, 0.0));
    Complex acc(0.0, 0.0);
    size_t tail_len = (tail && tail->size() == (size_t)(sps - 1)) ? tail->size() : 0;
    if (tail_len > 0)
    {
        for (const auto &v : *tail)
            acc += v;
    }

    for (size_t n = 0; n < n_samples; n++)
    {
        acc += rx[n];
        if (n >= (size_t)sps)
            acc -= rx[n - sps];
        else if (tail_len > 0 && n + tail_len >= (size_t)(sps - 1))
        {
            // Вычитаем самый старый отсчёт из хвоста предыдущего блока
            size_t tail_idx = n;
            if (n > 0 && tail_idx - 1 < tail_len)
                acc -= (*tail)[tail_idx - 1];
        }
        filt[n] = acc / (double)sps;
    }

    if (tail)
    {
        size_t keep = (size_t)std::max(0, sps - 1);
        tail->clear();
        if (keep > 0 && n_samples >= keep)
            tail->assign(rx.end() - keep, rx.end());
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
        found_preamble = (score > 0.45 && pre_idx + pat_len <= N);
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

    double max_pwr = 0.0;
    for (const auto &s : filt)
        max_pwr = std::max(max_pwr, std::norm(s));
    double pwr_thresh = std::max(1e-6, 0.05 * max_pwr);

    const double two_pi = 2.0 * M_PI;
    for (size_t i = 0; i < filt.size(); i++)
    {
        Complex sample = filt[i] * std::exp(Complex(0.0, -phase));
        filt[i] = sample;

        double re = sample.real();
        double im = sample.imag();
        double pwr = re * re + im * im;
        if (pwr < pwr_thresh)
            continue;

        double error = 0.0;
        if (use_qpsk)
        {
            error = -(re * im * (re * re - im * im)) / (pwr * pwr + 1e-9);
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

std::vector<std::vector<int16_t>> build_tx_chunks(PacketType type,
                                                  const std::string &name,
                                                  const std::vector<uint8_t> &payload,
                                                  int use_qpsk,
                                                  int sps,
                                                  int amplitude,
                                                  int preamble_mode,
                                                  size_t max_chunk_samples)
{
    std::vector<std::vector<int16_t>> chunks;
    if ((payload.empty() && name.empty()) || sps < 2)
        return chunks;

    uint8_t transfer_id = 1;
    std::vector<uint8_t> stream = pack_transfer_stream(name, payload, transfer_id);

    int copies = (preamble_mode == 0) ? 2 : 1;
    size_t pre_syms = BARKER13.size() * (size_t)copies;
    size_t syms_per_byte = use_qpsk ? 4 : 8;
    const size_t overhead_bytes = 9;

    size_t avail_syms = (max_chunk_samples > (size_t)(3 * sps))
                            ? ((max_chunk_samples - (size_t)(2 * sps)) / (size_t)sps)
                            : (pre_syms + (overhead_bytes + 4) * syms_per_byte);
    size_t avail_data_syms = (avail_syms > pre_syms + (overhead_bytes + 4) * syms_per_byte)
                                 ? (avail_syms - pre_syms)
                                 : ((overhead_bytes + 4) * syms_per_byte);
    size_t max_frame_bytes = avail_data_syms / syms_per_byte;
    size_t max_chunk_data = std::clamp<size_t>(
        max_frame_bytes > overhead_bytes ? (max_frame_bytes - overhead_bytes) : 4, 4, 240);

    size_t total_chunks_sz = (stream.size() + max_chunk_data - 1) / max_chunk_data;
    if (total_chunks_sz == 0 || total_chunks_sz > 65535)
        return chunks;

    uint16_t total_chunks = (uint16_t)total_chunks_sz;
    chunks.reserve(total_chunks);
    std::vector<double> h(sps, 1.0);

    for (uint16_t c = 0; c < total_chunks; c++)
    {
        size_t off = (size_t)c * max_chunk_data;
        uint8_t clen = (uint8_t)std::min(max_chunk_data, stream.size() - off);

        std::vector<uint8_t> frame = build_chunk_frame(type, transfer_id, c, total_chunks, stream.data() + off, clen);
        std::vector<int> bits;
        bytes_to_bits(frame, bits);

        std::vector<Complex> symbols;
        append_barker_preamble(symbols, copies);
        if (use_qpsk)
            modulate_qpsk(bits, symbols);
        else
            modulate_bpsk(bits, symbols);

        std::vector<Complex> up;
        upsample(symbols, sps, up);

        std::vector<Complex> y;
        convolve(up, h, y);

        std::vector<int16_t> sig(2 * y.size(), 0);
        for (size_t i = 0; i < y.size(); i++)
        {
            sig[2 * i]     = (int16_t)(amplitude * y[i].real());
            sig[2 * i + 1] = (int16_t)(amplitude * y[i].imag());
        }
        chunks.push_back(std::move(sig));
    }

    return chunks;
}

std::vector<std::vector<int16_t>> build_tx_chunks_from_file(PacketType type,
                                                            const std::string &file_path,
                                                            int use_qpsk,
                                                            int sps,
                                                            int amplitude,
                                                            int preamble_mode,
                                                            size_t max_chunk_samples)
{
    std::string expanded = expand_user_path(file_path);
    std::ifstream ifs(expanded, std::ios::binary);
    if (!ifs)
        return {};
    std::vector<uint8_t> data((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    return build_tx_chunks(type, expanded, data, use_qpsk, sps, amplitude, preamble_mode, max_chunk_samples);
}

std::vector<int16_t> build_tx_packet(PacketType type,
                                     const std::string &name,
                                     const std::vector<uint8_t> &payload,
                                     int use_qpsk,
                                     int sps,
                                     int gap_symbols,
                                     int amplitude,
                                     int preamble_mode,
                                     size_t &msg_len_out)
{
    auto chunks = build_tx_chunks(type, name, payload, use_qpsk, sps, amplitude, preamble_mode, 1880);
    if (chunks.empty())
    {
        msg_len_out = 0;
        return std::vector<int16_t>(2 * sps, 0);
    }

    size_t gap = (size_t)std::max(4, gap_symbols) * (size_t)sps;
    std::vector<int16_t> out;
    for (const auto &ch : chunks)
    {
        out.insert(out.end(), ch.begin(), ch.end());
        out.insert(out.end(), 2 * gap, 0);
    }
    msg_len_out = out.size() / 2;
    return out;
}

std::vector<int16_t> build_tx_from_file(PacketType type,
                                        const std::string &file_path,
                                        int use_qpsk,
                                        int sps,
                                        int gap_symbols,
                                        int amplitude,
                                        int preamble_mode,
                                        size_t &msg_len_out)
{
    std::string expanded = expand_user_path(file_path);
    std::ifstream ifs(expanded, std::ios::binary);
    if (!ifs)
    {
        msg_len_out = 0;
        return std::vector<int16_t>(2 * sps, 0);
    }
    std::vector<uint8_t> data((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    return build_tx_packet(type, expanded, data, use_qpsk, sps, gap_symbols, amplitude, preamble_mode, msg_len_out);
}

std::vector<int16_t> build_tx_signal(const std::string &msg,
                                     int use_qpsk,
                                     int sps,
                                     int gap_symbols,
                                     int amplitude,
                                     int preamble_mode,
                                     size_t &msg_len_out)
{
    std::vector<uint8_t> payload(msg.begin(), msg.end());
    return build_tx_packet(PacketType::Text, "", payload, use_qpsk, sps, gap_symbols, amplitude, preamble_mode, msg_len_out);
}

void reset_rx_decoder(SharedState &state)
{
    state.rx_sym_buf.clear();
    state.rx_mf_tail.clear();
    state.rx_prev_window.clear();
    state.rx_sample_pos = 0;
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
                         bool replace_constellation,
                         bool update_plots)
{
    if (num_samples == 0 || sps < 2)
        return;

    // 1. Входной комплексный буфер + оценка пика + удаление аппаратной постоянной составляющей (Zero-IF DC offset)
    std::vector<Complex> rx(num_samples);
    int local_peak = 0;
    Complex rot(0.0, 0.0);
    Complex dc_acc(0.0, 0.0);

    for (size_t i = 0; i < num_samples; i++)
    {
        int16_t vi = rx_buffer[2 * i];
        int16_t vq = rx_buffer[2 * i + 1];
        if (std::abs((int)vi) > local_peak) local_peak = std::abs((int)vi);
        if (std::abs((int)vq) > local_peak) local_peak = std::abs((int)vq);
        rx[i] = Complex((double)vi, (double)vq);
        dc_acc += rx[i];
    }

    Complex dc_mean = dc_acc / (double)num_samples;
    for (size_t i = 0; i < num_samples; i++)
    {
        rx[i] -= dc_mean;
        if (i > 0)
            rot += rx[i] * std::conj(rx[i - 1]);
    }

    double cfo_rad = (num_samples > 1 && std::abs(rot) > 0.0) ? std::arg(rot) : 0.0;
    if (replace_constellation)
    {
        state.rx_peak = local_peak;
        state.cfo_khz = cfo_rad * SAMPLE_RATE / (2.0 * M_PI) / 1e3;
    }

    if (replace_constellation)
        reset_rx_decoder(state);

    // 2. Согласованный фильтр: скользящее среднее длины sps
    std::vector<Complex> filt = apply_matched_filter(rx, sps, &state.rx_mf_tail);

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

    double mean_pwr = 0.0;
    for (size_t i = 0; i < num_samples; i++)
        mean_pwr += std::norm(rx[i]);
    mean_pwr /= (double)num_samples;

    int num_symbols = (int)(num_samples / sps) - 1;
    int best_phase = state.strobe_phase.load() % sps;
    if (local_peak > 50 && mean_pwr > 0.15 * (double)local_peak * (double)local_peak &&
        state.rx_sym_buf.size() <= 100)
        best_phase = find_best_strobe_phase(state, s_curve, sps, num_symbols);

    // 5. Самосинхронизирующееся почанковое декодирование End2end по скользящему окну
    decode_chunks_from_window(state, rx, sps, state.use_qpsk.load());

    if (update_plots)
    {
        update_constellation_and_plots(state, filt_i, filt_q, phases, s_curve,
                                       has_cfo_est, cfo_est_hz,
                                       sps, best_phase, replace_constellation);
    }
}