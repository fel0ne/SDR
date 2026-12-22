#pragma once

#include "app_state.hpp"

#include <GLFW/glfw3.h>
#include <string>
#include <vector>

struct GuiContext {
    GLFWwindow *window = nullptr;
    SharedState *state = nullptr;

    char uri_input[128]      = "ip:192.168.2.1";
    char msg_input[256]      = "Hello from TX";
    char tx_file_input[512]  = "";
    char pcm_path_input[512] = "../recorded_data/QPSK/rx_recv.pcm";

    std::vector<double> local_i;
    std::vector<double> local_q;
    std::vector<double> local_wi;
    std::vector<double> local_wq;
    std::vector<double> local_g_phases;
    std::vector<double> local_g_errors;
    std::vector<double> local_cfo_freq;
    std::vector<double> local_tl_ms;
    std::vector<double> local_tl_env;

    unsigned int rx_tex_id = 0;
    int rx_tex_w = 0;
    int rx_tex_h = 0;
    uint64_t rx_tex_gen = 0;
};

bool init_gui(GuiContext &ctx, SharedState &state, const std::string &init_uri, const std::string &init_msg);
void render_gui_frame(GuiContext &ctx, SharedState &state);
void shutdown_gui(GuiContext &ctx);
