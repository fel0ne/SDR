// Передача BPSK / QPSK сообщения между двумя Adalm Pluto по эфиру + воспроизведение из .pcm с таймлайном.
// Многопоточная версия с графическим интерфейсом (ImGui + ImPlot), синхронизацией Гарднера и петлёй Костаса.

#include "app_state.hpp"
#include "gui.hpp"
#include "sdr_worker.hpp"

#include <csignal>
#include <cstdlib>
#include <string>
#include <thread>

static SharedState g_state;

static void on_sigint(int sig)
{
    (void)sig;
    g_state.app_running = false;
    g_state.want_connected = false;
    std::signal(SIGINT, SIG_DFL);
}

static void parse_cli_args(int argc, char *argv[], SharedState &state, std::string &init_uri, std::string &init_msg)
{
    std::string init_mode = "tx";
    init_uri = "ip:192.168.2.1";
    init_msg = TX_MODE_MSG;
    bool auto_connect = false;

    if (argc >= 2)
    {
        init_mode = argv[1];
        bool is_tx = (init_mode == "tx");
        state.tx_freq_mhz = is_tx ? TX_MODE_TX_FREQ : RX_MODE_TX_FREQ;
        state.rx_freq_mhz = is_tx ? TX_MODE_RX_FREQ : RX_MODE_RX_FREQ;
        init_msg = is_tx ? TX_MODE_MSG : RX_MODE_MSG;
    }
    if (argc >= 3)
    {
        init_uri = argv[2];
        auto_connect = true;
    }
    if (argc >= 4)
    {
        init_msg = argv[3];
    }

    {
        std::lock_guard<std::mutex> lock(state.cfg_mutex);
        state.mode_tag   = init_mode;
        state.device_uri = init_uri;
        state.tx_message = init_msg;
    }
    state.want_connected = auto_connect;
}

int main(int argc, char *argv[])
{
    std::string init_uri;
    std::string init_msg;
    parse_cli_args(argc, argv, g_state, init_uri, init_msg);

    std::signal(SIGINT, on_sigint);

    GuiContext gui;
    if (!init_gui(gui, g_state, init_uri, init_msg))
        return -1;

    std::thread sdr_thread(sdr_worker, std::ref(g_state));

    while (!glfwWindowShouldClose(gui.window) && g_state.app_running)
    {
        render_gui_frame(gui, g_state);
    }

    g_state.app_running = false;
    g_state.want_connected = false;
    if (sdr_thread.joinable())
        sdr_thread.join();

    shutdown_gui(gui);
    return EXIT_SUCCESS;
}
