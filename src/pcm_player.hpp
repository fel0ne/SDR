#pragma once

#include "app_state.hpp"

#include <string>

bool load_pcm_file(SharedState &state, const std::string &path);
void run_file_player_step(SharedState &state);
