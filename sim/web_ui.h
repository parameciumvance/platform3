#pragma once
#include <string>

struct Config;
// 在 127.0.0.1 開一個小網頁伺服器，直到按 Ctrl+C
int runWebUi(const Config& cfg, int port, const std::string& project_dir);
