#pragma once
#include <string>

struct Config;
// 在 127.0.0.1 開一個小網頁伺服器，直到按 Ctrl+C。
// realtime：模擬照真實時間走，控制程式由使用者在另一個行程啟動
int runWebUi(const Config& cfg, int port, const std::string& project_dir, bool realtime);
