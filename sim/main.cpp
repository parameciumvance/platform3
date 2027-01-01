// PC 模擬器。
//   platform3_sim test [情境目錄]              跑完所有情境，列出通過與失敗
//   platform3_sim run <情境.scn> [--csv 檔]    跑一個情境，印出事件
//   platform3_sim ui [--port 8080]            開本機網頁，即時操作與注入故障
//   platform3_sim serve [--port 8080]         同上，但控制程式在另一個行程，照真實時間跑：
//                                             另外執行 platform3_arm --sim <platform.ini>
// 共用選項：
//   --config <platform.ini>
//   --split            控制程式放到另一個行程，和模擬時間鎖步，結果和同一個行程相同（test、run、ui）
//   --ctl <執行檔>      --split 要啟動的控制行程，預設是同目錄的 platform3_ctl
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include "scenario.h"
#include "split_control.h"
#include "web_ui.h"

#ifndef PROJECT_DIR
#define PROJECT_DIR "."
#endif
namespace fs = std::filesystem;

struct Result { bool ok; std::string title, why; int checks; double t; };

static Result play(const std::string& file, Config cfg, const std::string& csv, bool print) {
  Scenario sc;
  std::string err;
  if (!sc.load(file, err)) return {false, file, err, 0, 0};
  for (const auto& [k, v] : sc.sets)
    if (!cfg.set(k, v, err)) return {false, sc.title, err, 0, 0};
  if (err = checkParams(cfg.control); !err.empty()) return {false, sc.title, err, 0, 0};
  Session s(cfg);
  if (!csv.empty() && !s.openCsv(csv)) return {false, sc.title, "無法寫入 " + csv, 0, 0};
  ScenarioPlayer p(sc, s);
  size_t shown = 0;
  auto flush = [&] {
    for (; print && shown < s.log().size(); ++shown)
      std::printf("%9.3f  %s\n", s.log()[shown].t, s.log()[shown].text.c_str());
  };
  ScenarioPlayer::Status st;
  while ((st = p.poll()) == ScenarioPlayer::Running) { s.stepMs(); flush(); }
  flush();
  return {st == ScenarioPlayer::Passed, sc.title, p.why(), p.checks(), s.world.time()};
}

int main(int argc, char** argv) {
#ifdef _WIN32
  std::system("chcp 65001 > nul");
#endif
  std::vector<std::string> args;
  std::string config = PROJECT_DIR "/config/platform.ini", csv, ctl_exe;
  int port = 8080;
  bool split = false;
  for (int i = 1; i < argc; ++i) {
    auto next = [&] { return i + 1 < argc ? argv[++i] : ""; };
    if (!std::strcmp(argv[i], "--config")) config = next();
    else if (!std::strcmp(argv[i], "--csv")) csv = next();
    else if (!std::strcmp(argv[i], "--port")) port = std::atoi(next());
    else if (!std::strcmp(argv[i], "--split")) split = true;
    else if (!std::strcmp(argv[i], "--ctl")) { ctl_exe = next(); split = true; }
    else args.emplace_back(argv[i]);
  }
  const std::string mode = args.empty() ? "" : args[0];
  Config cfg;
  std::string err;
  if (!cfg.load(config, err) || !(err = checkParams(cfg.control)).empty()) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 2;
  }
  if (split) {
    if (mode == "serve") { std::fprintf(stderr, "serve 的控制程式要自己啟動，不能和 --split 一起用\n"); return 2; }
    if (!findControlExe(ctl_exe, err)) { std::fprintf(stderr, "%s\n", err.c_str()); return 2; }
    cfg.ctl_exe = ctl_exe;
  }

  if (mode == "run" && args.size() == 2) {
    const Result r = play(args[1], cfg, csv, true);
    std::printf("%s  %s%s%s\n", r.ok ? "通過" : "失敗", r.title.c_str(), r.ok ? "" : "\n      ", r.why.c_str());
    return r.ok ? 0 : 1;
  }
  if (mode == "test") {
    const std::string dir = args.size() > 1 ? args[1] : PROJECT_DIR "/scenarios";
    std::vector<std::string> files;
    std::error_code ec;
    for (const auto& e : fs::directory_iterator(dir, ec))
      if (e.path().extension() == ".scn") files.push_back(e.path().string());
    if (files.empty()) { std::fprintf(stderr, "%s 裡沒有 .scn 檔\n", dir.c_str()); return 2; }
    std::sort(files.begin(), files.end());
    int bad = 0;
    for (const auto& f : files) {
      const Result r = play(f, cfg, "", false);
      bad += !r.ok;
      std::printf("%s  %-28s %5.1f s  %2d 項  %s\n", r.ok ? "通過" : "失敗", fs::path(f).stem().string().c_str(),
                  r.t, r.checks, r.title.c_str());
      if (!r.ok) std::printf("      %s\n", r.why.c_str());
      std::fflush(stdout);
    }
    std::printf("\n%zu 個情境，%d 個失敗\n", files.size(), bad);
    return bad ? 1 : 0;
  }
  if (mode == "ui" || mode == "serve") return runWebUi(cfg, port, PROJECT_DIR, mode == "serve");

  std::printf("用法：\n"
              "  platform3_sim test [情境目錄]\n"
              "  platform3_sim run <情境.scn> [--csv 檔]\n"
              "  platform3_sim ui [--port 8080]\n"
              "  platform3_sim serve [--port 8080]   控制程式另外啟動：platform3_arm --sim <platform.ini>\n"
              "選項：\n"
              "  --config <platform.ini>\n"
              "  --split                             test、run、ui 的控制程式放到另一個行程，結果不變\n"
              "  --ctl <執行檔>                       指定那個行程的執行檔，預設是同目錄的 platform3_ctl\n"
              "\n控制命令：\n  %s\n\n故障注入：\n%s\n",
              Controller::help(), World::help());
  return mode.empty() ? 0 : 2;
}
