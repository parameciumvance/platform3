// 鎖步模式的控制行程：只有控制程式，沒有任何模擬的程式碼。
// 由 platform3_sim 的 --split 自動啟動，不用自己執行。
//
// 這裡沒有時鐘。模擬器叫一次就做一次 tick()，做完才輪到模擬時間往前走，
// 所以停在中斷點時整個世界也停住。
#include <cstdio>

#include "../link/sim_link.h"

int main(int argc, char** argv) {
  static SimLink sim;
  std::string err = "這個程式由 platform3_sim 的 --split 啟動，不用自己執行";
  if (argc != 2 || !sim.open(argv[1], err)) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 2;
  }
  static Controller ctl(sim, sim.params());
  while (sim.beginTick(ctl)) {
    ctl.tick();
    sim.endTick(ctl);
  }
  return 0;
}
