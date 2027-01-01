# 三軸平台控制程式與 PC 模擬器

控制程式只寫一份（`control/`）。在 PC 上接模擬的 FPGA 與機構，在 DE10-Nano 上接真的 FPGA 暫存器。
兩邊透過 `common/fpga_regs.h` 的暫存器表溝通，之後寫 RTL 也以這份為準。

## 開始使用

需要 CMake 3.16 以上和支援 C++17 的編譯器，沒有其他相依套件。
Linux 的 GCC、Clang 和 Windows 的 MinGW 測試過；Visual Studio 的編譯器沒有測過。

```
cmake -S . -B build
cmake --build build
./build/platform3_sim test                                      # 跑完所有情境
./build/platform3_sim ui                                        # 開 http://127.0.0.1:8080 即時操作
./build/platform3_sim run scenarios/02_hit_extend_stop.scn --csv out.csv
./build/unit_tests
```

用 Visual Studio 建置時，執行檔在 `build\Debug\` 底下。

上面這些都只有一個行程：模擬器直接呼叫控制程式的 `tick()`，測試和除錯最簡單。
要把控制程式分出去，見「控制程式放到另一個行程」。

## 目錄

| 目錄 | 內容 |
|---|---|
| `common/fpga_regs.h` | ARM 與 FPGA 的暫存器表，唯一的介面約定 |
| `control/` | 在 ARM 上跑的控制程式：狀態機、歸零、S 曲線、運動學、故障判斷 |
| `target_de10/` | DE10-Nano 的主程式：映射暫存器、1 kHz 即時迴圈。加 `--sim` 可以在 PC 上連到模擬器 |
| `target_pc/` | 鎖步模式的控制行程，由模擬器自動啟動 |
| `link/` | 兩個行程之間的共享記憶體 |
| `sim/` | 模擬端：FPGA、接線、驅動器、機構、安全迴路、情境、網頁 |
| `scenarios/` | 情境腳本，同時是自動測試；`soak/` 是一小時的長時間測試 |
| `config/platform.ini` | `[control]` 是控制程式的設定，`[sim]` 是真實世界的參數 |

## 開發流程

1. 改 `control/`。`tick()` 每 1 ms 執行一次，裡面不能配置記憶體、不能做檔案或網路 I/O。
2. `./build/platform3_sim test` 確認舊的情境都還過。
3. 新功能或新故障先寫一個情境，再寫程式。
4. 要單步除錯就在 VS Code 打開 `.scn` 檔按 F5。模擬時間跟著程式走，停在中斷點時整個世界也停住，不會觸發看門狗。

## 控制程式放到另一個行程

只支援 Linux。兩種模式用的都是同一份 `control/`，差別在誰管時間。

**鎖步**：模擬器每 1 ms 叫控制行程做一次 `tick()`，做完模擬時間才往前。結果和單行程完全相同。

```
./build/platform3_sim test --split        # run、ui 也可以加
```

要用 gdb 停在控制行程裡，先下 `set follow-fork-mode child`。停住時整個模擬世界也停住。

**真實時間**：兩邊各照自己的時鐘跑。控制程式就是板子上那支主程式，可以隨時關掉、當掉、再重開，模擬的平台會照樣反應。

```
sudo ./build/platform3_sim serve                         # 終端機 1，畫面在 http://127.0.0.1:8080
sudo ./build/platform3_arm --sim config/platform.ini     # 終端機 2，可以打命令，也可以用畫面操作
```

- `sudo` 只為了即時排程。不加也能跑，但電腦忙的時候控制程式會被耽擱，出現 `UNDERRUN`。
- 每次結果不保證相同，量到的延遲也是 PC 的，不代表 DE10-Nano。所以不能跑情境，也不放進自動測試。
- 停在中斷點時 FIFO 會用完，FPGA 就自己停機。要單步除錯請用單行程或鎖步。

單行程和鎖步模式裡，`tick()` 在模擬時間中是一瞬間做完的。板子上不是：ARM 做到一半，FPGA 可能已經停機。
這類前後交錯的問題要靠真實時間模式，或 `unit_tests` 裡的「tick() 做到一半被耽擱」才測得到。

## 寫情境

```
title 移動中按急停
set sim.brake_n 1200            # 改參數，要寫在最前面
wait state == DISABLED 2        # 等到成立，最多 2 秒
do enable                       # 控制命令
wait state == IDLE 2
do home
wait state == READY 40
do move 150 0 0                 # 高度 mm、roll 度、pitch 度
wait q1 > 100 5
inject estop on=1               # 注入故障
wait state == FAULT 0.05
sleep 0.2
mark                            # 記下位置，峰值歸零
sleep 2
expect moved1 < 0.05            # 現在就要成立
```

控制命令、所有故障與參數：執行 `./build/platform3_sim` 不加選項。

可以判斷的變數，結尾的數字是第幾軸：

| 變數 | 意思 |
|---|---|
| `state`、`fault`、`fault_axis`、`homed` | 控制程式的狀態。字串用 `==`、`!=`，多個值用 `\|` 隔開 |
| `q1` `v1` | 真實位置 mm、速度 mm/s |
| `moved1` `drop1` | 從上次 `mark` 起移動、往下掉了多少 mm |
| `err1` `peak_err1` | 真實位置減編碼器讀數，目前值、峰值 |
| `fe1` | 命令減編碼器 |
| `contact1` `peak_contact1` | 硬擋塊反力 N，目前值、峰值 |
| `torque1` `brake1` | 扭矩（% 額定）、煞車是否夾住 |
| `enc_rej1` `enc_rev1` `enc_err1` | 濾掉的毛刺、計數反轉、不合法跳變次數 |
| `z` `roll` `pitch` `tilt` `peak_tilt` | 平台的真實姿態 |
| `outputs` `di_rej` `t` | I/O 子板輸出是否打開、輸入濾掉的雜訊次數、時間 |
| `warn_noise` `warn_drift` `warn_pulse` `warn_slip` | 警告是否出現過 |

## 模擬了什麼

- **訊號干擾**：毛刺有自己的時間與寬度，落在哪條線、有沒有蓋過訊號邊緣，都以 10 ns 為單位算過 FPGA 的數位濾波和四倍頻解碼。
  所以改濾波長度，結果會跟著變。`emi` 的 `rate` 和 `width` 可以直接填示波器上量到的值。
- **機構**：平台是剛體，三軸慣量互相耦合；包含重力、轉子慣量、庫倫摩擦、偏心負載。兩端的硬擋塊是彈簧加阻尼。
- **驅動器**：位置與速度迴路、扭矩上限、位置偏差與過負載警報、煞車與斷扭矩的時序。
- **安全迴路**：延時型安全繼電器先夾煞車、再斷扭矩，不經過 FPGA。煞車夾緊和放開都有延遲。
- **控制器**：ARM 與 FPGA 時脈不同源、ARM 卡住或當掉、FPGA 沒載入時腳位飄高。
- **感測器**：接點彈跳、遲滯、黏住、斷線、移位。

## 沒有模擬的

- 缸保持垂直，忽略上端點的水平位移。傾角大或機構不同時，改 `control/kinematics.cpp` 和 `sim/plant.cpp`。
- 螺桿背隙、結構撓曲、溫度，以及驅動器的電流迴路細節。
- 干擾如何耦合進線路。模擬從「接收端看到的毛刺」開始，不能用來評估配線或接地好不好。
- FPGA 是行為模型，不是 RTL。`DIR_SETUP_CK` 只有暫存器，沒有檢查時序。

馬達、慣量、擋塊剛性等 `[sim]` 參數目前都是一般 750 W 等級的假設值，要用實機數據校正過，力量和停止距離的數字才能拿來做設計。

## 搬到 DE10-Nano

```
sudo apt install g++-arm-linux-gnueabihf
cmake -S . -B build-arm -DCMAKE_TOOLCHAIN_FILE=cmake/arm-linux-gnueabihf.cmake -DTARGET_DE10=ON
cmake --build build-arm
scp build-arm/platform3_arm config/platform.ini root@<板子的 IP>:
ssh -t root@<板子的 IP> ./platform3_arm platform.ini
```

- 需要照 `common/fpga_regs.h` 實作的 FPGA 設計，掛在 lightweight HPS-to-FPGA bridge。
- 需要 PREEMPT_RT 核心。執行中輸入 `status` 可以看每次喚醒最多晚了多少、`tick()` 最久跑多久。
- 板子上的 C 函式庫比交叉編譯器舊時會無法執行，改成在板子上直接編譯，或在 `target_link_libraries` 加 `-static`。

## 換成你的平台

改 `config/platform.ini`：

- `[control]`：缸的位置 `x1_mm`…`y3_mm`、`lead_mm`、`counts_per_rev`、軟體極限、`v_max`／`a_max`／`j_max`、`home_z_mm`。前三項 `[sim]` 會自動沿用。
- `[sim]`：行程、極限開關與原點感測器位置、`mass_kg`、`ixx`／`iyy`、馬達扭矩、煞車夾持力。

設定互相矛盾時程式會拒絕啟動並說明原因。
