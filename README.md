# Dual-Axis Gimbal 雙軸追蹤雲台

讓雙軸步進馬達雲台自動追蹤目標。影像端可選擇 **YOLO 人物偵測**或 **HSV 顏色偵測**，再用 PID 控制兩顆 ZDT 閉環步進馬達；YOLO 版另有網頁監看、鎖定目標、手勢控制與錄影（含聲音）功能。

![雲台結構說明](雲台_標註.png)

**示範影片**（HSV 顏色追蹤）：[2026-12-12 15-33-47_剪輯.mp4](<2026-12-12 15-33-47_剪輯.mp4>)

## 系統架構

```text
┌─ 影像端（擇一執行）──────────────────────────┐
│ UDP_sender_yolopeople_arduCam_v2.py    人物  │──► 網頁監看、鎖定、錄影
│ UDP_sender_yolopeople_gemini2_v2.py    人物  │    http://127.0.0.1:5000
│ UDP_sender_adpative_HSV_arduCam_v2.py  顏色  │    （僅 YOLO 版）
│ UDP_sender_adpative_HSV_gemini2_v2.py  顏色  │
└──────────────────────────────────────────────┘
        │ UDP 127.0.0.1:15005   "status,dx,dy"、"MODE,AUTO / MANUAL / TOGGLE"
        ▼    （I 鍵與目前模式由 UDP 15007 反向通知 YOLO 版）
UDP_PID_ZDT_TILT_RPM.py       PID 計算 + 鍵盤操作
        │ zdt_dual.py（Emm V5 序列協定，115200 bps）
        ▼
ZDT 閉環步進馬達 x2            位址 1 = Tilt（上下），位址 2 = Pan（左右）
```

影像與馬達控制是兩個獨立程式，透過 UDP 溝通，可以分開測試與調整。

## 各程式功能

### 直接執行的程式

| 程式 | 功能 | 相機 | 需要 CUDA |
|---|---|---|---|
| `run.bat` | 啟動 `yolo_cuda128` 環境、檢測函式庫、列出執行指令 | - | - |
| `UDP_sender_yolopeople_arduCam_v2.py` | 用 YOLO26n 偵測並鎖定一個人，送出誤差；以低解析度追蹤、高解析度錄影，提供網頁監看 | Arducam B0495 | 是 |
| `UDP_sender_yolopeople_gemini2_v2.py` | 功能同上，只有相機設定不同 | Orbbec Gemini 2 | 是 |
| `UDP_sender_adpative_HSV_arduCam_v2.py` | 用滑鼠選色，追蹤該顏色的目標，送出誤差 | Arducam B0495 | 否 |
| `UDP_sender_adpative_HSV_gemini2_v2.py` | 功能同上，只有相機設定不同 | Orbbec Gemini 2 | 否 |
| `UDP_PID_ZDT_TILT_RPM.py` | 接收誤差，以速度模式（RPM）控制兩軸；含手動操作與 Tilt 限位 | - | 否 |

### 函式庫（不用直接執行）

| 檔案 | 功能 |
|---|---|
| `zdt_dual.py` | 以單一序列埠控制兩顆 ZDT 馬達 |
| `web_monitor.py` | Flask 網頁：即時影像、追蹤狀態、鎖定、錄影與偵測資訊按鈕 |
| `video_recorder.py` | 背景錄影，存成 30 FPS 的 MP4 |
| `audio_recorder.py` | 麥克風選單、背景錄音，並把聲音合併進 MP4；單獨執行可測試麥克風 |
| `gesture_control.py` | 手勢辨識（MediaPipe）：開始/停止錄影、切換自動追蹤 |

### 影像程式比較

| 項目 | YOLO + Arducam | YOLO + Gemini 2 | HSV + Arducam | HSV + Gemini 2 |
|---|---|---|---|---|
| 相機解析度（YUY2） | 1920x1200 | 1920x1080 | 960x600 | 640x480 |
| 追蹤解析度 | 960x600 | 960x540 | 960x600 | 640x480 |
| 相機 FPS | 50 | 60 | 80 | 60 |
| 追蹤中實測 FPS | 約 43–46 | 約 42–49 | 約 66–73 | 約 57–60 |
| 目標選擇 | 自動鎖定最大的人，或滑鼠點選 | 同左 | 滑鼠拖曳選色 | 滑鼠拖曳選色 |

YOLO 的速度是在 RTX 3050 Laptop GPU 上測得。

### YOLO 版的雙解析度

```text
相機（高解析度）
   ├─ 縮小 → YOLO 偵測 → UDP → 馬達
   │      └→ 影像視窗、網頁
   └─ 原始大小 → 錄影
```

相機在高解析度不穩定時，把 `RECORD_HIGH_RES` 改成 `False`：

| `RECORD_HIGH_RES` | Arducam | Gemini 2 |
|---|---|---|
| `True`（預設） | 擷取與錄影 1920x1200 @50 | 擷取與錄影 1920x1080 @60 |
| `False` | 擷取與錄影 960x600 @80 | 擷取 1280x720 @60，錄影 960x540 |

錄影檔固定為 30 FPS。

## 執行環境

### 硬體

- 相機擇一（USB 3.0）：Arducam B0495 或 Orbbec Gemini 2
- ZDT 閉環步進馬達 x2，Emm V5 協定，位址分別設為 1 和 2
- USB 轉 TTL 模組（例如 CH340）
- 符合馬達規格的電源
- NVIDIA 顯示卡（只有 YOLO 版需要）

### 軟體

| 項目 | 版本 |
|---|---|
| 作業系統 | Windows 11（影像程式使用 DirectShow，只支援 Windows） |
| Python | 3.12 |
| PyTorch | 2.9.1 + CUDA 12.8 |
| Ultralytics | 8.4.175 |

### 安裝

`run.bat` 會啟動 `%USERPROFILE%\envs\yolo_cuda128`，請把虛擬環境建立在這個位置。以下指令在 PowerShell 執行：

```powershell
# 1. Create and activate the virtual environment
py -3.12 -m venv "$env:USERPROFILE\envs\yolo_cuda128"
& "$env:USERPROFILE\envs\yolo_cuda128\Scripts\Activate.ps1"

# 2. Install the CUDA build of PyTorch first, or pip will pick the CPU build
python -m pip install torch==2.9.1 torchvision==0.24.1 --index-url https://download.pytorch.org/whl/cu128

# 3. Install the other packages
python -m pip install -r requirements.txt

# 4. Only if yolo26n.pt is missing: download the YOLO model into this folder
python -c "from ultralytics import YOLO; YOLO('yolo26n.pt')"

# 5. Only if gesture_recognizer.task is missing: download the gesture model (8.4 MB)
Invoke-WebRequest "https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/latest/gesture_recognizer.task" -OutFile gesture_recognizer.task
```

倉庫已附上 `yolo26n.pt` 與 `gesture_recognizer.task`，下載整個倉庫就有模型，第 4、5 步只在檔案遺失時執行（請在程式資料夾執行）。沒有手勢模型時，程式仍可使用，只是手勢功能會停用。

如果 PowerShell 不允許執行 `Activate.ps1`，可改用命令提示字元執行 `activate.bat`。

只使用 HSV 版時，不需要第 2、4、5 步，第 3 步改為：

```powershell
python -m pip install opencv-python numpy pygrabber pyserial keyboard simple-pid
```

### 執行前確認

- USB 轉 TTL 模組已接上電腦。馬達程式啟動時會列出所有 COM port 供選擇，不用修改程式。
- 使用其他相機時，修改影像程式的 `CAMERA_NAME`。

## 執行方式

需要兩個視窗：一個執行影像程式，一個執行馬達控制。影像程式一次只能開一個。

### 1. 啟動影像程式

雙擊 `run.bat`，在視窗中擇一輸入。

**YOLO 人物追蹤**

```bat
python UDP_sender_yolopeople_arduCam_v2.py
```
```bat
python UDP_sender_yolopeople_gemini2_v2.py
```

啟動時會先列出麥克風，選擇錄影要用哪一支：

```text
========== 麥克風列表 ==========
  0 : 不錄聲音
  1 : 麥克風 (NVIDIA Broadcast)
  2 : Microphone Array (Realtek(R) Audio)
================================
請選擇麥克風（R=重新搜尋，直接按 Enter=不錄聲音）：
```

選好後請說話約 1.5 秒，程式會顯示最大音量。之後 Video 視窗會顯示網頁的位址，例如 `192.168.1.10:5000`（位址不會出現在網頁影像與錄影中）。

Video 視窗右上角另有兩個狀態標示，只顯示在 Video 視窗，不會出現在網頁影像與錄影中，也不受 `I` 鍵影響：

- **紅點**：錄影中
- **A**：馬達程式在自動 PID 追蹤模式（沒有執行馬達程式時不會出現）

| 操作 | 功能 |
|---|---|
| 不操作 | 自動鎖定畫面中最大的人 |
| 滑鼠左鍵點人物 | 鎖定那個人，並啟動馬達自動追蹤 |
| `R` | 放開目標，重新自動選擇（和網頁的「解除鎖定」不同） |
| `Q` | 離開 |

**HSV 顏色追蹤**

```bat
python UDP_sender_adpative_HSV_arduCam_v2.py
```
```bat
python UDP_sender_adpative_HSV_gemini2_v2.py
```

| 操作 | 功能 |
|---|---|
| 滑鼠拖曳 | 選取目標顏色，出現 `TARGET FOUND` 即可 |
| `R` | 清除目標 |
| `Q` | 離開 |

建議使用顏色鮮明的目標，並避開膚色與木頭色。

### 2. 啟動馬達控制

先把 Tilt 擺到**起始位置**（比想要的中心位置低 255 步，16 細分時約 28.7°），再雙擊一次 `run.bat` 開啟第二個視窗：

```bat
python UDP_PID_ZDT_TILT_RPM.py
```

啟動流程：

1. 程式列出 COM port，輸入埠號後按 Enter，例如 `5` 或 `COM5`（`R` 重新搜尋，`Q` 離開）。
   ```text
   ========== COM PORT 列表 ==========
     COM5 : USB-SERIAL CH340 (COM5)
   ===================================
   請選擇 port 號（例如 5，R=重新搜尋，Q=離開）：
   ```
2. **選定後 Tilt 會自動向上走 255 步**，並把走完的位置設為 Home。Pan 不會移動，啟動時的角度就是 Pan 的 Home。途中按 `Space`、`Q` 或 `Esc` 可取消。
3. 進入手動模式，可使用以下按鍵：

| 按鍵 | 功能 |
|---|---|
| `A` | 自動追蹤（YOLO 版主動鎖定人物時會自動切換） |
| `M` | 手動控制 |
| `←` `→` | Pan 連續轉動（手動） |
| `↑` `↓` | Tilt 連續轉動（手動） |
| `Home` | Pan、Tilt 回到 Home 位置 |
| `Space` | 立即停止兩軸，並切回手動 |
| `I` | 顯示/隱藏 YOLO 版的偵測資訊，和網頁按鈕相同 |
| `Q` | Pan 回到 Home，Tilt 回到 Home 再走 -255 步回到起始位置，然後結束程式 |
| `Esc` | 立即停止並結束程式，Tilt 不歸位 |

HSV 版請確認已鎖定正確的目標，再按 `A`。YOLO 版可直接點選人物或在網頁按「鎖定」，不用按 `A`。

### 3. 網頁監看、鎖定與錄影（YOLO 版）

執行 YOLO 程式後，用瀏覽器開啟 http://127.0.0.1:5000 ，可看到即時影像與追蹤數值。

| 操作 | 功能 |
|---|---|
| 鎖定 | 鎖定畫面中最大的人，並**啟動馬達自動追蹤**；已鎖定時沿用目前的人 |
| 點影像中的人 | 改為鎖定那個人，並**啟動馬達自動追蹤** |
| 解除鎖定 | 放開目標、停止馬達並切回手動；不會自動再鎖定，直到再次鎖定或點選人物 |
| 開始錄影 / 停止錄影 | 以相機的高解析度、30 FPS 錄影 |
| 隱藏 / 顯示偵測資訊 | 開關人物框、瞄準點、文字與網頁數據；影像視窗與錄影會一起切換，不影響追蹤。也可在馬達程式按 `I` |

鎖定與馬達的連動規則：

- 程式自動選到人時，**不會**啟動馬達，必須主動鎖定。
- 沒有人時按「鎖定」會等待，**有人出現時馬達就會啟動**；按「解除鎖定」可取消。
- 電腦的 `Space` 優先於網頁指令。但停止後若再次按「鎖定」，馬達會重新轉動。
- 馬達程式啟動完成前收到的鎖定會被忽略，需再按一次。
- 影像程式結束時，會通知馬達程式停止並切回手動。
- `Q` 是全域按鍵：在影像視窗按 `Q` 時，馬達程式也會歸位並結束。
- 不需要連動時，把 `LOCK_STARTS_PID` 改成 `False`，改用 `A` 鍵啟動。
- **停止錄影時會解除自動追蹤，Pan、Tilt 回到 Home**（同 `Home` 鍵）。網頁按鈕、比讚手勢、達到時間上限或磁碟空間不足而停止時都會執行。不需要時把 `HOME_AFTER_RECORDING` 改成 `False`。

**「解除鎖定」不是緊急停止**，需要確實停下馬達時，請按 `Space` 或關閉電源。

- **錄影檔**：影片存在電腦的 `recordings` 資料夾（高解析度約 460–490 MB／分鐘，960x600 約 120 MB／分鐘）。錄滿 30 分鐘或磁碟剩不到 2 GB 會自動停止。
- **偵測資訊錄進影片後無法移除**。需要乾淨的影片時，請先按「隱藏偵測資訊」，並用網頁按鈕停止錄影（手勢的紅色外框不會隱藏）。錄影中也可以切換，每次啟動程式預設為顯示。
- **聲音**：有選麥克風時會同時錄音，停止後在背景合併成一個 MP4，影像不重新編碼。合併時需要約一倍的影片空間；空間不足或合併失敗時，影片會保留，聲音另存為同檔名的 WAV。
- **聲音與畫面沒對上**：修改 `audio_recorder.py` 的 `AUDIO_OFFSET_MS`（毫秒），正值讓聲音延後，負值提前。
- **關掉網頁不會停止錄影**。結束程式請按 `Q`，影片才會正常存檔；看到「正在合併影像與聲音」時，請等它完成再關閉視窗。
- **用手機觀看**：把所用 YOLO 程式的 `WEB_HOST` 改成 `"0.0.0.0"`，手機連同一個 Wi-Fi，開啟 Video 視窗上顯示的位址。

> **注意**：網頁沒有密碼。設成 `0.0.0.0` 後，同一個網路的人都能觀看、錄影（有選麥克風時也會錄音），**並讓馬達轉動**，請勿在公共網路使用，也不要設定路由器連接埠轉發。

### 4. 手勢控制（YOLO 版）

對著相機比手勢並保持，不用碰電腦：

| 手勢 | 保持時間 | 動作 | 聲音 |
|---|---|---|---|
| 手掌全開（沒在錄影） | 2 秒 | 開始錄影 | 長嗶 3 秒，嗶完才開始錄 |
| 比讚（錄影中） | 3 秒 | 停止錄影 | 嗶、嗶、嗶 |
| 比「1」（食指朝上） | 2 秒 | 啟動/取消自動 PID 追蹤 | 嗶、嗶 |

- 只辨識**已鎖定的人**。手要舉到上半身、指尖朝上（比讚時大拇指朝上），建議手心朝向相機。
- 手掌全開只會開始錄影，比讚只會停止錄影，錄影中手掌全開不會停止。
- 偵測到手勢時，影像外緣會出現**紅色外框**，並顯示保持的秒數。
- 每次動作後要先放下手，再舉起來才算下一次。
- 比「1」時**馬達會立刻轉動**，不會等嗶聲結束。馬達程式沒開時也會嗶，但不會動作。
- **手勢不能當作緊急停止**，需要確實停下時請按 `Space` 或關閉電源。
- 錄影中比「1」，嗶聲會錄進影片。嗶聲從 Windows 預設的喇叭播放。

## 安全注意事項

- **按鍵是全域偵測**：在其他視窗打字按到 `A` 會啟動追蹤，按到 `Q` 會讓 Tilt 歸位並結束程式，按到 `I` 會切換偵測資訊。不用時請關閉馬達控制程式。
- **手勢可以啟動馬達**：說話時舉起食指超過 2 秒也可能觸發。不需要時把 `GESTURE_ENABLED` 改成 `False`。
- **網頁可以啟動馬達**：靠近或維修雲台前，請關閉馬達控制程式或電源。
- **YOLO 版會追人**：自動追蹤時，有人走進畫面就可能被鎖定並讓馬達轉動。只想追蹤點選的人，把 `AUTO_SELECT` 改成 `False`。
- **速度模式下，程式當掉或 USB 線脫落時，馬達會繼續轉**，軟體限位也會失效。測試時請把手放在電源開關旁。
- **啟動與按 `Q` 離開時，Tilt 都會自動移動**，請先確認機構旁沒有手或線材。緊急時請按 `Space` 或 `Esc`，不要按 `Q`。
- Tilt 限位是以 **Home** 為中心 ±45°，最高可到起始位置上方約 74°。請依機構修改 `TILT_MIN_DEG` 與 `TILT_MAX_DEG`。
- 按 `Esc` 結束、取消歸位或程式異常結束時，Tilt 不會回到起始位置。重新啟動前請先擺回，否則會從目前位置再往上走 255 步。
- 手動 Pan 預設為 300 RPM，第一次測試請先調低 `PAN_VELOCITY`。
- Pan 回 Home 時會**反轉回所有轉過的圈數**（最快 `PAN_HOME_RPM` = 30 RPM），可順便解開線材。Pan 轉向是轉動時從編碼器學到的；實際轉向與命令相反時程式會停止。Pan 沒有角度限位。

## 參數調整

馬達控制（`UDP_PID_ZDT_TILT_RPM.py`）：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `KP_PAN` | 0.15 | Pan 每 1 px 誤差對應的 RPM |
| `KP_TILT` | 0.20 | Tilt 每 1 px 誤差對應的 RPM |
| `PAN_AUTO_MAX_RPM` | 60 | 自動追蹤時的 Pan 速度上限 |
| `TILT_AUTO_MAX_RPM` | 40 | 自動追蹤時的 Tilt 速度上限 |
| `HOME_STEPS` | 255 | 啟動時移動的步數，離開時會反向走回 |
| `HOME_DIR` | `TILT_UP_DIR` | 啟動時的移動方向，向下請改為 `TILT_DOWN_DIR` |
| `PAN_HOME_RPM` | 30 | Pan 轉回 Home 的最高速度 |
| `DEADBAND` | 6 | 誤差在此範圍內不動作（px） |
| `PAN_INVERT` / `TILT_INVERT` | `True` / `False` | 追蹤方向相反時切換 |

YOLO 人物追蹤（兩個 `UDP_sender_yolopeople_*.py` 相同，需分別修改）：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `AUTO_SELECT` | `True` | 沒有目標時，自動鎖定最大的人 |
| `LOCK_STARTS_PID` | `True` | 主動鎖定時，是否同時啟動馬達自動追蹤 |
| `HOME_AFTER_RECORDING` | `True` | 停止錄影時，是否解除自動追蹤並讓 Pan、Tilt 回到 Home |
| `AIM_Y` | 0.4 | 追蹤點在人物框的高度：0 = 頭頂，0.3 = 約胸口，0.5 = 中間，1 = 腳底。只拍到部分身體時，會依拍到的範圍計算 |
| `RECORD_HIGH_RES` | `True` | 以高解析度擷取與錄影；`False` 為較低解析度 |
| `TEXT_COLOR` | `(0, 100, 0)` | 影像上的文字顏色（B, G, R），預設為深綠色 |
| `STALL_SECONDS` | 0.5 | 相機超過這個秒數沒有新影像，就停止追蹤並重新開啟相機 |
| `ACQUIRE_CONF` | 0.50 | 鎖定新目標所需的信心度 |
| `WEB_ENABLED` | `True` | 是否啟動網頁監看 |

手勢控制（`gesture_control.py`）：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `GESTURE_ENABLED` | `True` | 是否啟用手勢 |
| `START_SECONDS` / `STOP_SECONDS` | 2 / 3 | 手掌全開開始錄影、比讚停止錄影的保持秒數 |
| `PID_SECONDS` | 2 | 比「1」切換自動追蹤的保持秒數 |
| `MIN_SCORE` | 0.4 | 手勢信心度。辨識不到時調低，常誤觸發時調高 |
| `MAX_HAND_Y` | 0.4 | 手在人物框中的最低位置：0 = 頂端，1 = 底部 |

調整順序：

1. 先確認方向。如果越追越遠，按 `Space` 停止，再切換對應的 `INVERT`。
2. 追得太慢，KP 每次加 0.05。
3. 來回震盪，KP 降低約三成。

更換相機或影像程式後，視角與更新率可能不同，請先低速確認追蹤方向，再重新調整 KP。

## UDP 封包格式

純文字 `status,dx,dy`，例如 `1,-23,8`：

| 欄位 | 說明 |
|---|---|
| `status` | 1 = 偵測到目標，0 = 沒有目標 |
| `dx` | 水平誤差，正值表示目標在畫面右側 |
| `dy` | 垂直誤差，正值表示目標在畫面下方 |

YOLO 版另外會送出模式切換封包：

| 封包 | 說明 |
|---|---|
| `MODE,AUTO` | 切換到自動追蹤 |
| `MODE,MANUAL` | 停止馬達並切回手動 |
| `MODE,TOGGLE` | 在自動與手動之間切換（手勢「1」） |
| `MODE,HOME` | 停止馬達，Pan、Tilt 回到 Home 後切回手動（停止錄影時） |

在馬達程式按 `I` 時，會送出 `OVERLAY,TOGGLE` 到 YOLO 程式的 15007 埠。馬達程式也會每 0.25 秒送出 `PID,AUTO` 或 `PID,MANUAL`，YOLO 版據此顯示「A」；超過 1 秒沒收到就不顯示。

誤差會先換算成畫面寬度 320 px 的尺度再送出：HSV + Gemini 2 為畫面顯示值的 1/2，其他三個程式為 1/3。同樣的誤差資料也會送到 15006 埠，供繪圖程式使用。

## 常見問題

| 狀況 | 處理方式 |
|---|---|
| 顯示無法使用 CUDA | 用 `run.bat` 啟動環境；仍不行就重新安裝 CUDA 版 PyTorch |
| 找不到攝影機 | 檢查 USB 連線與 `CAMERA_NAME`，並關閉其他使用相機的程式 |
| 顯示「攝影機停止送出影像」 | 程式會自動重開相機，約需 3–6 秒。經常發生時，把相機直接接到電腦的 USB 3.0 孔（不經過 Hub）、換線，或把 `RECORD_HIGH_RES` 改成 `False` |
| 找不到模型檔 | 確認 `yolo26n.pt` 在程式資料夾；遺失時執行安裝步驟 4 |
| 錄影沒有聲音 | 重新啟動程式並選擇麥克風，確認測試音量高於 -60 dB，並在 Windows 隱私權設定允許傳統型應用程式存取麥克風 |
| 比手勢沒有反應 | 確認人物已鎖定、手舉得夠高，並查看啟動時是否顯示「手勢功能停用」 |
| 找不到 COM port | 檢查 USB 連線與 CH340 驅動程式，在選單按 `R` 重新搜尋 |
| 顯示 UDP 15005 無法使用 | 另一個馬達程式還開著，請先關閉 |
| `run.bat` 中文亂碼 | 檔案需維持 ANSI（Big5）編碼，不要存成 UTF-8 |

## 授權

本專案的程式採用 [MIT License](LICENSE)。

本專案附帶的模型檔不屬於 MIT License，各自依原授權發布：

| 檔案 | 來源 | 授權 |
|---|---|---|
| `yolo26n.pt` | [Ultralytics](https://github.com/ultralytics/ultralytics) | AGPL-3.0 |
| `gesture_recognizer.task` | [Google MediaPipe](https://ai.google.dev/edge/mediapipe/solutions/vision/gesture_recognizer) | Apache-2.0 |

YOLO 版使用的 Ultralytics 套件也採用 AGPL-3.0 授權，使用時請遵守其條款。
