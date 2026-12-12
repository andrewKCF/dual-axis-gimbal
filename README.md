# Dual-Axis Gimbal 雙軸追蹤雲台

用 HSV 顏色偵測搭配 PID，讓雙軸步進馬達雲台自動追蹤彩色目標，影像處理速度約 60 FPS。

![雲台結構說明](雲台_標註.png)

**示範影片**：[2026-12-12 15-33-47_剪輯.mp4](<2026-12-12 15-33-47_剪輯.mp4>)

## 系統架構

```text
Orbbec Gemini 2 (RGB 640x480, 60 FPS)
        │ USB
        ▼
HSV_UDP_sender_adpative_gemini2_v2.py   偵測顏色，計算目標與畫面中心的誤差
        │ UDP 127.0.0.1:15005   "status,dx,dy"
        ▼
PID_UDP_ZDT_TILT_RPM.py                 PID 計算 + 鍵盤操作
        │ zdt_dual.py（Emm V5 序列協定，115200 bps）
        ▼
ZDT 閉環步進馬達 x2                      位址 1 = Tilt（上下），位址 2 = Pan（左右）
```

影像與馬達控制是兩個獨立程式，透過 UDP 溝通，可以分開測試與調整。

## 檔案說明

| 檔案 | 用途 |
|---|---|
| `HSV_UDP_sender_adpative_gemini2_v2.py` | 影像端：選色、追蹤目標、以 UDP 送出誤差 |
| `PID_UDP_ZDT_TILT_RPM.py` | 控制端：兩軸都以速度模式（RPM）追蹤，含手動操作與 Tilt 限位 |
| `zdt_dual.py` | 函式庫：以單一序列埠控制兩顆 ZDT 馬達 |
| `TTL_contorl.py` | 參考範例：Raspberry Pi Pico（MicroPython）的 Emm V5 指令，主程式不會用到 |
| `requirements.txt` | Python 套件清單 |

## 硬體需求

- Orbbec Gemini 2 相機（USB 3.0）
- ZDT 閉環步進馬達 x2，Emm V5 協定，位址分別設為 1 和 2
- USB 轉 TTL 模組（例如 CH340）
- 符合馬達規格的電源

## 安裝

環境為 Windows 11、Python 3.12。影像程式使用 DirectShow，因此只支援 Windows。

```powershell
py -3.12 -m pip install -r requirements.txt
```

執行前請確認：

- `PID_UDP_ZDT_TILT_RPM.py` 的 `COM_PORT` 與裝置管理員顯示的埠號相同（預設 `COM3`）。
- 使用其他相機時，修改影像程式的 `CAMERA_NAME`。

## 使用方式

### 1. 啟動影像程式

```powershell
py -3.12 HSV_UDP_sender_adpative_gemini2_v2.py
```

在 Video 視窗用滑鼠拖曳選取目標顏色，出現 `TARGET FOUND` 即可。`R` 清除目標，`Q` 離開。

建議使用顏色鮮明的目標，並避開膚色與木頭色。

### 2. 啟動控制程式

先把 Tilt 擺到中間位置，再另開一個終端機：

```powershell
py -3.12 PID_UDP_ZDT_TILT_RPM.py
```

| 按鍵 | 功能 |
|---|---|
| `A` | 自動追蹤 |
| `M` | 手動控制 |
| `←` `→` | Pan 連續轉動（手動） |
| `↑` `↓` | Tilt 連續轉動（手動） |
| `Home` | Tilt 回到啟動位置 |
| `Space` | 立即停止兩軸，並切回手動 |
| `Esc` | 結束程式 |

## 安全注意事項

- **按鍵是全域偵測**：在其他視窗打字按到 `A`，也會啟動追蹤。不用時請關閉程式。
- **速度模式下，程式當掉或 USB 線脫落時，馬達會繼續轉**，軟體限位也會失效。測試時請把手放在電源開關旁。
- Tilt 限位是以**啟動時的位置**為中心 ±45°，請依機構修改 `TILT_MIN_DEG` 與 `TILT_MAX_DEG`。
- 手動 Pan 預設為 300 RPM，第一次測試請先調低 `PAN_VELOCITY`。

## 參數調整

以下參數都在 `PID_UDP_ZDT_TILT_RPM.py`：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `KP_PAN` | 0.15 | Pan 每 1 px 誤差對應的 RPM |
| `KP_TILT` | 0.20 | Tilt 每 1 px 誤差對應的 RPM |
| `PAN_AUTO_MAX_RPM` | 60 | 自動追蹤時的 Pan 速度上限 |
| `TILT_AUTO_MAX_RPM` | 40 | 自動追蹤時的 Tilt 速度上限 |
| `DEADBAND` | 6 | 誤差在此範圍內不動作（px） |
| `PAN_INVERT` / `TILT_INVERT` | `True` / `False` | 追蹤方向相反時切換 |

調整順序：

1. 先確認方向。如果越追越遠，按 `Space` 停止，再切換對應的 `INVERT`。
2. 追得太慢，KP 每次加 0.05。
3. 來回震盪，KP 降低約三成。

## UDP 封包格式

純文字 `status,dx,dy`，例如 `1,-23,8`：

| 欄位 | 說明 |
|---|---|
| `status` | 1 = 偵測到目標，0 = 沒有目標 |
| `dx` | 水平誤差，正值表示目標在畫面右側 |
| `dy` | 垂直誤差，正值表示目標在畫面下方 |

誤差會先換算成 320x240 的像素尺度再送出，所以是畫面顯示值的一半。同樣的資料也會送到 15006 埠，供繪圖程式使用。

## 授權與來源

本專案採用 [MIT License](LICENSE)，包含 `TTL_contorl.py`。

`TTL_contorl.py` 來自 ZDT（張大頭閉環伺服）提供的 Raspberry Pi Pico 通訊範例，原作者註記保留在檔案開頭。已取得 ZDT 客服同意，以 MIT License 公開。
