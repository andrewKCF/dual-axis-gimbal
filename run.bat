@echo off
rem Save this file as ANSI (Big5), not UTF-8, or cmd will misread the Chinese text
title YOLO CUDA 12.8

call "%USERPROFILE%\envs\yolo_cuda128\Scripts\activate.bat"

if errorlevel 1 (
    echo 虛擬環境啟動失敗！
    pause
    exit /b 1
)

rem Work in the folder of this batch file
cd /d "%~dp0"

echo ========== 檢測函式庫 ==========
python -c "import torch; print('torch', torch.__version__, '/ CUDA:', torch.cuda.is_available())"
python -c "import sys, importlib.util as u; m=[p for p,n in [('ultralytics','ultralytics'),('opencv-python','cv2'),('numpy','numpy'),('pyserial','serial'),('pygrabber','pygrabber'),('simple-pid','simple_pid'),('keyboard','keyboard'),('flask','flask'),('sounddevice','sounddevice'),('imageio-ffmpeg','imageio_ffmpeg'),('mediapipe','mediapipe')] if u.find_spec(n) is None]; print('Missing: '+' '.join(m) if m else 'All packages OK'); sys.exit(bool(m))"

if errorlevel 1 (
    echo 有缺少的函式庫，請執行：
    echo   python -m pip install pygrabber simple-pid keyboard flask sounddevice imageio-ffmpeg mediapipe
)

echo.
echo ========== 可執行的程式 ==========
echo 影像程式一次只開一個：
echo   python UDP_sender_yolopeople_arduCam_v2.py    （網頁監看 http://127.0.0.1:5000）
echo   python UDP_sender_yolopeople_gemini2_v2.py    （網頁監看 http://127.0.0.1:5000）
echo   python UDP_sender_adpative_HSV_arduCam_v2.py
echo   python UDP_sender_adpative_HSV_gemini2_v2.py
echo   python pingpong_detect_gemini2.py              （乒乓球辨識，只顯示，馬達不動）
echo 馬達控制，請另開一個視窗執行：
echo   python UDP_PID_ZDT_TILT_RPM.py
echo.

cmd /k
