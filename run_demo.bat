@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo ============================================================
echo  Laser Aiming - reset-triggered demo with live trajectory
echo  Press STM32 RESET to run one round. Press again to repeat.
echo ============================================================
python src\auto_start.py --window
if errorlevel 1 (
  echo.
  echo [ERROR] Python not found or startup failed.
  echo Install dependencies: pip install -r requirements.txt
)
echo.
pause
