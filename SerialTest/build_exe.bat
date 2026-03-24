@echo off
echo ===================================================
echo   RTU Tester Build Script (Windows)
echo ===================================================

echo [1/3] Installing dependencies (pyserial, pyyaml, pyinstaller)...
python -m pip install pyserial pyyaml pyinstaller -i https://pypi.tuna.tsinghua.edu.cn/simple

echo.
echo [2/3] Building exe with PyInstaller...
python -m PyInstaller --clean --noconfirm --onefile --console --name RTU_Tester rtu_tester.py

echo.
echo [3/3] Build Finished!
echo.
echo ===================================================
echo Exe file is located at: "dist\RTU_Tester.exe"
echo Please copy "config.yaml" to the same directory as the exe before running.
echo ===================================================
pause
