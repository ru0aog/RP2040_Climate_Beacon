@echo off  
chcp 65001 >nul  
rem ============================================================================  
rem build.bat — сборка beacon_panel.py в exe через PyInstaller  
rem ============================================================================  
  
set SCRIPT=tools\beacon_panel.py  
set NAME=beacon_panel  
  
echo [1/3] Установка зависимостей...  
pip install pyinstaller pyserial  
if errorlevel 1 goto :err  
  
echo [2/3] Сборка exe...  
pyinstaller --onefile --noconsole --name %NAME% %SCRIPT%  
if errorlevel 1 goto :err  
  
echo [3/3] Готово: dist\%NAME%.exe  
exit /b 0  
  
:err  
echo ОШИБКА сборки, см. вывод выше.  
pause  
exit /b 1  