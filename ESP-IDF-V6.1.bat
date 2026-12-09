@echo off
chcp 65001 >nul
D:
cd /d D:\Espressif\esp-idf
call export.bat
echo.
echo ==============================================
echo ✅ ESP-IDF v6.1 环境已经激活
echo 常用命令参考：
echo    idf.py set-target esp32c6    切换芯片
echo    idf.py build                 编译工程
echo    idf.py flash                 烧录固件
echo    idf.py monitor              串口查看日志
echo    idf.py build flash monitor  编译+烧录+串口一起跑
echo ==============================================
cd /d D:\project\pillow\esp32-s3\
echo.
cmd /k
