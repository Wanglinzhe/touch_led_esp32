@echo off
chcp 65001 >nul
title 凯上调试盒上位机 (KS Photonics Studio)
if exist "C:\Users\92093\AppData\Local\Programs\Python\Python312\python.exe" (
    "C:\Users\92093\AppData\Local\Programs\Python\Python312\python.exe" "%~dp0ks_studio\ks_studio_server.py"
) else (
    python "%~dp0ks_studio\ks_studio_server.py"
)
pause
