@echo off
rem 电机调试上位机启动脚本（H743_testApp，功能对齐 qt_motor_host）
cd /d %~dp0
python motor_host.py
if errorlevel 1 pause
