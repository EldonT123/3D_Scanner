@echo off
rem Opens the tilt-arm control window. Double-click it, or type  .\tilt-gui  in software\ (add --fake to simulate).
rem Uses uv from PATH, or the pip-installed copy on this laptop if uv isn't on PATH.
cd /d "%~dp0"
where uv >nul 2>nul && (set "UV=uv") || (set "UV=%APPDATA%\Python\Python313\Scripts\uv.exe")
"%UV%" run scanner tilt-gui %*
if errorlevel 1 pause
