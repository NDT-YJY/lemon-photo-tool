@echo off
chcp 65001 >nul
cd /d "%~dp0"
if not exist tools\node_modules (
  pushd tools
  call npm install
  popd
)
node tools\build-templates.js
pause
