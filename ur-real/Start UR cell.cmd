@echo off
title UR5e palletizing cell
cd /d "%~dp0"
echo ============================================================
echo   UR5e palletizing cell - official URSim controller + cell controller
echo ============================================================
echo [1/3] Starting URSim (Docker inside Ubuntu)...
wsl -d Ubuntu-24.04 -u root --cd "%~dp0." -- bash ursim.sh start
for /f "tokens=1" %%i in ('wsl -d Ubuntu-24.04 hostname -I') do set IP=%%i
echo       Robot address: %IP%
echo [2/3] Waiting for the controller to boot (first start takes 2-3 minutes)...
node -e "const net=require('net');let n=0;(function t(){const s=net.connect(29999,'%IP%');s.on('data',()=>{s.end();console.log('      controller ready');process.exit(0)});s.on('error',()=>{if(++n>120){console.log('controller did not answer');process.exit(1)}setTimeout(t,2000)})})()"
start "" "http://%IP%:6080/vnc.html?autoconnect=true&resize=scale"
start "" /min cmd /c "timeout /t 8 >nul & start http://localhost:8765/"
echo [3/3] Running the cell. Two browser tabs open: PolyScope (the robot's own screen)
echo       and the live 3D view of the cell at http://localhost:8765/
echo       Press Ctrl+C here to stop the robot.
node cell-controller.mjs --host %IP% %*
pause
