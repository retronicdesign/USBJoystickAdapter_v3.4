@echo off
setlocal
rem Compile les versions Atari (1 Mohm) et C64 (470 kohm) des paddles
rem avec Atmel Studio 7. A placer a la racine du depot (a cote de usbdrv).

set "STUDIO="
for %%D in (C D E) do (
  if exist "%%D:\Program Files (x86)\Atmel\Studio\7.0\AtmelStudio.exe" set "STUDIO=%%D:\Program Files (x86)\Atmel\Studio\7.0\AtmelStudio.exe"
)
if not defined STUDIO (
  echo AtmelStudio.exe introuvable. Corrige le chemin au debut de ce fichier.
  pause
  exit /b 1
)

set "ERREURS=0"
call :compile Atari_C64_Paddles_v3.4 Atari Atari Atari_Paddles_v3.4
call :compile Atari_C64_Paddles_v3.4 Commodore C64 C64_Paddles_v3.4
call :compile Atari_C64_Joystick_and_Paddles_v3.4 Atari Atari Atari_Joystick_and_Paddles_v3.4
call :compile Atari_C64_Joystick_and_Paddles_v3.4 Commodore C64 C64_Joystick_and_Paddles_v3.4

echo.
if "%ERREURS%"=="0" (echo Les 4 firmwares sont prets.) else (echo %ERREURS% echec^(s^), voir les fichiers .log ci-dessus.)
pause
exit /b %ERREURS%

rem :compile projet  configuration-de-la-solution  dossier-de-sortie  nom-du-hex
:compile
set "DIR=%~dp0%~1"
set "HEX=%DIR%\%~3\%~4.hex"
set "LOG=%TEMP%\%~4.log"
if exist "%HEX%" del "%HEX%"
if exist "%LOG%" del "%LOG%"
echo Compilation de %~4 ...
start "" /wait "%STUDIO%" "%DIR%\%~1.atsln" /rebuild %~2 /out "%LOG%"
if exist "%HEX%" (
  echo   OK    %HEX%
) else (
  echo   ECHEC %LOG%
  set /a ERREURS+=1
)
exit /b 0
