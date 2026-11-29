@echo off
chcp 65001 > nul

set PROJECT_DIR="D:\src\esp32_test02"

echo [1/3] Sprawdzam czy Ollama działa w tle...
tasklist /FI "IMAGENAME eq ollama.exe" 2>NUL | find /I /N "ollama.exe">NUL
if "%ERRORLEVEL%"=="0" (
    echo [ OK ] Ollama jest już uruchomiona.
) else (
    echo [ INFO ] Ollama nie działa. Uruchamiam proces...
    start "" "C:\Users\greg_\AppData\Local\Programs\Ollama\ollama app.exe"
    echo Czekam 5 sekund na załadowanie serwera...
    timeout /t 5 /nobreak > nul
)

echo [2/3] Wchodzę do folderu projektu...
cd /d %PROJECT_DIR%

echo [3/3] Uruchamiam Aidera z modelem Qwen 14B (16k context)...
echo ---------------------------------------------------------------
"aider.exe" --model ollama/qwen-agent-16k --max-chat-history-tokens 16384 --verbose

pause

