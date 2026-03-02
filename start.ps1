# Run via cmd so Python/uvicorn stderr (INFO logs) doesn't trigger PowerShell error stream
cmd /c ".\.venv\Scripts\python -m uvicorn server.app:app --host 127.0.0.1 --port 9000 2>&1"
