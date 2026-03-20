import os
import sys
from pathlib import Path

import uvicorn

# Repo root for path setup (server/__main__.py -> server/ -> repo root)
_repo_root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_repo_root))  # so reloader subprocess can import server
sys.path.insert(0, str(_repo_root / "python"))  # leibniz from source (correct kernels path)
os.environ.setdefault("LEIBNIZ_DATA", str(_repo_root / "data"))

if __name__ == "__main__":
    uvicorn.run(
        "server.app:app",
        host="127.0.0.1",
        port=9000,
        reload=True,
        log_level="critical",
        access_log=False,
    )
