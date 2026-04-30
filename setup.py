import os
import shutil
import subprocess
import sys
import venv
from pathlib import Path


def run(cmd: list[str], cwd: Path | None = None) -> None:
    r = subprocess.run(cmd, cwd=cwd or Path.cwd())
    if r.returncode != 0:
        sys.exit(r.returncode)


def pip_install(py: str, args: list[str], cwd: Path | None = None) -> None:
    try:
        r = subprocess.run([py, "-m", "pip", "install", *args], cwd=cwd or Path.cwd())
        if r.returncode == 0:
            return
    except (OSError, subprocess.SubprocessError):
        pass

    uv = shutil.which("uv")
    if uv is None:
        sys.exit("pip install failed and `uv` is not on PATH")
    run([uv, "pip", "install", "--python", py, *args], cwd=cwd)


def venv_python(venv_dir: Path) -> Path:
    if os.name == "nt":
        return venv_dir / "Scripts" / "python.exe"
    return venv_dir / "bin" / "python"


def main() -> None:
    root = Path(__file__).resolve().parent
    venv_dir = root / ".venv"

    # 1. Create a venv if needed (avoids PEP 668 on Linux/macOS system Python)
    if not venv_python(venv_dir).exists():
        venv.EnvBuilder(with_pip=True, upgrade_deps=True).create(venv_dir)

    py = str(venv_python(venv_dir))

    # 2. Install Python requirements (needed for download_kernels + maturin)
    pip_install(py, ["-r", str(root / "requirements.txt")])

    # 3. Download SPICE kernels (requires requests from step 2)
    run([py, str(root / "scripts" / "download_kernels.py")])

    # 4. Build and install leibniz in release mode
    run([py, "-m", "maturin", "build", "--release"], cwd=root)
    wheels_dir = root / "native" / "target" / "wheels"
    wheel = next(wheels_dir.glob("*.whl"), None)
    if wheel is None:
        sys.exit("No wheel found after maturin build")
    pip_install(py, ["--force-reinstall", str(wheel)])


if __name__ == "__main__":
    main()
