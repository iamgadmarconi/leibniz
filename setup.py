import subprocess
import sys
from pathlib import Path


def run(cmd: list[str], cwd: Path | None = None) -> None:
    r = subprocess.run(cmd, cwd=cwd or Path.cwd())
    if r.returncode != 0:
        sys.exit(r.returncode)


def main() -> None:
    root = Path(__file__).resolve().parent

    # 1. Install Python requirements (needed for download_kernels + server)
    run([sys.executable, "-m", "pip", "install", "-r", str(root / "requirements.txt")])

    # 2. Download SPICE kernels (requires requests from step 1)
    run([sys.executable, str(root / "scripts" / "download_kernels.py")])

    # 3. Build and install leibniz in release mode
    run([sys.executable, "-m", "maturin", "build", "--release"], cwd=root)
    wheels_dir = root / "native" / "target" / "wheels"
    wheel = next(wheels_dir.glob("*.whl"), None)
    if wheel is None:
        sys.exit("No wheel found after maturin build")
    run([sys.executable, "-m", "pip", "install", str(wheel)])


if __name__ == "__main__":
    main()