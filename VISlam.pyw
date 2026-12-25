"""IE415 VI-SLAM Dashboard - desktop launcher (no console window).

Starts the backend (which also serves the built dashboard) on 127.0.0.1:8010,
opens it in its own Edge app window, and stops the backend when the window closes.
"""
import ctypes
import os
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent
PORT = 8010
URL = f"http://127.0.0.1:{PORT}"
LOG_DIR = ROOT / "logs"
PROFILE_DIR = Path(os.environ.get("LOCALAPPDATA", ROOT)) / "IE415-VISlam-App"
NO_WINDOW = 0x08000000  # CREATE_NO_WINDOW


def message(text: str) -> None:
    ctypes.windll.user32.MessageBoxW(0, text, "IE415 VI-SLAM Dashboard", 0x10)


def backend_up() -> bool:
    try:
        with urllib.request.urlopen(URL + "/", timeout=1) as r:
            return r.status == 200 and b"<div id=\"root\">" in r.read()
    except Exception:
        return False


def find_edge() -> str | None:
    for base in (os.environ.get("ProgramFiles(x86)"), os.environ.get("ProgramFiles"), os.environ.get("LOCALAPPDATA")):
        if base:
            p = Path(base) / "Microsoft" / "Edge" / "Application" / "msedge.exe"
            if p.exists():
                return str(p)
    return None


def main() -> None:
    if not (ROOT / "frontend" / "dist" / "index.html").exists():
        message("Dashboard build not found.\n\nRun scripts\\build_app.ps1 once, then start the app again.")
        return

    server = None
    if not backend_up():
        LOG_DIR.mkdir(exist_ok=True)
        log = open(LOG_DIR / "backend.log", "a", encoding="utf-8")
        log.write(f"\n===== start {time.strftime('%Y-%m-%d %H:%M:%S')} =====\n")
        log.flush()
        server = subprocess.Popen(
            [sys.executable, "-m", "uvicorn", "backend.app.main:app", "--host", "127.0.0.1", "--port", str(PORT)],
            cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, creationflags=NO_WINDOW,
        )
        deadline = time.time() + 90
        while not backend_up():
            if server.poll() is not None or time.time() > deadline:
                server.kill()
                message(f"The backend failed to start.\n\nSee {LOG_DIR / 'backend.log'}")
                return
            time.sleep(0.5)

    edge = find_edge()
    try:
        if edge:
            # Own profile dir -> Edge runs as a separate process we can wait on.
            subprocess.run([edge, f"--app={URL}", f"--user-data-dir={PROFILE_DIR}",
                            "--no-first-run", "--window-size=1400,900"])
        else:
            import webbrowser
            webbrowser.open(URL)
            message("Microsoft Edge not found - opened in your default browser.\n\nPress OK to stop the backend.")
    finally:
        if server is not None:
            server.terminate()
            try:
                server.wait(10)
            except subprocess.TimeoutExpired:
                server.kill()


if __name__ == "__main__":
    main()
