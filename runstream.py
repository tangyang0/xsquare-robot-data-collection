"""Keep an explicit lease on the container reader. Closing docker stdout alone
does not stop a non-interactive docker exec process."""

from pathlib import Path
import subprocess, threading


def stream():
    src = (
        Path("streams.py")
        .read_text()
        .replace("from topics import topics", Path("topics.py").read_text())
    )
    return launch(
        [
            "docker",
            "exec",
            "-i",
            "ex001-sdk_server-1",
            "bash",
            "-c",
            'source setup.bash >&2 && exec python3 -u -c "$1"',
            "reader",
            src,
        ]
    )


def launch(command):
    p = subprocess.Popen(
        command,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
    )

    def pulse():
        try:
            while p.poll() is None and not p.stdout.closed:
                p.stdin.write(b".")
                p.stdin.flush()
                try:
                    p.wait(timeout=0.7)
                except subprocess.TimeoutExpired:
                    pass
        except (OSError, ValueError):
            pass
        finally:
            try:
                p.stdin.close()
            except OSError:
                pass

    threading.Thread(target=pulse, daemon=True).start()
    return p


def close_stream(p):
    p.stdout.close()
    try:
        p.wait(timeout=2)
    except subprocess.TimeoutExpired:
        p.terminate()
        try:
            p.wait(timeout=2)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
