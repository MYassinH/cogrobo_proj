#!/usr/bin/env python3
"""Build, preview, and maintain the cognitive robotics paper using standard-library Python."""

import argparse
import hashlib
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import time


ROOT = Path(__file__).resolve().parent.parent
BUILD = ROOT / "build"
PDF = BUILD / "main.pdf"
TOOLS = ROOT / ".tools"
LOCAL_COMPILER = TOOLS / "bin" / "tectonic"
VERSION = "0.17.0"
# SHA-256 digests published with the official GitHub release assets.
RELEASES = {
    ("Linux", "x86_64"): (
        "x86_64-unknown-linux-musl",
        "8533d07f9ccbd7a65824b9e0459041bca34af1eb33daba48f59215593753a3b7",
    ),
    ("Linux", "aarch64"): (
        "aarch64-unknown-linux-musl",
        "b10954a95404f3ab2328d2fa59a5ebab8e657f893fab096f98be8db7c0c979b8",
    ),
    ("Darwin", "x86_64"): (
        "x86_64-apple-darwin",
        "7c90ef5b6ddb1eb1937e4337add5237b79338e4b9676459fa91187d24d6cdf80",
    ),
    ("Darwin", "arm64"): (
        "aarch64-apple-darwin",
        "a3f1cac7c5678f01661a92212f58480ae3b0634115d880dbc59e2953ded45667",
    ),
}


def run(command, **kwargs):
    return subprocess.run(command, cwd=ROOT, check=True, **kwargs)


def setup():
    if LOCAL_COMPILER.is_file():
        run([str(LOCAL_COMPILER), "--version"])
        return
    target = RELEASES.get((platform.system(), platform.machine()))
    if target is None:
        raise RuntimeError("Install Tectonic or TeX Live + latexmk for your platform.")
    if not shutil.which("curl"):
        raise RuntimeError("Install curl, then run setup again.")
    triple, expected_hash = target
    archive_name = f"tectonic-{VERSION}-{triple}.tar.gz"
    url = (
        "https://github.com/tectonic-typesetting/tectonic/releases/download/"
        f"tectonic%40{VERSION}/{archive_name}"
    )
    TOOLS.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="setup-", dir=TOOLS) as directory:
        archive = Path(directory) / archive_name
        print(f"Downloading official Tectonic {VERSION} ({triple})...", flush=True)
        run([
            "curl", "--proto", "=https", "--proto-redir", "=https",
            "--tlsv1.2", "--fail", "--location", "--show-error",
            "--retry", "2", "--connect-timeout", "20", "--max-time", "300",
            "--output", str(archive), url,
        ])
        digest = hashlib.sha256(archive.read_bytes()).hexdigest()
        if digest != expected_hash:
            raise RuntimeError("Compiler download failed SHA-256 verification.")
        # Copy only the expected regular file; do not extract arbitrary paths.
        with tarfile.open(archive, "r:gz") as bundle:
            member = bundle.getmember("tectonic")
            if not member.isfile():
                raise RuntimeError("The release archive has no regular tectonic binary.")
            source = bundle.extractfile(member)
            with source, (Path(directory) / "tectonic").open("wb") as destination:
                shutil.copyfileobj(source, destination)
        binary = Path(directory) / "tectonic"
        binary.chmod(0o755)
        LOCAL_COMPILER.parent.mkdir(parents=True, exist_ok=True)
        binary.replace(LOCAL_COMPILER)
    run([str(LOCAL_COMPILER), "--version"])
    print("Installed in .tools/bin/tectonic. Next: make pdf")


def build():
    BUILD.mkdir(exist_ok=True)
    tectonic = str(LOCAL_COMPILER) if LOCAL_COMPILER.is_file() else shutil.which("tectonic")
    if tectonic:
        environment = os.environ.copy()
        # Keep downloaded support files in the project on Linux.
        environment["XDG_CACHE_HOME"] = str(TOOLS / "cache")
        run([
            tectonic, "--keep-logs", "--keep-intermediates", "--synctex",
            "--outdir", str(BUILD), str(ROOT / "main.tex"),
        ], env=environment)
    elif shutil.which("latexmk"):
        run(["latexmk", "-pdf", "main.tex"])
    else:
        raise RuntimeError("No LaTeX compiler found. Run 'make setup' first.")
    if not PDF.is_file() or PDF.stat().st_size == 0:
        raise RuntimeError("Compilation did not produce build/main.pdf.")
    print(f"PDF ready: {PDF}", flush=True)


def view():
    build()
    if platform.system() == "Darwin":
        run(["open", str(PDF)])
    elif platform.system() == "Windows":
        os.startfile(PDF)
    elif shutil.which("xdg-open"):
        run(["xdg-open", str(PDF)])
    else:
        raise RuntimeError(f"Open {PDF} in a PDF viewer or your editor.")


def source_snapshot():
    suffixes = {".tex", ".bib", ".cls", ".bst", ".png", ".jpg", ".jpeg", ".pdf"}
    paths = [path for path in ROOT.iterdir() if path.is_file() and path.suffix.lower() in suffixes]
    paths.extend(path for path in (ROOT / "figures").rglob("*")
                 if path.is_file() and path.suffix.lower() in suffixes)
    snapshot = {}
    for path in paths:
        try:
            status = path.stat()
        except FileNotFoundError:
            # Editors may briefly remove a file while saving it atomically.
            continue
        snapshot[str(path)] = (status.st_mtime_ns, status.st_size)
    return snapshot


def watch():
    print("Watching report sources. Open build/main.pdf in your viewer; Ctrl+C stops.", flush=True)
    previous = None
    while True:
        current = source_snapshot()
        if current != previous:
            previous = current
            try:
                build()
            except (subprocess.CalledProcessError, RuntimeError) as error:
                print(f"Build failed: {error}\nWaiting for edits...", file=sys.stderr, flush=True)
        time.sleep(1)


def check():
    build()
    with PDF.open("rb") as stream:
        if stream.read(5) != b"%PDF-":
            raise RuntimeError("Output is not a PDF file.")
    log = (BUILD / "main.log").read_text(errors="replace")
    problems = re.findall(
        r"^.*(?:undefined references|undefined citations|"
        r"(?:Citation|Reference)[^\n]*undefined|multiply[ -]defined|"
        r"Overfull \\[hv]box|Rerun to get cross-references right).*$",
        log, flags=re.MULTILINE | re.IGNORECASE,
    )
    if problems:
        raise RuntimeError("Resolve these LaTeX warnings:\n" + "\n".join(problems))
    if shutil.which("pdfinfo"):
        run(["pdfinfo", str(PDF)])
    print("Checks passed: PDF generated; no unresolved citations/references or overfull boxes.")


def clean():
    if BUILD.exists():
        shutil.rmtree(BUILD)
    print("Removed build/. Compiler and downloaded packages are retained.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("setup", "build", "view", "watch", "check", "clean"))
    arguments = parser.parse_args()
    try:
        globals()[arguments.command]()
    except KeyboardInterrupt:
        print("\nStopped.")
    except (OSError, RuntimeError, subprocess.CalledProcessError, tarfile.TarError) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
