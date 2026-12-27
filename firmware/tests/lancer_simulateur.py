"""Lance le firmware V0.7 simule sur ce PC, pour essayer l'application sans carte.

Usage : python firmware/tests/lancer_simulateur.py            (Ctrl+C pour arreter)
        python firmware/tests/lancer_simulateur.py --compiler sortie.exe

Adresse a saisir dans l'application : 127.0.0.1 sur ce PC, 10.0.2.2 dans l'emulateur Android.
"""
import subprocess
import sys
import tempfile
from pathlib import Path

from lancer_tests import ICI, INO, trouver_gpp


def compiler(exe):
    gpp, env = trouver_gpp()
    commande = [gpp, "-std=c++17", "-O1", "-DUDP_REEL", f"-I{ICI / 'mock'}", f'-DINO="{INO.as_posix()}"',
                str(ICI / "simulateur.cpp"), str(ICI / "udp_reel.cpp"), "-o", str(exe), "-static"]
    if sys.platform == "win32":
        commande.append("-lws2_32")
    subprocess.run(commande, env=env, check=True)


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--compiler":
        compiler(Path(sys.argv[2]).resolve())
        sys.exit()
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "simulateur.exe"
        compiler(exe)
        try:
            subprocess.run([str(exe)])
        except KeyboardInterrupt:
            pass
