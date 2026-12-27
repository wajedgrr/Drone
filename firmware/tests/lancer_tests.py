"""Teste le firmware V0.8 sur PC, sans carte. Usage : python firmware/tests/lancer_tests.py

Necessite g++ (dans le PATH, ou MSYS2 dans C:/msys64/ucrt64).
"""
import os
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ICI = Path(__file__).resolve().parent
INO = ICI.parent / "ESP32C3_Drone_V0_8" / "ESP32C3_Drone_V0_8.ino"

# Copie de vol, jamais ecrite dans le projet : puissance debridee et integrale active.
DEBRIDAGE = {
    "MODE_VOL = false": "MODE_VOL = true",
    "GAZ_MAX = 25": "GAZ_MAX = 70",
    "PUISSANCE_STAB_MAX = 35.0f": "PUISSANCE_STAB_MAX = 100.0f",
    "KI_ATT = 0.0f, KI_LACET = 0.0f": "KI_ATT = 150.0f, KI_LACET = 4.0f",
}

EXPOSANTS_MOTEURS = ["0.85", "1", "1.5", "2"]


def trouver_gpp():
    gpp = shutil.which("g++") or shutil.which("g++", path="C:/msys64/ucrt64/bin")
    if not gpp:
        sys.exit("g++ introuvable. Installez MSYS2 (paquet mingw-w64-ucrt-x86_64-gcc).")
    return gpp, dict(os.environ, PATH=str(Path(gpp).parent) + os.pathsep + os.environ["PATH"])


def main():
    gpp, env = trouver_gpp()

    code = INO.read_text(encoding="utf-8")
    for avant, apres in DEBRIDAGE.items():
        if code.count(avant) != 1:
            sys.exit(f"Reglage introuvable dans le firmware : {avant}")
        code = code.replace(avant, apres)

    with tempfile.TemporaryDirectory() as tmp:
        vol = Path(tmp) / "vol.ino"
        vol.write_text(code, encoding="utf-8")

        haut = Path(tmp) / "haut.ino"  # assez de gaz pour un drone lourd ou des moteurs faibles
        haut.write_text(code.replace("GAZ_MAX = 70", "GAZ_MAX = 95"), encoding="utf-8")

        def lancer(cas):
            nom, ino = cas
            exe = Path(tmp) / f"{nom}.exe"
            r = subprocess.run([gpp, "-std=c++17", "-O1", "-Wall", "-Wextra", f"-I{ICI / 'mock'}", f"-I{INO.parent}",
                                f'-DINO="{ino.as_posix()}"', str(ICI / f"{nom}.cpp"), "-o", str(exe)],
                               env=env, capture_output=True, text=True)
            if r.returncode:
                return nom, 1, r.stderr
            if nom == "test_securites":
                r = subprocess.run([str(exe)], env=env, capture_output=True, text=True)
                return nom, r.returncode, r.stdout
            # Memes essais avec des moteurs differents : poussee = commande ^ exposant.
            code, sortie = 0, ""
            for exposant in EXPOSANTS_MOTEURS:
                r = subprocess.run([str(exe), exposant], env=env, capture_output=True, text=True)
                code |= r.returncode
                sortie += f"--- moteurs : poussee = commande ^ {exposant}\n{r.stdout}"
            return nom, code, sortie

        with ThreadPoolExecutor() as pool:
            resultats = list(pool.map(lancer, [("test_securites", INO), ("test_boucle_fermee", vol), ("test_vol", haut)]))

    for nom, _, sortie in resultats:
        print(f"===== {nom}\n{sortie}")
    sys.exit(1 if any(code for _, code, _ in resultats) else 0)


if __name__ == "__main__":
    main()
