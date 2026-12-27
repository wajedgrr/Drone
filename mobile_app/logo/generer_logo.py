"""Dessine le logo et crée toutes les icônes Android et iOS.

Usage : python logo/generer_logo.py  (demande Pillow)
"""
from math import cos, radians, sin
from pathlib import Path

from PIL import Image, ImageDraw

APP = Path(__file__).resolve().parent.parent
N = 2048  # taille de dessin, réduite ensuite
HAUT, BAS = (43, 143, 176), (13, 59, 78)
BLANC, ORANGE, FONCE = (255, 255, 255, 255), (255, 176, 46, 255), (13, 59, 78, 255)


def fond(n):
    bande = Image.new("RGB", (1, n))
    for y in range(n):
        bande.putpixel((0, y), tuple(round(a + (b - a) * y / (n - 1)) for a, b in zip(HAUT, BAS)))
    return bande.resize((n, n)).convert("RGBA")


def trait(d, points, largeur, couleur):
    d.line(points, fill=couleur, width=round(largeur), joint="curve")
    for x, y in points:
        d.ellipse([x - largeur / 2, y - largeur / 2, x + largeur / 2, y + largeur / 2], fill=couleur)


def drone(taille):
    """Drone vu de dessus, l'avant (en orange) vers le haut. `taille` : part de l'image occupée."""
    im = Image.new("RGBA", (N, N), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    c, u = N / 2, N * taille / 2  # u : demi-largeur du drone
    r, e = u * 0.40, u * 0.60  # rayon d'une hélice, écart au centre
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = c + sx * e, c + sy * e
            couleur = ORANGE if sy < 0 else BLANC
            k = 1 - (r + 0.03 * u) / (e * 2**0.5)  # le bras s'arrête au cercle
            trait(d, [(c, c), (c + sx * e * k, c + sy * e * k)], u * 0.13, BLANC)
            d.ellipse([x - r, y - r, x + r, y + r], outline=couleur, width=round(u * 0.075))
            a = radians(-45 * sx * sy)
            p = r * 0.56
            trait(d, [(x - p * cos(a), y - p * sin(a)), (x + p * cos(a), y + p * sin(a))], u * 0.11, couleur)
    b = u * 0.32
    d.rounded_rectangle([c - b, c - b, c + b, c + b], radius=b * 0.42, fill=BLANC)
    w = [(-0.62, -0.42), (-0.32, 0.44), (0, -0.20), (0.32, 0.44), (0.62, -0.42)]
    trait(d, [(c + px * b, c + py * b) for px, py in w], b * 0.23, FONCE)
    return im


def enregistrer(im, chemin, n):
    chemin.parent.mkdir(parents=True, exist_ok=True)
    im.resize((n, n), Image.LANCZOS).save(chemin, optimize=True)


carre = Image.alpha_composite(fond(N), drone(0.80))
masque = Image.new("L", (N, N), 0)
ImageDraw.Draw(masque).rounded_rectangle([0, 0, N - 1, N - 1], radius=N * 0.22, fill=255)
arrondi = carre.copy()
arrondi.putalpha(masque)
enregistrer(arrondi, APP / "logo/logo.png", 512)

res = APP / "android/app/src/main/res"
avant = drone(0.49)  # Android peut rogner jusqu'au cercle central de 61 %
arriere = fond(N)
for nom, k in {"mdpi": 1, "hdpi": 1.5, "xhdpi": 2, "xxhdpi": 3, "xxxhdpi": 4}.items():
    enregistrer(arrondi, res / f"mipmap-{nom}/ic_launcher.png", round(48 * k))
    enregistrer(avant, res / f"mipmap-{nom}/ic_launcher_foreground.png", round(108 * k))
    enregistrer(arriere, res / f"mipmap-{nom}/ic_launcher_background.png", round(108 * k))

# iOS refuse la transparence : image carrée, sans canal alpha.
for f in (APP / "ios/Runner/Assets.xcassets/AppIcon.appiconset").glob("*.png"):
    enregistrer(carre.convert("RGB"), f, Image.open(f).width)
