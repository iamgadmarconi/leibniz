"""Asteroid catalog for SPICE-backed ephemerides."""

from .bodies import LeibnizBody

ASTEROID_DEFAULT_COLOR = "#8A8A8A"
ASTEROID_DEFAULT_RADIUS_KM = 50.0

ASTEROID_NUMBERS = (
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24,
    25, 26, 27, 28, 29, 30, 31, 32, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47,
    48, 49, 50, 51, 52, 53, 54, 56, 57, 58, 59, 62, 63, 65, 68, 69, 70, 71, 72, 74, 75, 76,
    77, 78, 80, 81, 83, 84, 85, 86, 87, 88, 89, 90, 91, 92, 93, 94, 95, 96, 97, 98, 99, 102,
    103, 104, 105, 106, 107, 109, 110, 111, 112, 114, 115, 117, 120, 121, 124, 127, 128, 129,
    130, 134, 135, 137, 139, 140, 141, 143, 144, 145, 146, 147, 148, 150, 154, 156, 159, 160,
    162, 163, 164, 165, 168, 171, 173, 175, 176, 181, 185, 187, 191, 192, 194, 195, 196, 200,
    201, 203, 205, 206, 209, 210, 211, 212, 213, 216, 221, 224, 225, 230, 233, 236, 238, 240,
    241, 247, 250, 259, 266, 268, 275, 276, 283, 287, 303, 304, 308, 313, 322, 324, 326, 328,
    329, 334, 335, 336, 337, 338, 344, 345, 346, 347, 349, 350, 354, 356, 357, 358, 360, 362,
    363, 365, 366, 369, 372, 373, 375, 377, 381, 385, 386, 387, 388, 389, 393, 404, 405, 407,
    409, 410, 412, 416, 419, 420, 423, 424, 426, 431, 433, 442, 444, 449, 451, 454, 455, 466,
    469, 471, 476, 481, 488, 489, 490, 491, 498, 505, 506, 508, 511, 514, 521, 532, 535, 536,
    545, 554, 566, 568, 595, 596, 602, 618, 626, 635, 654, 663, 674, 683, 690, 691, 694, 702,
    704, 705, 709, 712, 713, 739, 740, 747, 751, 762, 769, 772, 773, 776, 780, 788, 790, 791,
    804, 814, 849, 895, 909, 914, 980, 1015, 1021, 1036, 1093, 1467,
)

ASTEROID_DISPLAY_NAMES: dict[int, str] = {
    1: "Ceres", 2: "Pallas", 3: "Juno", 4: "Vesta", 5: "Astraea", 6: "Hebe", 7: "Iris", 8: "Flora", 9: "Metis", 10: "Hygiea",
    11: "Parthenope", 12: "Victoria", 13: "Egeria", 14: "Irene", 15: "Eunomia", 16: "Psyche", 17: "Thetis", 18: "Melpomene", 19: "Fortuna", 20: "Massalia",
    21: "Lutetia", 22: "Kalliope", 23: "Thalia", 24: "Themis", 25: "Phocaea", 26: "Proserpina", 27: "Euterpe", 28: "Bellona", 29: "Amphitrite", 30: "Urania",
    31: "Euphrosyne", 32: "Pomona", 34: "Circe", 35: "Leukothea", 36: "Atalante", 37: "Fides", 38: "Leda", 39: "Laetitia", 40: "Harmonia",
    41: "Daphne", 42: "Isis", 43: "Ariadne", 44: "Nysa", 45: "Eugenia", 46: "Hestia", 47: "Aglaja", 48: "Doris", 49: "Pales", 50: "Virginia",
    51: "Nemausa", 52: "52 Europa", 53: "Kalypso", 54: "Alexandra", 56: "Melete", 57: "Mnemosyne", 58: "Concordia", 59: "Elpis", 60: "Echo",
    62: "Erato", 63: "Ausonia", 65: "Cybele", 68: "Leto", 69: "Hesperia", 70: "Panopaea", 71: "Niobe", 72: "Feronia", 74: "Galatea", 75: "Eurydike",
    76: "Freia", 77: "Frigga", 78: "Diana", 80: "Sappho", 81: "Terpsichore", 83: "Beatrix", 84: "Klio", 85: "Io", 86: "Semele", 87: "Sylvia", 88: "Thisbe", 89: "Julia", 90: "Antiope",
    91: "Aegina", 92: "Undina", 93: "Minerva", 94: "Aurora", 95: "Arethusa", 96: "Aegle", 97: "Klotho", 98: "Ianthe", 99: "Dike", 100: "Hekate",
    102: "Miriam", 103: "Hera", 104: "Klymene", 105: "Artemis", 106: "Dione", 107: "Camilla", 109: "Felicitas", 110: "Lydia", 111: "Ate", 112: "Iphigenia",
    114: "Kassandra", 115: "Thyra", 117: "Lomia", 120: "Lachesis", 121: "Hermione", 124: "Alkeste", 127: "Johanna", 128: "Nemesis", 129: "Antigone", 130: "Elektra",
    134: "Sophrosyne", 135: "Hertha", 137: "Meliboea", 139: "Juewa", 140: "Siwa", 141: "Lumen", 143: "Adria", 144: "Vibilia", 145: "Adeona", 146: "Lucina", 147: "Protogeneia", 148: "Gallia", 150: "Nuwa", 154: "Bertha", 156: "Xanthippe", 159: "Aemilia", 160: "Una",
    162: "Laurentia", 163: "Erigone", 164: "Eva", 165: "Loreley", 168: "Sibylla", 171: "Ophelia", 173: "Ino", 175: "Andromache", 176: "Iduna", 181: "Eucharis", 185: "Eunike", 187: "Lamberta", 191: "Kolga", 192: "Nausikaa", 194: "Prokne", 195: "Eurykleia", 196: "Philomela", 200: "Dynamene", 201: "Penelope",
    203: "Pompeja", 205: "Martha", 206: "Hersilia", 209: "Dido", 210: "Isabella", 211: "Isolda", 212: "Medea", 213: "Lilaea", 216: "Kleopatra",
    221: "Eos", 224: "Oceana", 225: "Henrietta", 230: "Athamantis", 233: "Asterope", 236: "Honoria", 238: "Hypatia", 240: "Vanadis", 241: "Germania", 247: "Eukrate", 250: "Bettina", 259: "Aletheia", 266: "Aline", 268: "Adorea", 275: "Sapientia", 276: "Adelheid", 283: "Emma", 287: "Nephthys",
    303: "Josephina", 304: "Olga", 308: "Polyxo", 313: "Chaldaea", 322: "Phaeo", 324: "Bamberga", 326: "Tamara", 328: "Gudrun", 329: "Svea",
    334: "Chicago", 335: "Roberta", 336: "Lacadiera", 337: "Devosa", 338: "Budrosa", 344: "Desiderata", 345: "Tercidina", 346: "Hermentaria", 347: "Pariana", 349: "Dembowska", 350: "Ornamenta", 354: "Eleonora", 356: "Liguria", 357: "Ninina", 358: "Apollonia", 360: "Carlova", 362: "Havnia", 363: "Padua", 365: "Corduba", 366: "Vincentina", 369: "Aeria", 372: "Palma", 373: "Melusina", 375: "Ursula", 377: "Campania", 381: "Mirra", 385: "Ilmatar", 386: "Siegena", 387: "Aquitania", 388: "Charybdis", 389: "Industria", 393: "Lampetia",
    404: "Arsinoe", 405: "Thia", 407: "Arachne", 409: "Aspasia", 410: "Chloris", 412: "Elisabetha", 416: "Vaticana", 419: "Aurelia", 420: "Bertholda", 423: "Diotima", 424: "Gratia", 426: "Hippo", 431: "Nephele", 433: "Eros", 442: "Eichsfeldia", 444: "Gyptis", 449: "Hamburga", 451: "Patientia", 454: "Mathesis", 455: "Bruchsalia", 466: "Tisiphone", 469: "Argentina", 471: "Papagena", 476: "Hedwig", 481: "Emita", 488: "Kreusa", 489: "Comacina", 490: "Veritas", 491: "Carina", 498: "Tokio", 505: "Cava", 506: "Marion", 508: "Princetonia", 511: "Davida", 514: "Armida", 521: "Brixia", 532: "Herculina", 535: "Montague", 536: "Merapi", 545: "Messalina", 554: "Peraga", 566: "Stereoskopia", 568: "Cheruskia", 595: "Polyxena", 596: "Scheila", 602: "Marianna", 618: "Elfriede", 626: "Notburga", 635: "Vundtia", 654: "Zelinda", 663: "Gerlinde", 674: "Rachele", 683: "Lanzia", 690: "Wratislavia", 691: "Lehigh", 694: "Ekard", 702: "Alauda", 704: "Interamnia", 705: "Nimuë", 709: "Fringilla", 712: "Liviana", 713: "Luscinia", 739: "Mandeville", 740: "Cantabia", 747: "Winchester", 751: "Faina", 762: "Pulcova", 769: "Tatjana", 772: "Tanete", 773: "Irmintraud", 776: "Berbericia", 780: "Armenia", 788: "Hohensteina", 790: "Pretoria", 791: "Ani", 804: "Hispania", 814: "Tauris", 849: "Ara", 895: "Helio", 909: "Ulla", 914: "Palisana", 980: "Anacostia", 1015: "Christa", 1021: "Flammario", 1036: "Ganymed", 1093: "Freda", 1467: "Mashona",
}

ASTEROID_MU: dict[int, float] = {
    1: 62.628888644409926,
    2: 13.66587814596742,
    3: 1.920570700202588,
    4: 17.28823287917151,
    7: 1.13987232321841,
    10: 5.625147645385228,
    15: 2.023020987109828,
    16: 1.5896582441709421,
    31: 1.079371457703356,
    52: 2.683035924282179,
    65: 0.9381057563915132,
    87: 2.168232073699691,
    88: 1.18980770881219,
    107: 1.4437384031866,
    433: 0.0004463,
    511: 3.894483148170564,
    704: 2.830409639329984,
}

ASTEROID_RADIUS_KM: dict[int, float] = {
    1: 473.5333333333333,
    4: 266.0,
    16: 116.66666666666667,
    21: 53.0,
    52: 159.66666666666666,
    433: 9.333333333333334,
    511: 151.33333333333334,
}

# ---------------------------------------------------------------------------
# Raw data: number -> {name, mu, radius_km} for catalog build
# ---------------------------------------------------------------------------
_RAW_ASTEROIDS: dict[int, dict] = {
    num: {
        "name": ASTEROID_DISPLAY_NAMES.get(num, f"Asteroid {num}"),
        "mu": ASTEROID_MU.get(num, 0.0),
        "radius_km": ASTEROID_RADIUS_KM.get(num, ASTEROID_DEFAULT_RADIUS_KM),
    }
    for num in ASTEROID_NUMBERS
}


def asteroid_body_id(number: int) -> str:
    """Return the internal body id used for asteroid ephemerides."""
    return f"ast_{int(number)}"


def asteroid_spice_id(number: int) -> int:
    """Return the SPICE integer id for a numbered asteroid."""
    return 2_000_000 + int(number)


def asteroid_display_name(number: int) -> str:
    """Return a display-friendly label for an asteroid."""
    return ASTEROID_DISPLAY_NAMES.get(int(number), f"Asteroid {int(number)}")


def _build_asteroid_entry(number: int, data: dict) -> LeibnizBody:
    """Build a LeibnizBody for the asteroid catalog."""
    return LeibnizBody(
        name=data["name"],
        spice_id=asteroid_spice_id(number),
        mu=float(data["mu"]),
        radius_km=float(data["radius_km"]),
        color=ASTEROID_DEFAULT_COLOR,
    )


def _build_asteroid_catalog() -> dict[str, LeibnizBody]:
    return {
        asteroid_body_id(num): _build_asteroid_entry(num, data)
        for num, data in _RAW_ASTEROIDS.items()
    }


ASTEROID_CATALOG: dict[str, LeibnizBody] = _build_asteroid_catalog()

ASTEROID_RENDER_BODIES = tuple(
    ASTEROID_CATALOG.keys()
)

ASTEROID_PHYSICS_BODIES = tuple(
    asteroid_body_id(num)
    for num, data in _RAW_ASTEROIDS.items()
    if data["mu"] > 0.0
)


def is_asteroid_body_name(body_name: str) -> bool:
    """Return whether a body name belongs to the built-in asteroid group."""
    return str(body_name).strip().lower() in ASTEROID_CATALOG
