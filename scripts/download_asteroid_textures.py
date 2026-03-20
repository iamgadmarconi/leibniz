import os
import re
import time
import requests
import spiceypy as spice
from pathlib import Path
from bs4 import BeautifulSoup

# Avoid warning spam when using verify=False for DAMIT (their cert chain often fails)
try:
    import urllib3
    urllib3.disable_warnings(urllib3.exceptions.InsecureRequestWarning)
except Exception:
    pass

# Paths
BSP_PATH = r"C:\Users\Gad\Documents\Code\Personal\leibniz\data\kernels\codes_300ast_20100725.bsp"
OUTPUT_DIR = Path(r"C:\Users\Gad\Documents\Code\Personal\leibniz\web\assets\asteroids")
OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

DAMIT_BROWSE_URL = "https://damit.cuni.cz/projects/damit/asteroids/browse"

# Ephemeris (BSP/SPICE) uses NAIF ID = 2000000 + asteroid_number.
# DAMIT browse page uses the same IAU asteroid number in "(N) Name" (e.g. "(4) Vesta").
# So ast_num from the BSP (naif_id - 2000000) matches DAMIT's number directly — no separate DAMIT ID.

COMMON_NAMES = {
    1: 'Ceres', 2: 'Pallas', 3: 'Juno', 4: 'Vesta', 5: 'Astraea', 6: 'Hebe', 7: 'Iris', 8: 'Flora', 9: 'Metis', 10: 'Hygiea',
    11: 'Parthenope', 12: 'Victoria', 13: 'Egeria', 14: 'Irene', 15: 'Eunomia', 16: 'Psyche', 17: 'Thetis', 18: 'Melpomene', 19: 'Fortuna', 20: 'Massalia',
    21: 'Lutetia', 22: 'Kalliope', 23: 'Thalia', 24: 'Themis', 25: 'Phocaea', 26: 'Proserpina', 27: 'Euterpe', 28: 'Bellona', 29: 'Amphitrite', 30: 'Urania',
    31: 'Euphrosyne', 32: 'Pomona', 33: 'Polyhymnia', 34: 'Circe', 35: 'Leukothea', 36: 'Atalante', 37: 'Fides', 38: 'Leda', 39: 'Laetitia', 40: 'Harmonia',
    41: 'Daphne', 42: 'Isis', 43: 'Ariadne', 44: 'Nysa', 45: 'Eugenia', 46: 'Hestia', 47: 'Aglaja', 48: 'Doris', 49: 'Pales', 50: 'Virginia',
    51: 'Nemausa', 52: 'Europa', 53: 'Kalypso', 54: 'Alexandra', 55: 'Pandora', 56: 'Melete', 57: 'Mnemosyne', 58: 'Concordia', 59: 'Elpis', 60: 'Echo',
    61: 'Danae', 62: 'Erato', 63: 'Ausonia', 64: 'Angelina', 65: 'Cybele', 66: 'Maja', 67: 'Asia', 68: 'Leto', 69: 'Hesperia', 70: 'Panopaea',
    71: 'Niobe', 72: 'Feronia', 73: 'Klytia', 74: 'Galatea', 75: 'Eurydike', 76: 'Freia', 77: 'Frigga', 78: 'Diana', 79: 'Eurynome', 80: 'Sappho',
    81: 'Terpsichore', 82: 'Alkmene', 83: 'Beatrix', 84: 'Klio', 85: 'Io', 86: 'Semele', 87: 'Sylvia', 88: 'Thisbe', 89: 'Julia', 90: 'Antiope',
    91: 'Aegina', 92: 'Undina', 93: 'Minerva', 94: 'Aurora', 95: 'Arethusa', 96: 'Aegle', 97: 'Klotho', 98: 'Ianthe', 99: 'Dike', 100: 'Hekate',
    216: 'Kleopatra', 243: 'Ida', 433: 'Eros', 951: 'Gaspra', 2867: 'Steins', 4179: 'Toutatis',
    4979: 'Otawara', 5535: 'Annefrank', 25143: 'Itokawa', 101955: 'Bennu', 162173: 'Ryugu',
    486958: 'Arrokoth', 65803: 'Didymos', 152830: 'Dinkinesh', 153591: '1999_KW4'
}

def parse_bsp(bsp_file):
    print(f"Loading SPICE kernel: {bsp_file}")
    spice.furnsh(bsp_file)
    cell = spice.stypes.SPICEINT_CELL(100000)
    spice.spkobj(bsp_file, cell)
    
    count = spice.card(cell)
    print(f"Total objects found in SPK: {count}")
    
    asteroids = []
    for i in range(count):
        naif_id = cell[i]
        if naif_id > 2000000:
            ast_num = naif_id - 2000000
            asteroids.append((ast_num, naif_id))
            
    spice.kclear()
    return asteroids
    
def get_name(ast_num):
    """Return display name for asteroid (from local dict or number)."""
    return COMMON_NAMES.get(ast_num, str(ast_num))

def download_file(url, out_path, chunk_size=8192, verify=True):
    """Download url to out_path. Returns True on 200 and success."""
    headers = {'User-Agent': 'Mozilla/5.0 (Windows NT 10.0; Win64; x64)'}
    try:
        with requests.get(url, headers=headers, stream=True, timeout=10, verify=verify) as r:
            if r.status_code != 200:
                return False
            cl = int(r.headers.get('content-length', 0))
            if cl > 0:
                with open(out_path, 'wb') as f:
                    for chunk in r.iter_content(chunk_size=chunk_size):
                        f.write(chunk)
                return True
            # No Content-Length; read body and write
            data = r.content
            with open(out_path, 'wb') as f:
                f.write(data)
            return True
    except:
        return False

def check_exists(url, headers, verify=True):
    try:
        # Some servers block HEAD, so we do a range request if needed, but HEAD is standard.
        r = requests.head(url, headers=headers, timeout=5, verify=verify)
        if r.status_code == 200 and int(r.headers.get('content-length', 0)) > 100:
            return True
        return False
    except:
        return False


def build_damit_catalog():
    """Scrape DAMIT browse page(s) and map asteroid number -> list of shape.obj URLs.
    Asteroid number here is the IAU number (same as ephemeris ast_num = NAIF ID - 2000000).
    Fetches all pages (browse is paginated; page 1 has 1-15, page 2 has 16+, etc.).
    """
    catalog = {}
    headers = {'User-Agent': 'Mozilla/5.0 (Windows NT 10.0; Win64; x64)'}
    base_url = DAMIT_BROWSE_URL.rstrip('/')
    page = 1
    max_pages = 500  # safety limit
    while page <= max_pages:
        url = f"{base_url}/page:{page}" if page > 1 else base_url
        try:
            r = requests.get(url, headers=headers, timeout=15, verify=False)
            r.raise_for_status()
        except Exception as e:
            if page == 1:
                print(f"  [DAMIT] Could not fetch browse page: {e}")
            break
        soup = BeautifulSoup(r.text, 'html.parser')
        current_ast = None
        ast_re = re.compile(r'^\((\d+)\)\s')
        count_on_page = 0
        for a in soup.find_all('a', href=True):
            text = (a.get_text() or '').strip()
            href = a['href']
            m = ast_re.match(text)
            if m:
                current_ast = int(m.group(1))
                count_on_page += 1
            if current_ast is not None and 'AsteroidModel' in href and 'shape.obj' in href:
                full_url = href if href.startswith('http') else f"https://damit.cuni.cz{href}"
                catalog.setdefault(current_ast, []).append(full_url)
        if count_on_page == 0:
            break
        page += 1
        if page <= max_pages:
            time.sleep(0.5)  # be nice to the server between pages
    print(f"  [DAMIT] Catalog: {len(catalog)} asteroids with shape models (from {page - 1} page(s)).")
    return catalog


def pull_asteroid(ast_num, ast_dir, damit_catalog, headers):
    """Download shape.obj and spin.txt from DAMIT for this asteroid number."""
    urls = damit_catalog.get(ast_num)
    if not urls:
        return False
    obj_dest = ast_dir / f"{ast_num}.obj"
    spin_dest = ast_dir / "spin.txt"
    verify = False

    # Download shape.obj if missing
    if not obj_dest.exists():
        for obj_url in urls:
            if not check_exists(obj_url, headers, verify=verify):
                continue
            print(f"      [DAMIT OBJ] -> {obj_url}")
            if download_file(obj_url, obj_dest, verify=verify):
                print("        -> OK")
                break
        else:
            return False

    # Download spin.txt if missing (same model path as shape.obj, different filename).
    # Don't use HEAD check — server may not send Content-Length for .txt; try GET directly.
    if not spin_dest.exists():
        for obj_url in urls:
            spin_url = obj_url.replace("shape.obj", "spin.txt")
            if download_file(spin_url, spin_dest, verify=verify):
                print(f"      [DAMIT spin.txt] -> {spin_url}")
                print("        -> OK")
                break

    return True


def main():
    asteroids = parse_bsp(BSP_PATH)
    print(f"Found {len(asteroids)} asteroids in the BSP.")
    
    headers = {'User-Agent': 'Mozilla/5.0 (Windows NT 10.0; Win64; x64)'}
    print("Building DAMIT catalog from https://damit.cuni.cz/projects/damit/asteroids/browse ...")
    damit_catalog = build_damit_catalog()
    
    for ast_num, naif_id in asteroids:
        name = get_name(ast_num)
        print(f"\nProcessing {name} (#{ast_num})")
        
        ast_dir = OUTPUT_DIR / str(ast_num)
        ast_dir.mkdir(exist_ok=True)
        
        success = pull_asteroid(ast_num, ast_dir, damit_catalog, headers)
        if not success:
            print(f"  [-] No DAMIT model for {name} (#{ast_num}).")
            
if __name__ == '__main__':
    main()
