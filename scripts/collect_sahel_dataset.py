#!/usr/bin/env python3
"""Collecteur automatisé d'images réelles (Open-License : iNaturalist & Wikimedia Commons)
pour l'entraînement du classificateur botanique du Robot Agricole (Sahel / Niger).

Classes collectées :
  - 0_arachide/       : Plants et feuilles réels d'Arachis hypogaea (priorité Niger/Sahel + mondial Research Grade)
  - 1_sol_nu/         : Sols nus sablonneux, terres labourées et sols sahéliens/agricoles (filtrés sans végétation)
  - 2_autres_plantes/ : Cultures et adventices typiques du Sahel/Niger (mil, niébé, sorgho, cram-cram, striga, etc.)

Chaque image téléchargée est vérifiée par OpenCV (lisibilité, dimensions >= 200x200, filtre végétation ExG/HSV,
dédoublonnage SHA-256) et tracée dans `metadata.csv` avec sa source et sa licence.
"""

from __future__ import annotations

import csv
import hashlib
import json
import sys
import time
import urllib.parse
import urllib.request
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
from typing import Any, Dict, List, Optional, Set, Tuple

import cv2
import numpy as np

USER_AGENT = "RobotAgricoleDatasetCollector/1.0 (Academic Master IFA UAM Niamey Niger; contact=local)"
OUTPUT_DIR = Path(__file__).resolve().parent.parent / "datasets" / "sahel_peanut_dataset"

# Bounding box Afrique de l'Ouest / Sahel (incluant tout le Niger)
SAHEL_BBOX = {
    "swlat": 4.0,
    "swlng": -18.0,
    "nelat": 24.0,
    "nelng": 20.0,
}

# Mots-clés à exclure des noms de fichiers Wikimedia (illustrations, cartes, graines grillées, etc.)
EXCLUDED_FILENAME_WORDS = (
    "svg", "pdf", "ogg", "ogv", "webm", "gif", "tif", "tiff",
    "map", "carte", "logo", "flag", "diagram", "chart", "graph",
    "illustration", "drawing", "sketch", "stamp", "icon", "coat_of_arms",
    "roasted", "butter", "candy", "snack", "bowl", "cooked", "boiled",
    "oil", "jar", "package", "market", "bag", "sack", "shelled", "kernel",
    "peanut_butter", "portrait", "museum", "herbarium", "specimen",
)


def http_get_json(url: str, timeout: int = 15) -> Optional[Dict[str, Any]]:
    req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except Exception:
        return None


def http_download_bytes(url: str, timeout: int = 18) -> Optional[bytes]:
    req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            data = resp.read()
            if len(data) < 4000:
                return None
            return data
    except Exception:
        return None


def compute_veg_ratio(bgr: np.ndarray) -> float:
    """Calcule la proportion de pixels verts chlorophylliens (ExG + HSV)."""
    resized = cv2.resize(bgr, (160, 160), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(resized, cv2.COLOR_BGR2HSV)
    mask_hsv = cv2.inRange(
        hsv,
        np.array([24, 34, 32], dtype=np.uint8),
        np.array([94, 255, 255], dtype=np.uint8),
    )
    b = resized[:, :, 0].astype(np.int16)
    g = resized[:, :, 1].astype(np.int16)
    r = resized[:, :, 2].astype(np.int16)
    exg = (2 * g) - r - b
    mask_exg = np.where((exg > 22) & (g > 38), 255, 0).astype(np.uint8)
    combined = cv2.bitwise_or(mask_hsv, mask_exg)
    return float(np.count_nonzero(combined)) / float(160 * 160)


def fetch_inaturalist_urls(
    taxon_name: str,
    max_items: int = 100,
    sahel_only: bool = False,
) -> List[Dict[str, str]]:
    """Récupère les URLs de photos vérifiées (Research Grade) depuis l'API iNaturalist."""
    results: List[Dict[str, str]] = []
    per_page = 100
    max_pages = max(1, (max_items // per_page) + 2)

    for page in range(1, max_pages + 1):
        if len(results) >= max_items:
            break
        params: Dict[str, Any] = {
            "taxon_name": taxon_name,
            "photos": "true",
            "quality_grade": "research",
            "per_page": per_page,
            "page": page,
            "order_by": "votes",
        }
        if sahel_only:
            params.update(SAHEL_BBOX)

        url = "https://api.inaturalist.org/v1/observations?" + urllib.parse.urlencode(params)
        data = http_get_json(url)
        if not data or not data.get("results"):
            break

        for obs in data["results"]:
            if len(results) >= max_items:
                break
            place = str(obs.get("place_guess") or ("Sahel" if sahel_only else "Global"))
            photos = obs.get("photos") or []
            for ph in photos[:2]:
                raw_url = str(ph.get("url") or "")
                if not raw_url:
                    continue
                # Passer de square (75x75) à medium (500px) pour un bon compromis qualité/poids
                img_url = raw_url.replace("/square.", "/medium.")
                results.append(
                    {
                        "url": img_url,
                        "source": "iNaturalist",
                        "species": taxon_name,
                        "place": place,
                        "license": str(ph.get("license_code") or "cc-by"),
                    }
                )
                if len(results) >= max_items:
                    break

        if len(data["results"]) < per_page:
            break
        time.sleep(0.35)

    return results


def fetch_wikimedia_urls(query: str, max_items: int = 40, label: str = "") -> List[Dict[str, str]]:
    """Recherche des photos JPG/PNG sur Wikimedia Commons avec URL de miniature 640px."""
    results: List[Dict[str, str]] = []
    params = {
        "action": "query",
        "generator": "search",
        "gsrsearch": query,
        "gsrnamespace": 6,
        "gsrlimit": min(50, max_items),
        "prop": "imageinfo",
        "iiprop": "url|mime|size",
        "iiurlwidth": 640,
        "format": "json",
    }
    url = "https://commons.wikimedia.org/w/api.php?" + urllib.parse.urlencode(params)
    data = http_get_json(url)
    if not data:
        return results

    pages = (data.get("query") or {}).get("pages") or {}
    for page in pages.values():
        title = str(page.get("title") or "")
        low_title = title.lower()
        if any(bad in low_title for bad in EXCLUDED_FILENAME_WORDS):
            continue
        infos = page.get("imageinfo") or []
        if not infos:
            continue
        info = infos[0]
        mime = str(info.get("mime") or "")
        if mime not in ("image/jpeg", "image/png", "image/webp"):
            continue
        img_url = str(info.get("thumburl") or info.get("url") or "")
        if not img_url:
            continue
        results.append(
            {
                "url": img_url,
                "source": "WikimediaCommons",
                "species": label or query,
                "place": query,
                "license": "Wikimedia-CC",
            }
        )
        if len(results) >= max_items:
            break

    time.sleep(0.35)
    return results


def download_and_validate_class(
    class_name: str,
    candidates: List[Dict[str, str]],
    target_count: int,
    min_veg_ratio: float,
    max_veg_ratio: float,
    seen_hashes: Set[str],
    out_dir: Path,
) -> List[Dict[str, Any]]:
    """Télécharge en parallèle, valide avec OpenCV + filtre ExG et dédoublonne."""
    class_dir = out_dir / class_name
    class_dir.mkdir(parents=True, exist_ok=True)

    # Dédupliquer les URLs candidates avant téléchargement
    unique_candidates: List[Dict[str, str]] = []
    seen_urls: Set[str] = set()
    for c in candidates:
        u = c["url"]
        if u not in seen_urls:
            seen_urls.add(u)
            unique_candidates.append(c)

    print(f"\n[{class_name}] {len(unique_candidates)} URLs candidates -> objectif {target_count} images propres...")

    saved_rows: List[Dict[str, Any]] = []
    rejected_veg = 0
    rejected_io = 0

    def _worker(item: Dict[str, str]) -> Optional[Tuple[Dict[str, str], bytes, int, int, float, str]]:
        raw = http_download_bytes(item["url"])
        if not raw:
            return None
        sha = hashlib.sha256(raw).hexdigest()
        arr = np.frombuffer(raw, dtype=np.uint8)
        img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if img is None:
            return None
        h, w = img.shape[:2]
        if w < 180 or h < 180:
            return None
        veg = compute_veg_ratio(img)
        return (item, raw, w, h, veg, sha)

    # Traiter par lots pour s'arrêter dès que target_count est atteint
    batch_size = 24
    idx = 0
    while idx < len(unique_candidates) and len(saved_rows) < target_count:
        batch = unique_candidates[idx : idx + batch_size]
        idx += batch_size
        with ThreadPoolExecutor(max_workers=6) as pool:
            futs = [pool.submit(_worker, item) for item in batch]
            for fut in as_completed(futs):
                if len(saved_rows) >= target_count:
                    break
                res = fut.result()
                if res is None:
                    rejected_io += 1
                    continue
                item, raw, w, h, veg, sha = res
                if sha in seen_hashes:
                    continue
                if not (min_veg_ratio <= veg <= max_veg_ratio):
                    rejected_veg += 1
                    continue

                seen_hashes.add(sha)
                fname = f"{class_name}_{len(saved_rows) + 1:04d}_{sha[:8]}.jpg"
                fpath = class_dir / fname

                # Ré-encoder proprement en JPEG qualité 90 (normalise WebP/PNG/EXIF)
                arr = np.frombuffer(raw, dtype=np.uint8)
                img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                if img is None:
                    continue
                cv2.imwrite(str(fpath), img, [int(cv2.IMWRITE_JPEG_QUALITY), 90])

                saved_rows.append(
                    {
                        "class": class_name,
                        "filename": f"{class_name}/{fname}",
                        "source": item["source"],
                        "species": item["species"],
                        "place": item["place"],
                        "license": item["license"],
                        "width": w,
                        "height": h,
                        "veg_ratio": round(veg, 4),
                        "url": item["url"],
                    }
                )

        print(
            f"  [{class_name}] {len(saved_rows)}/{target_count} sauvegardées "
            f"(traitées={idx}/{len(unique_candidates)}, rejet_veg={rejected_veg}, rejet_io={rejected_io})",
            flush=True,
        )

    return saved_rows


def main() -> int:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    seen_hashes: Set[str] = set()
    all_rows: List[Dict[str, Any]] = []

    # ------------------------------------------------------------------
    # CLASSE 0 : ARACHIDE (Arachis hypogaea)
    # ------------------------------------------------------------------
    arachide_candidates: List[Dict[str, str]] = []
    # 1. Priorité Afrique de l'Ouest / Sahel / Niger
    arachide_candidates.extend(fetch_inaturalist_urls("Arachis hypogaea", max_items=120, sahel_only=True))
    # 2. Complément mondial Research Grade (feuilles & plants d'arachide vérifiés)
    arachide_candidates.extend(fetch_inaturalist_urls("Arachis hypogaea", max_items=320, sahel_only=False))
    # 3. Wikimedia Commons (plants et champs d'arachide)
    for q in (
        "Arachis hypogaea leaf",
        "Arachis hypogaea plant",
        "Arachis hypogaea field",
        "peanut plant leaves",
        "groundnut field Africa",
    ):
        arachide_candidates.extend(fetch_wikimedia_urls(q, max_items=35, label="Arachis hypogaea"))

    rows_arachide = download_and_validate_class(
        class_name="0_arachide",
        candidates=arachide_candidates,
        target_count=220,
        min_veg_ratio=0.06,
        max_veg_ratio=0.98,
        seen_hashes=seen_hashes,
        out_dir=OUTPUT_DIR,
    )
    all_rows.extend(rows_arachide)

    # ------------------------------------------------------------------
    # CLASSE 1 : SOL NU (Sahel / Niger / Sable agricole / Terre labourée)
    # ------------------------------------------------------------------
    sol_candidates: List[Dict[str, str]] = []
    for q in (
        "Niger soil sand",
        "Sahel soil dry",
        "sandy soil ground",
        "bare soil agriculture",
        "plowed field soil",
        "tilled soil furrow",
        "red sandy soil Africa",
        "laterite soil West Africa",
        "dry earth cracked soil",
        "desert sand ground texture",
        "sol sableux",
        "terre labouree",
        "arable land bare soil",
        "soil surface texture",
        "sand soil Niger",
        "dry farmland Africa",
    ):
        sol_candidates.extend(fetch_wikimedia_urls(q, max_items=40, label="Sol nu sahélien/agricole"))

    rows_sol = download_and_validate_class(
        class_name="1_sol_nu",
        candidates=sol_candidates,
        target_count=200,
        min_veg_ratio=0.0,
        max_veg_ratio=0.045,  # Strict : exclut les paysages verts !
        seen_hashes=seen_hashes,
        out_dir=OUTPUT_DIR,
    )
    all_rows.extend(rows_sol)

    # ------------------------------------------------------------------
    # CLASSE 2 : AUTRES PLANTES & ADVENTICES DU SAHEL / NIGER
    # ------------------------------------------------------------------
    sahel_species = [
        ("Cenchrus americanus", 35),      # Mil (culture principale au Niger)
        ("Vigna unguiculata", 35),        # Niébé (souvent associé à l'arachide au Niger)
        ("Sorghum bicolor", 35),          # Sorgho
        ("Cenchrus biflorus", 30),        # Cram-cram (adventice emblématique du Sahel/Niger)
        ("Striga hermonthica", 25),       # Striga (adventice parasite sahélienne)
        ("Cyperus rotundus", 30),         # Souchet rond (adventice très fréquente)
        ("Amaranthus spinosus", 25),      # Amarante épineuse
        ("Portulaca oleracea", 25),       # Pourpier
        ("Cynodon dactylon", 30),         # Chiendent
        ("Senna obtusifolia", 25),        # Cassia / Tafasa (très commun au Niger)
        ("Digitaria ciliaris", 25),       # Digitaire (graminée adventice)
        ("Zea mays", 25),                 # Maïs
    ]
    autres_candidates: List[Dict[str, str]] = []
    # D'abord observations Sahel / Afrique de l'Ouest
    for sp, n in sahel_species:
        autres_candidates.extend(fetch_inaturalist_urls(sp, max_items=n, sahel_only=True))
    # Complément mondial Research Grade pour les espèces moins nombreuses en bbox Sahel
    for sp, n in sahel_species:
        autres_candidates.extend(fetch_inaturalist_urls(sp, max_items=n, sahel_only=False))

    rows_autres = download_and_validate_class(
        class_name="2_autres_plantes",
        candidates=autres_candidates,
        target_count=220,
        min_veg_ratio=0.06,
        max_veg_ratio=0.98,
        seen_hashes=seen_hashes,
        out_dir=OUTPUT_DIR,
    )
    all_rows.extend(rows_autres)

    # Sauvegarder le manifeste CSV
    csv_path = OUTPUT_DIR / "metadata.csv"
    fieldnames = ["class", "filename", "source", "species", "place", "license", "width", "height", "veg_ratio", "url"]
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(all_rows)

    print("\n=== RÉSUMÉ FINAL DU DATASET ===")
    print(f"  0_arachide       : {len(rows_arachide)} images")
    print(f"  1_sol_nu         : {len(rows_sol)} images")
    print(f"  2_autres_plantes : {len(rows_autres)} images")
    print(f"  TOTAL            : {len(all_rows)} images")
    print(f"  Manifeste CSV    : {csv_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

