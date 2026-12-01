"""tests/test_vision_model_lab.py
Tests automatisés du « Labo Vision IA — Tester les Modèles » :
- Endpoint POST /api/vision/test-image sur les 3 vraies fixtures holdout (arachide, sol nu, autres plantes)
- Validation des erreurs HTTP 400 (extension invalide, fichier corrompu, fichier vide)
- Mode run_yolo=false
- Présence de l'interface Labo Vision IA côté Desktop (wizard_navigator.js) et Mobile (mobile.html)
"""

from pathlib import Path
import pytest
from fastapi.testclient import TestClient

from main import app

FIXTURES_DIR = Path(__file__).resolve().parent / "fixtures" / "vision"


@pytest.mark.parametrize(
    "filename,expected_class,expected_label",
    [
        ("arachide_sample.jpg", "arachide", "Arachide (Arachis hypogaea)"),
        ("sol_nu_sample.jpg", "sol_nu", "Sol nu"),
        ("autres_plantes_sample.jpg", "autres_plantes", "Autres plantes / Adventices"),
    ],
)
def test_vision_lab_real_fixtures_3class(filename: str, expected_class: str, expected_label: str):
    """Vérifie l'inférence réelle 3 classes ONNX + ExG/HSV + YOLOv8n sur chaque fixture terrain."""
    img_path = FIXTURES_DIR / filename
    assert img_path.is_file(), f"Fixture introuvable : {img_path}"

    with TestClient(app) as client:
        with img_path.open("rb") as f:
            resp = client.post(
                "/api/vision/test-image",
                files={"file": (filename, f, "image/jpeg")},
                data={"run_yolo": "true"},
            )

    assert resp.status_code == 200, resp.text
    data = resp.json()

    assert data["predicted_class"] == expected_class
    assert data["predicted_label"] == expected_label
    assert 0.0 < float(data["confidence"]) <= 1.0

    probs = data["probabilities"]
    assert set(probs.keys()) == {"arachide", "sol_nu", "autres_plantes"}
    for cls_k, val in probs.items():
        assert 0.0 <= float(val) <= 1.0, f"Probabilité hors bornes pour {cls_k}: {val}"

    assert float(data["latency_ms"]) > 0.0
    assert data["yolo_latency_ms"] is not None and float(data["yolo_latency_ms"]) >= 0.0
    assert 0.0 <= float(data["veg_ratio"]) <= 100.0
    assert isinstance(data["yolo_detections"], list)

    model_info = data["model_info"]
    assert model_info["model_file"] == "mobilenetv3_peanut.onnx"
    assert model_info["num_classes"] == 3
    assert model_info["input_resolution"] == "224x224"
    assert model_info["onnx_loaded"] is True

    assert isinstance(data["annotated_image_b64"], str)
    assert data["annotated_image_b64"].startswith("data:image/jpeg;base64,")


def test_vision_lab_without_yolo():
    """Vérifie que run_yolo=false désactive YOLOv8n tout en conservant MobileNetV3 + ExG."""
    img_path = FIXTURES_DIR / "sol_nu_sample.jpg"
    with TestClient(app) as client:
        with img_path.open("rb") as f:
            resp = client.post(
                "/api/vision/test-image",
                files={"file": ("sol_nu_sample.jpg", f, "image/jpeg")},
                data={"run_yolo": "false"},
            )

    assert resp.status_code == 200, resp.text
    data = resp.json()
    assert data["predicted_class"] == "sol_nu"
    assert data["yolo_latency_ms"] is None
    assert data["yolo_detections"] == []
    assert float(data["latency_ms"]) > 0.0


def test_vision_lab_invalid_files_return_400():
    """Vérifie le rejet propre en HTTP 400 pour extension non supportée, fichier corrompu ou vide."""
    with TestClient(app) as client:
        # 1. Extension invalide (.txt)
        r_ext = client.post(
            "/api/vision/test-image",
            files={"file": ("notes.txt", b"hello world", "text/plain")},
        )
        assert r_ext.status_code == 400

        # 2. Image JPEG corrompue
        r_corrupt = client.post(
            "/api/vision/test-image",
            files={"file": ("broken.jpg", b"not-a-valid-jpeg-payload", "image/jpeg")},
        )
        assert r_corrupt.status_code == 400

        # 3. Fichier vide
        r_empty = client.post(
            "/api/vision/test-image",
            files={"file": ("empty.jpg", b"", "image/jpeg")},
        )
        assert r_empty.status_code == 400


def test_vision_lab_ui_assets_served():
    """Vérifie que les assets et entrées du Labo Vision IA sont bien servis sur Desktop et Mobile."""
    with TestClient(app) as client:
        r_idx = client.get("/")
        assert r_idx.status_code == 200
        assert "/static/css/vision_lab.css" in r_idx.text

        r_mob = client.get("/mobile")
        assert r_mob.status_code == 200
        assert "tabBtnVisionLab" in r_mob.text
        assert "viewVisionLab" in r_mob.text

        r_wiz = client.get("/static/js/ui/wizard_navigator.js")
        assert r_wiz.status_code == 200
        assert "Outils &amp; Diagnostic IA" in r_wiz.text
        assert "openVisionLab" in r_wiz.text

        r_lab = client.get("/static/js/ui/vision_lab.js")
        assert r_lab.status_code == 200
        assert "/api/vision/test-image" in r_lab.text

