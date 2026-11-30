"""backend/vision/peanut_classifier.py
Classificateur IA Pré-entraîné Hors-Ligne — Modèle 3 Classes Niger :
  [0] arachide       : Arachide (Arachis hypogaea)
  [1] sol_nu         : Sol nu (tous sols agricoles du Niger — fin de ligne)
  [2] autres_plantes : Adventices et autres cultures sahéliennes (mil, sorgho, niébé, cram-cram, striga...)

Chaîne de modèles embarquables hors-ligne sur l'Unité Centrale (`ROBOT_UC`) :
1. Niveau 1A (poids pré-entraînés dans `backend/models/`) :
   - Réseau MobileNetV3-Small ONNX 3 classes via OpenCV DNN (`backend/models/mobilenetv3_peanut.onnx`)
   - Rétro-compatible automatiquement si un modèle ONNX 2 classes est chargé
   - YOLOv8n/v11 optionnel (`backend/models/yolo_peanut_pretrained.pt`) si Ultralytics disponible
2. Niveau 1B (Repli automatique 100% CPU OpenCV ExG + Contours foliaires si modèle absent).
"""

import logging
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

import cv2
import numpy as np

logger = logging.getLogger("PeanutClassifier")

_THIS_DIR = Path(__file__).resolve().parent
BACKEND_DIR = _THIS_DIR.parent if _THIS_DIR.name == "vision" else (_THIS_DIR / "backend")
MODELS_DIR = BACKEND_DIR / "models"

try:
    from ultralytics import YOLO as UltralyticsYOLO  # type: ignore
    ULTRALYTICS_AVAILABLE = True
except Exception:
    UltralyticsYOLO = None
    ULTRALYTICS_AVAILABLE = False


CLASS_PEANUT = "arachide"
CLASS_BARE_SOIL = "sol_nu"
CLASS_OTHER_PLANTS = "autres_plantes"

SPECIES_PEANUT = "Arachide détectée"
SPECIES_BARE_SOIL = "Sol Nu — Fin de ligne d'arachide"
SPECIES_OTHER_PLANTS = "Adventice / Autre plante détectée"


class PeanutPlantClassifier:
    """Classificateur 3 classes hors-ligne : Arachide vs Sol Nu vs Autres plantes/adventices."""

    def __init__(
        self,
        models_dir: Optional[Path] = None,
        confidence_threshold: float = 0.65,
        custom_predictor: Optional[Callable[[np.ndarray], Dict[str, Any]]] = None,
    ):
        self.models_dir = Path(models_dir) if models_dir else MODELS_DIR
        self.confidence_threshold = float(confidence_threshold)
        self.custom_predictor = custom_predictor

        self.yolo_weights_path = self.models_dir / "yolo_peanut_pretrained.pt"
        self.onnx_weights_path = self.models_dir / "mobilenetv3_peanut.onnx"

        self.yolo_model: Optional[Any] = None
        self.onnx_net: Optional[Any] = None
        self.onnx_loaded: bool = False
        self.num_classes: int = 3
        self.model_backend: str = "PeanutExG-Arachis-v3"

        self._try_load_pretrained_weights()

    def _try_load_pretrained_weights(self) -> None:
        """Charge automatiquement le modèle MobileNetV3 ONNX (ou YOLO si présent) depuis `backend/models/`."""
        if self.onnx_weights_path.is_file():
            try:
                self.onnx_net = cv2.dnn.readNetFromONNX(str(self.onnx_weights_path))
                self.onnx_loaded = self.onnx_net is not None and not self.onnx_net.empty()
                if self.onnx_loaded:
                    # Détecter dynamiquement 2 ou 3 classes via une passe rapide sur image vide
                    probe = np.zeros((1, 3, 224, 224), dtype=np.float32)
                    self.onnx_net.setInput(probe)
                    out_probe = self.onnx_net.forward().flatten()
                    self.num_classes = 3 if len(out_probe) >= 3 else 2
                    self.model_backend = f"MobileNetV3-Small-ONNX-{self.num_classes}cls ({self.onnx_weights_path.name})"
                    logger.info(
                        "✅ Modèle MobileNetV3-Small ONNX (%d classes) chargé : %s",
                        self.num_classes,
                        self.onnx_weights_path,
                    )
            except Exception as e:
                self.onnx_net = None
                self.onnx_loaded = False
                logger.warning("Échec chargement MobileNetV3 ONNX (%s) : %s", self.onnx_weights_path, e)

        if ULTRALYTICS_AVAILABLE and UltralyticsYOLO is not None and self.yolo_weights_path.is_file():
            try:
                self.yolo_model = UltralyticsYOLO(str(self.yolo_weights_path))
                if not self.onnx_loaded:
                    self.model_backend = f"YOLOv8-Peanut ({self.yolo_weights_path.name})"
                logger.info("✅ Poids YOLO Arachide chargés : %s", self.yolo_weights_path)
            except Exception as e:
                logger.warning("Échec chargement YOLO Arachide (%s) : %s", self.yolo_weights_path, e)

    @staticmethod
    def _extract_vegetation_mask(crop_bgr: np.ndarray) -> np.ndarray:
        """Segmente le feuillage chlorophyllien par fusion Excess Green (ExG = 2G - R - B) + HSV."""
        hsv = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2HSV)
        mask_hsv = cv2.inRange(
            hsv,
            np.array([24, 34, 32], dtype=np.uint8),
            np.array([94, 255, 255], dtype=np.uint8),
        )
        b = crop_bgr[:, :, 0].astype(np.int16)
        g = crop_bgr[:, :, 1].astype(np.int16)
        r = crop_bgr[:, :, 2].astype(np.int16)
        exg = (2 * g) - r - b
        mask_exg = np.where((exg > 22) & (g > 38), 255, 0).astype(np.uint8)
        combined = cv2.bitwise_or(mask_hsv, mask_exg)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        combined = cv2.morphologyEx(combined, cv2.MORPH_OPEN, kernel)
        combined = cv2.morphologyEx(combined, cv2.MORPH_CLOSE, kernel)
        return combined

    @staticmethod
    def _compute_exg_foliage_score(crop_bgr: np.ndarray) -> Dict[str, Any]:
        """Évalue la présence de feuillage chlorophyllien dense par OpenCV ExG + contours."""
        resized = cv2.resize(crop_bgr, (96, 96), interpolation=cv2.INTER_AREA)
        veg_mask = PeanutPlantClassifier._extract_vegetation_mask(resized)
        veg_pixels = int(np.count_nonzero(veg_mask))
        veg_ratio = float(veg_pixels) / float(96 * 96)

        if veg_ratio < 0.035:
            return {"veg_ratio": round(veg_ratio, 4), "exg_score": 0.0, "has_foliage": False}

        hsv = cv2.cvtColor(resized, cv2.COLOR_BGR2HSV)
        veg_idx = veg_mask > 0
        hues = hsv[:, :, 0][veg_idx].astype(np.float32)
        sats = hsv[:, :, 1][veg_idx].astype(np.float32)

        b_ch = resized[:, :, 0][veg_idx].astype(np.float32)
        g_ch = resized[:, :, 1][veg_idx].astype(np.float32)
        r_ch = resized[:, :, 2][veg_idx].astype(np.float32)
        exg_mean = float(np.mean((2.0 * g_ch) - r_ch - b_ch))

        hue_ok = float(np.mean((hues >= 30.0) & (hues <= 88.0)))
        mean_sat = float(np.mean(sats))

        contours, _ = cv2.findContours(veg_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        valid_area = sum(float(cv2.contourArea(c)) for c in contours if cv2.contourArea(c) >= 16.0)
        area_score = min(1.0, valid_area / float(96 * 96 * 0.14))

        exg_score = float(
            np.clip(
                0.35 * hue_ok
                + 0.25 * min(1.0, max(0.0, (mean_sat - 40.0) / 100.0))
                + 0.20 * min(1.0, max(0.0, exg_mean / 75.0))
                + 0.20 * area_score,
                0.0,
                0.99,
            )
        )
        return {"veg_ratio": round(veg_ratio, 4), "exg_score": round(exg_score, 4), "has_foliage": valid_area >= 16.0}

    def _score_single_crop(self, crop_bgr: np.ndarray) -> Dict[str, Any]:
        """Analyse 3 classes d'une vignette : arachide / sol_nu / autres_plantes."""
        if crop_bgr is None or not isinstance(crop_bgr, np.ndarray) or crop_bgr.size == 0:
            return {
                "predicted_class": CLASS_BARE_SOIL,
                "class_probabilities": {CLASS_PEANUT: 0.0, CLASS_BARE_SOIL: 1.0, CLASS_OTHER_PLANTS: 0.0},
                "is_peanut": False,
                "is_bare_soil": True,
                "is_other_plant": False,
                "peanut_confidence": 0.0,
                "label": SPECIES_BARE_SOIL,
                "vegetation_ratio": 0.0,
            }

        # Hook optionnel pour prédicteur externe injecté ou testé
        if self.custom_predictor is not None:
            pred = dict(self.custom_predictor(crop_bgr))
            conf = float(pred.get("peanut_confidence", 0.0))
            is_p = bool(pred.get("is_peanut", conf >= self.confidence_threshold))
            p_cls = str(pred.get("predicted_class", CLASS_PEANUT if is_p else CLASS_BARE_SOIL))
            probs_dict = pred.get("class_probabilities") or {
                CLASS_PEANUT: round(conf, 4),
                CLASS_BARE_SOIL: round(0.0 if is_p else (1.0 - conf), 4),
                CLASS_OTHER_PLANTS: 0.0,
            }
            lbl = (
                SPECIES_PEANUT
                if p_cls == CLASS_PEANUT
                else (SPECIES_OTHER_PLANTS if p_cls == CLASS_OTHER_PLANTS else SPECIES_BARE_SOIL)
            )
            return {
                "predicted_class": p_cls,
                "class_probabilities": probs_dict,
                "is_peanut": is_p,
                "is_bare_soil": p_cls == CLASS_BARE_SOIL,
                "is_other_plant": p_cls == CLASS_OTHER_PLANTS,
                "peanut_confidence": round(conf, 4),
                "label": lbl,
                "vegetation_ratio": float(pred.get("vegetation_ratio", 0.5 if is_p else 0.0)),
            }

        foliage = self._compute_exg_foliage_score(crop_bgr)
        veg_ratio = float(foliage["veg_ratio"])
        exg_score = float(foliage["exg_score"])

        # Niveau 1A-1 : Ultralytics YOLO optionnel si chargé (et ONNX absent)
        if self.yolo_model is not None and not self.onnx_loaded:
            try:
                results = self.yolo_model.predict(crop_bgr, verbose=False, imgsz=224)
                if results and len(results) > 0:
                    probs = getattr(results[0], "probs", None)
                    if probs is not None:
                        top_idx = int(probs.top1)
                        top_conf = float(probs.top1conf)
                        names = getattr(results[0], "names", {})
                        cls_name = str(names.get(top_idx, "")).lower()
                        is_p = ("peanut" in cls_name or "arachid" in cls_name) and top_conf >= self.confidence_threshold
                        conf = round(top_conf if is_p else 1.0 - top_conf, 4)
                        p_cls = CLASS_PEANUT if is_p else (CLASS_OTHER_PLANTS if foliage["has_foliage"] else CLASS_BARE_SOIL)
                        return {
                            "predicted_class": p_cls,
                            "class_probabilities": {
                                CLASS_PEANUT: conf,
                                CLASS_BARE_SOIL: round(0.0 if foliage["has_foliage"] else 1.0 - conf, 4),
                                CLASS_OTHER_PLANTS: round((1.0 - conf) if (not is_p and foliage["has_foliage"]) else 0.0, 4),
                            },
                            "is_peanut": is_p,
                            "is_bare_soil": p_cls == CLASS_BARE_SOIL,
                            "is_other_plant": p_cls == CLASS_OTHER_PLANTS,
                            "peanut_confidence": conf,
                            "label": SPECIES_PEANUT if is_p else (SPECIES_OTHER_PLANTS if p_cls == CLASS_OTHER_PLANTS else SPECIES_BARE_SOIL),
                            "vegetation_ratio": veg_ratio,
                        }
            except Exception as e:
                logger.debug("Fallback vers ONNX/ExG après erreur YOLO : %s", e)

        # Niveau 1A-2 : MobileNetV3-Small ONNX via OpenCV DNN
        if self.onnx_net is not None and self.onnx_loaded:
            try:
                blob = cv2.dnn.blobFromImage(
                    crop_bgr,
                    scalefactor=1.0 / 255.0,
                    size=(224, 224),
                    mean=(0.0, 0.0, 0.0),
                    swapRB=True,
                )
                self.onnx_net.setInput(blob)
                logits = self.onnx_net.forward().flatten()
                exp_l = np.exp(logits - np.max(logits))
                probs = exp_l / np.sum(exp_l)

                if len(probs) >= 3:
                    p_arachide = float(probs[0])
                    p_sol_nu = float(probs[1])
                    p_autres = float(probs[2])

                    # Garde rapide sol nu : absence totale de feuillage vert (< 3.5%) -> sol_nu
                    if not foliage["has_foliage"]:
                        adj_sol = max(p_sol_nu, 0.85)
                        adj_ara = min(p_arachide * 0.25, 0.12)
                        adj_aut = max(0.0, 1.0 - adj_sol - adj_ara)
                        return {
                            "predicted_class": CLASS_BARE_SOIL,
                            "class_probabilities": {
                                CLASS_PEANUT: round(adj_ara, 4),
                                CLASS_BARE_SOIL: round(adj_sol, 4),
                                CLASS_OTHER_PLANTS: round(adj_aut, 4),
                            },
                            "is_peanut": False,
                            "is_bare_soil": True,
                            "is_other_plant": False,
                            "peanut_confidence": round(adj_ara, 4),
                            "label": SPECIES_BARE_SOIL,
                            "vegetation_ratio": veg_ratio,
                            "onnx_score": round(p_arachide, 4),
                            "exg_score": exg_score,
                        }

                    # Fusion pondérée ONNX + ExG pour la confiance arachide,
                    # mais exigence stricte que p_arachide domine nettement p_autres et p_sol_nu !
                    combined_peanut = float(np.clip(0.80 * p_arachide + 0.20 * exg_score, 0.0, 0.99))
                    peanut_dominates = (
                        p_arachide > p_autres
                        and p_arachide > p_sol_nu
                        and (p_arachide - p_autres) >= 0.08
                    )
                    is_p = bool(peanut_dominates and combined_peanut >= self.confidence_threshold)

                    if is_p:
                        pred_cls = CLASS_PEANUT
                        lbl = SPECIES_PEANUT
                    elif p_sol_nu > p_autres and p_sol_nu >= 0.50:
                        pred_cls = CLASS_BARE_SOIL
                        lbl = SPECIES_BARE_SOIL
                    else:
                        pred_cls = CLASS_OTHER_PLANTS
                        lbl = SPECIES_OTHER_PLANTS

                    return {
                        "predicted_class": pred_cls,
                        "class_probabilities": {
                            CLASS_PEANUT: round(p_arachide, 4),
                            CLASS_BARE_SOIL: round(p_sol_nu, 4),
                            CLASS_OTHER_PLANTS: round(p_autres, 4),
                        },
                        "is_peanut": is_p,
                        "is_bare_soil": pred_cls == CLASS_BARE_SOIL,
                        "is_other_plant": pred_cls == CLASS_OTHER_PLANTS,
                        "peanut_confidence": round(combined_peanut if is_p else p_arachide, 4),
                        "label": lbl,
                        "vegetation_ratio": veg_ratio,
                        "onnx_score": round(p_arachide, 4),
                        "exg_score": exg_score,
                    }

                if len(probs) >= 2:
                    p_onnx = float(probs[0])
                    if not foliage["has_foliage"]:
                        combined_conf = min(p_onnx * 0.25, 0.18)
                    else:
                        combined_conf = float(np.clip(0.75 * p_onnx + 0.25 * exg_score, 0.0, 0.99))
                    is_p = bool(combined_conf >= self.confidence_threshold and foliage["has_foliage"])
                    pred_cls = CLASS_PEANUT if is_p else CLASS_BARE_SOIL
                    return {
                        "predicted_class": pred_cls,
                        "class_probabilities": {
                            CLASS_PEANUT: round(combined_conf, 4),
                            CLASS_BARE_SOIL: round(1.0 - combined_conf, 4),
                            CLASS_OTHER_PLANTS: 0.0,
                        },
                        "is_peanut": is_p,
                        "is_bare_soil": not is_p,
                        "is_other_plant": False,
                        "peanut_confidence": round(combined_conf, 4),
                        "label": SPECIES_PEANUT if is_p else SPECIES_BARE_SOIL,
                        "vegetation_ratio": veg_ratio,
                        "onnx_score": round(p_onnx, 4),
                        "exg_score": exg_score,
                    }
            except Exception as e:
                logger.debug("Fallback vers ExG après erreur MobileNetV3 ONNX : %s", e)

        # Niveau 1B : Repli OpenCV ExG + Contours pur
        is_p = bool(foliage["has_foliage"] and exg_score >= self.confidence_threshold)
        pred_cls = CLASS_PEANUT if is_p else CLASS_BARE_SOIL
        return {
            "predicted_class": pred_cls,
            "class_probabilities": {
                CLASS_PEANUT: round(exg_score, 4),
                CLASS_BARE_SOIL: round(1.0 - exg_score, 4),
                CLASS_OTHER_PLANTS: 0.0,
            },
            "is_peanut": is_p,
            "is_bare_soil": not is_p,
            "is_other_plant": False,
            "peanut_confidence": round(exg_score, 4),
            "label": SPECIES_PEANUT if is_p else SPECIES_BARE_SOIL,
            "vegetation_ratio": veg_ratio,
            "exg_score": exg_score,
        }

    def classify_crop(self, crop_bgr: np.ndarray) -> Dict[str, Any]:
        """Classifie une vignette isolée (ex: candidat adventice inter-rang ou plant unique)."""
        return self._score_single_crop(crop_bgr)

    def verify_peanut_crop(self, image_crops: List[np.ndarray]) -> Dict[str, Any]:
        """Prend les vignettes (`ROI crops`) extraites par OpenCV et répond en 3 classes :
        - `predicted_class`: `"arachide"` | `"sol_nu"` | `"autres_plantes"`
        - `class_probabilities`: `{"arachide": float, "sol_nu": float, "autres_plantes": float}`
        - `is_peanut`: True uniquement si la classe arachide domine et dépasse le seuil
        - `peanut_confidence`: float (0.0 à 1.0)
        - `detected_species_label`: libellé lisible en français
        """
        if not image_crops:
            return {
                "predicted_class": CLASS_BARE_SOIL,
                "class_probabilities": {CLASS_PEANUT: 0.0, CLASS_BARE_SOIL: 1.0, CLASS_OTHER_PLANTS: 0.0},
                "is_peanut": False,
                "is_bare_soil": True,
                "is_other_plant": False,
                "peanut_confidence": 0.0,
                "detected_species_label": SPECIES_BARE_SOIL,
                "crops_analyzed": 0,
                "model_backend": self.model_backend,
                "onnx_loaded": self.onnx_loaded,
                "num_classes": self.num_classes,
                "per_crop": [],
            }

        crop_results: List[Dict[str, Any]] = [self._score_single_crop(crop) for crop in image_crops]
        peanut_votes = sum(1 for sc in crop_results if sc["is_peanut"])
        other_votes = sum(1 for sc in crop_results if sc.get("is_other_plant", False))

        avg_p_arachide = round(float(np.mean([sc["class_probabilities"][CLASS_PEANUT] for sc in crop_results])), 4)
        avg_p_sol = round(float(np.mean([sc["class_probabilities"][CLASS_BARE_SOIL] for sc in crop_results])), 4)
        avg_p_autres = round(float(np.mean([sc["class_probabilities"][CLASS_OTHER_PLANTS] for sc in crop_results])), 4)

        veg_scores = [sc["peanut_confidence"] for sc in crop_results if sc["is_peanut"]]
        if veg_scores:
            avg_conf = round(float(np.mean(veg_scores)), 4)
        else:
            avg_conf = round(float(np.mean([sc["peanut_confidence"] for sc in crop_results])), 4)

        # Un rang n'est validé comme arachide que si les votes arachide dominent les votes adventices
        is_peanut = bool(
            peanut_votes >= 1
            and peanut_votes >= other_votes
            and avg_conf >= self.confidence_threshold
            and avg_p_arachide >= avg_p_autres
        )

        if is_peanut:
            pred_cls = CLASS_PEANUT
            final_label = SPECIES_PEANUT
        elif other_votes > 0 or (avg_p_autres > avg_p_sol and avg_p_autres >= 0.35):
            pred_cls = CLASS_OTHER_PLANTS
            final_label = SPECIES_OTHER_PLANTS
        else:
            pred_cls = CLASS_BARE_SOIL
            final_label = SPECIES_BARE_SOIL

        return {
            "predicted_class": pred_cls,
            "class_probabilities": {
                CLASS_PEANUT: avg_p_arachide,
                CLASS_BARE_SOIL: avg_p_sol,
                CLASS_OTHER_PLANTS: avg_p_autres,
            },
            "is_peanut": is_peanut,
            "is_bare_soil": pred_cls == CLASS_BARE_SOIL,
            "is_other_plant": pred_cls == CLASS_OTHER_PLANTS,
            "peanut_confidence": avg_conf,
            "detected_species_label": final_label,
            "crops_analyzed": len(crop_results),
            "model_backend": self.model_backend,
            "onnx_loaded": self.onnx_loaded,
            "num_classes": self.num_classes,
            "per_crop": crop_results,
        }
