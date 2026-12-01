#!/usr/bin/env python3
"""Entraînement MobileNetV3-Small 3 classes (Arachide, Sol Nu du Niger, Autres Plantes/Adventices)
selon un protocole académique strict 70 / 15 / 15 (Train / Validation / Test indépendant verrouillé)
et export ONNX strictement compatible `cv2.dnn.readNetFromONNX()`.

Classes (ordre strict) :
  0: arachide       (0_arachide)
  1: sol_nu         (1_sol_nu)
  2: autres_plantes (2_autres_plantes)
"""

from __future__ import annotations

import csv
import hashlib
import io
import json
import random
import sys
import time
import types
from pathlib import Path
from typing import Any, Dict, List, Tuple

# Compatibilité pyenv Python sans extensions natives _bz2 / _lzma (non utilisées par notre dataset)
for _mod_name, _cls_name in (("bz2", "BZ2File"), ("lzma", "LZMAFile")):
    if _mod_name not in sys.modules:
        try:
            __import__(_mod_name)
        except ModuleNotFoundError:
            _stub = types.ModuleType(_mod_name)
            setattr(_stub, _cls_name, io.BytesIO)
            _stub.open = open
            if _mod_name == "lzma":
                _stub.FORMAT_AUTO = 0
                _stub.FORMAT_XZ = 1
                _stub.FORMAT_ALONE = 2
            sys.modules[_mod_name] = _stub

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import torch
import torch.nn as nn
from PIL import Image
from sklearn.metrics import (
    accuracy_score,
    classification_report,
    confusion_matrix,
    f1_score,
    precision_recall_fscore_support,
)
from sklearn.model_selection import train_test_split
from torch.utils.data import DataLoader, Dataset
from torchvision import models, transforms

SEED = 42
ROOT = Path(__file__).resolve().parent.parent
DATASET_DIR = ROOT / "datasets" / "sahel_peanut_dataset"
REPORT_DIR = DATASET_DIR / "training_report"
SPLITS_CSV_PATH = DATASET_DIR / "splits_70_15_15.csv"
METADATA_CSV_PATH = DATASET_DIR / "metadata.csv"
ONNX_OUT_PATH = ROOT / "robot_uc" / "backend" / "models" / "mobilenetv3_peanut.onnx"

CLASS_FOLDERS = ["0_arachide", "1_sol_nu", "2_autres_plantes"]
CLASS_NAMES = ["arachide", "sol_nu", "autres_plantes"]
CLASS_LABELS_FR = ["Arachide", "Sol nu", "Autres plantes"]


def set_seed(seed: int = SEED) -> None:
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)


class NigerFieldDataset(Dataset):
    def __init__(self, samples: List[Tuple[Path, int]], transform=None):
        self.samples = samples
        self.transform = transform

    def __len__(self) -> int:
        return len(self.samples)

    def __getitem__(self, idx: int):
        path, label = self.samples[idx]
        bgr = cv2.imread(str(path))
        if bgr is None:
            img = Image.open(path).convert("RGB")
        else:
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            img = Image.fromarray(rgb)
        if self.transform is not None:
            img = self.transform(img)
        return img, label


def cv2_resize_224(pil_img: Image.Image) -> Image.Image:
    """Redimensionnement identique à cv2.dnn.blobFromImage (INTER_LINEAR) pour zéro dérive PyTorch/ONNX."""
    arr = np.asarray(pil_img)
    resized = cv2.resize(arr, (224, 224), interpolation=cv2.INTER_LINEAR)
    return Image.fromarray(resized)


class NormalizedMobileNetV3(nn.Module):
    """Encapsule la normalisation ImageNet dans le graphe ONNX afin que cv2.dnn
    puisse envoyer directement un blob RGB [0..1] (scalefactor=1/255, swapRB=True)."""

    def __init__(self, num_classes: int = 3):
        super().__init__()
        self.register_buffer("mean", torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1))
        self.register_buffer("std", torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1))
        backbone = models.mobilenet_v3_small(weights=models.MobileNet_V3_Small_Weights.DEFAULT)
        in_features = backbone.classifier[-1].in_features
        backbone.classifier[-1] = nn.Linear(in_features, num_classes)
        self.model = backbone

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        x_norm = (x - self.mean) / self.std
        return self.model(x_norm)


def load_samples() -> Tuple[List[Tuple[Path, int]], List[int]]:
    samples: List[Tuple[Path, int]] = []
    labels: List[int] = []
    for cls_idx, folder in enumerate(CLASS_FOLDERS):
        cls_dir = DATASET_DIR / folder
        files = sorted(cls_dir.glob("*.jpg"))
        for f in files:
            samples.append((f, cls_idx))
            labels.append(cls_idx)
    return samples, labels


def create_strict_70_15_15_splits(
    samples: List[Tuple[Path, int]], labels: List[int]
) -> Tuple[List[Tuple[Path, int]], List[Tuple[Path, int]], List[Tuple[Path, int]]]:
    """Découpe stratifiée stricte 70 / 15 / 15 avec vérification anti-fuite (nom, MD5, URL)
    et sauvegarde dans `splits_70_15_15.csv` + colonne `split` dans `metadata.csv`.
    """
    assert len(samples) == 457, f"Attendu 457 images vérifiées, trouvé {len(samples)}"

    # 15 % réservés strictement pour le Test indépendant (69 images)
    rem_samples, test_samples = train_test_split(
        samples, test_size=69, stratify=labels, random_state=SEED
    )
    rem_labels = [y for _, y in rem_samples]
    # 15 % réservés pour la Validation (69 images), reste = Train (319 images)
    train_samples, val_samples = train_test_split(
        rem_samples, test_size=69, stratify=rem_labels, random_state=SEED
    )

    def _counts(sub: List[Tuple[Path, int]]) -> List[int]:
        return [sum(1 for _, y in sub if y == c) for c in range(3)]

    tr_c, va_c, te_c = _counts(train_samples), _counts(val_samples), _counts(test_samples)
    assert tr_c == [121, 84, 114], f"Effectifs train inattendus : {tr_c}"
    assert va_c == [26, 18, 25], f"Effectifs val inattendus : {va_c}"
    assert te_c == [26, 18, 25], f"Effectifs test inattendus : {te_c}"

    # Vérification anti-fuite stricte (nom de fichier, hash MD5, URL)
    meta_rows = list(csv.DictReader(METADATA_CSV_PATH.open(encoding="utf-8")))
    url_by_file = {r["filename"]: str(r.get("url") or "").strip() for r in meta_rows}

    split_signatures: Dict[str, Dict[str, set]] = {}
    split_by_filename: Dict[str, str] = {}
    split_csv_rows: List[Dict[str, str]] = []

    for split_name, sub in (("train", train_samples), ("val", val_samples), ("test", test_samples)):
        fset, md5set, urlset = set(), set(), set()
        for fpath, cls_idx in sub:
            rel = f"{fpath.parent.name}/{fpath.name}"
            md5 = hashlib.md5(fpath.read_bytes()).hexdigest()
            url = url_by_file.get(rel, "")
            fset.add(rel)
            md5set.add(md5)
            if url:
                urlset.add(url)
            split_by_filename[rel] = split_name
            split_csv_rows.append({
                "split": split_name,
                "class": CLASS_FOLDERS[cls_idx],
                "filename": rel,
            })
        split_signatures[split_name] = {"files": fset, "md5": md5set, "url": urlset}

    for a, b in (("train", "val"), ("train", "test"), ("val", "test")):
        assert not (split_signatures[a]["files"] & split_signatures[b]["files"]), f"Fuite filename {a}/{b}"
        assert not (split_signatures[a]["md5"] & split_signatures[b]["md5"]), f"Fuite MD5 {a}/{b}"
        assert not (split_signatures[a]["url"] & split_signatures[b]["url"]), f"Fuite URL {a}/{b}"

    # Sauvegarder splits_70_15_15.csv
    with SPLITS_CSV_PATH.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=["split", "class", "filename"])
        writer.writeheader()
        writer.writerows(split_csv_rows)

    # Mettre à jour la colonne `split` dans metadata.csv sans dupliquer les colonnes
    base_fields = [k for k in meta_rows[0].keys() if k != "split"]
    fieldnames = ["split"] + base_fields
    for r in meta_rows:
        r["split"] = split_by_filename.get(r["filename"], "unknown")
        assert r["split"] in ("train", "val", "test"), f"Ligne metadata orpheline : {r['filename']}"
    with METADATA_CSV_PATH.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(meta_rows)

    print(
        f"Découpage strict 70/15/15 vérifié (0 fuite nom/MD5/URL) :\n"
        f"  train : {tr_c} (total={sum(tr_c)}, {100*sum(tr_c)/len(samples):.1f}%)\n"
        f"  val   : {va_c} (total={sum(va_c)}, {100*sum(va_c)/len(samples):.1f}%)\n"
        f"  test  : {te_c} (total={sum(te_c)}, {100*sum(te_c)/len(samples):.1f}%) [VERROUILLÉ]"
    )
    return train_samples, val_samples, test_samples


@torch.no_grad()
def evaluate_pytorch(
    model: nn.Module, loader: DataLoader, device: torch.device
) -> Dict[str, Any]:
    model.eval()
    all_preds: List[int] = []
    all_targets: List[int] = []
    for xb, yb in loader:
        xb = xb.to(device)
        logits = model(xb)
        preds = logits.argmax(dim=1).cpu().numpy()
        all_preds.extend(preds.tolist())
        all_targets.extend(yb.numpy().tolist())
    y_true = np.array(all_targets)
    y_pred = np.array(all_preds)
    acc = float(accuracy_score(y_true, y_pred))
    macro_f1 = float(f1_score(y_true, y_pred, average="macro"))
    cm = confusion_matrix(y_true, y_pred, labels=[0, 1, 2])
    prec, rec, f1_per_cls, supp = precision_recall_fscore_support(
        y_true, y_pred, labels=[0, 1, 2], zero_division=0
    )
    return {
        "accuracy": round(acc, 4),
        "macro_f1": round(macro_f1, 4),
        "y_true": y_true,
        "y_pred": y_pred,
        "confusion_matrix": cm,
        "per_class": {
            CLASS_NAMES[i]: {
                "precision": round(float(prec[i]), 4),
                "recall": round(float(rec[i]), 4),
                "f1": round(float(f1_per_cls[i]), 4),
                "support": int(supp[i]),
            }
            for i in range(3)
        },
    }


def evaluate_onnx_cv2(
    onnx_path: Path,
    pt_model: nn.Module,
    samples: List[Tuple[Path, int]],
    measure_latency: bool = True,
) -> Dict[str, Any]:
    net = cv2.dnn.readNetFromONNX(str(onnx_path))
    assert not net.empty(), "cv2.dnn.readNetFromONNX returned empty network!"

    y_true: List[int] = []
    y_pred: List[int] = []
    latencies_ms: List[float] = []
    max_prob_diff = 0.0

    pt_model.eval()
    for i, (fpath, true_y) in enumerate(samples):
        bgr = cv2.imread(str(fpath))
        assert bgr is not None, f"Image illisible : {fpath}"
        blob = cv2.dnn.blobFromImage(
            bgr, scalefactor=1.0 / 255.0, size=(224, 224), mean=(0.0, 0.0, 0.0), swapRB=True
        )
        t0 = time.perf_counter()
        net.setInput(blob)
        out_cv = net.forward()
        dt_ms = (time.perf_counter() - t0) * 1000.0
        if measure_latency and i >= 3:
            latencies_ms.append(dt_ms)

        assert out_cv.shape == (1, 3), f"Forme ONNX inattendue : {out_cv.shape}"
        logits_cv = out_cv.flatten()
        e_cv = np.exp(logits_cv - np.max(logits_cv))
        p_cv = e_cv / np.sum(e_cv)

        with torch.no_grad():
            pt_logits = pt_model(torch.from_numpy(blob)).numpy().flatten()
            e_pt = np.exp(pt_logits - np.max(pt_logits))
            p_pt = e_pt / np.sum(e_pt)
            max_prob_diff = max(max_prob_diff, float(np.max(np.abs(p_cv - p_pt))))

        y_true.append(true_y)
        y_pred.append(int(np.argmax(p_cv)))

    y_true_arr = np.array(y_true)
    y_pred_arr = np.array(y_pred)
    acc = float(accuracy_score(y_true_arr, y_pred_arr))
    macro_f1 = float(f1_score(y_true_arr, y_pred_arr, average="macro"))
    cm = confusion_matrix(y_true_arr, y_pred_arr, labels=[0, 1, 2])
    prec, rec, f1_per_cls, supp = precision_recall_fscore_support(
        y_true_arr, y_pred_arr, labels=[0, 1, 2], zero_division=0
    )
    return {
        "accuracy": round(acc, 4),
        "macro_f1": round(macro_f1, 4),
        "max_pytorch_vs_cv2_prob_diff": round(max_prob_diff, 6),
        "mean_latency_ms": round(float(np.mean(latencies_ms)), 2) if latencies_ms else 0.0,
        "p95_latency_ms": round(float(np.percentile(latencies_ms, 95)), 2) if latencies_ms else 0.0,
        "confusion_matrix": cm,
        "per_class": {
            CLASS_NAMES[i]: {
                "precision": round(float(prec[i]), 4),
                "recall": round(float(rec[i]), 4),
                "f1": round(float(f1_per_cls[i]), 4),
                "support": int(supp[i]),
            }
            for i in range(3)
        },
        "y_true": y_true_arr,
        "y_pred": y_pred_arr,
    }


def plot_confusion_matrix(cm: np.ndarray, title: str, out_path: Path) -> None:
    fig, ax = plt.subplots(figsize=(6.4, 5.5), dpi=180)
    im = ax.imshow(cm, interpolation="nearest", cmap=plt.cm.Greens)
    ax.figure.colorbar(im, ax=ax, fraction=0.046, pad=0.04)
    ax.set(
        xticks=np.arange(len(CLASS_LABELS_FR)),
        yticks=np.arange(len(CLASS_LABELS_FR)),
        xticklabels=CLASS_LABELS_FR,
        yticklabels=CLASS_LABELS_FR,
        ylabel="Classe réelle",
        xlabel="Classe prédite",
        title=title,
    )
    plt.setp(ax.get_xticklabels(), rotation=18, ha="right", rotation_mode="anchor")

    thresh = cm.max() / 2.0 if cm.max() > 0 else 0.5
    row_sums = cm.sum(axis=1, keepdims=True)
    for i in range(cm.shape[0]):
        for j in range(cm.shape[1]):
            pct = (100.0 * cm[i, j] / row_sums[i, 0]) if row_sums[i, 0] > 0 else 0.0
            ax.text(
                j, i, f"{cm[i, j]}\n({pct:.1f}%)",
                ha="center", va="center",
                color="white" if cm[i, j] > thresh else "#0f172a",
                fontsize=10.5, fontweight="bold",
            )
    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def plot_curves(history: List[Dict[str, float]], best_epoch: int, out_path: Path) -> None:
    epochs = [h["epoch"] for h in history]
    train_loss = [h["train_loss"] for h in history]
    train_f1 = [h["train_macro_f1"] * 100.0 for h in history]
    val_acc = [h["val_acc"] * 100.0 for h in history]
    val_f1 = [h["val_macro_f1"] * 100.0 for h in history]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.0, 4.4), dpi=160)
    ax1.plot(epochs, train_loss, marker="o", color="#0ea5e9", linewidth=2, label="Loss Train")
    ax1.axvline(best_epoch, color="#10b981", linestyle="--", alpha=0.75, label=f"Best Checkpoint (Ep. {best_epoch})")
    ax1.set_title("Perte d'entraînement (CrossEntropy pondérée)")
    ax1.set_xlabel("Époque")
    ax1.set_ylabel("Loss")
    ax1.legend()
    ax1.grid(True, alpha=0.3)

    ax2.plot(epochs, train_f1, marker="^", linestyle="--", label="Macro-F1 Train (%)", color="#6366f1", linewidth=1.8)
    ax2.plot(epochs, val_f1, marker="s", label="Macro-F1 Validation (%)", color="#f59e0b", linewidth=2.2)
    ax2.plot(epochs, val_acc, marker="o", label="Accuracy Validation (%)", color="#10b981", linewidth=2)
    ax2.axvline(best_epoch, color="#10b981", linestyle="--", alpha=0.75)
    ax2.set_title("Courbes Train vs Validation (Protocole 70/15/15)")
    ax2.set_xlabel("Époque")
    ax2.set_ylabel("Score (%)")
    ax2.set_ylim(0, 103)
    ax2.legend()
    ax2.grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def write_evaluation_report_md(payload: Dict[str, Any], out_path: Path) -> None:
    dc = payload["dataset_counts"]
    vm = payload["validation_metrics"]
    tm = payload["test_metrics"]
    cm_v = vm["confusion_matrix"]
    cm_t = tm["confusion_matrix"]
    lat = payload["cv2_dnn_cpu_latency_ms"]

    def _cls_rows(m: Dict[str, Any]) -> str:
        lines = []
        for k, fr in zip(CLASS_NAMES, CLASS_LABELS_FR):
            c = m["per_class"][k]
            lines.append(
                f"| `{k}` ({fr}) | {c['precision']*100:.2f} % | {c['recall']*100:.2f} % | "
                f"**{c['f1']*100:.2f} %** | {c['support']} |"
            )
        return "\n".join(lines)

    md = f"""# Rapport Scientifique d'Évaluation — Protocole Strict 70 / 15 / 15 (`MobileNetV3-Small` 3 Classes Niger)

## 1. Découpage Stratifié Reproductible (`seed = {payload['seed']}`, Zéro Fuite de Données)
| Classe | Entraînement (~70 %) | Validation (~15 %) | Test Indépendant (~15 %) | Total |
|---|---:|---:|---:|---:|
| `0` — Arachide (*Arachis hypogaea*) | {dc['train']['arachide']} | {dc['val']['arachide']} | {dc['test']['arachide']} | **{dc['total']['arachide']}** |
| `1` — Sol nu (sols agricoles du Niger) | {dc['train']['sol_nu']} | {dc['val']['sol_nu']} | {dc['test']['sol_nu']} | **{dc['total']['sol_nu']}** |
| `2` — Autres plantes / Adventices Sahel | {dc['train']['autres_plantes']} | {dc['val']['autres_plantes']} | {dc['test']['autres_plantes']} | **{dc['total']['autres_plantes']}** |
| **Total** | **{sum(dc['train'].values())}** | **{sum(dc['val'].values())}** | **{sum(dc['test'].values())}** | **{sum(dc['total'].values())}** |

> Le jeu **Test (`n = {sum(dc['test'].values())}`)** a été strictement verrouillé avant l'entraînement : jamais lu pendant les {len(payload['history'])} époques ni utilisé pour la sélection du checkpoint (sélectionné à l'**époque {payload['best_epoch']}** sur le Macro-F1 de Validation).

---

## 2. Synthèse Comparative Validation vs Test Indépendant
| Indicateur | Validation (`n = {sum(dc['val'].values())}`) | **Test Indépendant (`n = {sum(dc['test'].values())}`)** |
|---|---:|---:|
| Accuracy globale (PyTorch) | {vm['accuracy']*100:.2f} % | **{tm['accuracy']*100:.2f} %** |
| Accuracy globale (`cv2.dnn` ONNX CPU) | {vm['cv2_dnn_accuracy']*100:.2f} % | **{tm['cv2_dnn_accuracy']*100:.2f} %** |
| **Macro-F1** | {vm['macro_f1']*100:.2f} % | **{tm['macro_f1']*100:.2f} %** |
| Écart max probabilités PyTorch vs `cv2.dnn` | `{vm['max_pytorch_vs_cv2_prob_diff']:.6f}` | **`{tm['max_pytorch_vs_cv2_prob_diff']:.6f}`** |

- **Poids du modèle ONNX (`opset {payload['opset_version']}`) :** **{payload['onnx_size_mb']:.3f} Mo** (`{payload['onnx_path']}`)
- **Latence CPU moyenne (`cv2.dnn`, entrée `[1, 3, 224, 224]`) :** **{lat['mean']:.2f} ms/image** (P95 = **{lat['p95']:.2f} ms**)

---

## 3. Détail Par Classe — Validation (`n = {sum(dc['val'].values())}`)
| Classe | Precision | Recall | F1-score | Support |
|---|---:|---:|---:|---:|
{_cls_rows(vm)}

### Matrice de Confusion — Validation (`n = {sum(dc['val'].values())}`)
| Réel \\ Prédit | Arachide | Sol nu | Autres plantes |
|---|---:|---:|---:|
| **Arachide** | **{cm_v[0][0]}** | {cm_v[0][1]} | {cm_v[0][2]} |
| **Sol nu** | {cm_v[1][0]} | **{cm_v[1][1]}** | {cm_v[1][2]} |
| **Autres plantes** | {cm_v[2][0]} | {cm_v[2][1]} | **{cm_v[2][2]}** |

---

## 4. Détail Par Classe — Test Indépendant (`n = {sum(dc['test'].values())}` — Évaluation Finale Unique)
| Classe | Precision | Recall | F1-score | Support |
|---|---:|---:|---:|---:|
{_cls_rows(tm)}

### Matrice de Confusion — Test Indépendant (`n = {sum(dc['test'].values())}`)
| Réel \\ Prédit | Arachide | Sol nu | Autres plantes |
|---|---:|---:|---:|
| **Arachide** | **{cm_t[0][0]}** | {cm_t[0][1]} | {cm_t[0][2]} |
| **Sol nu** | {cm_t[1][0]} | **{cm_t[1][1]}** | {cm_t[1][2]} |
| **Autres plantes** | {cm_t[2][0]} | {cm_t[2][1]} | **{cm_t[2][2]}** |
"""
    out_path.write_text(md, encoding="utf-8")


def main() -> int:
    set_seed(SEED)
    REPORT_DIR.mkdir(parents=True, exist_ok=True)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"Device: {device} | PyTorch {torch.__version__}")

    samples, labels = load_samples()
    train_samples, val_samples, test_samples = create_strict_70_15_15_splits(samples, labels)

    train_counts = [sum(1 for _, y in train_samples if y == c) for c in range(3)]
    val_counts = [sum(1 for _, y in val_samples if y == c) for c in range(3)]
    test_counts = [sum(1 for _, y in test_samples if y == c) for c in range(3)]

    train_tf = transforms.Compose([
        transforms.RandomResizedCrop(224, scale=(0.58, 1.0)),
        transforms.RandomHorizontalFlip(p=0.5),
        transforms.RandomVerticalFlip(p=0.5),
        transforms.RandomRotation(25),
        transforms.ColorJitter(brightness=0.35, contrast=0.30, saturation=0.25, hue=0.04),
        transforms.Lambda(cv2_resize_224),
        transforms.ToTensor(),  # [0, 1] — normalisation ImageNet intégrée au modèle
    ])
    eval_tf = transforms.Compose([
        transforms.Lambda(cv2_resize_224),
        transforms.ToTensor(),
    ])

    train_loader = DataLoader(NigerFieldDataset(train_samples, train_tf), batch_size=24, shuffle=True, num_workers=2)
    train_eval_loader = DataLoader(NigerFieldDataset(train_samples, eval_tf), batch_size=24, shuffle=False, num_workers=2)
    val_loader = DataLoader(NigerFieldDataset(val_samples, eval_tf), batch_size=24, shuffle=False, num_workers=2)
    test_loader = DataLoader(NigerFieldDataset(test_samples, eval_tf), batch_size=24, shuffle=False, num_workers=2)

    # Pondération calculée EXCLUSIVEMENT sur les effectifs de train
    total_tr = float(sum(train_counts))
    weights = torch.tensor([total_tr / (3.0 * max(1, c)) for c in train_counts], dtype=torch.float32, device=device)
    criterion = nn.CrossEntropyLoss(weight=weights, label_smoothing=0.03)
    print(f"Class weights (train) : {[round(float(w), 3) for w in weights]}")

    model = NormalizedMobileNetV3(num_classes=3).to(device)

    history: List[Dict[str, float]] = []
    best_f1 = -1.0
    best_state = None
    best_epoch = 0

    # --- PHASE 1 : Tête gelée (8 époques) ---
    for p in model.model.features.parameters():
        p.requires_grad = False
    optimizer = torch.optim.AdamW(filter(lambda p: p.requires_grad, model.parameters()), lr=1.2e-3, weight_decay=2e-4)

    phase1_epochs = 8
    phase2_epochs = 14
    total_epochs = phase1_epochs + phase2_epochs

    for epoch in range(1, total_epochs + 1):
        if epoch == phase1_epochs + 1:
            # --- PHASE 2 : Fine-tuning progressif des derniers blocs + classificateur ---
            for idx_b, block in enumerate(model.model.features):
                if idx_b >= 7:
                    for p in block.parameters():
                        p.requires_grad = True
            optimizer = torch.optim.AdamW(
                filter(lambda p: p.requires_grad, model.parameters()), lr=1.2e-4, weight_decay=3e-4
            )
            scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=phase2_epochs, eta_min=5e-6)
            print("--- Début Phase 2 : fine-tuning blocs features[7:] + classifier (lr=1.2e-4) ---")

        model.train()
        running_loss = 0.0
        n_batches = 0
        for xb, yb in train_loader:
            xb, yb = xb.to(device), yb.to(device)
            optimizer.zero_grad()
            logits = model(xb)
            loss = criterion(logits, yb)
            loss.backward()
            optimizer.step()
            running_loss += float(loss.item())
            n_batches += 1

        if epoch > phase1_epochs:
            scheduler.step()

        avg_loss = running_loss / max(1, n_batches)
        tr_res = evaluate_pytorch(model, train_eval_loader, device)
        val_res = evaluate_pytorch(model, val_loader, device)
        val_acc = val_res["accuracy"]
        val_f1 = val_res["macro_f1"]

        history.append({
            "epoch": epoch,
            "train_loss": round(avg_loss, 4),
            "train_acc": tr_res["accuracy"],
            "train_macro_f1": tr_res["macro_f1"],
            "val_acc": val_acc,
            "val_macro_f1": val_f1,
        })

        marker = ""
        if val_f1 > best_f1:
            best_f1 = val_f1
            best_epoch = epoch
            best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
            marker = " *BEST VAL*"
        print(
            f"Epoch {epoch:02d}/{total_epochs} | loss={avg_loss:.4f} | "
            f"train_f1={tr_res['macro_f1']*100:.2f}% | val_acc={val_acc*100:.2f}% | "
            f"val_macro_f1={val_f1*100:.2f}%{marker}",
            flush=True,
        )

    assert best_state is not None
    model.load_state_dict(best_state)
    model.eval()

    # 1. Export ONNX opset 13 du meilleur checkpoint (sélectionné uniquement sur val)
    ONNX_OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    dummy = torch.randn(1, 3, 224, 224, dtype=torch.float32)
    export_kwargs = dict(
        input_names=["input"],
        output_names=["logits"],
        opset_version=13,
        do_constant_folding=True,
    )
    try:
        torch.onnx.export(model.cpu(), dummy, str(ONNX_OUT_PATH), dynamo=False, **export_kwargs)
    except TypeError:
        torch.onnx.export(model.cpu(), dummy, str(ONNX_OUT_PATH), **export_kwargs)

    onnx_size_mb = round(ONNX_OUT_PATH.stat().st_size / (1024 * 1024), 3)
    print(f"\nONNX exporté : {ONNX_OUT_PATH} ({onnx_size_mb} Mo)")

    # 2. Métriques finales Validation (PyTorch + cv2.dnn)
    val_pt = evaluate_pytorch(model, val_loader, torch.device("cpu"))
    val_cv2 = evaluate_onnx_cv2(ONNX_OUT_PATH, model, val_samples, measure_latency=False)

    # 3. ÉVALUATION FINALE UNIQUE SUR LE JEU DE TEST INDÉPENDANT (69 images verrouillées)
    test_pt = evaluate_pytorch(model, test_loader, torch.device("cpu"))
    test_cv2 = evaluate_onnx_cv2(ONNX_OUT_PATH, model, test_samples, measure_latency=True)

    print("\n=== RAPPORT VALIDATION (n=69, sélection checkpoint) ===")
    print(classification_report(val_pt["y_true"], val_pt["y_pred"], target_names=CLASS_NAMES, digits=4))
    print("Matrice Validation:\n", val_pt["confusion_matrix"])
    print(f"Parité Val cv2.dnn : acc={val_cv2['accuracy']*100:.2f}% | max_prob_diff={val_cv2['max_pytorch_vs_cv2_prob_diff']:.6f}")

    print("\n=== RAPPORT TEST INDÉPENDANT HOLDOUT (n=69, ÉVALUATION UNIQUE) ===")
    print(classification_report(test_cv2["y_true"], test_cv2["y_pred"], target_names=CLASS_NAMES, digits=4))
    print("Matrice Test Indépendant:\n", test_cv2["confusion_matrix"])
    print(
        f"Test PyTorch acc={test_pt['accuracy']*100:.2f}% | Test cv2.dnn acc={test_cv2['accuracy']*100:.2f}% | "
        f"Macro-F1={test_cv2['macro_f1']*100:.2f}% | max_prob_diff={test_cv2['max_pytorch_vs_cv2_prob_diff']:.6f} | "
        f"latence CPU moy={test_cv2['mean_latency_ms']:.2f} ms (p95={test_cv2['p95_latency_ms']:.2f} ms)"
    )

    # 4. Graphiques (Test indépendant + Validation + Courbes Train/Val)
    plot_confusion_matrix(
        test_cv2["confusion_matrix"],
        "Matrice de confusion — Test Indépendant (n = 69, 3 classes Niger)",
        REPORT_DIR / "confusion_matrix_test.png",
    )
    plot_confusion_matrix(
        val_cv2["confusion_matrix"],
        "Matrice de confusion — Validation (n = 69, 3 classes Niger)",
        REPORT_DIR / "confusion_matrix_val.png",
    )
    plot_confusion_matrix(
        test_cv2["confusion_matrix"],
        "Matrice de confusion — Test Indépendant (n = 69, 3 classes Niger)",
        REPORT_DIR / "confusion_matrix.png",
    )
    plot_curves(history, best_epoch=best_epoch, out_path=REPORT_DIR / "training_curves.png")

    report_payload = {
        "protocol": "strict_70_15_15_holdout",
        "model_name": "MobileNetV3-Small (3 classes Niger)",
        "onnx_path": str(ONNX_OUT_PATH.relative_to(ROOT)),
        "onnx_size_mb": onnx_size_mb,
        "opset_version": 13,
        "input_shape": [1, 3, 224, 224],
        "output_shape": [1, 3],
        "classes": CLASS_NAMES,
        "seed": SEED,
        "best_epoch": best_epoch,
        "dataset_counts": {
            "train": dict(zip(CLASS_NAMES, train_counts)),
            "val": dict(zip(CLASS_NAMES, val_counts)),
            "test": dict(zip(CLASS_NAMES, test_counts)),
            "total": dict(zip(CLASS_NAMES, [a + b + c for a, b, c in zip(train_counts, val_counts, test_counts)])),
        },
        "validation_metrics": {
            "accuracy": val_pt["accuracy"],
            "macro_f1": val_pt["macro_f1"],
            "cv2_dnn_accuracy": val_cv2["accuracy"],
            "cv2_dnn_macro_f1": val_cv2["macro_f1"],
            "max_pytorch_vs_cv2_prob_diff": val_cv2["max_pytorch_vs_cv2_prob_diff"],
            "per_class": val_cv2["per_class"],
            "confusion_matrix": val_cv2["confusion_matrix"].tolist(),
        },
        "test_metrics": {
            "accuracy": test_pt["accuracy"],
            "macro_f1": test_pt["macro_f1"],
            "cv2_dnn_accuracy": test_cv2["accuracy"],
            "cv2_dnn_macro_f1": test_cv2["macro_f1"],
            "max_pytorch_vs_cv2_prob_diff": test_cv2["max_pytorch_vs_cv2_prob_diff"],
            "per_class": test_cv2["per_class"],
            "confusion_matrix": test_cv2["confusion_matrix"].tolist(),
        },
        "cv2_dnn_cpu_latency_ms": {
            "mean": test_cv2["mean_latency_ms"],
            "p95": test_cv2["p95_latency_ms"],
        },
        "history": history,
    }
    (REPORT_DIR / "metrics.json").write_text(json.dumps(report_payload, indent=2, ensure_ascii=False), encoding="utf-8")
    write_evaluation_report_md(report_payload, REPORT_DIR / "evaluation_report.md")
    print(f"Rapport scientifique sauvegardé dans : {REPORT_DIR}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
