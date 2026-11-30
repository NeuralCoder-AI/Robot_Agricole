#!/usr/bin/env python3
"""Entraînement MobileNetV3-Small 3 classes (Arachide, Sol Nu du Niger, Autres Plantes/Adventices)
et export ONNX strictement compatible `cv2.dnn.readNetFromONNX()`.

Classes (ordre strict) :
  0: arachide       (0_arachide)
  1: sol_nu         (1_sol_nu)
  2: autres_plantes (2_autres_plantes)
"""

from __future__ import annotations

import json
import random
import sys
import time
import types
from pathlib import Path
from typing import Dict, List, Tuple

# Compatibilité pyenv Python sans extensions natives _bz2 / _lzma (non utilisées par notre dataset)
import io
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


@torch.no_grad()
def evaluate(model: nn.Module, loader: DataLoader, device: torch.device) -> Tuple[float, float, np.ndarray, np.ndarray]:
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
    return acc, macro_f1, y_true, y_pred


def plot_confusion_matrix(cm: np.ndarray, out_path: Path) -> None:
    fig, ax = plt.subplots(figsize=(6.2, 5.4), dpi=160)
    im = ax.imshow(cm, interpolation="nearest", cmap=plt.cm.Greens)
    ax.figure.colorbar(im, ax=ax, fraction=0.046, pad=0.04)
    ax.set(
        xticks=np.arange(len(CLASS_LABELS_FR)),
        yticks=np.arange(len(CLASS_LABELS_FR)),
        xticklabels=CLASS_LABELS_FR,
        yticklabels=CLASS_LABELS_FR,
        ylabel="Classe réelle",
        xlabel="Classe prédite",
        title="Matrice de confusion — MobileNetV3-Small (3 classes Niger)",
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
                fontsize=10, fontweight="bold",
            )
    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def plot_curves(history: List[Dict[str, float]], out_path: Path) -> None:
    epochs = [h["epoch"] for h in history]
    train_loss = [h["train_loss"] for h in history]
    val_acc = [h["val_acc"] * 100.0 for h in history]
    val_f1 = [h["val_macro_f1"] * 100.0 for h in history]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.5, 4.2), dpi=150)
    ax1.plot(epochs, train_loss, marker="o", color="#0ea5e9", linewidth=2)
    ax1.set_title("Perte d'entraînement (CrossEntropy)")
    ax1.set_xlabel("Époque")
    ax1.set_ylabel("Loss")
    ax1.grid(True, alpha=0.3)

    ax2.plot(epochs, val_acc, marker="o", label="Accuracy val (%)", color="#10b981", linewidth=2)
    ax2.plot(epochs, val_f1, marker="s", label="Macro-F1 val (%)", color="#f59e0b", linewidth=2)
    ax2.set_title("Performance validation (80/20 stratifié)")
    ax2.set_xlabel("Époque")
    ax2.set_ylabel("Score (%)")
    ax2.set_ylim(0, 102)
    ax2.legend()
    ax2.grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def main() -> int:
    set_seed(SEED)
    REPORT_DIR.mkdir(parents=True, exist_ok=True)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"Device: {device} | PyTorch {torch.__version__}")

    samples, labels = load_samples()
    train_samples, val_samples = train_test_split(
        samples, test_size=0.20, stratify=labels, random_state=SEED
    )

    train_counts = [sum(1 for _, y in train_samples if y == c) for c in range(3)]
    val_counts = [sum(1 for _, y in val_samples if y == c) for c in range(3)]
    print(f"Split stratifié 80/20 : train={train_counts} (total={len(train_samples)}), val={val_counts} (total={len(val_samples)})")

    train_tf = transforms.Compose([
        transforms.RandomResizedCrop(224, scale=(0.58, 1.0)),
        transforms.RandomHorizontalFlip(p=0.5),
        transforms.RandomVerticalFlip(p=0.5),
        transforms.RandomRotation(25),
        transforms.ColorJitter(brightness=0.35, contrast=0.30, saturation=0.25, hue=0.04),
        transforms.Lambda(cv2_resize_224),
        transforms.ToTensor(),  # [0, 1] — normalisation ImageNet intégrée au modèle
    ])
    val_tf = transforms.Compose([
        transforms.Lambda(cv2_resize_224),
        transforms.ToTensor(),
    ])

    train_loader = DataLoader(NigerFieldDataset(train_samples, train_tf), batch_size=24, shuffle=True, num_workers=2)
    val_loader = DataLoader(NigerFieldDataset(val_samples, val_tf), batch_size=24, shuffle=False, num_workers=2)

    # Pondération des classes inversement proportionnelle à l'effectif
    total_tr = float(sum(train_counts))
    weights = torch.tensor([total_tr / (3.0 * max(1, c)) for c in train_counts], dtype=torch.float32, device=device)
    criterion = nn.CrossEntropyLoss(weight=weights, label_smoothing=0.03)
    print(f"Class weights: {[round(float(w), 3) for w in weights]}")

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
        val_acc, val_f1, _, _ = evaluate(model, val_loader, device)
        history.append({"epoch": epoch, "train_loss": round(avg_loss, 4), "val_acc": round(val_acc, 4), "val_macro_f1": round(val_f1, 4)})
        marker = ""
        if val_f1 > best_f1:
            best_f1 = val_f1
            best_epoch = epoch
            best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
            marker = " *BEST*"
        print(f"Epoch {epoch:02d}/{total_epochs} | loss={avg_loss:.4f} | val_acc={val_acc*100:.2f}% | val_macro_f1={val_f1*100:.2f}%{marker}", flush=True)

    assert best_state is not None
    model.load_state_dict(best_state)
    model.eval()

    # Évaluation finale du meilleur checkpoint
    val_acc, val_f1, y_true, y_pred = evaluate(model, val_loader, device)
    cm = confusion_matrix(y_true, y_pred, labels=[0, 1, 2])
    prec, rec, f1_per_cls, supp = precision_recall_fscore_support(y_true, y_pred, labels=[0, 1, 2], zero_division=0)
    print("\n=== RAPPORT VALIDATION (MEILLEUR CHECKPOINT) ===")
    print(classification_report(y_true, y_pred, target_names=CLASS_NAMES, digits=4))
    print("Matrice de confusion:\n", cm)

    # Export ONNX opset 13 strictement compatible cv2.dnn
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

    # Vérification immédiate via cv2.dnn.readNetFromONNX() + cohérence PyTorch vs OpenCV + latence CPU
    net = cv2.dnn.readNetFromONNX(str(ONNX_OUT_PATH))
    assert not net.empty(), "cv2.dnn.readNetFromONNX returned empty network!"

    max_prob_diff = 0.0
    cv2_correct = 0
    latencies_ms: List[float] = []

    for i, (fpath, true_y) in enumerate(val_samples):
        bgr = cv2.imread(str(fpath))
        blob = cv2.dnn.blobFromImage(bgr, scalefactor=1.0 / 255.0, size=(224, 224), mean=(0.0, 0.0, 0.0), swapRB=True)
        t0 = time.perf_counter()
        net.setInput(blob)
        out_cv = net.forward()
        dt_ms = (time.perf_counter() - t0) * 1000.0
        if i >= 3:  # ignorer 3 passes de warmup
            latencies_ms.append(dt_ms)

        assert out_cv.shape == (1, 3), f"Unexpected ONNX output shape: {out_cv.shape}"
        logits_cv = out_cv.flatten()
        e_cv = np.exp(logits_cv - np.max(logits_cv))
        p_cv = e_cv / np.sum(e_cv)
        if int(np.argmax(p_cv)) == true_y:
            cv2_correct += 1

        # Comparaison exacte avec PyTorch sur le même tenseur blob
        with torch.no_grad():
            pt_logits = model(torch.from_numpy(blob)).numpy().flatten()
            e_pt = np.exp(pt_logits - np.max(pt_logits))
            p_pt = e_pt / np.sum(e_pt)
            max_prob_diff = max(max_prob_diff, float(np.max(np.abs(p_cv - p_pt))))

    cv2_val_acc = cv2_correct / max(1, len(val_samples))
    mean_latency_ms = float(np.mean(latencies_ms)) if latencies_ms else 0.0
    p95_latency_ms = float(np.percentile(latencies_ms, 95)) if latencies_ms else 0.0
    print(
        f"Vérification cv2.dnn OK : shape=(1, 3) | max_prob_diff={max_prob_diff:.6f} | "
        f"val_acc_cv2={cv2_val_acc*100:.2f}% | latence CPU moy={mean_latency_ms:.2f} ms (p95={p95_latency_ms:.2f} ms)"
    )

    # Graphiques & JSON rapport scientifique
    plot_confusion_matrix(cm, REPORT_DIR / "confusion_matrix.png")
    plot_curves(history, REPORT_DIR / "training_curves.png")

    report_payload = {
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
            "total": dict(zip(CLASS_NAMES, [a + b for a, b in zip(train_counts, val_counts)])),
        },
        "validation_metrics": {
            "accuracy": round(val_acc, 4),
            "macro_f1": round(val_f1, 4),
            "cv2_dnn_accuracy": round(cv2_val_acc, 4),
            "max_pytorch_vs_cv2_prob_diff": round(max_prob_diff, 6),
            "per_class": {
                CLASS_NAMES[i]: {
                    "precision": round(float(prec[i]), 4),
                    "recall": round(float(rec[i]), 4),
                    "f1": round(float(f1_per_cls[i]), 4),
                    "support": int(supp[i]),
                }
                for i in range(3)
            },
            "confusion_matrix": cm.tolist(),
        },
        "cv2_dnn_cpu_latency_ms": {
            "mean": round(mean_latency_ms, 2),
            "p95": round(p95_latency_ms, 2),
        },
        "history": history,
    }
    (REPORT_DIR / "metrics.json").write_text(json.dumps(report_payload, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"Rapport scientifique sauvegardé dans : {REPORT_DIR}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

