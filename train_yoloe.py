"""
Fine-tuning de YOLOE-26n con el dataset custom_object_detector_vehicle_y-1
y exportacion del resultado a NCNN.

NOTA: el modelo NCNN (model.ncnn.bin / .param) es solo de inferencia y no se
puede entrenar. Se parte de los pesos PyTorch originales (yoloe-26n-seg.pt) y,
al terminar, se exporta el modelo entrenado a NCNN otra vez.

El dataset solo tiene bounding boxes (no mascaras), por eso se entrena en modo
deteccion (yoloe-26n.yaml) cargando los pesos del modelo -seg.

Requisitos:
    pip install ultralytics ncnn

Uso:
    python train_yoloe.py
    python train_yoloe.py --epochs 150 --batch 8 --device cpu
"""

import argparse
from pathlib import Path

import torch
import yaml
from ultralytics import YOLOE
from ultralytics.models.yolo.yoloe import YOLOEPETrainer

ROOT = Path(__file__).resolve().parent                     # .../NachoTesla
DATASET_DIR = ROOT / "custom_object_detector_vehicle_y-1"
PRETRAINED = ROOT.parent / "yoloe-26n-seg.pt"               # .../Proyecto/yoloe-26n-seg.pt
RUNS_DIR = ROOT / "runs"


def build_data_yaml() -> Path:
    """Crea un data.yaml con rutas absolutas (las de Roboflow '../train' fallan)."""
    with open(DATASET_DIR / "data.yaml", encoding="utf-8") as f:
        original = yaml.safe_load(f)

    data = {
        "path": str(DATASET_DIR),
        "train": "train/images",
        "val": "valid/images",
        "test": "test/images",
        "nc": original["nc"],
        "names": original["names"],
    }
    out = DATASET_DIR / "data_train.yaml"
    with open(out, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--device", default="0" if torch.cuda.is_available() else "cpu")
    parser.add_argument("--workers", type=int, default=2)   # bajo en Windows
    parser.add_argument("--name", default="yoloe26n_vehicle")
    parser.add_argument("--no-export", action="store_true", help="No exportar a NCNN al final")
    args = parser.parse_args()

    if not PRETRAINED.exists():
        raise FileNotFoundError(f"No se encontraron los pesos pre-entrenados: {PRETRAINED}")

    data_yaml = build_data_yaml()
    print(f"Dataset: {data_yaml}")
    print(f"Pesos base: {PRETRAINED}")
    print(f"Dispositivo: {args.device}")

    # Arquitectura de deteccion + pesos del modelo YOLOE-26n-seg
    model = YOLOE("yoloe-26n.yaml")
    model.load(str(PRETRAINED))

    model.train(
        data=str(data_yaml),
        trainer=YOLOEPETrainer,
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        device=args.device,
        workers=args.workers,
        optimizer="AdamW",
        lr0=1e-3,
        warmup_bias_lr=0.0,
        weight_decay=0.025,
        momentum=0.9,
        close_mosaic=10,
        patience=30,
        project=str(RUNS_DIR),
        name=args.name,
        exist_ok=True,
    )

    best = RUNS_DIR / args.name / "weights" / "best.pt"
    print(f"\nMejor modelo: {best}")

    # Evaluacion en el split de test
    trained = YOLOE(str(best))
    trained.val(data=str(data_yaml), split="test", imgsz=args.imgsz, device=args.device)

    # Exportar a NCNN (genera la carpeta best_ncnn_model junto a best.pt)
    if not args.no_export:
        path = trained.export(format="ncnn", imgsz=args.imgsz)
        print(f"Modelo NCNN exportado en: {path}")


if __name__ == "__main__":
    main()
