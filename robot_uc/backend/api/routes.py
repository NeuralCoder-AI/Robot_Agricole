"""backend/api/routes.py - Routes REST et WebSocket /ws."""
import asyncio
import base64
import json
import logging
from pathlib import Path
import threading
import time
from typing import Any, Dict, List, Optional
import anyio
import cv2
import numpy as np
from fastapi import APIRouter, File, Form, HTTPException, Request, UploadFile, WebSocket, WebSocketDisconnect
from fastapi.responses import StreamingResponse
from pydantic import BaseModel

logger = logging.getLogger("routes")

from backend.api import server_context
from backend.api.server_context import build_state_payload
from backend.api.ws_manager import ws_manager
from backend.api.network_utils import detect_local_wifi_ip, detect_all_local_ips, SERVER_PORT, EXPO_PORT
from backend.hardware.hardware_bridge import ESP32HardwareBridge, ExecutionMode
from backend.navigation.robot_controller import RobotMode
from backend.vision.camera_manager import camera_manager
from backend.config.robot_config import robot_config, get_deployment_target, is_robot_uc_mode
from backend.system.auto_deploy_manager import auto_deploy_manager

router = APIRouter()

class CommandRequest(BaseModel):
    command: str
    with_checksum: bool = False


class DriveRequest(BaseModel):
    a: int
    d: int
    ms: int | None = None


class PulseRequest(BaseModel):
    motor: int
    speed: int
    ms: int


class MissionRequest(BaseModel):
    name: str
    steps: List[List[int]] | None = None
    field_length_m: float | None = None
    field_width_m: float | None = None
    spacing_cm: int | None = None
    seed_with_tines_down: bool | None = None
    progression_direction: int | None = 1
    direction_mode: str | None = None
    start_x: float | None = None
    start_z: float | None = None
    boundary_mode: str | None = None


def _require_not_mission_locked(action_desc: str = "cette opération") -> None:
    """Mission Lock côté serveur : rejette en HTTP 409 Conflict toute mutation concurrente
    (changement de mission, calibration, géométrie, reconnexion matériel/caméra) pendant une mission active ou en pause.
    """
    if server_context.robot and server_context.robot.is_mission_locked():
        snap = server_context.robot.get_mission_snapshot()
        raise HTTPException(
            status_code=409,
            detail={
                "code": "MISSION_LOCKED",
                "message": (
                    f"Mission active ({snap.get('mission_label')}) : impossible de {action_desc} "
                    "tant que la mission n'est pas arrêtée (STOP/ESTOP)."
                ),
                "mission_snapshot": snap,
            },
        )


# ------------------------------------------------------------------------------
# Endpoints REST (diffusent également l'état à tous les clients WebSocket)
# ------------------------------------------------------------------------------
@router.get("/api/status")
async def get_status(request: Request):
    """Retourne l'état actuel complet du robot (incluant mission_snapshot & caméra) avec IP réévaluée en temps réel."""
    live_ip = detect_local_wifi_ip(request_host=request.headers.get("host"))
    snap = server_context.robot.get_mission_snapshot()
    return {
        "armed": server_context.robot.armed,
        "mode": server_context.robot.mode.value,
        "mission": server_context.robot.current_mission_name,
        "mission_running": server_context.robot.mission_running,
        "mission_active": snap["mission_active"],
        "mission_paused": snap["mission_paused"],
        "mission_state": server_context.robot.get_mission_state(),
        "mission_snapshot": snap,
        "use_simulator": server_context.robot.use_simulator,
        "last_telemetry": server_context.robot.last_telemetry,
        "agronomics": server_context.robot.get_agronomic_metrics(),
        "robot_specs": server_context.robot.get_robot_specs(),
        "hardware": server_context.robot.get_hardware_status(),
        "camera": camera_manager.get_status(),
        "solar_bms": server_context.robot.solar_bms.get_status(),
        "ekf_localization": server_context.robot.ekf_localizer.get_state(),
        "seed_map": server_context.robot.seed_map.summary(),
        "local_ip": live_ip,
        "all_ips": detect_all_local_ips(),
        "expo_url": f"exp://{live_ip}:{EXPO_PORT}",
        "mobile_url": f"http://{live_ip}:{SERVER_PORT}/mobile",
        "ws_url": f"ws://{live_ip}:{SERVER_PORT}/ws",
        "connected_clients": len(ws_manager.active_connections),
    }


@router.get("/api/hardware/status")
async def get_hardware_status():
    """Retourne l'état du mode (SIMULATION_ONLY / COUPLED) et de la liaison ESP32-S3."""
    return server_context.robot.get_hardware_status()


@router.get("/api/hardware/ports")
async def get_hardware_ports():
    """Scanne et retourne les ports série USB/UART disponibles (/dev/ttyUSB*, /dev/ttyACM*)."""
    return {"ports": ESP32HardwareBridge.scan_serial_ports()}


@router.get("/api/hardware/serial-ports")
async def get_hardware_serial_ports():
    """Alias pour /api/hardware/ports demandée par le cockpit matériel."""
    return {"ports": ESP32HardwareBridge.scan_serial_ports()}


@router.get("/api/camera/devices")
async def get_camera_devices():
    """Scanne et liste les périphériques vidéo USB /dev/video*."""
    return {"devices": camera_manager.scan_camera_devices()}


@router.get("/api/camera/status")
async def get_camera_status():
    """Retourne l'état courant de la caméra, des modèles Dual-ONNX (YOLOv8n + MobileNetV3) et du pipeline vision."""
    status = camera_manager.get_status()
    status.setdefault("yolo_onnx_loaded", bool(getattr(camera_manager.yolo_pipeline, "yolo_onnx_loaded", False)))
    status.setdefault("yolo_model_name", str(getattr(camera_manager.yolo_pipeline, "yolo_model_name", "yolov8n.onnx")))
    return status


@router.post("/api/camera/connect")
async def post_camera_connect(payload: Dict[str, Any]):
    """Connecte la Caméra USB (78°) (/dev/video0 prioritaire sur ROBOT_UC) et démarre le flux."""
    _require_not_mission_locked("reconnecter la caméra")
    dev = payload.get("device_index", payload.get("index"))
    w = payload.get("width", 1280 if is_robot_uc_mode() else 640)
    h = payload.get("height", 720 if is_robot_uc_mode() else 480)
    fps = payload.get("fps", 30)
    resolution = payload.get("resolution")
    k1 = payload.get("k1")
    tilt = payload.get("camera_pitch_deg", payload.get("camera_tilt_deg", payload.get("tilt_deg", payload.get("tilt"))))
    cam_h = payload.get("camera_height_m")
    auto_p = payload.get("auto_pitch")
    mission = payload.get("current_mission", payload.get("mission"))
    status = await asyncio.to_thread(
        camera_manager.connect,
        device_index=dev,
        width=w,
        height=h,
        fps=fps,
        resolution=resolution,
        k1=k1,
        tilt_deg=tilt,
        mission=mission,
        camera_height_m=cam_h,
        auto_pitch=auto_p,
    )
    await ws_manager.broadcast({"type": "camera_status", "camera": status})
    return status


@router.post("/api/camera/disconnect")
async def post_camera_disconnect():
    """Déconnecte la Caméra USB (78°)."""
    _require_not_mission_locked("déconnecter la caméra")
    status = await asyncio.to_thread(camera_manager.disconnect)
    await ws_manager.broadcast({"type": "camera_status", "camera": status})
    return status


@router.post("/api/camera/config")
async def post_camera_config(payload: Dict[str, Any]):
    """Configure la distorsion k1, l'inclinaison caméra (manuel/auto), la hauteur ou la mission."""
    _require_not_mission_locked("modifier la configuration caméra")
    k1 = payload.get("k1")
    tilt = payload.get("camera_pitch_deg", payload.get("camera_tilt_deg", payload.get("tilt_deg", payload.get("tilt"))))
    cam_h = payload.get("camera_height_m")
    auto_p = payload.get("auto_pitch")
    mission = payload.get("current_mission", payload.get("mission"))
    status = camera_manager.set_config(
        k1=k1,
        camera_tilt_deg=tilt,
        camera_pitch_deg=payload.get("camera_pitch_deg"),
        camera_height_m=cam_h,
        auto_pitch=auto_p,
        current_mission=mission,
    )
    if server_context.robot:
        server_context.robot.sync_dynamic_config(robot_config.get_specs())
    await ws_manager.broadcast({"type": "camera_status", "camera": status})
    return status


@router.post("/api/camera/calibrate-pitch")
async def post_camera_calibrate_pitch(payload: Optional[Dict[str, Any]] = None):
    """Déclenche l'auto-calibration de l'angle caméra (Point de Fuite ou Mire au sol 1.00 m)."""
    _require_not_mission_locked("recalibrer l'angle caméra")
    body = payload or {}
    mode = str(body.get("mode", "vanishing_point"))
    marker_distance_m = float(body.get("marker_distance_m", 1.0))
    y_marker = body.get("y_marker")
    cam_h = body.get("camera_height_m")
    res = await asyncio.to_thread(
        camera_manager.calibrate_pitch,
        mode=mode,
        marker_distance_m=marker_distance_m,
        y_marker=float(y_marker) if y_marker is not None else None,
        camera_height_m=float(cam_h) if cam_h is not None else None,
    )
    updated_specs = robot_config.get_specs()
    if server_context.robot:
        server_context.robot.sync_dynamic_config(updated_specs)
    await ws_manager.broadcast({"type": "camera_status", "camera": res["status"]})
    await ws_manager.broadcast({"type": "config_specs_updated", "specs": updated_specs})
    return res


@router.get("/api/camera/stream")
def get_camera_stream():
    """Stream MJPEG temps réel de la Caméra USB (78°) avec HUD vision."""
    return StreamingResponse(
        camera_manager.generate_mjpeg_stream(),
        media_type="multipart/x-mixed-replace; boundary=frame",
    )


_VISION_LAB_LOCK = threading.Lock()
_VISION_LAB_MAX_BYTES = 10 * 1024 * 1024  # 10 Mo
_VISION_LAB_ALLOWED_EXTS = {".jpg", ".jpeg", ".png", ".webp"}
_VISION_LAB_ALLOWED_MIMES = {"image/jpeg", "image/jpg", "image/png", "image/webp"}
_VISION_LAB_LABELS = {
    "arachide": "Arachide (Arachis hypogaea)",
    "sol_nu": "Sol nu",
    "autres_plantes": "Autres plantes / Adventices",
}


def _run_vision_lab_inference(raw_bytes: bytes, run_yolo: bool = True) -> Dict[str, Any]:
    """Exécute l'inférence réelle (MobileNetV3 3 classes ONNX + ExG/HSV + YOLOv8n optionnel)
    sur une image importée, sans aucune action moteur ni dépendance caméra/ESP32.
    """
    arr = np.frombuffer(raw_bytes, dtype=np.uint8)
    img_bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img_bgr is None or img_bgr.size == 0:
        raise ValueError("Impossible de décoder l'image (fichier corrompu ou format non supporté).")

    h_orig, w_orig = img_bgr.shape[:2]
    pipeline = camera_manager.pipeline
    classifier = pipeline.peanut_classifier

    # 1. Inférence réelle MobileNetV3-Small 3 classes ONNX (mesure latence CPU exacte)
    with _VISION_LAB_LOCK:
        t0 = time.perf_counter()
        cls_res = classifier.classify_crop(img_bgr)
        latency_ms = round((time.perf_counter() - t0) * 1000.0, 2)

    probs_raw = cls_res.get("class_probabilities") or {}
    probabilities = {
        "arachide": round(float(probs_raw.get("arachide", 0.0)), 4),
        "sol_nu": round(float(probs_raw.get("sol_nu", 0.0)), 4),
        "autres_plantes": round(float(probs_raw.get("autres_plantes", 0.0)), 4),
    }
    predicted_class = str(cls_res.get("predicted_class", "sol_nu"))
    if predicted_class not in _VISION_LAB_LABELS:
        predicted_class = max(probabilities, key=probabilities.get)
    predicted_label = _VISION_LAB_LABELS[predicted_class]
    confidence = round(float(probabilities.get(predicted_class, 0.0)), 4)

    # 2. Masque végétation ExG / HSV identique à RealVisionPipeline
    veg_mask = pipeline._compute_vegetation_mask(img_bgr)
    veg_ratio_pct = round(100.0 * float(np.count_nonzero(veg_mask)) / float(max(1, veg_mask.size)), 2)

    # 3. Détection d'obstacles YOLOv8n ONNX (optionnelle)
    yolo_detections: List[Dict[str, Any]] = []
    yolo_latency_ms: Optional[float] = None
    if run_yolo:
        t_y0 = time.perf_counter()
        raw_dets = pipeline.detect_objects_onnx(img_bgr, conf_thresh=0.35, nms_thresh=0.45)
        yolo_latency_ms = round((time.perf_counter() - t_y0) * 1000.0, 2)
        for det in raw_dets:
            bbox = det.get("bbox") or det.get("xyxy") or [0.0, 0.0, 0.0, 0.0]
            yolo_detections.append({
                "class_name": str(det.get("class_name", "obstacle")),
                "confidence": round(float(det.get("conf", 0.0)), 4),
                "bbox": [round(float(v), 1) for v in bbox[:4]],
                "is_mobile": bool(det.get("is_mobile_class", False)),
            })

    # 4. Génération de l'aperçu annoté (max 800 px de large) : overlay ExG léger + boîtes YOLO
    max_w = 800
    if w_orig > max_w:
        scale = max_w / float(w_orig)
        new_w = max_w
        new_h = max(1, int(round(h_orig * scale)))
        vis = cv2.resize(img_bgr, (new_w, new_h), interpolation=cv2.INTER_AREA)
        mask_vis = cv2.resize(veg_mask, (new_w, new_h), interpolation=cv2.INTER_NEAREST)
    else:
        scale = 1.0
        vis = img_bgr.copy()
        mask_vis = veg_mask

    # Overlay vert léger sur la végétation ExG/HSV
    green_layer = vis.copy()
    green_layer[mask_vis > 0] = (45, 215, 75)
    vis = cv2.addWeighted(green_layer, 0.28, vis, 0.72, 0.0)

    # Dessin des boîtes YOLOv8n détectées
    for det in yolo_detections:
        x1, y1, x2, y2 = [int(round(v * scale)) for v in det["bbox"]]
        color = (60, 68, 244) if det["is_mobile"] else (248, 189, 56)
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
        tag = f"{det['class_name']} {int(round(det['confidence'] * 100))}%"
        (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.52, 1)
        ty = max(th + 6, y1 - 4)
        cv2.rectangle(vis, (x1, ty - th - 6), (x1 + tw + 8, ty + 2), color, -1)
        cv2.putText(vis, tag, (x1 + 4, ty - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (15, 23, 42), 1, cv2.LINE_AA)

    ok_enc, jpg_buf = cv2.imencode(".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
    annotated_b64 = (
        "data:image/jpeg;base64," + base64.b64encode(jpg_buf.tobytes()).decode("ascii")
        if ok_enc
        else None
    )

    return {
        "predicted_class": predicted_class,
        "predicted_label": predicted_label,
        "confidence": confidence,
        "probabilities": probabilities,
        "veg_ratio": veg_ratio_pct,
        "latency_ms": latency_ms,
        "yolo_latency_ms": yolo_latency_ms,
        "image_size": {"width": w_orig, "height": h_orig},
        "model_info": {
            "model_file": classifier.onnx_weights_path.name,
            "model_backend": classifier.model_backend,
            "onnx_loaded": bool(classifier.onnx_loaded),
            "num_classes": int(classifier.num_classes),
            "input_resolution": "224x224",
            "yolo_model": str(pipeline.yolo_model_name),
            "yolo_loaded": bool(pipeline.yolo_onnx_loaded),
        },
        "yolo_detections": yolo_detections,
        "annotated_image_b64": annotated_b64,
    }


@router.post("/api/vision/test-image")
async def post_vision_test_image(
    file: UploadFile = File(...),
    run_yolo: bool = Form(True),
):
    """Labo Vision IA — Teste une image importée sur les vrais modèles embarqués
    (`mobilenetv3_peanut.onnx` 3 classes + ExG/HSV + `yolov8n.onnx`), sans aucune action moteur.
    """
    filename = (file.filename or "").strip()
    ext = Path(filename).suffix.lower() if filename else ""
    content_type = (file.content_type or "").lower().split(";")[0].strip()

    ext_ok = bool(ext and ext in _VISION_LAB_ALLOWED_EXTS)
    mime_ok = bool(content_type and content_type in _VISION_LAB_ALLOWED_MIMES)
    if (ext and not ext_ok) or (not ext and content_type and not mime_ok):
        raise HTTPException(
            status_code=400,
            detail="Format de fichier non supporté. Formats acceptés : JPG, JPEG, PNG, WEBP.",
        )

    raw_bytes = await file.read()
    if not raw_bytes:
        raise HTTPException(status_code=400, detail="Le fichier image est vide.")
    if len(raw_bytes) > _VISION_LAB_MAX_BYTES:
        raise HTTPException(
            status_code=400,
            detail="Image trop volumineuse (taille maximale autorisée : 10 Mo).",
        )

    try:
        return await asyncio.to_thread(_run_vision_lab_inference, raw_bytes, bool(run_yolo))
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc



@router.post("/api/hardware/mode")
async def post_hardware_mode(payload: Dict[str, Any]):
    """Change le mode d'exécution (SIMULATION_ONLY vs COUPLED) et diffuse l'état."""
    _require_not_mission_locked("changer le mode d'exécution")
    mode = str(payload.get("execution_mode") or payload.get("mode") or "SIMULATION_ONLY")
    hw = server_context.robot.set_execution_mode(mode)
    await ws_manager.broadcast({"type": "hardware_status", "hardware": hw})
    await ws_manager.broadcast(build_state_payload("state"))
    return hw


@router.post("/api/hardware/connect")
async def post_hardware_connect(payload: Dict[str, Any]):
    """Configure et teste la connexion au vrai robot ESP32-S3 (PING -> PONG + VER + STATUS)."""
    _require_not_mission_locked("reconnecter le matériel ESP32-S3")
    logger.info("Connexion matériel demandée: transport=%s host=%s port=%s serial=%s", payload.get("transport"), payload.get("host"), payload.get("port"), payload.get("serial_port"))
    hw = await anyio.to_thread.run_sync(server_context.robot.configure_and_connect_hardware, payload)
    logger.info("Résultat connexion: connected=%s last_error=%s latency=%s", hw.get("connected"), hw.get("last_error"), hw.get("latency_ms"))
    await ws_manager.broadcast({"type": "hardware_status", "hardware": hw})
    await ws_manager.broadcast(build_state_payload("state"))
    return hw


@router.post("/api/hardware/disconnect")
async def post_hardware_disconnect():
    """Ferme la connexion au robot physique ESP32-S3."""
    _require_not_mission_locked("déconnecter le matériel ESP32-S3")
    hw = await anyio.to_thread.run_sync(server_context.robot.disconnect_hardware)
    await ws_manager.broadcast({"type": "hardware_status", "hardware": hw})
    await ws_manager.broadcast(build_state_payload("state"))
    return hw


@router.post("/api/hardware/ping")
async def post_hardware_ping(payload: Optional[Dict[str, Any]] = None):
    """Teste directement PING -> PONG sur le pont matériel ESP32-S3."""
    res = await anyio.to_thread.run_sync(server_context.robot.ping_hardware, payload or {})
    hw = server_context.robot.get_hardware_status()
    await ws_manager.broadcast({"type": "hardware_status", "hardware": hw})
    return res


@router.post("/api/hardware/read-config")
async def post_hardware_read_config():
    """Lit VER, STATUS, GCFG, PERF et CFG:1..8 sur l'ESP32-S3."""
    res = await anyio.to_thread.run_sync(server_context.robot.read_all_hardware_configs)
    await ws_manager.broadcast({"type": "hardware_config_dump", "data": res, "hardware": res["hardware"]})
    await ws_manager.broadcast(build_state_payload("state"))
    return res


@router.post("/api/hardware/calibrate")
async def post_hardware_calibrate(payload: Dict[str, Any]):
    """Applique les réglages NVS d'un moteur (INV, MIN, MAX, RAMP, TMAX)."""
    _require_not_mission_locked("modifier la calibration NVS")
    res = server_context.robot.calibrate_motor_nvs(
        motor_id=int(payload.get("motor", 1)),
        inv=payload.get("inv"),
        min_pwm=payload.get("min_pwm"),
        max_pwm=payload.get("max_pwm"),
        ramp=payload.get("ramp"),
        tmax=payload.get("tmax"),
    )
    await ws_manager.broadcast({"type": "hardware_status", "hardware": res["hardware"]})
    await ws_manager.broadcast(build_state_payload("state"))
    return res


@router.get("/api/config/specs")
async def get_config_specs():
    """Retourne les dimensions dynamiques persistantes du robot (mètres, angles caméra, délais)."""
    specs = robot_config.get_specs()
    return {**specs, "specs": specs}


@router.put("/api/config/specs")
@router.post("/api/config/specs")
async def put_config_specs(payload: Dict[str, Any]):
    """Met à jour et persiste les dimensions dynamiques du robot dans robot_specs.sqlite / robot_specs.json."""
    _require_not_mission_locked("modifier la géométrie/configuration du robot")
    updated = robot_config.update_specs(payload)
    if server_context.robot:
        server_context.robot.sync_dynamic_config(updated)
    await ws_manager.broadcast(
        {
            "type": "config_specs_updated",
            "specs": updated,
            "robot_specs": server_context.robot.get_robot_specs() if server_context.robot else updated,
        }
    )
    await ws_manager.broadcast(build_state_payload("state"))
    return {"status": "updated", **updated, "specs": updated}


@router.post("/api/config/specs/reset")
async def reset_config_specs():
    """Réinitialise les dimensions dynamiques aux valeurs par défaut."""
    _require_not_mission_locked("réinitialiser la configuration du robot")
    reset_val = robot_config.reset_specs()
    if server_context.robot:
        server_context.robot.sync_dynamic_config(reset_val)
    await ws_manager.broadcast(
        {
            "type": "config_specs_updated",
            "specs": reset_val,
        }
    )
    await ws_manager.broadcast(build_state_payload("state"))
    return {"status": "reset", **reset_val, "specs": reset_val}


@router.get("/api/robot-specs")
async def get_robot_specs():
    """Retourne les dimensions mécaniques actuelles du robot (en cm)."""
    return server_context.robot.get_robot_specs()


@router.post("/api/robot-specs")
async def post_robot_specs(specs: Dict[str, Any]):
    """Met à jour les dimensions du robot à la volée, les sauvegarde dans robot_specs.json et diffuse specs_updated."""
    _require_not_mission_locked("modifier les dimensions du robot")
    updated = server_context.robot.update_robot_specs(specs)
    await ws_manager.broadcast(
        {
            "type": "specs_updated",
            "robot_specs": updated,
            "agronomics": server_context.robot.get_agronomic_metrics(),
        }
    )
    await ws_manager.broadcast(build_state_payload("state"))
    return {"status": "updated", "robot_specs": updated}


@router.post("/api/robot-specs/reset")
async def post_robot_specs_reset():
    """Réinitialise toutes les dimensions aux vraies mesures du relevé terrain (DEFAULT_ROBOT_SPECS)."""
    _require_not_mission_locked("réinitialiser les dimensions du robot")
    reset_specs = server_context.robot.reset_robot_specs()
    await ws_manager.broadcast(
        {
            "type": "specs_updated",
            "robot_specs": reset_specs,
            "agronomics": server_context.robot.get_agronomic_metrics(),
        }
    )
    await ws_manager.broadcast(build_state_payload("state"))
    return {"status": "reset", "robot_specs": reset_specs}


@router.get("/api/vision")
async def get_vision_analysis():
    """Retourne la dernière analyse temps réel du Cerveau de Vision IA OpenCV."""
    if not server_context.robot or not hasattr(server_context.robot, "vision_brain"):
        return {"status": "unavailable"}
    return server_context.robot.vision_brain.last_analysis


@router.post("/api/arm")
async def post_arm():
    res = server_context.robot.arm()
    await ws_manager.broadcast(build_state_payload("state"))
    return {"status": res, "armed": server_context.robot.armed}


@router.post("/api/estop")
async def post_estop():
    res = server_context.robot.estop()
    await ws_manager.broadcast(build_state_payload("state"))
    return {"status": res, "armed": server_context.robot.armed, "is_armed": server_context.robot.is_armed, "estop": server_context.robot.estop_active}


@router.post("/api/stop")
async def post_stop():
    res = server_context.robot.stop()
    await ws_manager.broadcast(build_state_payload("state"))
    return {"status": res}


@router.post("/api/command")
async def post_command(req: CommandRequest):
    if req.command.strip().upper().split("*")[0].strip() == "ESTOP":
        res = server_context.robot.estop()
    elif req.command.strip().upper().split("*")[0].strip() == "ARM":
        res = server_context.robot.arm()
    else:
        res = server_context.robot.send_command(req.command, with_checksum=req.with_checksum)
    await ws_manager.broadcast(build_state_payload("state"))
    return {"command": req.command, "response": res}


@router.post("/api/drive")
async def post_drive(req: DriveRequest):
    res = server_context.robot.drive(req.a, req.d, ms=req.ms)
    await ws_manager.broadcast(build_state_payload("state"))
    return {"status": res}


@router.post("/api/mission")
async def post_mission(req: MissionRequest):
    _require_not_mission_locked("démarrer une nouvelle mission")
    steps = [tuple(s) for s in (req.steps or [])]
    extra: Dict[str, Any] = {"steps": steps}
    if req.field_length_m is not None:
        extra["field_length_m"] = req.field_length_m
    if req.field_width_m is not None:
        extra["field_width_m"] = req.field_width_m
    if req.spacing_cm is not None:
        extra["spacing_cm"] = req.spacing_cm
    if req.seed_with_tines_down is not None:
        extra["seed_with_tines_down"] = req.seed_with_tines_down
    if req.progression_direction is not None:
        extra["progression_direction"] = req.progression_direction
    if req.direction_mode is not None:
        extra["direction_mode"] = req.direction_mode
    if req.start_x is not None:
        extra["start_x"] = req.start_x
    if req.start_z is not None:
        extra["start_z"] = req.start_z
    if req.boundary_mode is not None:
        extra["boundary_mode"] = req.boundary_mode
    ok = server_context.robot.start_mission_async(req.name, **extra)
    if not ok:
        raise HTTPException(status_code=400, detail="Impossible de lancer la mission (occupé ou inconnue)")
    snap = server_context.robot.get_mission_snapshot()
    await ws_manager.broadcast(
        {
            "type": "mission_status",
            "mission": req.name,
            "started": ok,
            "mode": server_context.robot.mode.value,
            "mission_state": server_context.robot.get_mission_state(),
            "mission_snapshot": snap,
        }
    )
    await ws_manager.broadcast(build_state_payload("state"))
    return {
        "status": "started",
        "mission": req.name,
        "mission_state": server_context.robot.get_mission_state(),
        "mission_snapshot": snap,
    }


@router.post("/api/pause")
async def post_pause():
    ok = server_context.robot.pause_mission()
    snap = server_context.robot.get_mission_snapshot()
    await ws_manager.broadcast({"type": "mission_paused", "paused": server_context.robot.mission_paused, "ok": ok, "mission_snapshot": snap})
    await ws_manager.broadcast(build_state_payload("state"))
    return {"status": "paused" if ok else "not_paused", "paused": server_context.robot.mission_paused, "mission_snapshot": snap}


@router.post("/api/resume")
async def post_resume():
    ok = server_context.robot.resume_mission()
    snap = server_context.robot.get_mission_snapshot()
    await ws_manager.broadcast({"type": "mission_resumed", "paused": server_context.robot.mission_paused, "ok": ok, "mission_snapshot": snap})
    await ws_manager.broadcast(build_state_payload("state"))
    return {"status": "resumed" if ok else "not_resumed", "paused": server_context.robot.mission_paused, "mission_snapshot": snap}


@router.post("/api/abort")
async def post_abort():
    server_context.robot.abort_mission()
    server_context.robot.stop()
    snap = server_context.robot.get_mission_snapshot()
    await ws_manager.broadcast(
        {
            "type": "mission_aborted",
            "mode": server_context.robot.mode.value,
            "mission_state": server_context.robot.get_mission_state(),
            "mission_snapshot": snap,
        }
    )
    await ws_manager.broadcast(build_state_payload("state"))
    return {"status": "aborted", "mission_snapshot": snap}


# ------------------------------------------------------------------------------
# Endpoint WebSocket bidirectionnel multi-clients (Mobile + Dashboard 3D PC)
# ------------------------------------------------------------------------------
@router.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await ws_manager.connect(websocket)

    # Envoi de l'état initial au client qui vient de se connecter
    await websocket.send_text(json.dumps(build_state_payload("state")))
    # Notification aux autres clients du nombre de connexions actives
    await ws_manager.broadcast(
        {"type": "clients_update", "connected_clients": len(ws_manager.active_connections)},
        exclude=websocket,
    )

    try:
        while True:
            data_text = await websocket.receive_text()
            try:
                msg = json.loads(data_text)
            except json.JSONDecodeError:
                # Si c'est du texte brut, on le traite comme une commande série directe
                msg = {"type": "cmd", "command": data_text}

            msg_type = msg.get("type", "")

            if msg_type == "ping":
                # Mesure de latence PING/PONG + maintien du watchdog UART + renvoi de l'IP live
                if server_context.robot.simulator:
                    server_context.robot.simulator.last_cmd_time = time.perf_counter()
                live_ip = detect_local_wifi_ip()
                await websocket.send_text(
                    json.dumps(
                        {
                            "type": "pong",
                            "ts": msg.get("ts"),
                            "server_ts": int(time.time() * 1000),
                            "armed": server_context.robot.armed,
                            "mode": server_context.robot.mode.value,
                            "local_ip": live_ip,
                            "ws_url": f"ws://{live_ip}:{SERVER_PORT}/ws",
                        }
                    )
                )

            elif msg_type == "cmd":
                cmd = msg.get("command", "")
                with_crc = bool(msg.get("with_checksum", False))
                res = server_context.robot.send_command(cmd, with_checksum=with_crc)
                await websocket.send_text(json.dumps({"type": "cmd_result", "command": cmd, "response": res}))
                await ws_manager.broadcast(build_state_payload("state"), exclude=websocket)

            elif msg_type == "arm":
                res = server_context.robot.arm()
                await websocket.send_text(json.dumps({"type": "cmd_result", "command": "ARM", "response": res}))
                await ws_manager.broadcast(build_state_payload("state"))

            elif msg_type == "estop":
                res = server_context.robot.estop()
                await websocket.send_text(json.dumps({"type": "cmd_result", "command": "ESTOP", "response": res}))
                await ws_manager.broadcast(build_state_payload("state"))

            elif msg_type == "stop":
                motor_idx = msg.get("motor")
                if motor_idx is not None:
                    res = server_context.robot.stop_motor(int(motor_idx))
                    cmd_str = f"STOP:{int(motor_idx)}"
                else:
                    res = server_context.robot.stop()
                    cmd_str = "STOP"
                await websocket.send_text(json.dumps({"type": "cmd_result", "command": cmd_str, "response": res}))
                await ws_manager.broadcast(build_state_payload("state"), exclude=websocket)

            elif msg_type == "drive":
                a = int(msg.get("a", 0))
                d = int(msg.get("d", 0))
                ms = msg.get("ms")
                res = server_context.robot.drive(a, d, ms=int(ms) if ms is not None else None)
                cmd_str = f"DRIVE:{a},{d}:{int(ms)}" if ms is not None else f"DRIVE:{a},{d}"
                await websocket.send_text(json.dumps({"type": "cmd_result", "command": cmd_str, "response": res}))
                await ws_manager.broadcast(build_state_payload("state"), exclude=websocket)

            elif msg_type == "tank":
                l = int(msg.get("l", 0))
                r = int(msg.get("r", 0))
                ms = msg.get("ms")
                res = server_context.robot.tank(l, r, ms=int(ms) if ms is not None else None)
                cmd_str = f"TANK:{l},{r}:{int(ms)}" if ms is not None else f"TANK:{l},{r}"
                await websocket.send_text(json.dumps({"type": "cmd_result", "command": cmd_str, "response": res}))
                await ws_manager.broadcast(build_state_payload("state"), exclude=websocket)

            elif msg_type == "motor":
                n = int(msg.get("motor", 1))
                v = int(msg.get("speed", 0))
                ms = msg.get("ms")
                res = server_context.robot.motor(n, v, ms=int(ms) if ms is not None else None)
                cmd_str = f"M{n}:{v}:{int(ms)}" if ms is not None else f"M{n}:{v}"
                await websocket.send_text(json.dumps({"type": "cmd_result", "command": cmd_str, "response": res}))
                await ws_manager.broadcast(build_state_payload("state"), exclude=websocket)

            elif msg_type == "pulse":
                n = int(msg.get("motor", 1))
                v = int(msg.get("speed", 0))
                ms = int(msg.get("ms", 1000))
                res = server_context.robot.pulse(n, v, ms)
                await websocket.send_text(
                    json.dumps({"type": "cmd_result", "command": f"PULSE:{n}:{v}:{ms}", "response": res})
                )
                await ws_manager.broadcast(build_state_payload("state"), exclude=websocket)

            elif msg_type == "mode":
                new_mode = msg.get("mode", "MANUAL")
                server_context.robot.set_mode(RobotMode(new_mode))
                await ws_manager.broadcast(
                    {
                        "type": "mode_changed",
                        "mode": server_context.robot.mode.value,
                        "armed": server_context.robot.armed,
                        "mission": server_context.robot.current_mission_name,
                        "mission_state": server_context.robot.get_mission_state(),
                    }
                )

            elif msg_type in ("mission", "mission_start"):
                if server_context.robot.is_mission_locked():
                    snap = server_context.robot.get_mission_snapshot()
                    await websocket.send_text(
                        json.dumps(
                            {
                                "type": "mission_lock_rejected",
                                "status_code": 409,
                                "message": f"Mission déjà active ({snap.get('mission_label')}) : impossible de lancer une deuxième mission.",
                                "mission_snapshot": snap,
                            }
                        )
                    )
                    continue
                mission_name = msg.get("name") or msg.get("mission") or ""
                raw_steps = msg.get("steps")
                steps = [tuple(s) for s in raw_steps] if raw_steps else []
                mission_kwargs: Dict[str, Any] = {"steps": steps}
                if msg.get("field_length_m") is not None:
                    mission_kwargs["field_length_m"] = float(msg["field_length_m"])
                if msg.get("field_width_m") is not None:
                    mission_kwargs["field_width_m"] = float(msg["field_width_m"])
                if msg.get("spacing_cm") is not None:
                    mission_kwargs["spacing_cm"] = int(msg["spacing_cm"])
                if msg.get("seed_with_tines_down") is not None:
                    mission_kwargs["seed_with_tines_down"] = bool(msg["seed_with_tines_down"])
                elif msg.get("use_tines") is not None:
                    mission_kwargs["seed_with_tines_down"] = bool(msg["use_tines"])
                if msg.get("progression_direction") is not None:
                    mission_kwargs["progression_direction"] = int(msg["progression_direction"])
                if msg.get("direction_mode") is not None:
                    mission_kwargs["direction_mode"] = str(msg["direction_mode"])
                if msg.get("start_x") is not None:
                    mission_kwargs["start_x"] = float(msg["start_x"])
                if msg.get("start_z") is not None:
                    mission_kwargs["start_z"] = float(msg["start_z"])
                if msg.get("boundary_mode") is not None:
                    mission_kwargs["boundary_mode"] = str(msg["boundary_mode"])
                ok = server_context.robot.start_mission_async(mission_name, **mission_kwargs)
                snap = server_context.robot.get_mission_snapshot()
                await ws_manager.broadcast(
                    {
                        "type": "mission_status",
                        "mission": mission_name,
                        "started": ok,
                        "mode": server_context.robot.mode.value,
                        "mission_state": server_context.robot.get_mission_state(),
                        "mission_snapshot": snap,
                    }
                )
                await ws_manager.broadcast(build_state_payload("state"))

            elif msg_type == "pause_mission":
                ok = server_context.robot.pause_mission()
                snap = server_context.robot.get_mission_snapshot()
                await ws_manager.broadcast(
                    {
                        "type": "mission_paused",
                        "paused": server_context.robot.mission_paused,
                        "ok": ok,
                        "mission_state": server_context.robot.get_mission_state(),
                        "mission_snapshot": snap,
                    }
                )
                await ws_manager.broadcast(build_state_payload("state"))

            elif msg_type == "resume_mission":
                ok = server_context.robot.resume_mission()
                snap = server_context.robot.get_mission_snapshot()
                await ws_manager.broadcast(
                    {
                        "type": "mission_resumed",
                        "paused": server_context.robot.mission_paused,
                        "ok": ok,
                        "mission_state": server_context.robot.get_mission_state(),
                        "mission_snapshot": snap,
                    }
                )
                await ws_manager.broadcast(build_state_payload("state"))

            elif msg_type == "abort_mission":
                server_context.robot.abort_mission()
                server_context.robot.stop()
                snap = server_context.robot.get_mission_snapshot()
                await ws_manager.broadcast(
                    {
                        "type": "mission_aborted",
                        "mode": server_context.robot.mode.value,
                        "mission_state": server_context.robot.get_mission_state(),
                        "mission_snapshot": snap,
                    }
                )
                await ws_manager.broadcast(build_state_payload("state"))

            elif msg_type == "seed_config":
                spacing_cm = msg.get("spacing_cm")
                auto_seed = msg.get("auto_seed")
                use_tines = msg.get("use_tines")
                if use_tines is None and msg.get("seed_with_tines_down") is not None:
                    use_tines = msg.get("seed_with_tines_down")
                field_length_m = msg.get("field_length_m")
                field_width_m = msg.get("field_width_m")
                metrics = server_context.robot.set_seeding_config(
                    spacing_cm=int(spacing_cm) if spacing_cm is not None else None,
                    auto_seed=bool(auto_seed) if auto_seed is not None else None,
                    use_tines=bool(use_tines) if use_tines is not None else None,
                    field_length_m=float(field_length_m) if field_length_m is not None else None,
                    field_width_m=float(field_width_m) if field_width_m is not None else None,
                )
                await ws_manager.broadcast(
                    {
                        "type": "agronomics",
                        "agronomics": metrics,
                    }
                )
                await ws_manager.broadcast(
                    {
                        "type": "specs_updated",
                        "robot_specs": server_context.robot.get_robot_specs(),
                        "agronomics": server_context.robot.get_agronomic_metrics(),
                    }
                )
                await ws_manager.broadcast(build_state_payload("state"))

            elif msg_type in (
                "update_specs",
                "reset_specs",
                "set_execution_mode",
                "hardware_connect",
                "hardware_disconnect",
                "nvs_calibrate",
                "camera_connect",
                "camera_disconnect",
                "camera_config",
            ) and server_context.robot.is_mission_locked():
                snap = server_context.robot.get_mission_snapshot()
                await websocket.send_text(
                    json.dumps(
                        {
                            "type": "mission_lock_rejected",
                            "status_code": 409,
                            "message": f"Mission active ({snap.get('mission_label')}) : modification '{msg_type}' refusée tant que la mission n'est pas arrêtée.",
                            "mission_snapshot": snap,
                        }
                    )
                )

            elif msg_type == "update_specs":
                raw_specs = msg.get("specs") or msg.get("robot_specs") or {}
                if isinstance(raw_specs, dict):
                    updated = server_context.robot.update_robot_specs(raw_specs)
                    await ws_manager.broadcast(
                        {
                            "type": "specs_updated",
                            "robot_specs": updated,
                            "agronomics": server_context.robot.get_agronomic_metrics(),
                        }
                    )
                    await ws_manager.broadcast(build_state_payload("state"))

            elif msg_type == "reset_specs":
                reset_specs = server_context.robot.reset_robot_specs()
                await ws_manager.broadcast(
                    {
                        "type": "specs_updated",
                        "robot_specs": reset_specs,
                        "agronomics": server_context.robot.get_agronomic_metrics(),
                    }
                )
                await ws_manager.broadcast(build_state_payload("state"))

            elif msg_type == "set_execution_mode":
                exec_mode = str(msg.get("execution_mode") or msg.get("mode") or "SIMULATION_ONLY")
                hw = server_context.robot.set_execution_mode(exec_mode)
                await ws_manager.broadcast({"type": "hardware_status", "hardware": hw})
                await ws_manager.broadcast(build_state_payload("state"))

            elif msg_type == "hardware_connect":
                hw = await asyncio.to_thread(server_context.robot.configure_and_connect_hardware, msg)
                await ws_manager.broadcast({"type": "hardware_status", "hardware": hw})
                await ws_manager.broadcast(build_state_payload("state"))

            elif msg_type == "hardware_disconnect":
                hw = server_context.robot.disconnect_hardware()
                await ws_manager.broadcast({"type": "hardware_status", "hardware": hw})
                await ws_manager.broadcast(build_state_payload("state"))

            elif msg_type == "hardware_read_config":
                dump = await asyncio.to_thread(server_context.robot.read_all_hardware_configs)
                await ws_manager.broadcast(
                    {
                        "type": "hardware_config_dump",
                        "data": dump,
                        "hardware": dump["hardware"],
                    }
                )
                await ws_manager.broadcast(build_state_payload("state"))

            elif msg_type == "nvs_calibrate":
                cal_res = await asyncio.to_thread(
                    server_context.robot.calibrate_motor_nvs,
                    motor_id=int(msg.get("motor", 1)),
                    inv=msg.get("inv"),
                    min_pwm=msg.get("min_pwm"),
                    max_pwm=msg.get("max_pwm"),
                    ramp=msg.get("ramp"),
                    tmax=msg.get("tmax"),
                )
                await ws_manager.broadcast({"type": "hardware_status", "hardware": cal_res["hardware"]})
                await ws_manager.broadcast(build_state_payload("state"))

            elif msg_type == "camera_connect":
                dev = msg.get("device_index", msg.get("index", 0))
                w = msg.get("width", 640)
                h = msg.get("height", 480)
                fps = msg.get("fps", 30)
                cam_status = await asyncio.to_thread(
                    camera_manager.connect,
                    device_index=dev,
                    width=w,
                    height=h,
                    fps=fps,
                    resolution=msg.get("resolution"),
                    k1=msg.get("k1"),
                    tilt_deg=msg.get("camera_tilt_deg", msg.get("tilt_deg", msg.get("tilt"))),
                    mission=msg.get("current_mission", msg.get("mission")),
                )
                await ws_manager.broadcast({"type": "camera_status", "camera": cam_status})

            elif msg_type == "camera_disconnect":
                cam_status = await asyncio.to_thread(camera_manager.disconnect)
                await ws_manager.broadcast({"type": "camera_status", "camera": cam_status})

            elif msg_type == "camera_config":
                cam_status = camera_manager.set_config(
                    k1=msg.get("k1"),
                    camera_tilt_deg=msg.get("camera_pitch_deg", msg.get("camera_tilt_deg", msg.get("tilt"))),
                    camera_pitch_deg=msg.get("camera_pitch_deg"),
                    camera_height_m=msg.get("camera_height_m"),
                    auto_pitch=msg.get("auto_pitch"),
                    current_mission=msg.get("current_mission", msg.get("mission")),
                )
                if server_context.robot:
                    server_context.robot.sync_dynamic_config(robot_config.get_specs())
                await ws_manager.broadcast({"type": "camera_status", "camera": cam_status})


            elif msg_type == "terrain_feedback":
                p = float(msg.get("pitch", 0.0))
                r = float(msg.get("roll", 0.0))
                obs = bool(msg.get("obstacle", False))
                dist = float(msg.get("distance", 99.0))
                dense = bool(msg.get("dense_weed", False))
                speed_kmh = msg.get("speed_kmh")
                weeds_destroyed = msg.get("weeds_destroyed")
                weeds_total = msg.get("weeds_total")
                seeds_sown = msg.get("seeds_sown")
                tines_depth = msg.get("tines_depth")
                solar_angle = msg.get("solar_angle")
                distance_traveled_m = msg.get("distance_traveled_m")
                robot_x = msg.get("robot_x")
                robot_z = msg.get("robot_z")
                robot_yaw = msg.get("robot_yaw")
                weeds_in_fov = msg.get("weeds_in_fov")
                obstacles_in_fov = msg.get("obstacles_in_fov")
                crop_rows_x = msg.get("crop_rows_x")
                server_context.robot.update_terrain_sensor_data(
                    pitch=p,
                    roll=r,
                    obstacle=obs,
                    distance=dist,
                    dense_weed=dense,
                    speed_kmh=float(speed_kmh) if speed_kmh is not None else None,
                    weeds_destroyed=int(weeds_destroyed) if weeds_destroyed is not None else None,
                    weeds_total=int(weeds_total) if weeds_total is not None else None,
                    seeds_sown=int(seeds_sown) if seeds_sown is not None else None,
                    tines_depth=float(tines_depth) if tines_depth is not None else None,
                    solar_angle=float(solar_angle) if solar_angle is not None else None,
                    distance_traveled_m=float(distance_traveled_m) if distance_traveled_m is not None else None,
                    robot_x=float(robot_x) if robot_x is not None else None,
                    robot_z=float(robot_z) if robot_z is not None else None,
                    robot_yaw=float(robot_yaw) if robot_yaw is not None else None,
                    weeds_in_fov=weeds_in_fov if isinstance(weeds_in_fov, list) else None,
                    obstacles_in_fov=obstacles_in_fov if isinstance(obstacles_in_fov, list) else None,
                    crop_rows_x=crop_rows_x if isinstance(crop_rows_x, list) else None,
                )
                # Diffuser les métriques agronomiques 3D + HUD Vision IA vers tous les clients (Mobile & PC)
                await ws_manager.broadcast(
                    {
                        "type": "agronomics",
                        "agronomics": server_context.robot.get_agronomic_metrics(),
                    }
                )

    except WebSocketDisconnect:
        ws_manager.disconnect(websocket)
        await ws_manager.broadcast({"type": "clients_update", "connected_clients": len(ws_manager.active_connections)})
    except Exception as e:
        logger.error("Erreur WebSocket : %s", e)
        ws_manager.disconnect(websocket)

@router.get("/api/network")
async def get_network_info(request: Request):
    """Réévalue en temps réel l'adresse IP locale active (Wi-Fi ou Hotspot) à chaque appel."""
    host_header = request.headers.get("host")
    ip = detect_local_wifi_ip(request_host=host_header, deep_scan=True)
    all_ips = detect_all_local_ips(deep_scan=True)
    return {
        "local_ip": ip,
        "all_ips": all_ips,
        "port": SERVER_PORT,
        "bridge_port": 8082,
        "expo_port": EXPO_PORT,
        "expo_url": f"exp://{ip}:{EXPO_PORT}",
        "dashboard_url": f"http://{ip}:{SERVER_PORT}/",
        "mobile_url": f"http://{ip}:{SERVER_PORT}/mobile",
        "ws_url": f"ws://{ip}:{SERVER_PORT}/ws",
        "bridge_ws_url": f"ws://{ip}:8082/ws",
        "connected_clients": len(ws_manager.active_connections),
        "timestamp": int(time.time() * 1000),
    }


@router.get("/api/system/info")
async def get_system_info():
    """Retourne le profil de déploiement (ROBOT_UC vs DEV_FULL), l'état simulation et le mode forcé."""
    target = get_deployment_target()
    robot_uc = target == "ROBOT_UC"
    if robot_uc and server_context.robot and server_context.robot.execution_mode != ExecutionMode.REAL_ZERO_SIM.value:
        server_context.robot.execution_mode = ExecutionMode.REAL_ZERO_SIM.value
    cam_pc = getattr(camera_manager.pipeline, "peanut_classifier", None)
    return {
        "deployment_target": target,
        "is_robot_uc": robot_uc,
        "simulation_enabled": not robot_uc,
        "forced_execution_mode": ExecutionMode.REAL_ZERO_SIM.value if robot_uc else None,
        "execution_mode": (
            ExecutionMode.REAL_ZERO_SIM.value
            if robot_uc
            else (server_context.robot.execution_mode if server_context.robot else ExecutionMode.SIMULATION_ONLY.value)
        ),
        "auto_hardware_boot": robot_uc,
        "mission_running": bool(server_context.robot and server_context.robot.mission_running),
        "onnx_loaded": bool(cam_pc is not None and getattr(cam_pc, "onnx_loaded", False)),
        "yolo_onnx_loaded": bool(getattr(camera_manager.yolo_pipeline, "yolo_onnx_loaded", False)),
        "yolo_model_name": str(getattr(camera_manager.yolo_pipeline, "yolo_model_name", "yolov8n.onnx")),
        "version": auto_deploy_manager.get_version_info(),
    }


@router.get("/api/system/version")
async def get_system_version():
    """Retourne le hash court du commit Git actif, le message du dernier commit, l'horodatage et le mode."""
    return auto_deploy_manager.get_version_info()


@router.post("/api/system/trigger-update")
async def post_system_trigger_update(payload: Optional[Dict[str, Any]] = None):
    """Déclenche une mise à jour Git / redémarrage avec Safe-Reload Guard (bloqué si mission en cours)."""
    body = payload or {}
    branch = body.get("branch")
    commit_hash = body.get("commit_hash")
    force_apply_local = bool(body.get("force_apply_local", True))

    # Garder le pointeur live sur le contrôleur actif
    auto_deploy_manager.set_mission_running_guard(
        lambda: bool(server_context.robot and server_context.robot.mission_running)
    )
    res = await asyncio.to_thread(
        auto_deploy_manager.trigger_update,
        branch=branch,
        commit_hash=commit_hash,
        force_apply_local=force_apply_local,
    )
    await ws_manager.broadcast({"type": "system_update_status", **res})
    return res



