/**
 * web/js/ui/vision_lab.js — Interface réutilisable « Labo Vision IA — Tester les Modèles ».
 * Permet d'importer une photo (PC ou téléphone) et d'exécuter l'inférence réelle
 * MobileNetV3-Small (3 classes ONNX) + ExG/HSV + YOLOv8n via POST /api/vision/test-image,
 * sans aucune commande moteur ni caméra/ESP32 branché.
 */

const _sessionHistory = [];
const MAX_HISTORY = 5;

const VERDICT_META = {
    arachide: {
        icon: "🌱",
        short: "Arachide",
        full: "🌱 Arachide (Arachis hypogaea)",
        css: "verdict-arachide",
    },
    sol_nu: {
        icon: "🏜️",
        short: "Sol nu",
        full: "🏜️ Sol nu",
        css: "verdict-sol_nu",
    },
    autres_plantes: {
        icon: "🌿",
        short: "Autres plantes",
        full: "🌿 Autres plantes / Adventices",
        css: "verdict-autres_plantes",
    },
};

function escapeHtml(str) {
    return String(str ?? "")
        .replace(/&/g, "&amp;")
        .replace(/</g, "&lt;")
        .replace(/>/g, "&gt;")
        .replace(/"/g, "&quot;");
}

function fmtPct(val01) {
    const pct = Math.max(0, Math.min(100, (Number(val01) || 0) * 100));
    return `${pct.toFixed(1)} %`;
}

export function mountVisionLab(containerEl, options = {}) {
    if (!containerEl) return;
    const compact = Boolean(options.compact);
    const uid = `vlab_${Math.random().toString(36).slice(2, 8)}`;

    containerEl.innerHTML = `
        <div class="vlab-root ${compact ? "vlab-compact" : ""}" id="${uid}_root">
            <div class="vlab-dropzone" id="${uid}_dropzone">
                <div class="vlab-drop-title">📸 Glissez-déposez une photo agricole ici</div>
                <div class="vlab-drop-sub">Formats JPG, PNG, WEBP (max 10 Mo) • Inférence locale 100 % hors-ligne, zéro action moteur</div>
                <div class="vlab-drop-actions">
                    <button type="button" class="vlab-upload-btn" id="${uid}_btnPick">
                        📂 Choisir ou Prendre une Photo
                    </button>
                    <label class="vlab-yolo-toggle" id="${uid}_yoloLabel">
                        <input type="checkbox" id="${uid}_runYolo" checked />
                        <span>Détecter obstacles (YOLOv8n)</span>
                    </label>
                </div>
                <input type="file" id="${uid}_fileInput" accept="image/*" style="display:none;" />
            </div>

            <div class="vlab-status-bar" id="${uid}_status"></div>

            <div class="vlab-results-grid" id="${uid}_results" style="display:none;">
                <!-- COLONNE GAUCHE : APERÇU ORIGINAL / ANALYSE ExG + YOLO -->
                <div class="vlab-panel">
                    <div class="vlab-preview-toolbar">
                        <span style="font-size:12px; font-weight:800; color:#cbd5e1;">🖼️ Aperçu Image</span>
                        <div class="vlab-toggle-group">
                            <button type="button" class="vlab-toggle-btn" id="${uid}_btnOrig">Image originale</button>
                            <button type="button" class="vlab-toggle-btn active" id="${uid}_btnAnnot">Analyse ExG + YOLO</button>
                        </div>
                    </div>
                    <div class="vlab-preview-frame">
                        <img id="${uid}_previewImg" alt="Aperçu photo analysée" />
                    </div>
                    <div class="vlab-preview-caption">
                        <span id="${uid}_fileName">—</span>
                        <span id="${uid}_imgDims">—</span>
                    </div>
                </div>

                <!-- COLONNE DROITE : VERDICT + PROBAS 3 CLASSES + CARTOUCHE TECHNIQUE -->
                <div class="vlab-panel">
                    <div class="vlab-verdict-card" id="${uid}_verdictCard">
                        <div>
                            <div class="vlab-verdict-label" id="${uid}_verdictLabel">—</div>
                            <div class="vlab-verdict-sub" id="${uid}_verdictSub">Classification 3 classes Niger</div>
                        </div>
                        <div class="vlab-verdict-conf" id="${uid}_verdictConf">—</div>
                    </div>

                    <div class="vlab-probs-box">
                        <div class="vlab-prob-row">
                            <div class="vlab-prob-head">
                                <span>🌱 Arachide (Arachis hypogaea)</span>
                                <span class="vlab-prob-pct" id="${uid}_pctArachide">0.0 %</span>
                            </div>
                            <div class="vlab-prob-track">
                                <div class="vlab-prob-fill cls-arachide" id="${uid}_barArachide" style="width:0%;"></div>
                            </div>
                        </div>
                        <div class="vlab-prob-row">
                            <div class="vlab-prob-head">
                                <span>🏜️ Sol nu</span>
                                <span class="vlab-prob-pct" id="${uid}_pctSol">0.0 %</span>
                            </div>
                            <div class="vlab-prob-track">
                                <div class="vlab-prob-fill cls-sol_nu" id="${uid}_barSol" style="width:0%;"></div>
                            </div>
                        </div>
                        <div class="vlab-prob-row">
                            <div class="vlab-prob-head">
                                <span>🌿 Autres plantes / Adventices</span>
                                <span class="vlab-prob-pct" id="${uid}_pctAutres">0.0 %</span>
                            </div>
                            <div class="vlab-prob-track">
                                <div class="vlab-prob-fill cls-autres_plantes" id="${uid}_barAutres" style="width:0%;"></div>
                            </div>
                        </div>
                    </div>

                    <div class="vlab-tech-grid">
                        <div class="vlab-tech-item">
                            <div class="vlab-tech-k">⚡ Latence CPU (ONNX)</div>
                            <div class="vlab-tech-v" id="${uid}_latency">— ms</div>
                        </div>
                        <div class="vlab-tech-item">
                            <div class="vlab-tech-k">🌿 Végétation ExG/HSV</div>
                            <div class="vlab-tech-v" id="${uid}_vegRatio">— %</div>
                        </div>
                        <div class="vlab-tech-item" style="grid-column: 1 / -1;">
                            <div class="vlab-tech-k">🧠 Modèle actif</div>
                            <div class="vlab-tech-v" id="${uid}_modelInfo" style="font-size:11.5px;">mobilenetv3_peanut.onnx — 3 classes</div>
                        </div>
                    </div>

                    <div class="vlab-yolo-box">
                        <div class="vlab-yolo-title" id="${uid}_yoloTitle">🛡️ Obstacles détectés (YOLOv8n)</div>
                        <div class="vlab-yolo-chips" id="${uid}_yoloList">
                            <span class="vlab-yolo-empty">Aucun obstacle détecté</span>
                        </div>
                    </div>
                </div>
            </div>

            <div class="vlab-history-strip" id="${uid}_historyWrap" style="display:none;">
                <div class="vlab-history-title">🕘 Historique de session (5 derniers tests)</div>
                <div class="vlab-history-list" id="${uid}_historyList"></div>
            </div>
        </div>
    `;

    const dropzone = document.getElementById(`${uid}_dropzone`);
    const btnPick = document.getElementById(`${uid}_btnPick`);
    const fileInput = document.getElementById(`${uid}_fileInput`);
    const runYoloChk = document.getElementById(`${uid}_runYolo`);
    const yoloLabel = document.getElementById(`${uid}_yoloLabel`);
    const statusBar = document.getElementById(`${uid}_status`);
    const resultsWrap = document.getElementById(`${uid}_results`);

    const btnOrig = document.getElementById(`${uid}_btnOrig`);
    const btnAnnot = document.getElementById(`${uid}_btnAnnot`);
    const previewImg = document.getElementById(`${uid}_previewImg`);
    const fileNameEl = document.getElementById(`${uid}_fileName`);
    const imgDimsEl = document.getElementById(`${uid}_imgDims`);

    const verdictCard = document.getElementById(`${uid}_verdictCard`);
    const verdictLabel = document.getElementById(`${uid}_verdictLabel`);
    const verdictSub = document.getElementById(`${uid}_verdictSub`);
    const verdictConf = document.getElementById(`${uid}_verdictConf`);

    const pctArachide = document.getElementById(`${uid}_pctArachide`);
    const barArachide = document.getElementById(`${uid}_barArachide`);
    const pctSol = document.getElementById(`${uid}_pctSol`);
    const barSol = document.getElementById(`${uid}_barSol`);
    const pctAutres = document.getElementById(`${uid}_pctAutres`);
    const barAutres = document.getElementById(`${uid}_barAutres`);

    const latencyEl = document.getElementById(`${uid}_latency`);
    const vegRatioEl = document.getElementById(`${uid}_vegRatio`);
    const modelInfoEl = document.getElementById(`${uid}_modelInfo`);
    const yoloTitleEl = document.getElementById(`${uid}_yoloTitle`);
    const yoloListEl = document.getElementById(`${uid}_yoloList`);

    const historyWrap = document.getElementById(`${uid}_historyWrap`);
    const historyList = document.getElementById(`${uid}_historyList`);

    let currentItem = null;
    let viewMode = "annotated"; // "original" | "annotated"

    const setStatus = (mode, msg) => {
        statusBar.className = "vlab-status-bar" + (mode ? ` ${mode}` : "");
        statusBar.textContent = msg || "";
    };

    const updatePreviewSrc = () => {
        if (!currentItem) return;
        const hasAnnot = Boolean(currentItem.data?.annotated_image_b64);
        const useAnnot = viewMode === "annotated" && hasAnnot;
        btnOrig.classList.toggle("active", !useAnnot);
        btnAnnot.classList.toggle("active", useAnnot);
        previewImg.src = useAnnot ? currentItem.data.annotated_image_b64 : currentItem.originalUrl;
    };

    const renderHistory = () => {
        if (_sessionHistory.length === 0) {
            historyWrap.style.display = "none";
            return;
        }
        historyWrap.style.display = "block";
        historyList.innerHTML = "";
        _sessionHistory.forEach((item, idx) => {
            const meta = VERDICT_META[item.data.predicted_class] || VERDICT_META.sol_nu;
            const btn = document.createElement("button");
            btn.type = "button";
            btn.className = "vlab-hist-item" + (currentItem === item ? " active" : "");
            btn.title = `${item.filename} — ${meta.short} (${fmtPct(item.data.confidence)})`;
            btn.innerHTML = `
                <img class="vlab-hist-thumb" src="${item.originalUrl}" alt="Test ${idx + 1}" />
                <div class="vlab-hist-meta">
                    <span>${meta.icon} ${escapeHtml(meta.short)}</span>
                    <span>${Math.round((Number(item.data.confidence) || 0) * 100)}%</span>
                </div>
            `;
            btn.onclick = () => displayResultItem(item);
            historyList.appendChild(btn);
        });
    };

    const displayResultItem = (item) => {
        currentItem = item;
        const d = item.data;
        resultsWrap.style.display = "grid";

        fileNameEl.textContent = item.filename || "image";
        if (d.image_size) {
            imgDimsEl.textContent = `${d.image_size.width} × ${d.image_size.height} px`;
        } else {
            imgDimsEl.textContent = "";
        }

        viewMode = d.annotated_image_b64 ? "annotated" : "original";
        updatePreviewSrc();

        const meta = VERDICT_META[d.predicted_class] || VERDICT_META.sol_nu;
        verdictCard.className = `vlab-verdict-card ${meta.css}`;
        verdictLabel.textContent = `${meta.icon} ${d.predicted_label || meta.short}`;
        verdictSub.textContent = `Classe prédite : ${d.predicted_class}`;
        verdictConf.textContent = fmtPct(d.confidence);

        const probs = d.probabilities || {};
        const pA = Number(probs.arachide || 0);
        const pS = Number(probs.sol_nu || 0);
        const pO = Number(probs.autres_plantes || 0);

        pctArachide.textContent = fmtPct(pA);
        barArachide.style.width = `${Math.min(100, Math.max(0, pA * 100)).toFixed(1)}%`;
        pctSol.textContent = fmtPct(pS);
        barSol.style.width = `${Math.min(100, Math.max(0, pS * 100)).toFixed(1)}%`;
        pctAutres.textContent = fmtPct(pO);
        barAutres.style.width = `${Math.min(100, Math.max(0, pO * 100)).toFixed(1)}%`;

        const yoloMs = typeof d.yolo_latency_ms === "number" ? ` | YOLO ${d.yolo_latency_ms.toFixed(1)} ms` : "";
        latencyEl.textContent = `${Number(d.latency_ms || 0).toFixed(2)} ms${yoloMs}`;
        vegRatioEl.textContent = `${Number(d.veg_ratio || 0).toFixed(2)} %`;

        const mi = d.model_info || {};
        modelInfoEl.textContent = `${mi.model_file || "mobilenetv3_peanut.onnx"} — ${mi.num_classes || 3} classes • ${mi.input_resolution || "224x224"}`;

        const dets = Array.isArray(d.yolo_detections) ? d.yolo_detections : [];
        yoloTitleEl.textContent = `🛡️ Obstacles détectés (${mi.yolo_model || "YOLOv8n"}) — ${dets.length}`;
        if (dets.length === 0) {
            yoloListEl.innerHTML = `<span class="vlab-yolo-empty">✅ Aucun obstacle détecté</span>`;
        } else {
            yoloListEl.innerHTML = dets
                .map((det) => {
                    const cls = det.is_mobile ? "vlab-yolo-chip mobile-obs" : "vlab-yolo-chip";
                    const pct = Math.round((Number(det.confidence) || 0) * 100);
                    return `<span class="${cls}">${escapeHtml(det.class_name)} (${pct}%)</span>`;
                })
                .join("");
        }

        renderHistory();
    };

    const runAnalysisForFile = async (file) => {
        if (!file) return;
        if (file.size > 10 * 1024 * 1024) {
            setStatus("error", "❌ Image trop volumineuse (maximum 10 Mo).");
            return;
        }
        setStatus("loading", `⏳ Analyse en cours sur ${file.name} (MobileNetV3 3 classes + ExG/HSV${runYoloChk.checked ? " + YOLOv8n" : ""})...`);

        const formData = new FormData();
        formData.append("file", file);
        formData.append("run_yolo", runYoloChk.checked ? "true" : "false");

        try {
            const resp = await fetch("/api/vision/test-image", {
                method: "POST",
                body: formData,
            });
            const payload = await resp.json().catch(() => ({}));
            if (!resp.ok) {
                const detail = typeof payload.detail === "string" ? payload.detail : `Erreur HTTP ${resp.status}`;
                setStatus("error", `❌ ${detail}`);
                return;
            }
            setStatus("", "");
            const originalUrl = URL.createObjectURL(file);
            const item = {
                filename: file.name || "photo.jpg",
                originalUrl,
                data: payload,
            };
            _sessionHistory.unshift(item);
            while (_sessionHistory.length > MAX_HISTORY) {
                const removed = _sessionHistory.pop();
                if (removed && removed.originalUrl) {
                    try { URL.revokeObjectURL(removed.originalUrl); } catch (_) { }
                }
            }
            displayResultItem(item);
        } catch (err) {
            setStatus("error", `❌ Erreur réseau lors de l'inférence : ${err.message}`);
        }
    };

    btnPick.onclick = (e) => {
        e.stopPropagation();
        fileInput.value = "";
        fileInput.click();
    };
    yoloLabel.onclick = (e) => e.stopPropagation();
    dropzone.onclick = () => {
        fileInput.value = "";
        fileInput.click();
    };

    fileInput.onchange = () => {
        if (fileInput.files && fileInput.files[0]) {
            runAnalysisForFile(fileInput.files[0]);
        }
    };

    dropzone.ondragover = (e) => {
        e.preventDefault();
        dropzone.classList.add("dragover");
    };
    dropzone.ondragleave = () => dropzone.classList.remove("dragover");
    dropzone.ondrop = (e) => {
        e.preventDefault();
        dropzone.classList.remove("dragover");
        const f = e.dataTransfer && e.dataTransfer.files && e.dataTransfer.files[0];
        if (f) runAnalysisForFile(f);
    };

    btnOrig.onclick = () => {
        viewMode = "original";
        updatePreviewSrc();
    };
    btnAnnot.onclick = () => {
        viewMode = "annotated";
        updatePreviewSrc();
    };

    // Si un historique existe déjà dans la session, réafficher le dernier résultat
    if (_sessionHistory.length > 0) {
        displayResultItem(_sessionHistory[0]);
    }
}

