#include "WebInterface.h"

// --- SITO WEB UNICO (HTML + CSS + JS) ---

const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="it">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>ESP32 Robot Arm DEBUG</title>
    <script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
    <script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js"></script>
    <style>
        :root { --bg: #1a1a2e; --panel: #16213e; --accent: #4ECDC4; --text: #eee; --danger: #ff6b6b; }
        body { margin: 0; padding: 0; font-family: 'Segoe UI', sans-serif; background: var(--bg); color: var(--text); height: 100vh; overflow: hidden; }
        .container { display: flex; height: 100%; padding: 10px; gap: 10px; box-sizing: border-box; }
        .panel { background: var(--panel); border-radius: 8px; padding: 15px; display: flex; flex-direction: column; box-shadow: 0 4px 6px rgba(0,0,0,0.3); }
        .left-panel { width: 300px; overflow-y: auto; }
        .center-panel { flex-grow: 1; position: relative; padding: 0; overflow: hidden; min-height: 60vh; }
        .right-panel { width: 280px; overflow-y: auto; }
        h2 { margin-top: 0; color: var(--accent); font-size: 1.2rem; border-bottom: 1px solid #333; padding-bottom: 10px; }
        .joint-control { margin-bottom: 15px; }
        .joint-control label { display: flex; justify-content: space-between; font-size: 0.9rem; margin-bottom: 5px; color: #aaa; }
        .joint-control span { color: var(--accent); font-weight: bold; }
        input[type=range] { width: 100%; cursor: pointer; }
        .btn { border: none; padding: 10px; border-radius: 4px; font-weight: bold; cursor: pointer; width: 100%; margin-bottom: 10px; color: white; transition: 0.2s; }
        .btn:hover { opacity: 0.8; }
        .btn-danger { background: var(--danger); }
        .btn-primary { background: #2980b9; }
        .btn-success { background: #2ecc71; }
        .status-badge { text-align: center; padding: 5px; border-radius: 4px; font-size: 0.8rem; margin-bottom: 20px; font-weight: bold; }
        .connected { background: rgba(46, 204, 113, 0.2); color: #2ecc71; border: 1px solid #2ecc71; }
        .disconnected { background: rgba(231, 76, 60, 0.2); color: var(--danger); border: 1px solid var(--danger); }
        #3d-viewer { width: 100%; height: 75vh; background: #1a1a2e; }
        .overlay-info { position: absolute; top: 10px; left: 10px; background: rgba(0,0,0,0.7); padding: 10px; border-radius: 4px; pointer-events: none; z-index: 10; }
        .input-group { margin-bottom: 10px; }
        .input-group label { display: block; font-size: 0.8rem; color: #888; }
        .input-group input { width: 100%; padding: 8px; background: #0f1525; border: 1px solid #333; color: white; border-radius: 4px; box-sizing: border-box; }
        .console-log { margin-top: auto; background: #0f1525; height: 120px; padding: 5px; font-family: monospace; font-size: 0.8rem; color: #00ff00; overflow-y: auto; border: 1px solid #333; }
        .picker-container { display: flex; gap: 8px; margin: 10px 0; align-items: stretch; }
        #xy-canvas { border: 1px solid #4ECDC4; border-radius: 4px; cursor: crosshair; background: #0a0e1a; }
        .z-slider-wrap { display: flex; flex-direction: column; align-items: center; width: 40px; position: relative; }
        .z-slider-wrap input[type=range] { writing-mode: vertical-lr; direction: rtl; width: 30px; height: 210px; cursor: pointer; }
        .z-slider-wrap .z-label { font-size: 0.7rem; color: #888; margin-top: 4px; }
        .z-slider-wrap .z-val { font-size: 0.8rem; color: var(--accent); font-weight: bold; }
        .picker-title { font-size: 0.85rem; color: #aaa; margin: 8px 0 4px 0; }
        @media (max-width: 800px) { .container { flex-direction: column; overflow-y: auto; } .left-panel, .right-panel, .center-panel { width: 100%; height: auto; } .center-panel { height: 300px; min-height: 300px; } body { overflow: auto; } }
    </style>
</head>
<body>
    <div class="container">
        <div class="panel left-panel">
            <h2>Controlli Giunti</h2>
            <div id="connection-status" class="status-badge disconnected">Connessione...</div>
            <div id="sliders"></div>
            <button class="btn btn-danger" onclick="sendCommand('stop', {})">STOP EMERGENZA</button>
            <button class="btn btn-primary" onclick="sendCommand('reset', {})">Reset Home</button>
        </div>
        <div class="panel center-panel">
            <div id="3d-viewer" style="width: 100%; height: 600px; background: #1a1a2e;"></div>
            <div class="overlay-info"><p id="ee-pos">X: 0 Y: 0 Z: 0</p></div>
        </div>
        <div class="panel right-panel">
            <h2>Cinematica Inversa</h2>
            <div class="input-group"><label>X</label><input type="number" id="ik-x" value="150" oninput="syncPickerFromInputs()"></div>
            <div class="input-group"><label>Y</label><input type="number" id="ik-y" value="0" oninput="syncPickerFromInputs()"></div>
            <div class="input-group"><label>Z</label><input type="number" id="ik-z" value="100" oninput="syncZSliderFromInput()"></div>
            <button class="btn btn-success" onclick="sendIK()">Vai a Posizione</button>
            <div class="picker-title">Selettore XY / Z</div>
            <div class="picker-container">
                <canvas id="xy-canvas" width="210" height="210"></canvas>
                <div class="z-slider-wrap">
                    <span class="z-val" id="z-slider-val">100</span>
                    <input type="range" id="z-slider" min="-100" max="300" value="100" oninput="onZSlider(this.value)">
                    <span class="z-label">Z mm</span>
                </div>
            </div>
            <div class="console-log" id="console"></div>
        </div>
    </div>
    <script>
        let ws;
        let scene, camera, renderer, controls;
        let armMeshes = []; 
        let jointMeshes = [];
        const joints = [90, 180, 10, 90, 90]; 

        const dhParams = [
            {a: -17.2, alpha: -Math.PI/2, d: 56.5, theta0: Math.PI/2, scale: 1.0},
            {a: 120.0, alpha: 0,          d: 0.0,  theta0: 3.6128,    scale: 1.135},
            {a: 40.0,  alpha: Math.PI/2,  d: 0.0,  theta0: Math.PI/2, scale: 1.0},
            {a: 0.0,   alpha: Math.PI/2,  d: 165.0,theta0: Math.PI/2, scale: 1.0},
            {a: 38.0,  alpha: 0,          d: 0.0,  theta0: -0.122,    scale: 1.0}
        ];

        function init() {
            createSliders();
            init3D();
            connectWebSocket();
            log("Sistema Ready v3 (Solid Mesh)");
        }

        function createSliders() {
            const container = document.getElementById('sliders');
            for(let i=0; i<5; i++) {
                const div = document.createElement('div');
                div.className = 'joint-control';
                div.innerHTML = `<label>J${i} <span id="val-j${i}">${joints[i]}°</span></label><input type="range" id="j${i}" min="0" max="180" step="0.1" value="${joints[i]}" oninput="updateJoint(${i}, this.value)">`;
                container.appendChild(div);
            }
        }

        function connectWebSocket() {
            const statusDiv = document.getElementById('connection-status');
            ws = new WebSocket(`ws://${location.hostname}/ws`);
            ws.onopen = () => { statusDiv.textContent = "🟢 CONNESSO"; statusDiv.className = "status-badge connected"; };
            ws.onclose = () => { statusDiv.textContent = "🔴 DISCONNESSO"; statusDiv.className = "status-badge disconnected"; setTimeout(connectWebSocket, 2000); };
            ws.onmessage = (e) => {
                const data = JSON.parse(e.data);
                if (data.angles) updateSlidersFromRemote(data.angles);
                if (data.pos) document.getElementById('ee-pos').textContent = `X: ${data.pos.x.toFixed(1)} Y: ${data.pos.y.toFixed(1)} Z: ${data.pos.z.toFixed(1)}`;
                if (data.cmd === "log") log(data.msg);
            };
        }

        function sendCommand(cmd, payload) { if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify({cmd: cmd, ...payload})); }

        function updateJoint(id, value) {
            const v = parseFloat(value);
            document.getElementById(`val-j${id}`).textContent = v.toFixed(1) + "°";
            joints[id] = v;
            sendCommand("move", {id: id, angle: joints[id]});
            updateArmModel();
        }

        function updateSlidersFromRemote(angles) {
            for (let i = 0; i < 5; i++) {
                const slider = document.getElementById(`j${i}`);
                if(slider && document.activeElement !== slider) {
                    slider.value = angles[i];
                    document.getElementById(`val-j${i}`).textContent = angles[i].toFixed(1) + "°";
                    joints[i] = angles[i];
                }
            }
            updateArmModel();
        }

        function sendIK() {
            const x = parseFloat(document.getElementById('ik-x').value);
            const y = parseFloat(document.getElementById('ik-y').value);
            const z = parseFloat(document.getElementById('ik-z').value);
            log(`Invio IK: X=${x} Y=${y} Z=${z}`);
            sendCommand("ik", {x: x, y: y, z: z});
        }

        function log(msg) {
            const c = document.getElementById('console');
            const time = new Date().toLocaleTimeString();
            c.innerHTML += `<div><span style="color:#888">[${time}]</span> ${msg}</div>`;
            c.scrollTop = c.scrollHeight;
        }

        // --- 3D LOGIC ---

        function getDHMatrix(a, alpha, d, theta) {
            const ct = Math.cos(theta); const st = Math.sin(theta);
            const ca = Math.cos(alpha); const sa = Math.sin(alpha);
            return new THREE.Matrix4().set(
                ct, -st*ca, st*sa, a*ct,
                st, ct*ca, -ct*sa, a*st,
                0, sa, ca, d,
                0, 0, 0, 1
            );
        }

        function alignMesh(mesh, A, B) {
            const direction = new THREE.Vector3().subVectors(B, A);
            const len = direction.length();
            if(len < 1) { 
                mesh.visible = false; 
                return; 
            }
            mesh.visible = true;
            mesh.scale.set(1, len, 1);
            const mid = new THREE.Vector3().addVectors(A, B).multiplyScalar(0.5);
            mesh.position.copy(mid);
            mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction.clone().normalize());
        }

        function updateArmModel() {
            let T = new THREE.Matrix4();
            const positions = [new THREE.Vector3(0,0,0)];

            for(let i=0; i<5; i++) {
                const p = dhParams[i];
                const theta = (joints[i] * p.scale * Math.PI / 180) - p.theta0;
                const Ti = getDHMatrix(p.a, p.alpha, p.d, theta);
                T.multiply(Ti);
                const pos = new THREE.Vector3();
                pos.setFromMatrixPosition(T);
                positions.push(pos);
            }

            for(let i=0; i<positions.length; i++) {
                jointMeshes[i].position.copy(positions[i]);
                if (i > 0) {
                   alignMesh(armMeshes[i-1], positions[i-1], positions[i]);
                }
            }
        }

        function init3D() {
            const container = document.getElementById('3d-viewer');
            scene = new THREE.Scene(); scene.background = new THREE.Color(0x1a1a2e);
            
            camera = new THREE.PerspectiveCamera(50, container.clientWidth / container.clientHeight, 1, 2000);
            camera.position.set(200, 200, 200); 
            camera.up.set(0, 0, 1);
            camera.lookAt(0, 0, 100);

            renderer = new THREE.WebGLRenderer({ antialias: true });
            renderer.setSize(container.clientWidth, container.clientHeight);
            container.appendChild(renderer.domElement);
            
            if (typeof THREE.OrbitControls !== 'undefined') {
                 controls = new THREE.OrbitControls(camera, renderer.domElement);
                 controls.enableDamping = true;
                 controls.dampingFactor = 0.05;
            } else {
                log("WARN: OrbitControls missing");
            }

            log("THREE Init: " + container.clientWidth + "x" + container.clientHeight);

            scene.add(new THREE.GridHelper(500, 20).rotateX(Math.PI/2));
            scene.add(new THREE.AxesHelper(100));
            scene.add(new THREE.AmbientLight(0x606060));
            const dl = new THREE.DirectionalLight(0xffffff, 1); dl.position.set(100, 100, 200); scene.add(dl);

            // Obstacle Box (MCU enclosure)
            const boxW = 210 - 40, boxH = 80 - (-80), boxD = 0 - (-70);
            const boxGeo = new THREE.BoxGeometry(boxW, boxH, boxD);
            const boxMat = new THREE.MeshPhongMaterial({ color: 0xff4444, transparent: true, opacity: 0.18, side: THREE.DoubleSide });
            const boxMesh = new THREE.Mesh(boxGeo, boxMat);
            boxMesh.position.set((40+210)/2, (-80+80)/2, (-70+0)/2);
            scene.add(boxMesh);
            const edgeMat = new THREE.LineBasicMaterial({ color: 0xff6666, linewidth: 1 });
            const edges = new THREE.EdgesGeometry(boxGeo);
            const wireframe = new THREE.LineSegments(edges, edgeMat);
            wireframe.position.copy(boxMesh.position);
            scene.add(wireframe);

            const matTube = new THREE.MeshPhongMaterial({ color: 0x4ECDC4 });
            const matJoint = new THREE.MeshPhongMaterial({ color: 0xff6b6b });

            for(let i=0; i<5; i++) {
                const cylGeo = new THREE.CylinderGeometry(5, 5, 1, 16);
                const cyl = new THREE.Mesh(cylGeo, matTube);
                scene.add(cyl);
                armMeshes.push(cyl);
            }
            for(let i=0; i<6; i++) { 
                const sphere = new THREE.Mesh(new THREE.SphereGeometry(8), matJoint);
                scene.add(sphere);
                jointMeshes.push(sphere);
            }

            updateArmModel();
            animate();
            
            window.addEventListener('resize', () => { camera.aspect = container.clientWidth / container.clientHeight; camera.updateProjectionMatrix(); renderer.setSize(container.clientWidth, container.clientHeight); });
        }

        function animate() { 
            requestAnimationFrame(animate); 
            if(controls) controls.update();
            renderer.render(scene, camera); 
        }

        // --- XY PICKER ---
        const xyRange = { xMin: -300, xMax: 300, yMin: -300, yMax: 300 };
        // Obstacle box footprint on XY plane
        const obsBox = { xMin: 40, xMax: 210, yMin: -80, yMax: 80 };
        let xyDragging = false;

        function drawXYCanvas() {
            const cvs = document.getElementById('xy-canvas');
            if (!cvs) return;
            const ctx = cvs.getContext('2d');
            const w = cvs.width, h = cvs.height;
            ctx.clearRect(0, 0, w, h);

            // Grid
            ctx.strokeStyle = '#1e2a45';
            ctx.lineWidth = 0.5;
            for (let i = 0; i <= 6; i++) {
                const p = i * w / 6;
                ctx.beginPath(); ctx.moveTo(p, 0); ctx.lineTo(p, h); ctx.stroke();
                ctx.beginPath(); ctx.moveTo(0, p); ctx.lineTo(w, p); ctx.stroke();
            }

            // Axes
            const cx = (-xyRange.xMin) / (xyRange.xMax - xyRange.xMin) * w;
            const cy = (xyRange.yMax) / (xyRange.yMax - xyRange.yMin) * h;
            ctx.strokeStyle = '#335';
            ctx.lineWidth = 1;
            ctx.beginPath(); ctx.moveTo(cx, 0); ctx.lineTo(cx, h); ctx.stroke();
            ctx.beginPath(); ctx.moveTo(0, cy); ctx.lineTo(w, cy); ctx.stroke();

            // Obstacle box footprint
            const bx1 = (obsBox.xMin - xyRange.xMin) / (xyRange.xMax - xyRange.xMin) * w;
            const bx2 = (obsBox.xMax - xyRange.xMin) / (xyRange.xMax - xyRange.xMin) * w;
            const by1 = (xyRange.yMax - obsBox.yMax) / (xyRange.yMax - xyRange.yMin) * h;
            const by2 = (xyRange.yMax - obsBox.yMin) / (xyRange.yMax - xyRange.yMin) * h;
            ctx.fillStyle = 'rgba(255,68,68,0.15)';
            ctx.fillRect(bx1, by1, bx2-bx1, by2-by1);
            ctx.strokeStyle = '#ff6666';
            ctx.lineWidth = 1;
            ctx.strokeRect(bx1, by1, bx2-bx1, by2-by1);

            // Labels
            ctx.fillStyle = '#666';
            ctx.font = '9px sans-serif';
            ctx.fillText('X', w - 12, cy - 4);
            ctx.fillText('Y', cx + 4, 12);
            // Tick labels
            ctx.fillStyle = '#555';
            ctx.font = '8px sans-serif';
            ctx.fillText(xyRange.xMin, 2, cy - 3);
            ctx.fillText(xyRange.xMax, w - 24, cy - 3);
            ctx.fillText(xyRange.yMax, cx + 3, 10);
            ctx.fillText(xyRange.yMin, cx + 3, h - 3);

            // Crosshair
            const ikx = parseFloat(document.getElementById('ik-x').value) || 0;
            const iky = parseFloat(document.getElementById('ik-y').value) || 0;
            const px = (ikx - xyRange.xMin) / (xyRange.xMax - xyRange.xMin) * w;
            const py = (xyRange.yMax - iky) / (xyRange.yMax - xyRange.yMin) * h;

            ctx.strokeStyle = 'rgba(78,205,196,0.5)';
            ctx.lineWidth = 0.5;
            ctx.setLineDash([4,4]);
            ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, h); ctx.stroke();
            ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(w, py); ctx.stroke();
            ctx.setLineDash([]);

            ctx.fillStyle = '#4ECDC4';
            ctx.beginPath(); ctx.arc(px, py, 5, 0, Math.PI*2); ctx.fill();
            ctx.strokeStyle = '#fff';
            ctx.lineWidth = 1.5;
            ctx.beginPath(); ctx.arc(px, py, 5, 0, Math.PI*2); ctx.stroke();

            // Coord label near crosshair
            ctx.fillStyle = '#4ECDC4';
            ctx.font = 'bold 9px sans-serif';
            ctx.fillText(`(${ikx.toFixed(0)}, ${iky.toFixed(0)})`, px + 8, py - 8);
        }

        function xyCanvasToCoords(e) {
            const cvs = document.getElementById('xy-canvas');
            const rect = cvs.getBoundingClientRect();
            const mx = e.clientX - rect.left;
            const my = e.clientY - rect.top;
            const x = xyRange.xMin + (mx / cvs.width) * (xyRange.xMax - xyRange.xMin);
            const y = xyRange.yMax - (my / cvs.height) * (xyRange.yMax - xyRange.yMin);
            return { x: Math.round(x), y: Math.round(y) };
        }

        function onXYClick(e) {
            const c = xyCanvasToCoords(e);
            document.getElementById('ik-x').value = c.x;
            document.getElementById('ik-y').value = c.y;
            drawXYCanvas();
        }

        function syncPickerFromInputs() { drawXYCanvas(); }

        function onZSlider(val) {
            document.getElementById('ik-z').value = val;
            document.getElementById('z-slider-val').textContent = val;
        }

        function syncZSliderFromInput() {
            const v = document.getElementById('ik-z').value;
            document.getElementById('z-slider').value = v;
            document.getElementById('z-slider-val').textContent = v;
        }

        function initPicker() {
            const cvs = document.getElementById('xy-canvas');
            if (!cvs) return;
            cvs.addEventListener('mousedown', (e) => { xyDragging = true; onXYClick(e); });
            cvs.addEventListener('mousemove', (e) => { if (xyDragging) onXYClick(e); });
            cvs.addEventListener('mouseup', () => { xyDragging = false; });
            cvs.addEventListener('mouseleave', () => { xyDragging = false; });
            // Touch support
            cvs.addEventListener('touchstart', (e) => { e.preventDefault(); xyDragging = true; onXYClick(e.touches[0]); });
            cvs.addEventListener('touchmove', (e) => { e.preventDefault(); if (xyDragging) onXYClick(e.touches[0]); });
            cvs.addEventListener('touchend', () => { xyDragging = false; });
            drawXYCanvas();
        }
        
        window.addEventListener('load', () => {
            if (typeof THREE === 'undefined') {
                alert("Errore: Libreria Three.js non caricata! Controlla la connessione internet.");
                log("ERRORE: THREE mancante");
                document.getElementById('connection-status').textContent = "ERROR: NO 3D LIB";
            } else {
                init();
                initPicker();
                setTimeout(() => {
                    const container = document.getElementById('3d-viewer');
                    if (container.clientHeight === 0) {
                        alert("Attenzione: Altezza finestra 0! Ridimensiona il browser.");
                    }
                    camera.aspect = container.clientWidth / container.clientHeight; 
                    camera.updateProjectionMatrix(); 
                    renderer.setSize(container.clientWidth, container.clientHeight);
                    log("Resize Force: " + container.clientWidth + "x" + container.clientHeight);
                }, 1000); 
            }
        });
    </script>
</body>
</html>
)rawliteral";

WebInterface::WebInterface(RobotController* robot, Kinematics* kinematics) 
    : _server(80), _ws("/ws"), _robot(robot), _kinematics(kinematics) {}

void WebInterface::begin() {
    _ws.onEvent(std::bind(&WebInterface::onWsEvent, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3, std::placeholders::_4, std::placeholders::_5, std::placeholders::_6));
    _server.addHandler(&_ws);

    _server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
        request->send_P(200, "text/html", index_html);
    });

    _server.begin();
    Serial.println("[WEB] Server HTTP (Inline) avviato");
}

void WebInterface::broadcastStatus() {
    JsonDocument doc;
    JsonArray angles = doc["angles"].to<JsonArray>();
    for(int i=0; i<NUM_SERVOS; i++) angles.add(_robot->getCurrentAngle(i));
    
    float x, y, z;
    float currentAngles[5];
    for(int i=0; i<5; i++) currentAngles[i] = _robot->getCurrentAngle(i);
    _kinematics->forwardKinematics(currentAngles, x, y, z);
    
    JsonObject pos = doc["pos"].to<JsonObject>();
    pos["x"] = x; pos["y"] = y; pos["z"] = z;

    char buffer[512];
    serializeJson(doc, buffer);
    _ws.textAll(buffer);
}

void WebInterface::onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
    if(type == WS_EVT_DATA) handleWebSocketMessage(arg, data, len);
}

void WebInterface::handleWebSocketMessage(void *arg, uint8_t *data, size_t len) {
    AwsFrameInfo *info = (AwsFrameInfo*)arg;
    if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
        JsonDocument doc;
        DeserializationError error = deserializeJson(doc, data, len);
        if (!error) {
            const char* cmd = doc["cmd"];
            if (strcmp(cmd, "move") == 0) {
                int id = doc["id"];
                float angle = doc["angle"];
                _robot->setTargetAngle(id, angle);
                
                char msg[64];
                snprintf(msg, sizeof(msg), "CMD: J%d -> %.1f", id, angle);
                char json[128];
                snprintf(json, sizeof(json), "{\"cmd\":\"log\",\"msg\":\"%s\"}", msg);
                _ws.textAll(json);
            }
            else if (strcmp(cmd, "ik") == 0) {
                float new_angles[5];
                for(int i=0; i<5; i++) new_angles[i] = _robot->getTargetAngle(i);
                
                float x = doc["x"]; float y = doc["y"]; float z = doc["z"];
                
                if (_kinematics->inverseKinematics(x, y, z, new_angles)) {
                     _robot->setTargetAngles(new_angles);
                     char msg[128];
                     snprintf(msg, sizeof(msg), "IK OK: J0=%.0f J1=%.0f J2=%.0f J3=%.0f J4=%.0f", new_angles[0], new_angles[1], new_angles[2], new_angles[3], new_angles[4]);
                     char json[256];
                     snprintf(json, sizeof(json), "{\"cmd\":\"log\",\"msg\":\"%s\"}", msg);
                     _ws.textAll(json);
                } else {
                     _ws.textAll("{\"cmd\":\"log\",\"msg\":\"IK ERROR: Target irraggiungibile\"}");
                }
            }
            else if (strcmp(cmd, "reset") == 0) _robot->resetToZero();
            else if (strcmp(cmd, "stop") == 0) _robot->emergencyStop();
        }
    }
}
