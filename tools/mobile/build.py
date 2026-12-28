"""web_sim/ arayüzünden sunucusuz telefon sürümünü (mobile_sim/) üretir.

Kullanım:
    python tools/mobile/generate_data.py   # harita, görevler ve önceden çözülmüş rastgele senaryolar
    python tools/mobile/build.py           # sayfa dosyaları

three.js 0.169.0 dosyaları mobile_sim/three/ altında hazır durur; bu betik onları değiştirmez.
web_sim/ değişip bir metin bulunamazsa betik AssertionError ile durur, ilgili satır güncellenmelidir.
"""

import json
import pathlib
import re
import shutil

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent.parent
S = ROOT / "web_sim"
O = ROOT / "mobile_sim"
def sub(s,a,b,n=1):
    assert s.count(a)>=1,a[:80]
    return s.replace(a,b) if n==0 else s.replace(a,b,n)
for f in S.glob('*.js'):
    if f.name!='app.js': shutil.copy(f,O/f.name)
seeds=sorted(int(p.stem[2:]) for p in (O/'data').glob('r_*.json'))
j=(S/'app.js').read_text(encoding='utf-8')
j=re.sub(r'"/static/([a-z_]+\.js)\?v=\d+"',r'"./\1"',j)
j=sub(j,'function radToDeg','''// Telefon düzeni ve sunucusuz veri: çözümler Python/PuLP ile önceden üretildi (data/)
const isPhone = matchMedia("(max-width: 760px), (max-height: 500px)").matches;
const isTouch = matchMedia("(pointer: coarse)").matches;
const RANDOM_SEEDS = '''+json.dumps(seeds)+''';
let lastRandomSeed = null;
let randomQueue = [];
async function getData(name) {
  const res = await fetch(`./data/${name}.json`);
  if (!res.ok) throw new Error(`${name}: HTTP ${res.status}`);
  return res.json();
}
function nextRandomSeed() {
  if (randomQueue.length === 0) {
    randomQueue = RANDOM_SEEDS.filter((s) => s !== lastRandomSeed);
    for (let i = randomQueue.length - 1; i > 0; i--) {
      const k = Math.floor(Math.random() * (i + 1));
      [randomQueue[i], randomQueue[k]] = [randomQueue[k], randomQueue[i]];
    }
  }
  return randomQueue.pop();
}

function radToDeg''')
j=sub(j,'Math.min(window.devicePixelRatio, 2)','Math.min(window.devicePixelRatio, isTouch ? 1.5 : 2)')
j=sub(j,'mapSize.set(2048, 2048)','mapSize.set(isTouch ? 1024 : 2048, isTouch ? 1024 : 2048)')
j=sub(j,'''    const res = await fetch("/api/map/campus");
    const data = await res.json();''','''    const data = await getData("campus");''')
j=sub(j,'''    setStatus("OSM map loading error: " + err.message);''','''    setStatus("OSM map loading error: " + err.message);
    throw err;''')
j=sub(j,'''  const res = await fetch("/api/missions");
  const data = await res.json();''','''  const data = { missions: await getData("missions") };''')
a=j.index('  const res = await fetch(`/api/missions/${'); b=j.index('  renderKnownNodes(currentMission.known_nodes);',a)
j=j[:a]+'''  const isRandom = filename === "random_scenario.plan" && lastRandomSeed !== null;
  currentMission = await getData(isRandom ? `r_${lastRandomSeed}` : `m_${filename.replaceAll(".", "_")}`);
'''+j[b:]
j=re.sub(r'  fetch\(`/api/energy/reset.*\n','',j)
j=sub(j,'"⏳ Solving MILP..."','"⏳ Loading..."')
j=sub(j,'"Solving new random 3D BC-TSP scenario with PuLP/CBC..."','"Loading a random scenario solved with PuLP/CBC..."')
a=j.index('    const res = await fetch("/api/missions/random"'); b=j.index('    currentMission = data;',a)
j=j[:a]+'''    const seed = nextRandomSeed();
    const data = await getData(`r_${seed}`);
    lastRandomSeed = seed;
'''+j[b:]
a=j.index('    // Listeyi güncelle ama'); b=j.index('    missionSelect.value = "random_scenario.plan";',a)
j=j[:a]+j[b:]
# MAVLink bölümü (sunucu ister) çıkarılır
a=j.index('async function postJson'); b=j.index('function setLiveUi',a); j=j[:a]+j[b:]
a=j.index('function setLiveUi'); b=j.index('// =====',a)
j=j[:a]+j[b:]
j=j.replace('// 9. MAVLink SITL Bağlantı & WebSocket (Opsiyonel Canlı Köprü)','// 9. MAVLink SITL köprüsü bu sürümde yok (sunucu gerektirir)')
j=sub(j,'  connectWebSocket();\n','')
j=sub(j,'''btnReset.addEventListener("click", () => {
  resetSim();
  setMenuCollapsed(false);''','''btnReset.addEventListener("click", () => {
  resetSim();
  setMenuCollapsed(isPhone);''')
a=j.index('(async () => {\n  await loadCampusMap'); 
j=j[:a]+'''const loadingEl = document.getElementById("loading");
document.querySelectorAll("#opt-telemetry-panel, #right-panel").forEach((panel) => {
  panel.querySelector(".panel-header").addEventListener("click", () => panel.classList.toggle("open"));
});
renderer.domElement.addEventListener("webglcontextlost", () => {
  loadingEl.textContent = "The phone paused the 3D view. Reload the page to continue.";
  loadingEl.hidden = false;
});
(async () => {
  try {
    await loadCampusMap();
    applyTheme(chkDay.checked);
    await loadMissionsList();
    if (isPhone) setMenuCollapsed(true);
    animate();
    loadingEl.hidden = true;
  } catch (err) {
    loadingEl.textContent = "The simulation could not load: " + err.message;
  }
})();
'''
j=sub(j,'renderer.shadowMap.enabled = true;','renderer.shadowMap.enabled = true;\nrenderer.shadowMap.autoUpdate = !isTouch; // telefonda gölgeler 3 karede bir yenilenir\nlet frameNo = 0;')
j=sub(j,'  renderer.render(scene, camera);','  if (isTouch && frameNo++ % 3 === 0) renderer.shadowMap.needsUpdate = true;\n  renderer.render(scene, camera);')
j=sub(j,'const distBack = Math.min(420, Math.max(62, sep * 0.85 + 38));','const portrait = Math.min(2.3, Math.max(1, 1.05 / camera.aspect)); // dar ekranda iki drone da kadraja sığsın\n      const distBack = portrait * Math.min(420, Math.max(62, sep * 0.85 + 38));')
j=sub(j,'const camH = Math.min(340, Math.max(mid.y + 38, sep * 0.5 + 32));','const camH = Math.max(mid.y + 38 * portrait, Math.min(340, sep * 0.5 + 32) * portrait);')
(O/'app.js').write_text(j,encoding='utf-8',newline='\n')
h=(S/'index.html').read_text(encoding='utf-8')
h=sub(h,'initial-scale=1.0"','initial-scale=1.0, viewport-fit=cover"')
h=sub(h,'<title>3D Real-World UAV Simulator — IEU Campus</title>','''<title>Balçova drone simülasyonu</title>
  <meta name="claude:search" content="3D drone delivery simulator over a real map of Balçova, İzmir. Two drones fly at once: one on the optimized TSP route, one on the unoptimized route, with live battery, altitude, speed and energy. Pick a scenario or a random one, press Play, and switch cameras. Works on phones by touch." />''')
h=re.sub(r'/static/(style\.css|app\.js)\?v=\d+',r'\1',h)
h=re.sub(r'https://unpkg.com/three@0.169.0/build/','./three/',h); h=h.replace('https://unpkg.com/three@0.169.0/examples/jsm/','./three/addons/')
a=h.index('    <!-- Optional MAVLink'); b=h.index('    <div id="status-box"',a); h=h[:a]+h[b:]
h=sub(h,'<div id="viewport"></div>','<div id="viewport"></div>\n  <div id="loading">Loading the Balçova map…</div>')
h=sub(h,'title="Minimize / Expand Settings"','title="Settings" aria-label="Settings"')
h=sub(h,'<span class="bar-divider"></span>\n','<span class="bar-divider"></span>\n    <div class="cam-row">\n')
h=sub(h,'<button id="cam-top">Top</button>\n','<button id="cam-top">Top</button>\n    </div>\n')
(O/'index.html').write_text(h,encoding='utf-8',newline='\n')
c=(S/'style.css').read_text(encoding='utf-8')
c+=(HERE/'phone.css').read_text(encoding='utf-8')
(O/'style.css').write_text(c,encoding='utf-8',newline='\n')

# --- Kalın rotalar, küçük sokak adları, takip kamerasında yakınlaştırma ---
shutil.copy(HERE/'routes.js',O/'routes.js')
def cut(s,a,b,new):
    i=s.index(a); k=s.index(b,i); return s[:i]+new+s[k:]
j=(O/'app.js').read_text(encoding='utf-8')
j=sub(j,'import { paintGround,','import { NAIVE_COLOR, OPT_COLOR, RouteLine, capSprite } from "./routes.js";\nimport { paintGround,')
j=cut(j,'const MAX_TRAIL_PTS','function appendTrail(vec3)','''const PLAN_PX = 3;
const TRAIL_PX = 6;
const optPlan = new RouteLine(scene, OPT_COLOR, PLAN_PX, 2000, 4);
const naivePlan = new RouteLine(scene, NAIVE_COLOR, PLAN_PX, 2000, 1);
const naiveTrail = new RouteLine(scene, NAIVE_COLOR, TRAIL_PX, 3000, 7);
const optTrail = new RouteLine(scene, OPT_COLOR, TRAIL_PX, 3000, 10);

function clearTrail() {
  optTrail.clear();
  naiveTrail.clear();
}

function appendTrailTo(trail, vec3) {
  trail.add(vec3, 1.2);
}

''')
j=sub(j,'  optTrail.line.visible = showOpt;\n  naiveTrail.line.visible = showNaive;','  optTrail.setShown(showOpt);\n  naiveTrail.setShown(showNaive);')
j=cut(j,'function renderMissionRoute','// =====','''function planPoints(waypoints, flightPath) {
  // Binaların üstünden geçen gerçek uçuş profili varsa onu çiz
  return terrainEnabled && flightPath?.length >= 2
    ? flightPath.map((p) => enuToThree(p.x, p.y, p.z))
    : waypoints.map((wp) => enuToThree(wp.x, wp.y, getWpDisplayZ(wp)));
}

function renderMissionRoute(waypoints, otherWaypoints, activeMode, showCompare) {
  disposeGroup(routeGroup);
  optPlan.clear();
  naivePlan.clear();
  if (!waypoints || waypoints.length < 2) return;

  const isNaive = activeMode === "naive";
  const optWps = isNaive ? otherWaypoints : waypoints;
  const naiveWps = isNaive ? waypoints : otherWaypoints;
  if ((!isNaive || showCompare) && optWps?.length >= 2) optPlan.setPoints(planPoints(optWps, currentMission?.flight_path));
  if ((isNaive || showCompare) && naiveWps?.length >= 2) naivePlan.setPoints(planPoints(naiveWps, currentMission?.naive_flight_path));

  waypoints.forEach((wp) => {
    const dot = new THREE.Mesh(
      new THREE.SphereGeometry(1.8, 12, 12),
      new THREE.MeshBasicMaterial({ color: isNaive ? NAIVE_COLOR : OPT_COLOR })
    );
    dot.position.copy(enuToThree(wp.x, wp.y, getWpDisplayZ(wp) + 0.6));
    routeGroup.add(dot);
  });
}

''')
j=sub(j,'const compareRouteGroup = new THREE.Group();\nscene.add(compareRouteGroup);\n','')
j=sub(j,'  scene.add(group);\n  return { group,','  scene.add(group);\n  tag.renderOrder = 30; // rota çizgilerinin üstünde okunsun\n  return { tag, group,')
j=sub(j,'function animate() {','''// Takip kameralarında iki parmak (veya tekerlek) ile yakınlaştırma
let followZoom = 1;
const STREET_ZOOM_M = 200;
{
  const touches = new Map();
  let pinch = 0;
  const el = renderer.domElement;
  const setZoom = (z) => { followZoom = Math.min(2, Math.max(cameraMode === "follow" ? 0.5 : 0.35, z)); };
  const gap = () => { const [a, b] = [...touches.values()]; return Math.hypot(a.x - b.x, a.y - b.y); };
  el.addEventListener("pointerdown", (e) => {
    if (e.pointerType !== "touch") return;
    touches.set(e.pointerId, { x: e.clientX, y: e.clientY });
    if (touches.size === 2) pinch = gap();
  });
  window.addEventListener("pointermove", (e) => {
    if (!touches.has(e.pointerId)) return;
    touches.set(e.pointerId, { x: e.clientX, y: e.clientY });
    if (touches.size !== 2) return;
    const d = gap();
    if (cameraMode.startsWith("follow") && d > 10 && pinch > 10) setZoom(followZoom * (pinch / d));
    pinch = d;
  });
  for (const t of ["pointerup", "pointercancel"]) window.addEventListener(t, (e) => touches.delete(e.pointerId));
  el.addEventListener("wheel", (e) => {
    if (cameraMode.startsWith("follow")) setZoom(followZoom * Math.exp(e.deltaY * 0.001));
  }, { passive: true });
}

function isZoomedIn() {
  if (cameraMode === "fpv") return false;
  if (cameraMode.startsWith("follow")) return followZoom <= 0.7;
  return camera.position.distanceTo(controls.target) < STREET_ZOOM_M;
}

function updateSceneTags() {
  const h = window.innerHeight;
  camera.updateMatrixWorld();
  for (const sp of markersGroup.children) if (sp.isSprite) capSprite(sp, camera, h, 0, 22);
  for (const { sp } of compassSprites) capSprite(sp, camera, h, 0, 22);
  for (const rig of [optRig, naiveRig]) capSprite(rig.tag, camera, h, 20, 26);
}

function animate() {''')
j=sub(j,'* Math.min(420, Math.max(62, sep * 0.85 + 38));','* followZoom * Math.min(420, Math.max(62, sep * 0.85 + 38));')
j=sub(j,'Math.max(mid.y + 38 * portrait, Math.min(340, sep * 0.5 + 32) * portrait);','Math.max(mid.y + 38 * portrait * followZoom, Math.min(340, sep * 0.5 + 32) * portrait * followZoom);')
j=j.replace('Math.sin(tState.yaw) * 44','Math.sin(tState.yaw) * 44 * followZoom').replace('Math.cos(tState.yaw) * 44','Math.cos(tState.yaw) * 44 * followZoom').replace('Math.sin(focusState.yaw) * 44','Math.sin(focusState.yaw) * 44 * followZoom').replace('Math.cos(focusState.yaw) * 44','Math.cos(focusState.yaw) * 44 * followZoom')
j=sub(j,'tPos.y + 22);','tPos.y + 22 * followZoom);')
j=sub(j,'focusPos.y < 14 ? Math.max(28, focusPos.y + 26) : Math.max(14, focusPos.y + 22);','focusPos.y < 14 ? Math.max(28 * followZoom, focusPos.y + 26 * followZoom) : Math.max(14, focusPos.y + 22 * followZoom);')
j=sub(j,'    cameraMode = mode;\n','    cameraMode = mode;\n    followZoom = 1;\n')
j=sub(j,'  mapLabels.update(camera,','  updateSceneTags();\n  mapLabels.zoomed = isZoomedIn();\n  // Yola yazılı büyük adlar ve tabelalar yalnızca drone kamerasında\n  if (streetNamesGroup) streetNamesGroup.visible = chkNames.checked && cameraMode === "fpv";\n  mapLabels.update(camera,')
(O/'app.js').write_text(j,encoding='utf-8',newline='\n')
s=(O/'streets.js').read_text(encoding='utf-8')
s=re.sub(r'(major|minor|place|park|slope)(: \{ bg: [^}]*?px: )\d+',lambda m:m[1]+m[2]+('9' if m[1]=='minor' else '10'),s)
s=sub(s,'    const k = 2;\n','    const k = 3;\n')
s=sub(s,'+ 16 * k;','+ 10 * k;'); s=sub(s,'(st.px + 9) * k;','(st.px + 6) * k;')
s=sub(s,'      if (low && it.style !== "place") continue;\n','      if (!this.zoomed && it.priority < 95) continue; // uzaktan yalnızca metro ve kampüs\n')
(O/'streets.js').write_text(s,encoding='utf-8',newline='\n')
h=(O/'index.html').read_text(encoding='utf-8')
h=sub(h,'#a855f7"></span> Optimal MILP','#00e0c6"></span> Optimal route')
h=sub(h,'#f43f5e"></span> Naive Route','#ff2d55"></span> Naive route')
h=cut(h,'        <div class="legend-item"><span class="dot" style="background:#2dd4bf">','      </div>','        <div class="legend-item">Thin line: planned</div>\n        <div class="legend-item">Thick line: flown</div>\n')
h=sub(h,'<span>Street &amp; Place Names</span>','<span>Street &amp; Place Names (when zoomed in)</span>')
(O/'index.html').write_text(h,encoding='utf-8',newline='\n')
