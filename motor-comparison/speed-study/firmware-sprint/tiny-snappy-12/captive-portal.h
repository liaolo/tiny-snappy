#pragma once
// The web page. From Sesame's captive-portal.h (github.com/dorianborian/sesame-robot, Apache-2.0). Changed: this
// robot's movements on the buttons, servo setup (centre, trim, flip) in place of eight motor sliders, a speed setting, flat
// colours; the paw joystick is left out. WiFi setup, gamepad and themes are Sesame's.

#include <Arduino.h>

// ======================================================================
// --- WEB INTERFACE HTML ---
// ======================================================================


const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE HTML><html>
<head>
  <title>Tiny Snappy</title>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <meta charset="UTF-8">
  <style>
    :root {
      --content-color: #66d9ef;
      --content-color-dark: #e67a30;
      --content-color-darker: #cc6b29;
      --content-color-glow: rgba(255, 140, 66, 0.3);
    }
    
    * {
      user-select: none;
      -webkit-user-select: none;
      -webkit-touch-callout: none;
    }
    
    body { 
      font-family: 'Segoe UI', Roboto, Helvetica, Arial, sans-serif; 
      text-align: center; 
      background: #0a0a0a;
      color: #e0e0e0; 
      touch-action: manipulation; 
      margin: 0;
      padding: 10px;
      overflow-x: hidden;
      box-sizing: border-box;
    }
    
    h2 { 
      margin: 10px 0 20px 0;
      color: #fff;
      font-size: 32px;
      font-weight: 600;
      text-shadow: 0 2px 4px rgba(0,0,0,0.5);
    }
    
    /* Command Queue Status */
    .command-queue {
      font-size: 12px;
      color: #888;
      margin-bottom: 20px;
    }
    .command-queue.full {
      color: #ff6b6b;
      font-weight: bold;
    }
    
    /* Section Containers */
    .sections-container {
      display: flex;
      flex-direction: column;
      gap: 15px;
      max-width: 1400px;
      margin: 0 auto;
    }
    
    .section {
      background: rgba(30, 30, 30, 0.8);
      border: 1px solid #333;
      border-radius: 16px;
      padding: 15px;
      margin: 0 auto;
      width: calc(100% - 20px);
      max-width: 450px;
      box-sizing: border-box;
    }
    
    .section-title {
      font-size: 16px;
      font-weight: 600;
      color: var(--content-color);
      margin: 0 0 15px 0;
      text-transform: uppercase;
      letter-spacing: 1px;
    }
    
    /* Button Base Styles */
    button { 
      background: #3a3a3a;
      border: none; 
      color: #e0e0e0; 
      padding: 15px; 
      font-size: 18px; 
      border-radius: 12px; 
      cursor: pointer; 
      transition: all 0.1s;
      font-weight: 500;
    }
    button:active { 
      transform: translateY(2px); 
    }
    
    /* D-Pad Controls */
    .dpad-container { 
      display: flex; 
      flex-direction: column;
      align-items: center;
      gap: 15px;
      width: 100%;
    }
    .dpad { 
      display: grid; 
      grid-template-columns: repeat(3, 1fr); 
      grid-template-rows: repeat(2, 1fr); 
      gap: 12px;
      width: 100%;
      max-width: 294px;
      aspect-ratio: 3 / 2;
    }
    .dpad button { 
      font-size: 35px; 
      border: 2px solid #555; 
      color: #fff;
      width: 100%;
      height: 100%;
      min-height: 70px;
    }
    .spacer { 
      visibility: hidden; 
    }
    
    /* Pose Grid */
    .grid { 
      display: grid; 
      grid-template-columns: repeat(3, 1fr); 
      gap: 10px; 
    }
    .btn-pose { 
      background: var(--content-color);
      padding: 12px 8px;
      font-size: 15px;
    }
    .btn-pose:active { 
      background: var(--content-color-dark);
    }
    
    /* Special Buttons */
    .btn-stop-all { 
      background: #e63946;
      width: 100%; 
      font-size: 20px; 
      padding: 18px; 
      border: 2px solid #ff6b6b;
      color: #fff;
      text-transform: uppercase;
      letter-spacing: 2px;
    }
    .btn-stop-all:active { 
      background: #c92a35;
      transform: translateY(3px); 
    }
    
    .btn-settings { 
      background: #555;
      padding: 12px 25px;
      font-size: 16px;
    }
    
    /* Motor Controls */
    .lock-indicator {
      font-size: 11px;
      color: #ff6b6b;
      text-align: center;
      margin-top: 5px;
      display: none;
    }
    .lock-indicator.active {
      display: block;
    }
    
    .motor-controls {
      margin-top: 10px;
    }
    .motor-slider {
      margin: 15px 0;
    }
    .motor-slider label {
      display: flex;
      justify-content: space-between;
      font-size: 12px;
      color: #aaa;
      margin-bottom: 5px;
    }
    .motor-slider input[type="range"] {
      width: 100%;
      height: 6px;
      background: #333;
      border-radius: 5px;
      outline: none;
      -webkit-appearance: none;
    }
    .motor-slider input[type="range"]::-webkit-slider-thumb {
      -webkit-appearance: none;
      width: 18px;
      height: 18px;
      background: var(--content-color);
      border-radius: 50%;
      cursor: pointer;
    }
    .motor-slider input[type="range"]::-moz-range-thumb {
      width: 18px;
      height: 18px;
      background: var(--content-color);
      border-radius: 50%;
      cursor: pointer;
      border: none;
    }
    .motor-slider input[type="range"]:disabled {
      opacity: 0.5;
      cursor: not-allowed;
    }
    .motor-slider input[type="range"]:disabled::-webkit-slider-thumb,
    .motor-slider input[type="range"]:disabled::-moz-range-thumb {
      background: #666;
      cursor: not-allowed;
    }
    
    /* Gamepad Status */
    .gamepad-status {
      font-size: 13px;
      padding: 8px 14px;
      border-radius: 10px;
      border: 2px solid #666;
      color: #ccc;
      background: rgba(26, 26, 26, 0.8);
      display: inline-block;
    }
    .gamepad-status.connected {
      border-color: #2ecc71;
      color: #2ecc71;
      background: rgba(46, 204, 113, 0.1);
    }
    
    /* Settings Panel */
    .settings-panel { 
      display: none; 
      position: fixed; 
      top: 0; 
      left: 0; 
      width: 100%; 
      height: 100%; 
      background: rgba(0,0,0,0.9); 
      z-index: 100; 
      backdrop-filter: blur(8px);
      overflow-y: auto;
    }
    .settings-content { 
      background: #1e1e1e;
      border: 1px solid #444; 
      max-width: 400px; 
      margin: 30px auto; 
      padding: 25px; 
      border-radius: 20px; 
      text-align: left;  
    }
    .settings-content h3 { 
      color: var(--content-color); 
      margin-top: 0; 
      text-align: center;
      font-size: 24px;
    }
    .settings-section {
      margin: 20px 0;
      padding: 15px;
      background: rgba(0,0,0,0.3);
      border-radius: 10px;
    }
    .settings-section h4 {
      color: var(--content-color);
      margin: 0 0 10px 0;
      font-size: 14px;
      text-transform: uppercase;
      letter-spacing: 1px;
    }
    .settings-content label { 
      display: block; 
      margin-top: 12px; 
      font-weight: 500; 
      color: #ccc;
      font-size: 13px;
    }
    .settings-content input, 
    .settings-content select { 
      width: 100%; 
      padding: 10px; 
      margin-top: 5px; 
      background: #333; 
      color: #fff; 
      border: 1px solid #555; 
      border-radius: 8px; 
      box-sizing: border-box;
      font-size: 14px;
    }
    .btn-save { 
      background: #2ecc71;
      width: 100%; 
      margin-top: 25px; 
      color: #fff; 
    }
    .btn-close { 
      background: #e74c3c;
      width: 100%; 
      margin-top: 12px; 
      color: #fff; 
    }
    
    /* Desktop Layout */
    @media (min-width: 1024px) {
      body {
        padding: 15px;
      }
      .section {
        padding: 20px;
        width: 100%;
      }
      h2 {
        margin-bottom: 30px;
      }
      .command-queue {
        margin-bottom: 30px;
      }
      .sections-container {
        flex-direction: row;
        justify-content: center;
        align-items: flex-start;
        gap: 50px;
        padding: 0 20px;
      }
      .section-column {
        flex: 0 1 450px;
        display: flex;
        flex-direction: column;
        gap: 20px;
      }
      .section {
        width: 100%;
        max-width: 450px;
        margin: 0;
      }
    }
  </style>
</head>
<body>
  <h2>Tiny Snappy</h2>
  <div class="command-queue" id="queueStatus">Command Queue: 0/3</div>
  
  <div class="sections-container">
    <div class="section-column">
      <!-- Movement Control Section -->
      <div class="section">
    <div class="section-title">Movement Control</div>
    <div class="dpad-container">
      <div class="dpad">
        <div class="spacer"></div>
        <button data-hold="forward">&#9650;</button>
        <div class="spacer"></div>
        
        <button data-hold="left">&#9664;</button>
        <button data-hold="backward">&#9660;</button>
        <button data-hold="right">&#9654;</button>
      </div>
      <button class="btn-stop-all" onclick="stop()">STOP</button>
      <p style="font-size:13px; margin:6px 0 0">Stands still. <b>The servos stay on</b> and hold the pose.</p>
      <button class="btn-settings" style="width:100%; margin-top:10px;" onclick="pose('off')">SERVOS OFF</button>
      <p style="font-size:13px; margin:6px 0 0">Cuts the servos: it goes limp and sinks down. The power bank stays connected.</p>
      <button class="btn-settings" id="aiButton" style="width:100%; margin-top:10px;" onclick="switchAi()">Let the AI drive</button>
    </div>
  </div>

      <!-- Poses & Animations Section -->
      <div class="section">
        <div class="section-title">Poses & Animations</div>
        <div class="grid">
          <button class="btn-pose" onclick="pose('stand')">Stand</button>
          <button class="btn-pose" onclick="pose('sit')">Sit</button>
          <button class="btn-pose" onclick="pose('wave')">Wave</button>
          <button class="btn-pose" onclick="holdFor('dance', 8000)">Dance</button>
          <button class="btn-pose" onclick="pose('pinch')">Pinch</button>
          <button class="btn-pose" onclick="pose('claws_up')">Claws up</button>
          <button class="btn-pose" onclick="pose('claws_down')">Claws down</button>
          <button class="btn-pose" onclick="pose('look_up')">Look up</button>
          <button class="btn-pose" onclick="pose('look_down')">Look down</button>
        </div>
      </div>
    </div>

    <div class="section-column">
      <div class="section">
        <div class="section-title">Charging dock</div>
        <div class="grid">
          <button class="btn-pose" onclick="pose('leave')">Leave the dock</button>
          <button class="btn-pose" onclick="pose('dock')">Sit on the dock</button>
          <button class="btn-pose" onclick="pose('on_dock')">I put it on the dock</button>
          <button class="btn-pose" onclick="pose('off_dock')">I took it off</button>
        </div>
        <p style="font-size:13px; margin:6px 0 0">On the dock it only walks backward, off the pad. &ldquo;Sit on the dock&rdquo; is for when it already stands lined up on it.
          Put it there by hand with the servos off, claws up. Check the lights on the power bank: the robot can't feel whether it is charging.</p>
      </div>
      <!-- Settings & Status Section -->
      <div class="section">
        <div class="section-title">System</div>
        <button class="btn-settings" onclick="openSettings()">Settings</button>
        <div style="margin-top: 15px;">
          <div id="gamepadStatus" class="gamepad-status">Gamepad disconnected</div>
        </div>
      </div>
    </div>
  </div>

  <div id="settingsPanel" class="settings-panel">
    <div class="settings-content">
      <h3>Settings</h3>
      
      <div class="settings-section">
        <h4>Movement</h4>
        <label>Speed: <span id="speedVal">80</span>% of its fastest walk</label>
        <input type="range" id="speed" min="50" max="100" value="80" style="width:100%" oninput="document.getElementById('speedVal').textContent=this.value">
        <label>Way of walking, from the next walk on:</label>
        <select id="walks">
          <option value="0">Usual</option>
          <option value="1">High steps: slower, for rugs and cables</option>
          <option value="2">Gentle walk: smooth floors only</option>
          <option value="3" id="sprintWalk" hidden disabled>Sprint: needs a strong supply</option>
        </select>
      </div>

      <div class="settings-section">
        <h4>Theme</h4>
        <label>Accent Color:</label>
        <select id="themeColor">
          <option value="#66d9ef">Cyan (Default)</option>
          <option value="#ff8c42">Orange</option>
          <option value="#a8dadc">Light Blue</option>
          <option value="#2ecc71">Green</option>
          <option value="#e74c3c">Red</option>
          <option value="#9b59b6">Purple</option>
          <option value="#f39c12">Yellow</option>
          <option value="#e91e63">Pink</option>
          <option value="custom">Custom</option>
        </select>
        <input type="color" id="customColor" value="#66d9ef" style="margin-top: 10px; display: none;">
      </div>

      <div class="settings-section">
        <h4>WiFi / Network</h4>
        <div id="wifiStatus" style="font-size:13px; color:#ccc; margin-bottom:10px;">Checking&hellip;</div>
        <label>Network:</label>
        <select id="wifiSsid">
          <option value="">&mdash; scan for networks &mdash;</option>
        </select>
        <label style="margin-top:12px;">
          <input type="checkbox" id="wifiManual" style="width:auto; margin-right:8px;" onchange="toggleManualSsid()">
          Enter name manually (hidden network)
        </label>
        <input type="text" id="wifiSsidManual" placeholder="Network name" style="display:none;">
        <label>Password:</label>
        <input type="password" id="wifiPass" placeholder="WiFi password">
        <button class="btn-settings" style="width:100%; margin-top:12px;" onclick="scanWifi()">Scan for Networks</button>
        <button class="btn-settings" style="width:100%; margin-top:8px;" onclick="connectWifi()">Connect</button>
        <div id="wifiResult" style="font-size:13px; margin-top:10px; min-height:18px;"></div>
      </div>

      <button class="btn-settings" style="width: 100%; margin-top: 20px;" onclick="openMotorControl()">Servo Setup</button>

      <button class="btn-save" onclick="saveSettings()">Save Settings</button>
      <button class="btn-close" onclick="closeSettings()">Close</button>
    </div>
  </div>

  <div id="motorControlPanel" class="settings-panel">
    <div class="settings-content">
      <h3>Servo Setup</h3>
      <div class="settings-section">
        <h4>1. Before putting on the horns</h4>
        <p style="font-size:14px">Holds every servo at its middle, so each horn goes on in the right place. After 2 minutes
          without a touch here the servos switch off; press it again to go on.</p>
        <button class="btn-settings" style="width:100%" onclick="pose('centre')">Centre all servos</button>
        <button class="btn-settings" style="width:100%; margin-top:8px" onclick="pose('off')">Servos off</button>
      </div>
      <div class="settings-section">
        <h4>2. Fine-tune</h4>
        <p style="font-size:14px">Still centred, set each trim until the joint sits exactly at its mark, then save. &ldquo;Test&rdquo; moves one servo (only while centred);
          if a joint turns the wrong way in a movement, press Flip.</p>
        <div id="servoList">Loading&hellip;</div>
        <button class="btn-save" onclick="servoPost('save=1').then(() => { this.textContent = 'Saved'; })">Save trims</button>
      </div>

      <button class="btn-close" onclick="closeMotorControl()">Close</button>
    </div>
  </div>

<script>
// Command queue management - max 3 commands
let commandQueue = 0;
const MAX_COMMANDS = 3;

// Load theme on page load
document.addEventListener('DOMContentLoaded', () => {
  loadTheme();
});

function loadTheme() {
  const savedColor = localStorage.getItem('themeColor');
  if (savedColor) {
    applyTheme(savedColor);
  }
}

function applyTheme(color) {
  const root = document.documentElement;
  root.style.setProperty('--content-color', color);
  
  // Calculate darker shades
  const rgb = hexToRgb(color);
  if (rgb) {
    const dark = `rgb(${Math.max(0, rgb.r - 20)}, ${Math.max(0, rgb.g - 20)}, ${Math.max(0, rgb.b - 20)})`;
    const darker = `rgb(${Math.max(0, rgb.r - 40)}, ${Math.max(0, rgb.g - 40)}, ${Math.max(0, rgb.b - 40)})`;
    const glow = `rgba(${rgb.r}, ${rgb.g}, ${rgb.b}, 0.3)`;
    
    root.style.setProperty('--content-color-dark', dark);
    root.style.setProperty('--content-color-darker', darker);
    root.style.setProperty('--content-color-glow', glow);
  }
}

function hexToRgb(hex) {
  const result = /^#?([a-f\d]{2})([a-f\d]{2})([a-f\d]{2})$/i.exec(hex);
  return result ? {
    r: parseInt(result[1], 16),
    g: parseInt(result[2], 16),
    b: parseInt(result[3], 16)
  } : null;
}

function updateQueueStatus() {
  const queueEl = document.getElementById('queueStatus');
  queueEl.textContent = `Command Queue: ${commandQueue}/${MAX_COMMANDS}`;
  if (commandQueue >= MAX_COMMANDS) {
    queueEl.classList.add('full');
  } else {
    queueEl.classList.remove('full');
  }
}

function canSendCommand() {
  return commandQueue < MAX_COMMANDS;
}

function incrementQueue() {
  commandQueue++;
  updateQueueStatus();
  setTimeout(() => {
    if (commandQueue > 0) {
      commandQueue--;
    }
    updateQueueStatus();
  }, 1000);
}

// A walk lasts only while it is asked for: the held command goes out every 300 ms, and the robot stops by itself one second
// after the last. One request at a time, each given up after 0.8 s.
let held = null, holdTimer = null, holdEnd = null, holdRequest = null;
function sendHeld() {
  if (!held || holdRequest) return;
  const mine = holdRequest = new AbortController();
  const late = setTimeout(() => mine.abort(), 800);
  fetch('/cmd?go=' + held, { signal: mine.signal }).catch(() => {}).finally(() => { clearTimeout(late); if (holdRequest === mine) holdRequest = null; });
}
function forget() {
  held = null;
  clearInterval(holdTimer); clearTimeout(holdEnd);
  if (holdRequest) { holdRequest.abort(); holdRequest = null; }
}
function move(dir) {
  forget();
  held = dir;
  sendHeld();
  holdTimer = setInterval(sendHeld, 300);
}
function holdFor(name, ms) { move(name); holdEnd = setTimeout(letGo, ms); }
function letGo() {                       // the button was let go, or this page can't be seen any more
  if (!held) return;
  forget();
  const send = () => { if (!held) fetch('/cmd?release=1', { keepalive: true }).catch(() => {}); };
  send(); setTimeout(send, 200);         // twice: a last "go" may still have been on its way
}
document.addEventListener('DOMContentLoaded', () => document.querySelectorAll('[data-hold]').forEach(b => {
  b.style.touchAction = 'none';
  b.addEventListener('pointerdown', e => { e.preventDefault(); move(b.dataset.hold); });
  for (const end of ['pointerup', 'pointercancel', 'pointerleave', 'touchend', 'touchcancel']) b.addEventListener(end, letGo);
  b.addEventListener('contextmenu', e => e.preventDefault());
}));
document.addEventListener('visibilitychange', () => { if (document.hidden) letGo(); });
window.addEventListener('pagehide', letGo);
window.addEventListener('blur', letGo);

function stop() { 
  forget();
  commandQueue = 0;
  updateQueueStatus();
  fetch('/cmd?stop=1').catch(console.log); 
}

// The AI on your computer moves the robot only while this is on. STOP switches it off.
let aiOn = false;
function showAi(s) {
  aiOn = s.ai;
  document.getElementById('aiButton').textContent = !s.ai ? 'Let the AI drive' : s.personDriving ? 'AI is waiting for you. Tap to switch it off' : 'AI is driving. Tap to switch it off';
}
function switchAi() { fetch('/api/ai?allow=' + (aiOn ? 0 : 1), { method: 'POST' }).then(r => r.json()).then(showAi).catch(console.log); }
setInterval(() => { if (!document.hidden) fetch('/api/status').then(r => r.json()).then(showAi).catch(() => {}); }, 3000);

function pose(name) { 
  forget();
  if (name !== 'off' && !canSendCommand()) return;
  incrementQueue();
  fetch('/cmd?pose=' + name).catch(console.log); 
}

// The latest position only, and one request at a time, so dragging a slider never floods the robot.
let testBusy = false, testNext = null;
function testServo(n, value) {
  testNext = [n, value];
  if (testBusy) return;
  const [m, v] = testNext; testNext = null; testBusy = true;
  fetch('/cmd?motor=' + m + '&value=' + v).catch(console.log).finally(() => {
    testBusy = false;
    if (testNext) testServo(...testNext);
  });
}
function servoPost(query) { return fetch('/api/servos?' + query, { method: 'POST' }); }
function setTrim(n, change) {
  const el = document.getElementById('t' + n);
  const v = Math.max(-12, Math.min(12, parseInt(el.textContent) + change));
  el.textContent = v;
  servoPost('motor=' + n + '&trim=' + v);
}
function flip(n, button) {
  button.dataset.dir = -button.dataset.dir;
  button.textContent = button.dataset.dir > 0 ? 'Flip' : 'Flipped';
  servoPost('motor=' + n + '&dir=' + button.dataset.dir);
}
// servo names come from the robot
function loadServos() {
  fetch('/api/servos').then(r => r.json()).then(list => {
    document.getElementById('servoList').innerHTML = list.map((s, i) => {
      const n = i + 1;
      return (i === 0 ? '<h4>Hips</h4>' : i === 4 ? '<h4>Lower legs</h4>' : '') +
        '<div class="motor-slider"><label><span>' + n + '. ' + s.joint + ' (channel ' + s.plug + ')</span><span>trim <b id="t' + n + '">' + s.trim + '</b>&deg;</span></label>' +
        '<div style="display:flex; gap:6px; align-items:center"><button onclick="setTrim(' + n + ',-1)">&minus;</button><button onclick="setTrim(' + n + ',1)">+</button>' +
        '<input type="range" aria-label="Test" min="0" max="180" value="90" oninput="testServo(' + n + ', this.value)">' +
        '<button data-dir="' + s.dir + '" onclick="flip(' + n + ', this)">' + (s.dir > 0 ? 'Flip' : 'Flipped') + '</button></div></div>';
    }).join('');
  }).catch(() => { document.getElementById('servoList').textContent = 'Could not read the servos.'; });
}

function openSettings() {
  loadWifiStatus();
  fetch('/getSettings').then(r => r.json()).then(data => {
    document.getElementById('speed').value = data.speed;
    document.getElementById('speedVal').textContent = data.speed;
    document.getElementById('sprintWalk').hidden = document.getElementById('sprintWalk').disabled = !data.sprint;
    document.getElementById('walks').value = data.walks;

    // Load theme settings
    const savedColor = localStorage.getItem('themeColor') || '#66d9ef';
    const colorSelect = document.getElementById('themeColor');
    const customColorInput = document.getElementById('customColor');
    
    // Check if saved color matches a preset
    let matchFound = false;
    for (let option of colorSelect.options) {
      if (option.value === savedColor) {
        colorSelect.value = savedColor;
        matchFound = true;
        break;
      }
    }
    
    if (!matchFound) {
      colorSelect.value = 'custom';
      customColorInput.value = savedColor;
      customColorInput.style.display = 'block';
    }
    
    document.getElementById('settingsPanel').style.display = 'block';
  }).catch(() => {
    const savedColor = localStorage.getItem('themeColor') || '#66d9ef';
    document.getElementById('themeColor').value = savedColor;
    
    document.getElementById('settingsPanel').style.display = 'block';
  });
  
  // Add event listener for theme color change
  document.getElementById('themeColor').addEventListener('change', function() {
    const customColorInput = document.getElementById('customColor');
    if (this.value === 'custom') {
      customColorInput.style.display = 'block';
    } else {
      customColorInput.style.display = 'none';
      applyTheme(this.value);
    }
  });
  
  document.getElementById('customColor').addEventListener('input', function() {
    applyTheme(this.value);
  });
}

function closeSettings() { 
  document.getElementById('settingsPanel').style.display = 'none'; 
}

function openMotorControl() {
  loadServos();
  document.getElementById('motorControlPanel').style.display = 'block';
}

function closeMotorControl() {
  document.getElementById('motorControlPanel').style.display = 'none';
}

function saveSettings() {
  const speed = document.getElementById('speed').value;

  // Save theme color
  const colorSelect = document.getElementById('themeColor');
  const customColorInput = document.getElementById('customColor');
  const themeColor = colorSelect.value === 'custom' ? customColorInput.value : colorSelect.value;
  localStorage.setItem('themeColor', themeColor);
  applyTheme(themeColor);
  
  fetch('/setSettings?speed=' + speed + '&walks=' + document.getElementById('walks').value)
    .then(() => closeSettings())
    .catch(() => closeSettings());
}

function toggleManualSsid() {
  const manual = document.getElementById('wifiManual').checked;
  document.getElementById('wifiSsidManual').style.display = manual ? 'block' : 'none';
  document.getElementById('wifiSsid').style.display = manual ? 'none' : 'block';
}

// Builds "http://<host> (<ip>)" as safe DOM nodes (no innerHTML — SSIDs/values
// are untrusted and could carry markup).
function appendRobotLink(parent, host, ip) {
  const a = document.createElement('a');
  a.href = 'http://' + host;
  a.textContent = 'http://' + host;
  a.style.color = 'var(--content-color)';
  parent.appendChild(a);
  parent.appendChild(document.createTextNode(' (' + ip + ')'));
}

// Appends "http://<host> (<ip>)" — or just the raw IP when the robot reports
// its mDNS responder didn't start — as safe DOM nodes.
function appendRobotAddress(parent, d) {
  if (d.mdns) {
    appendRobotLink(parent, d.host, d.ip);
  } else {
    parent.appendChild(document.createTextNode('http://' + d.ip));
  }
}

function loadWifiStatus() {
  fetch('/api/wifi/status').then(r => r.json()).then(d => {
    const el = document.getElementById('wifiStatus');
    el.textContent = '';
    if (d.connected) {
      el.appendChild(document.createTextNode('Connected to '));
      const b = document.createElement('b');
      b.textContent = d.ssid;            // textContent: SSID is untrusted
      el.appendChild(b);
      el.appendChild(document.createTextNode(' — '));
      appendRobotAddress(el, d);
    } else if (d.connecting) {
      el.textContent = 'Connecting…';
    } else {
      el.textContent = 'Not connected (Access Point mode only).';
    }
  }).catch(() => {
    document.getElementById('wifiStatus').textContent = 'Status unavailable.';
  });
}

// The scan runs asynchronously on the robot: /api/wifi/scan answers
// {"scanning":true} until results are ready, so poll about once a second.
function scanWifi() {
  document.getElementById('wifiResult').textContent = 'Scanning…';
  pollWifiScan(0);
}

function pollWifiScan(attempt) {
  const sel = document.getElementById('wifiSsid');
  const result = document.getElementById('wifiResult');
  fetch('/api/wifi/scan').then(r => r.json()).then(data => {
    if (!Array.isArray(data)) {
      if (attempt < 20) setTimeout(() => pollWifiScan(attempt + 1), 1000);
      else result.textContent = 'Scan timed out.';
      return;
    }
    // Map (not {}): SSIDs are untrusted and may collide with
    // Object.prototype keys ('constructor', '__proto__', ...).
    const best = new Map();
    data.forEach(n => {
      if (!n.ssid) return;
      if (!best.has(n.ssid) || n.rssi > best.get(n.ssid).rssi) best.set(n.ssid, n);
    });
    const nets = Array.from(best.values()).sort((a, b) => b.rssi - a.rssi);
    sel.textContent = '';
    const ph = document.createElement('option');
    ph.value = '';
    ph.textContent = '— select network —';
    sel.appendChild(ph);
    nets.forEach(n => {
      const pct = Math.min(100, Math.max(0, 2 * (n.rssi + 100)));
      const opt = document.createElement('option');
      opt.value = n.ssid;
      opt.textContent = n.ssid + ' (' + pct + '%' + (n.secure ? ' 🔒' : '') + ')';
      sel.appendChild(opt);
    });
    result.textContent = nets.length ? (nets.length + ' networks found.') : 'No networks found.';
  }).catch(() => {
    // Transient AP hiccup — retry on the same schedule.
    if (attempt < 20) setTimeout(() => pollWifiScan(attempt + 1), 1000);
    else result.textContent = 'Scan failed.';
  });
}

// POST starts the attempt; the robot connects in the background (its access
// point may briefly drop while it changes WiFi channel), so the outcome is
// read by polling /api/wifi/status — which also survives that brief drop.
function connectWifi() {
  const manual = document.getElementById('wifiManual').checked;
  const ssid = manual ? document.getElementById('wifiSsidManual').value.trim()
                      : document.getElementById('wifiSsid').value;
  const pass = document.getElementById('wifiPass').value;
  const result = document.getElementById('wifiResult');
  if (!ssid) { result.textContent = 'Please select or enter a network.'; return; }
  result.textContent = 'Connecting to ' + ssid + '… (can take ~15s)';
  const body = 'ssid=' + encodeURIComponent(ssid) + '&password=' + encodeURIComponent(pass);
  fetch('/api/wifi/connect', {
    method: 'POST',
    headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
    body: body
  }).then(r => r.json()).then(d => {
    if (d.success) {
      setTimeout(() => pollWifiConnect(0), 1500);
    } else {
      result.textContent = 'Failed: ' + (d.error || 'could not start connection') + '.';
    }
  }).catch(() => {
    // The request may have been cut off mid-flight; the attempt is most
    // likely still running on the robot, so poll for the outcome anyway.
    setTimeout(() => pollWifiConnect(0), 1500);
  });
}

function pollWifiConnect(attempt) {
  const result = document.getElementById('wifiResult');
  fetch('/api/wifi/status').then(r => r.json()).then(d => {
    if (d.connected) {
      result.textContent = 'Connected! Reach the robot at ';
      appendRobotAddress(result, d);
      loadWifiStatus();
      return;
    }
    if (d.connecting) {
      if (attempt < 30) setTimeout(() => pollWifiConnect(attempt + 1), 1000);
      else result.textContent = 'Still trying… reopen Settings to check the status.';
      return;
    }
    result.textContent = 'Failed: ' + (d.lastError || 'could not connect') +
      '. Check the password and that it is a 2.4GHz network.';
  }).catch(() => {
    // The phone may be rejoining the robot's AP after a channel change.
    if (attempt < 30) setTimeout(() => pollWifiConnect(attempt + 1), 1000);
    else result.textContent = 'Lost contact with the robot. Rejoin its WiFi network and reopen Settings.';
  });
}

let activeGamepadIndex = null;
let gamepadPollId = null;
let lastButtonStates = [];
let lastAxisDir = { x: 0, y: 0 };
const axisThreshold = 0.5;
const pollIntervalMs = 80;

const buttonBindings = {
  0: () => pose('stand'),   // A / Cross
  1: () => pose('wave'),    // B / Circle
  2: () => holdFor('dance', 8000),   // X / Square
  3: () => pose('pinch'),  // Y / Triangle
  4: () => pose('claws_up'),   // LB / L1
  5: () => pose('claws_down'), // RB / R1
  6: () => pose('look_up'),  // LT / L2
  7: () => pose('look_down'),   // RT / R2
  8: () => stop(),          // Back / Share
  9: () => pose('sit'),    // Start / Options
  12: () => move('forward'),// D-pad up
  13: () => move('backward'),// D-pad down
  14: () => move('left'),   // D-pad left
  15: () => move('right'),  // D-pad right
  16: () => stop()          // Home / PS
};

const buttonReleaseStop = new Set([12, 13, 14, 15]);

function updateGamepadStatus(connected) {
  const status = document.getElementById('gamepadStatus');
  if (!status) return;
  if (connected) {
    status.textContent = 'Gamepad connected';
    status.classList.add('connected');
  } else {
    status.textContent = 'Gamepad disconnected';
    status.classList.remove('connected');
  }
}

function handleButtonChange(index, pressed) {
  if (pressed) {
    const action = buttonBindings[index];
    if (action) action();
  } else if (buttonReleaseStop.has(index)) {
    letGo();
  }
}

function getAxisDirection(x, y) {
  if (Math.abs(x) < axisThreshold && Math.abs(y) < axisThreshold) return { x: 0, y: 0 };
  if (Math.abs(x) > Math.abs(y)) {
    return { x: x > 0 ? 1 : -1, y: 0 };
  }
  return { x: 0, y: y > 0 ? 1 : -1 };
}

function applyAxisDirection(dir) {
  if (dir.x === 1) move('right');
  else if (dir.x === -1) move('left');
  else if (dir.y === 1) move('backward');
  else if (dir.y === -1) move('forward');
  else letGo();
}

function pollGamepad() {
  const pads = navigator.getGamepads ? navigator.getGamepads() : [];
  const pad = pads && activeGamepadIndex !== null ? pads[activeGamepadIndex] : null;
  if (!pad) {
    letGo();
    updateGamepadStatus(false);
    return;
  }
  updateGamepadStatus(true);

  if (!lastButtonStates.length) {
    lastButtonStates = pad.buttons.map(b => !!b.pressed);
  }
  pad.buttons.forEach((btn, i) => {
    const pressed = !!btn.pressed;
    if (pressed !== lastButtonStates[i]) {
      handleButtonChange(i, pressed);
      lastButtonStates[i] = pressed;
    }
  });

  const x = pad.axes[0] || 0;
  const y = pad.axes[1] || 0;
  const dir = getAxisDirection(x, y);
  if (dir.x !== lastAxisDir.x || dir.y !== lastAxisDir.y) {
    applyAxisDirection(dir);
    lastAxisDir = dir;
  }
}

window.addEventListener('gamepadconnected', (e) => {
  activeGamepadIndex = e.gamepad.index;
  lastButtonStates = [];
  lastAxisDir = { x: 0, y: 0 };
  updateGamepadStatus(true);
  if (!gamepadPollId) {
    gamepadPollId = setInterval(pollGamepad, pollIntervalMs);
  }
});

window.addEventListener('gamepaddisconnected', (e) => {
  if (activeGamepadIndex === e.gamepad.index) {
    activeGamepadIndex = null;
    lastButtonStates = [];
    lastAxisDir = { x: 0, y: 0 };
    letGo();
    updateGamepadStatus(false);
  }
});

if (navigator.getGamepads) {
  setInterval(() => {
    if (activeGamepadIndex !== null) return;
    const pads = navigator.getGamepads();
    if (!pads) return;
    for (let i = 0; i < pads.length; i++) {
      if (pads[i]) {
        activeGamepadIndex = pads[i].index;
        updateGamepadStatus(true);
        if (!gamepadPollId) {
          gamepadPollId = setInterval(pollGamepad, pollIntervalMs);
        }
        break;
      }
    }
  }, 1000);
}
</script>
</body>
</html>
)rawliteral";
