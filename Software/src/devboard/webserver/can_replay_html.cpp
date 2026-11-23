#include "can_replay_html.h"
#include <Arduino.h>
#include "../../datalayer/datalayer.h"
#include "index_html.h"

String can_replay_processor(void) {
  String content;
  content.reserve(8192);
  content += index_html_header;
  content += HELP_SCRIPT;
  content += INDEX_HTML_NAV_LINK;

  content += R"html(<style>
*{box-sizing:border-box}
body{background:#121316;color:#f3f5f8;text-align:left}
.card{background:#212327;border:1px solid #2e3138;border-radius:16px;padding:16px;margin-bottom:14px}
.card-hd{display:flex;align-items:center;justify-content:space-between;gap:10px;padding-bottom:10px;margin-bottom:12px;border-bottom:1px dashed #32363f}
.card-hd h3{margin:0;font-size:1.05rem;font-weight:700;color:#f3f5f8}
h4{margin:14px 0 8px;font-size:.88rem;font-weight:600;color:#8d939e;text-transform:uppercase;letter-spacing:.03em}
p{margin:0 0 10px;font-size:.88rem;color:#8d939e}
.row{display:flex;flex-wrap:wrap;align-items:center;gap:8px;margin-bottom:10px}
button{background:#24272d;color:#f3f5f8;border:1px solid #353944;border-radius:10px;padding:10px 14px;cursor:pointer;font:500 .88rem/1.2 inherit;transition:background .15s,border-color .15s}
button:hover:not(:disabled){background:#2e323b;border-color:#4a5060}
button:disabled{opacity:.45;cursor:not-allowed}
.btn-go{background:#16a34a;border-color:#16a34a;color:#fff;font-weight:600}
.btn-go:hover:not(:disabled){background:#15803d;border-color:#15803d}
.btn-stop{background:#dc2626;border-color:#dc2626;color:#fff;font-weight:600}
.btn-stop:hover:not(:disabled){background:#b91c1c;border-color:#b91c1c}
.btn-dl{background:#2563eb;border-color:#2563eb;color:#fff;font-weight:600}
.btn-dl:hover:not(:disabled){background:#1d4ed8;border-color:#1d4ed8}
select,input[type=file]{background:#17191d;color:#f3f5f8;border:1px solid #32363f;border-radius:10px;padding:9px 12px;font:inherit;font-size:.88rem;max-width:100%}
label{font-size:.9rem;color:#cbd5e1}
.pill{display:inline-block;padding:3px 10px;border-radius:999px;font-size:.8rem;font-weight:600}
.p-dim{background:#2a2d35;color:#cbd5e1}
.p-ok{background:rgba(34,197,94,.16);color:#4ade80}
.p-err{background:rgba(239,68,68,.18);color:#f87171}
.stats{font-size:.84rem;color:#8d939e;margin-bottom:8px;font-variant-numeric:tabular-nums}
pre{background:#14161a;border:1px solid #2b2e36;border-radius:12px;padding:12px;margin:0;color:#cbd5e1;font:12px/1.4 ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;max-height:280px;overflow:auto;white-space:pre;text-align:left}
.sep{border:0;border-top:1px dashed #32363f;margin:14px 0}
</style>)html";

  content += INDEX_HTML_NAV_START INDEX_HTML_NAV_END;

  // CAN dump card
  content += R"html(<div class='card'>
<div class='card-hd'>
  <h3 data-h=candump>CAN dump</h3>
  <span id='dumpStatus' class='pill p-dim'>Idle</span>
</div>
<div class='row'>
  <button id='btnStartDump' class='btn-go' onclick='startDump()'>Start dump</button>
  <button id='btnStopDump' class='btn-stop' onclick='stopDump(true)' disabled>Stop &amp; Download .txt</button>
  <button id='btnDlDump' class='btn-dl' onclick='downloadDump()' disabled>Download .txt</button>
  <button onclick='openRawDump()'>Raw tab</button>
</div>
<div id='dumpStats' class='stats'>0 lines &middot; 0 B</div>
<pre id='dumpPreview'>Press "Start dump" to capture live CAN frames, then "Stop &amp; Download .txt" to save the full log.</pre>)html";

#ifdef SDCARD
  if (datalayer.system.info.CAN_SD_logging_active) {
    content += "<hr class='sep'><div class='row'>";
    content += "<button onclick='exportCANLog()'>Export SD card CAN log</button>";
    content += "<button onclick='deleteCANLog()'>Delete SD card CAN log</button>";
    content += "</div>";
  }
#endif  // SDCARD
  content += "</div>";

  // CAN replay card
  content += "<div class='card'><div class='card-hd'><h3 data-h=canreplay>CAN replay</h3>"
             "<span id='statusIndicator' class='pill p-dim'>Stopped</span></div>";

  content += "<h4>Step 1: Select CAN Interface for Playback</h4><div class='row'>";
  content += "<select id='canInterface' name='canInterface'>";
  content += "<option value='" + String(CAN_NATIVE) + "' " +
             (datalayer.system.info.can_replay_interface == CAN_NATIVE ? "selected" : "") + ">CAN Native</option>";
  content += "<option value='" + String(CANFD_NATIVE) + "' " +
             (datalayer.system.info.can_replay_interface == CANFD_NATIVE ? "selected" : "") + ">CANFD Native</option>";
  content += "<option value='" + String(CAN_ADDON_MCP2515) + "' " +
             (datalayer.system.info.can_replay_interface == CAN_ADDON_MCP2515 ? "selected" : "") +
             ">CAN Addon MCP2515</option>";
  content += "<option value='" + String(CANFD_ADDON_MCP2518) + "' " +
             (datalayer.system.info.can_replay_interface == CANFD_ADDON_MCP2518 ? "selected" : "") +
             ">CANFD Addon MCP2518</option>";
  content += "<option value='" + String(CANFD_ADDON_MCP2518_2) + "' " +
             (datalayer.system.info.can_replay_interface == CANFD_ADDON_MCP2518_2 ? "selected" : "") +
             ">CANFD Addon MCP2518 #2</option>";
  content += "</select>";
  content += "<button onclick='sendCANSelection()'>Apply</button></div>";

  content += R"html(<h4>Step 2: Upload CAN Log File</h4>
<p>Select a .txt CANdump log file to upload</p>
<div class='row'>
  <input type='file' id='file-input' accept='.txt'>
  <button id='upload-btn'>Upload</button>
</div>
<h4>Step 3: Playback Control</h4>
<div class='row'>
  <label><input type='checkbox' id='loopCheckbox'> Loop</label>
  <button class='btn-go' onclick='startReplay()'>Start</button>
  <button class='btn-stop' onclick='stopReplay()'>Stop</button>
</div>
<h4>Uploaded Log Preview</h4>
<pre id='file-content'></pre>
</div>
<script>
let dumpChunks = [], dumpBytes = 0, dumpLines = 0, dumpAbort = null;
const dStatus = document.getElementById('dumpStatus');
const dStats = document.getElementById('dumpStats');
const dPreview = document.getElementById('dumpPreview');
const btnStart = document.getElementById('btnStartDump');
const btnStop = document.getElementById('btnStopDump');
const btnDl = document.getElementById('btnDlDump');

function fmtBytes(b) {
  if (b < 1024) return b + ' B';
  if (b < 1048576) return (b / 1024).toFixed(1) + ' KB';
  return (b / 1048576).toFixed(2) + ' MB';
}
function setDumpStatus(txt, cls) {
  dStatus.textContent = txt;
  dStatus.className = 'pill ' + cls;
}
function openRawDump() { window.open('/dump_can', '_blank'); }

function downloadDump() {
  if (!dumpBytes) { alert('No CAN data captured yet.'); return; }
  const now = new Date();
  const pad = n => String(n).padStart(2, '0');
  const fname = 'can_dump_' + now.getFullYear() + '-' + pad(now.getMonth() + 1) + '-' + pad(now.getDate()) + '_' +
                pad(now.getHours()) + '-' + pad(now.getMinutes()) + '-' + pad(now.getSeconds()) + '.txt';
  const blob = new Blob(dumpChunks, { type: 'text/plain;charset=utf-8' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = fname;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  setTimeout(() => URL.revokeObjectURL(url), 2000);
}

function stopDump(autoDownload) {
  if (dumpAbort) {
    dumpAbort.abort();
    dumpAbort = null;
  }
  btnStart.disabled = false;
  btnStop.disabled = true;
  btnDl.disabled = dumpBytes === 0;
  setDumpStatus('Stopped', 'p-dim');
  if (autoDownload && dumpBytes > 0) {
    downloadDump();
  }
}

async function startDump() {
  if (dumpAbort) return;
  dumpChunks = [];
  dumpBytes = 0;
  dumpLines = 0;
  let previewLines = [];
  let partial = '';
  let lastPaint = 0;
  const decoder = new TextDecoder();

  dumpAbort = new AbortController();
  btnStart.disabled = true;
  btnStop.disabled = false;
  btnDl.disabled = true;
  dPreview.textContent = 'Waiting for CAN frames...';
  dStats.textContent = '0 lines \u00b7 0 B';
  setDumpStatus('Recording...', 'p-ok');

  const paint = () => {
    dStats.textContent = dumpLines.toLocaleString() + ' lines \u00b7 ' + fmtBytes(dumpBytes);
    if (previewLines.length) {
      dPreview.textContent = previewLines.join('\n');
      dPreview.scrollTop = dPreview.scrollHeight;
    }
    btnDl.disabled = dumpBytes === 0;
  };

  try {
    const resp = await fetch('/dump_can', {
      credentials: 'same-origin',
      cache: 'no-store',
      signal: dumpAbort.signal
    });
    if (!resp.ok || !resp.body) throw new Error('HTTP ' + resp.status);
    const reader = resp.body.getReader();
    while (true) {
      const { value, done } = await reader.read();
      if (done) break;
      if (value && value.byteLength) {
        dumpChunks.push(value);
        dumpBytes += value.byteLength;
        const text = partial + decoder.decode(value, { stream: true });
        const parts = text.split('\n');
        partial = parts.pop();
        if (parts.length) {
          dumpLines += parts.length;
          for (let i = 0; i < parts.length; i++) previewLines.push(parts[i]);
          if (previewLines.length > 150) previewLines = previewLines.slice(-150);
        }
        const t = Date.now();
        if (t - lastPaint > 150) {
          lastPaint = t;
          paint();
        }
      }
    }
    paint();
    if (dumpAbort) stopDump(false);
  } catch (err) {
    paint();
    if (err && err.name === 'AbortError') return;
    dumpAbort = null;
    btnStart.disabled = false;
    btnStop.disabled = true;
    setDumpStatus('Error: ' + (err.message || 'disconnected'), 'p-err');
  }
}

window.addEventListener('beforeunload', () => { if (dumpAbort) dumpAbort.abort(); });

const fileInput = document.getElementById('file-input');
const uploadBtn = document.getElementById('upload-btn');
const fileContent = document.getElementById('file-content');
let selectedFile = null;

fileInput.addEventListener('change', () => { selectedFile = fileInput.files[0]; });
uploadBtn.addEventListener('click', () => {
  if (!selectedFile) { alert('Please select a file first!'); return; }
  const formData = new FormData();
  formData.append('file', selectedFile);
  const xhr = new XMLHttpRequest();
  xhr.open('POST', '/import_can_log', true);
  xhr.onload = () => {
    if (xhr.status === 200) {
      alert('File uploaded successfully!');
      const reader = new FileReader();
      reader.onload = e => { fileContent.textContent = e.target.result; };
      reader.readAsText(selectedFile);
    } else {
      alert('Upload failed! Server error.');
    }
  };
  xhr.send(formData);
});

function startReplay() {
  const loop = document.getElementById('loopCheckbox').checked ? 1 : 0;
  fetch('/startReplay?loop=' + loop, { method: 'GET' })
    .then(r => r.text())
    .then(data => {
      console.log(data);
      const st = document.getElementById('statusIndicator');
      st.textContent = 'Running...';
      st.className = 'pill p-ok';
      if (loop === 0) {
        setTimeout(() => {
          st.textContent = 'Completed';
          st.className = 'pill p-dim';
        }, 5000);
      }
    })
    .catch(err => console.error('Error:', err));
}
function stopReplay() {
  fetch('/stopReplay', { method: 'GET' })
    .then(r => r.text())
    .then(data => {
      console.log(data);
      const st = document.getElementById('statusIndicator');
      st.textContent = 'Stopped';
      st.className = 'pill p-err';
    })
    .catch(err => console.error('Error:', err));
}
function sendCANSelection() {
  const selectedInterface = document.getElementById('canInterface').value;
  const xhr = new XMLHttpRequest();
  xhr.open('GET', '/setCANInterface?interface=' + selectedInterface, true);
  xhr.onreadystatechange = function() {
    if (xhr.readyState === 4) {
      alert((xhr.status === 200 ? 'Success: ' : 'Error: ') + xhr.responseText);
    }
  };
  xhr.send();
}
)html";

#ifdef SDCARD
  if (datalayer.system.info.CAN_SD_logging_active) {
    content += "function exportCANLog() { window.location.href = '/export_can_log'; }";
    content += "function deleteCANLog() { window.location.href = '/delete_can_log'; }";
  }
#endif  // SDCARD
  content += "</script>";
  content += index_html_footer;
  return content;
}