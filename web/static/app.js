(() => {
  const $ = (id) => document.getElementById(id);

  const imgMap = {
    rgb: $("imgRgb"),
    depth: $("imgDepth"),
    radar: $("imgRadar"),
    thermal: $("imgThermal"),
  };
  const statusMap = {
    thermal: $("stThermal"),
    radar: $("stRadar"),
    rgb: $("stRgb"),
    depth: $("stDepth"),
  };
  // Collection Hz from status frame counters (saved/accepted frames), not JPEG
  // arrivals: preview encode/WS can lag and under-report thermal especially.
  const hzTrack = {
    thermal: { hz: null, hzT0: null, hzN0: null, status: "idle", frames: null, error: null },
    radar: { hz: null, hzT0: null, hzN0: null, status: "idle", frames: null, error: null },
    rgb: { hz: null, hzT0: null, hzN0: null, status: "idle", frames: null, error: null },
    depth: { hz: null, hzT0: null, hzN0: null, status: "idle", frames: null, error: null },
  };
  // Replay has no per-frame status counters; fall back to JPEG arrival timing.
  const previewHzTimes = { thermal: [], radar: [], rgb: [], depth: [] };
  const HZ_WINDOW_MS = 2000;

  const btnPreview = $("btnPreview");
  const btnRecord = $("btnRecord");
  const btnStop = $("btnStop");
  const btnReplayPlay = $("btnReplayPlay");
  const btnReplayPause = $("btnReplayPause");
  const btnReplayStop = $("btnReplayStop");
  const btnReplayRefresh = $("btnReplayRefresh");
  const replaySession = $("replaySession");
  const replaySpeed = $("replaySpeed");
  const replayScrub = $("replayScrub");
  const replayTime = $("replayTime");
  const replayDur = $("replayDur");
  const liveModeHint = $("liveModeHint");
  const logBox = $("logBox");
  const sessionLabel = $("sessionLabel");
  const runDot = $("runDot");

  let ws = null;
  let pingTimer = null;
  let capturing = false;
  let recording = false;
  let replaying = false;
  let replayPaused = false;
  let scrubbing = false;

  function appendLog(msg) {
    logBox.textContent += `${msg}\n`;
    logBox.scrollTop = logBox.scrollHeight;
  }

  function modalityBody() {
    return {
      thermal: $("modThermal").checked,
      radar: $("modRadar").checked,
      rgb: $("modRgb").checked,
      depth: $("modDepth").checked,
      radar_cli_port: $("cliPort").value.trim(),
      radar_data_port: $("dataPort").value.trim(),
      radar_cfg: $("radarCfg").value || "human5m",
      thermal_port: $("thermalPort").value.trim(),
      realsense_serial: $("rsSerial").value.trim(),
      rgb_fps: Number($("rgbFps").value) || 8,
      depth_fps: Number($("depthFps").value) || 8,
      radar_fps: Number($("radarFps").value) || 8,
      thermal_fps: Number($("thermalFps").value) || 8,
      user: Number($("sessionUser").value) || 0,
      activity: ($("sessionActivity").value || "").trim(),
      others: ($("sessionOthers").value || "").trim(),
    };
  }

  async function loadExperiment() {
    const userSel = $("sessionUser");
    const actSel = $("sessionActivity");
    if (!userSel || !actSel) return;
    try {
      const res = await fetch("/api/experiment");
      const data = await res.json();
      const users = data.users || { 0: "user0" };
      const activities = data.activities || [];
      userSel.innerHTML = "";
      Object.keys(users)
        .sort((a, b) => Number(a) - Number(b))
        .forEach((id) => {
          const opt = document.createElement("option");
          opt.value = id;
          opt.textContent = `${id} - ${users[id]}`;
          userSel.appendChild(opt);
        });
      if ([...userSel.options].some((o) => o.value === "0")) userSel.value = "0";
      actSel.innerHTML = "";
      const placeholder = document.createElement("option");
      placeholder.value = "";
      placeholder.textContent = "(select activity)";
      actSel.appendChild(placeholder);
      activities.forEach((name) => {
        const opt = document.createElement("option");
        opt.value = name;
        opt.textContent = name;
        actSel.appendChild(opt);
      });
    } catch (err) {
      appendLog(`Failed to load experiment.json: ${err}`);
      userSel.innerHTML = '<option value="0">0 - user0</option>';
      actSel.innerHTML =
        '<option value="">(select activity)</option><option value="sitting">sitting</option><option value="standing">standing</option><option value="walking">walking</option>';
    }
  }

  function updateLiveHint() {
    if (recording) {
      liveModeHint.textContent = "Recording — saving selected modalities to disk.";
    } else if (capturing) {
      liveModeHint.textContent =
        "Preview only — live display, not saving. Click Start recording anytime.";
    } else {
      liveModeHint.innerHTML =
        'Idle — preview shows selected modalities without saving; recording writes <code>data/YYYYMMDD_HHMMSS/</code>.';
    }
  }

  function setLiveState({ running, isRecording, session }) {
    capturing = !!running;
    recording = !!isRecording && capturing;
    btnPreview.disabled = capturing || replaying;
    btnRecord.disabled = replaying || (capturing && recording);
    btnStop.disabled = !capturing;
    btnRecord.textContent = capturing && !recording ? "Start recording" : "Start recording";
    runDot.classList.toggle("live", capturing && !replaying);
    runDot.classList.toggle("replay", replaying && !capturing);
    runDot.classList.toggle("rec", recording);
    if (session) {
      sessionLabel.textContent = session;
    } else if (capturing && !recording) {
      sessionLabel.textContent = "(preview)";
    } else if (!capturing && !replaying) {
      sessionLabel.textContent = "(idle)";
    }
    updateLiveHint();
    updateReplayButtons();
  }

  function updateReplayButtons() {
    const hasSession = !!replaySession.value;
    btnReplayPlay.disabled = capturing || !hasSession;
    btnReplayPause.disabled = !replaying;
    btnReplayStop.disabled = !replaying && !replayPaused;
    replayScrub.disabled = !replaying && Number(replayScrub.max) <= 0;
    replaySession.disabled = replaying;
    replaySpeed.disabled = capturing;
  }

  function renderStatus(modality) {
    const el = statusMap[modality];
    const tr = hzTrack[modality];
    if (!el || !tr) return;
    let text = tr.status || "idle";
    if (tr.error) {
      text = `${tr.status}: ${tr.error}`;
    } else {
      const bits = [];
      if (tr.frames != null) bits.push(`n=${tr.frames}`);
      if (tr.hz != null && Number.isFinite(tr.hz)) bits.push(`${tr.hz.toFixed(1)} Hz`);
      if (bits.length) text = `${tr.status}  ${bits.join("  ")}`;
    }
    el.textContent = text;
  }

  function resetHz(modality) {
    const tr = hzTrack[modality];
    if (!tr) return;
    tr.hz = null;
    tr.hzT0 = null;
    tr.hzN0 = null;
    previewHzTimes[modality] = [];
  }

  function noteCollectionHz(modality, frames) {
    const tr = hzTrack[modality];
    if (!tr || frames == null || !Number.isFinite(Number(frames))) return;
    const n = Number(frames);
    const now = performance.now();
    if (tr.hzT0 == null || tr.hzN0 == null || n < tr.hzN0) {
      tr.hzT0 = now;
      tr.hzN0 = n;
      return;
    }
    const dt = (now - tr.hzT0) / 1000;
    const dn = n - tr.hzN0;
    if (dt >= 0.4 && dn >= 1) {
      tr.hz = dn / dt;
      if (dt >= 2.0) {
        tr.hzT0 = now;
        tr.hzN0 = n;
      }
    }
  }

  function setStatus(modality, status, extra = {}) {
    const tr = hzTrack[modality];
    if (!tr) return;
    tr.status = status;
    if (Object.prototype.hasOwnProperty.call(extra, "error")) tr.error = extra.error || null;
    if (status === "idle" || status === "stopped" || status === "starting" || status === "not_ready") {
      resetHz(modality);
    }
    if (extra.frames != null) {
      tr.frames = extra.frames;
      if (status === "live" || status === "preview" || status === "recording") {
        // Prefer server-measured collection Hz when provided.
        if (extra.hz != null && Number.isFinite(Number(extra.hz))) {
          tr.hz = Number(extra.hz);
        } else if (!replaying) {
          noteCollectionHz(modality, extra.frames);
        }
      }
    }
    renderStatus(modality);
  }

  function notePreviewHz(modality) {
    const tr = hzTrack[modality];
    if (!tr) return;
    const now = performance.now();
    const times = previewHzTimes[modality] || (previewHzTimes[modality] = []);
    times.push(now);
    const cutoff = now - HZ_WINDOW_MS;
    while (times.length && times[0] < cutoff) times.shift();
    if (times.length >= 2) {
      const dt = (times[times.length - 1] - times[0]) / 1000;
      tr.hz = dt > 1e-6 ? (times.length - 1) / dt : null;
    }
    renderStatus(modality);
  }

  function showFrame(modality, jpegB64) {
    const img = imgMap[modality];
    if (!img || !jpegB64) return;
    img.src = `data:image/jpeg;base64,${jpegB64}`;
    img.classList.add("show");
    img.closest(".stage")?.classList.add("has-frame");
    // Live capture Hz comes from status frame counters; JPEG timing is replay-only.
    if (replaying) notePreviewHz(modality);
  }

  function clearFrames() {
    Object.values(imgMap).forEach((img) => {
      img.classList.remove("show");
      img.removeAttribute("src");
      img.closest(".stage")?.classList.remove("has-frame");
    });
    Object.keys(hzTrack).forEach((k) => resetHz(k));
  }

  function applyReplayState(st) {
    if (!st) return;
    replaying = !!st.playing || !!st.paused;
    replayPaused = !!st.paused;
    const dur = Number(st.duration_s) || 0;
    const t = Number(st.t_rel) || 0;
    if (!scrubbing) {
      replayScrub.max = String(Math.max(dur, 0));
      replayScrub.value = String(Math.min(t, dur));
    }
    replayTime.textContent = `${t.toFixed(1)} s`;
    replayDur.textContent = `/ ${dur.toFixed(1)} s`;
    if (st.session && replaying) {
      sessionLabel.textContent = `replay:${st.session}`;
    }
    if (st.speed != null && document.activeElement !== replaySpeed) {
      replaySpeed.value = String(st.speed);
    }
    if (st.counts) {
      Object.entries(st.counts).forEach(([mod, n]) => {
        if (statusMap[mod]) {
          const tag = st.playing ? "replay" : st.paused ? "paused" : "idle";
          setStatus(mod, tag, { frames: n });
        }
      });
    }
    if (!st.playing && !st.paused) {
      replaying = false;
      replayPaused = false;
      if (!capturing) sessionLabel.textContent = st.session ? `replay:${st.session}` : "(idle)";
    }
    runDot.classList.toggle("live", capturing && !replaying);
    runDot.classList.toggle("replay", replaying && !capturing);
    updateReplayButtons();
    btnReplayPause.textContent = replayPaused ? "Resume" : "Pause";
  }

  async function refreshSessions(preferId) {
    try {
      const res = await fetch("/api/sessions");
      const data = await res.json();
      const sessions = data.sessions || [];
      const prev = preferId || replaySession.value;
      replaySession.innerHTML = "";
      if (!sessions.length) {
        const opt = document.createElement("option");
        opt.value = "";
        opt.textContent = "(no sessions)";
        replaySession.appendChild(opt);
      } else {
        sessions.forEach((s) => {
          const opt = document.createElement("option");
          opt.value = s.id;
          const mods = (s.modalities || []).join("+") || "empty";
          opt.textContent = `${s.id}  ${s.duration_s}s  [${mods}]`;
          replaySession.appendChild(opt);
        });
        if (prev && [...replaySession.options].some((o) => o.value === prev)) {
          replaySession.value = prev;
        }
      }
      updateReplayButtons();
    } catch (err) {
      appendLog(`Session list error: ${err}`);
    }
  }

  function connectWs() {
    const proto = location.protocol === "https:" ? "wss" : "ws";
    ws = new WebSocket(`${proto}://${location.host}/ws`);
    ws.onopen = () => appendLog("WebSocket connected");
    ws.onclose = () => {
      appendLog("WebSocket disconnected — retrying…");
      clearTimeout(pingTimer);
      setTimeout(connectWs, 1500);
    };
    ws.onerror = () => {};
    ws.onmessage = (ev) => {
      let msg;
      try {
        msg = JSON.parse(ev.data);
      } catch {
        return;
      }
      if (msg.type === "hello") {
        setLiveState({
          running: !!msg.running,
          isRecording: !!msg.recording,
          session: msg.session,
        });
        if (msg.modalities) {
          Object.entries(msg.modalities).forEach(([k, v]) => {
            setStatus(k, v.status || "idle", v);
          });
        }
        applyReplayState(msg.replay);
      } else if (msg.type === "session") {
        setLiveState({
          running: !!msg.running,
          isRecording: !!msg.recording,
          session: msg.session,
        });
        if (!msg.running) refreshSessions();
      } else if (msg.type === "status") {
        setStatus(msg.modality, msg.status, msg);
      } else if (msg.type === "log") {
        appendLog(msg.message);
      } else if (msg.type === "frame") {
        showFrame(msg.modality, msg.jpeg_b64);
      } else if (msg.type === "replay") {
        applyReplayState(msg);
      }
    };
    pingTimer = setInterval(() => {
      if (ws && ws.readyState === WebSocket.OPEN) ws.send("ping");
    }, 15000);
  }

  async function startPreview() {
    clearFrames();
    Object.keys(statusMap).forEach((k) => setStatus(k, "idle"));
    btnPreview.disabled = true;
    try {
      const res = await fetch("/api/preview/start", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(modalityBody()),
      });
      const data = await res.json();
      if (!data.ok) {
        appendLog(`Preview failed: ${data.error || res.status}`);
        btnPreview.disabled = false;
        return;
      }
      setLiveState({ running: true, isRecording: false, session: null });
      appendLog("Preview started (not recording)");
    } catch (err) {
      appendLog(`Preview error: ${err}`);
      btnPreview.disabled = false;
    }
  }

  async function startRecording() {
    const body = modalityBody();
    if (!body.activity) {
      appendLog("Select an activity before recording.");
      return;
    }
    if (!capturing) clearFrames();
    btnRecord.disabled = true;
    try {
      const res = await fetch("/api/record/start", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      const data = await res.json();
      if (!data.ok) {
        appendLog(`Record failed: ${data.error || res.status}`);
        btnRecord.disabled = capturing && recording;
        return;
      }
      setLiveState({
        running: true,
        isRecording: true,
        session: data.session,
      });
      appendLog(`Recording → ${data.session}`);
    } catch (err) {
      appendLog(`Record error: ${err}`);
      btnRecord.disabled = false;
    }
  }

  async function stopLive() {
    btnStop.disabled = true;
    appendLog("Stopping…");
    try {
      await fetch("/api/stop", { method: "POST" });
    } catch (err) {
      appendLog(`Stop error: ${err}`);
      btnStop.disabled = false;
    }
  }

  async function replayPlay() {
    const session_id = replaySession.value;
    if (!session_id) return;
    clearFrames();
    try {
      const res = await fetch("/api/replay/start", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          session_id,
          speed: Number(replaySpeed.value) || 1,
        }),
      });
      const data = await res.json();
      if (!data.ok) {
        appendLog(`Replay failed: ${data.error || res.status}`);
        return;
      }
      applyReplayState(data.replay);
      appendLog(`Replay → ${session_id}`);
    } catch (err) {
      appendLog(`Replay error: ${err}`);
    }
  }

  async function replayPauseToggle() {
    const endpoint = replayPaused ? "/api/replay/resume" : "/api/replay/pause";
    try {
      const res = await fetch(endpoint, { method: "POST" });
      const data = await res.json();
      applyReplayState(data.replay);
    } catch (err) {
      appendLog(`Replay pause error: ${err}`);
    }
  }

  async function replayStop() {
    try {
      const res = await fetch("/api/replay/stop", { method: "POST" });
      const data = await res.json();
      applyReplayState(data.replay);
      appendLog("Replay stopped.");
    } catch (err) {
      appendLog(`Replay stop error: ${err}`);
    }
  }

  let seekTimer = null;
  function onScrubInput() {
    scrubbing = true;
    const t = Number(replayScrub.value) || 0;
    replayTime.textContent = `${t.toFixed(1)} s`;
    clearTimeout(seekTimer);
    seekTimer = setTimeout(async () => {
      try {
        const res = await fetch("/api/replay/seek", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ t_rel: t }),
        });
        const data = await res.json();
        applyReplayState(data.replay);
      } catch (err) {
        appendLog(`Seek error: ${err}`);
      } finally {
        scrubbing = false;
      }
    }, 80);
  }

  replaySpeed.addEventListener("change", async () => {
    if (!replaying) return;
    try {
      const res = await fetch("/api/replay/speed", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ speed: Number(replaySpeed.value) || 1 }),
      });
      const data = await res.json();
      applyReplayState(data.replay);
    } catch (err) {
      appendLog(`Speed error: ${err}`);
    }
  });

  btnPreview.addEventListener("click", startPreview);
  btnRecord.addEventListener("click", startRecording);
  btnStop.addEventListener("click", stopLive);
  btnReplayPlay.addEventListener("click", replayPlay);
  btnReplayPause.addEventListener("click", replayPauseToggle);
  btnReplayStop.addEventListener("click", replayStop);
  btnReplayRefresh.addEventListener("click", () => refreshSessions());
  replayScrub.addEventListener("input", onScrubInput);
  replaySession.addEventListener("change", updateReplayButtons);

  fetch("/api/state")
    .then((r) => r.json())
    .then((s) => {
      setLiveState({
        running: !!s.running,
        isRecording: !!s.recording,
        session: s.session,
      });
      (s.logs || []).forEach(appendLog);
      Object.entries(s.modalities || {}).forEach(([k, v]) => setStatus(k, v.status || "idle", v));
      applyReplayState(s.replay);
    })
    .catch(() => {})
    .finally(() => {
      loadExperiment();
      refreshSessions();
      connectWs();
    });
})();
