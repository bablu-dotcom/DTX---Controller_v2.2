(() => {
  "use strict";

  const LAYOUT_STORAGE_KEY = "dtx_hud_layout_v4";
  const TX_CFG_STORAGE_KEY = "dtx_tx_cfg_v1";
  const TX_INTERVAL_MS = 20;
  const PING_INTERVAL_MS = 1000;

  const DEFAULT_LAYOUT = {
    "btn-arm":         { x: 15, y: 12, scale: 1.0, opacity: 1.0 },
    "btn-disarm":      { x: 29, y: 12, scale: 1.0, opacity: 1.0 },
    "btn-takeoff":     { x: 43, y: 12, scale: 1.0, opacity: 1.0 },
    "btn-land":        { x: 57, y: 12, scale: 1.0, opacity: 1.0 },
    "btn-loiter":      { x: 71, y: 12, scale: 1.0, opacity: 1.0 },
    "btn-rtl":         { x: 85, y: 12, scale: 1.0, opacity: 1.0 },
    "stick-left":      { x: 17, y: 58, scale: 1.0, opacity: 1.0 },
    "center-logo":     { x: 50, y: 44, scale: 1.0, opacity: 1.0 },
    "speed-control":   { x: 50, y: 70, scale: 1.0, opacity: 1.0 },
    "stick-right":     { x: 83, y: 58, scale: 1.0, opacity: 1.0 },
    "btn-servo-open":  { x: 41, y: 87, scale: 1.0, opacity: 1.0 },
    "btn-servo-close": { x: 59, y: 87, scale: 1.0, opacity: 1.0 }
  };

  const SPEED_SCALES = {
    slow: 0.40,
    normal: 0.70,
    sport: 1.00
  };

  const ARDUCOPTER_MODES = {
    0: "STAB", 1: "ACRO", 2: "ALT HOLD", 3: "AUTO",
    4: "GUIDED", 5: "LOITER", 6: "RTL", 7: "CIRCLE",
    9: "LAND", 11: "DRIFT", 16: "POS HOLD"
  };

  const GPS_FIX_LABELS = ["NO GPS", "NO FIX", "2D FIX", "3D FIX", "DGPS", "RTK FLT", "RTK FIX"];

  const txCfg = loadTxConfig();
  const state = {
    ws: null,
    linkState: "disconnected",
    userInitiatedDisconnect: false,
    reconnectTimer: null,
    pingMs: null,
    lastPingSentMs: 0,
    pingSeq: 1,

    // Raw stick positions (-1.0 .. +1.0; throttle is -1.0 .. +1.0 starting at -1.0 = 1000)
    rawRoll: 0,
    rawPitch: 0,
    rawThrottle: -1,
    rawYaw: 0,

    // Effective transmitted PWM (1000..2000)
    roll: 1500,
    pitch: 1500,
    throttle: 1000,
    yaw: 1500,
    auxPwm: 1000,
    cmdQueue: [],

    // Speed, Trim & Calibration
    speedMode: txCfg.speedMode,
    trims: txCfg.trims,
    calibrationMode: false,

    // Flight mode selection & tap visual latches
    loiterEnabled: false,
    takeoffActive: false,
    landActive: false,
    rtlActive: false,
    modeTapHoldUntilMs: 0,
    lastWsRxMs: 0,
    lastDisarmTapMs: 0,

    // Downlink MAVLink Telemetry
    voltageMv: 0,
    sats: 0,
    fixType: 0,
    armed: false,
    fcAlive: false,
    failsafe: false,
    customMode: 4,
    servoOpen: false,

    // UI state
    editMode: false,
    selectedHudId: null,
    layout: loadLayout(),
    deferredInstallPrompt: null,
    settingsOpen: false,

    // Messages log
    messages: [],
    unreadCount: 0,
    unreadHasError: false,
    unreadHasWarn: false,
    msgDrawerOpen: false,
    msgFilterErrorsOnly: false
  };

  const rcBuf = new ArrayBuffer(11);
  const rcView = new DataView(rcBuf);
  const pingBuf = new ArrayBuffer(5);
  const pingView = new DataView(pingBuf);

  const el = {
    btnSettings: document.getElementById("btn-settings"),
    settingsDrawer: document.getElementById("settings-drawer"),
    btnCloseSettings: document.getElementById("btn-close-settings"),
    chkCalMode: document.getElementById("chk-cal-mode"),
    calCh1: document.getElementById("cal-ch1"),
    calCh2: document.getElementById("cal-ch2"),
    calCh3: document.getElementById("cal-ch3"),
    calCh4: document.getElementById("cal-ch4"),
    btnResetTrims: document.getElementById("btn-reset-trims"),
    btnConnect: document.getElementById("btn-connect"),
    connectLabel: document.getElementById("connect-label"),
    sats: document.getElementById("telem-sats"),
    fix: document.getElementById("telem-fix"),
    volt: document.getElementById("telem-volt"),
    fcPill: document.getElementById("telem-fc-pill"),
    btnInstall: document.getElementById("btn-install"),
    btnCustomize: document.getElementById("btn-customize"),
    btnResetLayout: document.getElementById("btn-reset-layout"),
    flightDeck: document.getElementById("flight-deck"),
    stickLeftBase: document.getElementById("stick-left-base"),
    stickLeftKnob: document.getElementById("stick-left-knob"),
    stickRightBase: document.getElementById("stick-right-base"),
    stickRightKnob: document.getElementById("stick-right-knob"),
    readoutLeft: document.getElementById("readout-left"),
    readoutRight: document.getElementById("readout-right"),
    btnArm: document.querySelector('[data-hud-id="btn-arm"]'),
    btnTakeoff: document.querySelector('[data-hud-id="btn-takeoff"]'),
    btnLand: document.querySelector('[data-hud-id="btn-land"]'),
    btnLoiter: document.querySelector('[data-hud-id="btn-loiter"]'),
    btnRtl: document.querySelector('[data-hud-id="btn-rtl"]'),
    btnServoOpen: document.querySelector('[data-hud-id="btn-servo-open"]'),
    btnServoClose: document.querySelector('[data-hud-id="btn-servo-close"]'),
    toolbar: document.getElementById("customizer-toolbar"),
    editSelectedName: document.getElementById("edit-selected-name"),
    sliderScale: document.getElementById("slider-scale"),
    valScale: document.getElementById("val-scale"),
    sliderOpacity: document.getElementById("slider-opacity"),
    valOpacity: document.getElementById("val-opacity"),
    btnSaveLayout: document.getElementById("btn-save-layout"),
    btnMessages: document.getElementById("btn-messages"),
    msgPillLabel: document.getElementById("msg-pill-label"),
    msgCount: document.getElementById("msg-count"),
    msgDrawer: document.getElementById("msg-drawer"),
    msgList: document.getElementById("msg-list"),
    btnMsgAll: document.getElementById("btn-msg-all"),
    btnMsgErr: document.getElementById("btn-msg-err"),
    btnMsgClear: document.getElementById("btn-msg-clear"),
    btnMsgClose: document.getElementById("btn-msg-close"),
    toast: document.getElementById("toast")
  };

  let toastTimer = null;
  function showToast(msg, durationMs = 2500) {
    el.toast.textContent = msg;
    el.toast.classList.add("show");
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => el.toast.classList.remove("show"), durationMs);
  }

  function clampNum(v, min, max, fallback) {
    if (!Number.isFinite(v)) return fallback;
    return Math.min(max, Math.max(min, v));
  }

  // ============================================================================
  // TX CONFIG (SPEED + TRIMS) & EFFECTIVE PWM COMPUTATION
  // ============================================================================
  function loadTxConfig() {
    const def = {
      speedMode: "normal",
      trims: { roll: 0, pitch: 0, throttle: 0, yaw: 0 }
    };
    try {
      const raw = localStorage.getItem(TX_CFG_STORAGE_KEY);
      if (!raw) return def;
      const p = JSON.parse(raw);
      if (p.speedMode && SPEED_SCALES[p.speedMode]) def.speedMode = p.speedMode;
      if (p.trims) {
        for (const k of ["roll", "pitch", "throttle", "yaw"]) {
          def.trims[k] = Math.round(clampNum(Number(p.trims[k]), -100, 100, 0));
        }
      }
    } catch (_) {}
    return def;
  }

  function saveTxConfig() {
    try {
      localStorage.setItem(TX_CFG_STORAGE_KEY, JSON.stringify({
        speedMode: state.speedMode,
        trims: state.trims
      }));
    } catch (_) {}
  }

  function computeEffectivePwm() {
    const scale = state.calibrationMode ? 1.0 : (SPEED_SCALES[state.speedMode] || 0.70);
    const tRoll = state.calibrationMode ? 0 : state.trims.roll;
    const tPitch = state.calibrationMode ? 0 : state.trims.pitch;
    const tThr = state.calibrationMode ? 0 : state.trims.throttle;
    const tYaw = state.calibrationMode ? 0 : state.trims.yaw;

    state.roll = Math.round(clampNum(1500 + state.rawRoll * 500 * scale + tRoll, 1000, 2000, 1500));
    state.pitch = Math.round(clampNum(1500 + state.rawPitch * 500 * scale + tPitch, 1000, 2000, 1500));

    // Allow full Yaw 1000/2000 in bottom corner for FS-i6 stick arm/disarm
    const inBottomArmZone = !state.calibrationMode && state.rawThrottle <= -0.82 && Math.abs(state.rawYaw) >= 0.72;
    const yawScale = inBottomArmZone ? 1.0 : scale;
    state.yaw = Math.round(clampNum(1500 + state.rawYaw * 500 * yawScale + tYaw, 1000, 2000, 1500));

    // Throttle preserves full 1000 bottom for safe arming/disarming, scales climb/descent range
    let thrPwm;
    if (state.calibrationMode || scale >= 0.99) {
      thrPwm = 1500 + state.rawThrottle * 500;
    } else if (state.rawThrottle <= -0.88) {
      const t = (state.rawThrottle + 1.0) / 0.12;
      const scaledEdge = 1500 - 500 * scale * 0.88;
      thrPwm = 1000 + t * (scaledEdge - 1000);
    } else {
      thrPwm = 1500 + state.rawThrottle * 500 * scale;
    }
    state.throttle = Math.round(clampNum(thrPwm + tThr, 1000, 2000, 1000));

    el.calCh1.textContent = `CH1 ROL: ${state.roll}`;
    el.calCh2.textContent = `CH2 PIT: ${state.pitch}`;
    el.calCh3.textContent = `CH3 THR: ${state.throttle}`;
    el.calCh4.textContent = `CH4 YAW: ${state.yaw}`;
  }

  // ============================================================================
  // LAYOUT PERSISTENCE & HUD CUSTOMIZER
  // ============================================================================
  function cloneDefaultLayout() {
    const out = {};
    for (const [k, v] of Object.entries(DEFAULT_LAYOUT)) out[k] = { ...v };
    return out;
  }

  function loadLayout() {
    const base = cloneDefaultLayout();
    try {
      const raw = localStorage.getItem(LAYOUT_STORAGE_KEY);
      if (!raw) return base;
      const parsed = JSON.parse(raw);
      for (const id of Object.keys(base)) {
        if (parsed && parsed[id]) {
          base[id] = {
            x: clampNum(Number(parsed[id].x), 4, 96, base[id].x),
            y: clampNum(Number(parsed[id].y), 5, 95, base[id].y),
            scale: clampNum(Number(parsed[id].scale), 0.75, 1.40, base[id].scale),
            opacity: clampNum(Number(parsed[id].opacity), 0.40, 1.00, base[id].opacity)
          };
        }
      }
    } catch (_) {
      return base;
    }
    return base;
  }

  function saveLayout() {
    try { localStorage.setItem(LAYOUT_STORAGE_KEY, JSON.stringify(state.layout)); } catch (_) {}
  }

  function applyLayoutToAll() {
    el.flightDeck.querySelectorAll(".hud-item").forEach((node) => {
      const cfg = state.layout[node.dataset.hudId];
      if (!cfg) return;
      node.style.left = `${cfg.x}%`;
      node.style.top = `${cfg.y}%`;
      node.style.transform = `translate(-50%, -50%) scale(${cfg.scale})`;
      node.style.opacity = String(cfg.opacity);
    });
  }

  function selectHudElement(id) {
    state.selectedHudId = id;
    el.flightDeck.querySelectorAll(".hud-item").forEach((node) => {
      node.classList.toggle("selected", node.dataset.hudId === id);
    });
    if (!id || !state.layout[id]) {
      el.editSelectedName.textContent = "TAP ELEMENT";
      return;
    }
    const targetNode = el.flightDeck.querySelector(`[data-hud-id="${id}"]`);
    el.editSelectedName.textContent = targetNode ? (targetNode.dataset.label || id) : id;
    const cfg = state.layout[id];
    const scalePct = Math.round(cfg.scale * 100);
    const opPct = Math.round(cfg.opacity * 100);
    el.sliderScale.value = String(scalePct);
    el.valScale.textContent = `${scalePct}%`;
    el.sliderOpacity.value = String(opPct);
    el.valOpacity.textContent = `${opPct}%`;
  }

  function setEditMode(enabled) {
    state.editMode = enabled;
    el.flightDeck.classList.toggle("edit-mode", enabled);
    el.toolbar.classList.toggle("visible", enabled);
    el.btnCustomize.classList.toggle("edit-active", enabled);
    el.btnCustomize.textContent = enabled ? "💾 SAVE LAYOUT" : "🎛 CUSTOMIZE HUD";
    if (enabled) {
      state.rawRoll = 0;
      state.rawPitch = 0;
      state.rawYaw = 0;
      updateStickVisuals();
      selectHudElement("stick-left");
      showToast("HUD Edit Mode: Drag items & adjust scale/opacity");
    } else {
      saveLayout();
      selectHudElement(null);
      showToast("Custom HUD layout saved");
    }
  }

  function initLayoutDrag() {
    let dragState = null;
    el.flightDeck.addEventListener("pointerdown", (e) => {
      if (!state.editMode) return;
      const item = e.target.closest(".hud-item");
      if (!item) return;
      e.preventDefault();
      const id = item.dataset.hudId;
      selectHudElement(id);
      const deckRect = el.flightDeck.getBoundingClientRect();
      const cfg = state.layout[id];
      dragState = {
        id, item, pointerId: e.pointerId,
        startX: e.clientX, startY: e.clientY,
        origX: cfg.x, origY: cfg.y,
        deckW: deckRect.width || 1, deckH: deckRect.height || 1
      };
      item.setPointerCapture(e.pointerId);
    });

    el.flightDeck.addEventListener("pointermove", (e) => {
      if (!dragState || e.pointerId !== dragState.pointerId) return;
      e.preventDefault();
      const cfg = state.layout[dragState.id];
      cfg.x = clampNum(dragState.origX + ((e.clientX - dragState.startX) / dragState.deckW) * 100, 4, 96, cfg.x);
      cfg.y = clampNum(dragState.origY + ((e.clientY - dragState.startY) / dragState.deckH) * 100, 5, 95, cfg.y);
      dragState.item.style.left = `${cfg.x}%`;
      dragState.item.style.top = `${cfg.y}%`;
    });

    const endDrag = (e) => {
      if (dragState && e.pointerId === dragState.pointerId) dragState = null;
    };
    el.flightDeck.addEventListener("pointerup", endDrag);
    el.flightDeck.addEventListener("pointercancel", endDrag);

    el.sliderScale.addEventListener("input", () => {
      if (!state.selectedHudId) return;
      const pct = Number(el.sliderScale.value);
      el.valScale.textContent = `${pct}%`;
      state.layout[state.selectedHudId].scale = pct / 100;
      applyLayoutToAll();
    });

    el.sliderOpacity.addEventListener("input", () => {
      if (!state.selectedHudId) return;
      const pct = Number(el.sliderOpacity.value);
      el.valOpacity.textContent = `${pct}%`;
      state.layout[state.selectedHudId].opacity = pct / 100;
      applyLayoutToAll();
    });

    el.btnCustomize.addEventListener("click", () => setEditMode(!state.editMode));
    el.btnSaveLayout.addEventListener("click", () => setEditMode(false));
    el.btnResetLayout.addEventListener("click", () => {
      state.layout = cloneDefaultLayout();
      saveLayout();
      applyLayoutToAll();
      if (state.editMode && state.selectedHudId) selectHudElement(state.selectedHudId);
      showToast("Layout reset to default");
    });
  }

  // ============================================================================
  // DUAL MODE-2 MULTI-TOUCH JOYSTICKS
  // ============================================================================
  function squareToCircle(sx, sy) {
    const r = Math.hypot(sx, sy);
    const m = Math.max(Math.abs(sx), Math.abs(sy));
    if (r <= 1e-6) return [0, 0];
    return [sx * (m / r), sy * (m / r)];
  }

  function updateStickVisuals() {
    computeEffectivePwm();
    const maxTravel = 57;
    const [lvx, lvy] = squareToCircle(state.rawYaw, state.rawThrottle);
    el.stickLeftKnob.style.transform = `translate(${(lvx * maxTravel).toFixed(1)}px, ${(-lvy * maxTravel).toFixed(1)}px)`;
    el.readoutLeft.textContent = `THR ${state.throttle} • YAW ${state.yaw}`;

    const [rvx, rvy] = squareToCircle(state.rawRoll, state.rawPitch);
    el.stickRightKnob.style.transform = `translate(${(rvx * maxTravel).toFixed(1)}px, ${(-rvy * maxTravel).toFixed(1)}px)`;
    el.readoutRight.textContent = `PIT ${state.pitch} • ROL ${state.roll}`;
  }

  function bindJoystick(baseEl, hudId, isLeftStick) {
    let activePointerId = null;
    const updateFromPointer = (clientX, clientY) => {
      const rect = baseEl.getBoundingClientRect();
      const scale = (state.layout[hudId] && state.layout[hudId].scale) || 1.0;
      const cx = rect.left + rect.width / 2;
      const cy = rect.top + rect.height / 2;
      const maxTravelVisual = (rect.width / 2) - (28 * scale);

      let vx = maxTravelVisual > 0 ? (clientX - cx) / maxTravelVisual : 0;
      let vy = maxTravelVisual > 0 ? -(clientY - cy) / maxTravelVisual : 0;
      let r = Math.hypot(vx, vy);
      if (r > 1 && r > 0) {
        vx /= r;
        vy /= r;
        r = 1;
      }

      // Disc-to-square mapping so 45-deg corners reach full (-1,-1)..(+1,+1)
      const m = Math.max(Math.abs(vx), Math.abs(vy));
      const normX = m > 1e-6 ? clampNum(vx * r / m, -1, 1, 0) : 0;
      const normY = m > 1e-6 ? clampNum(vy * r / m, -1, 1, 0) : 0;

      if (isLeftStick) {
        state.rawYaw = normX;
        state.rawThrottle = Math.abs(normY) <= 0.03 ? 0 : normY;
      } else {
        state.rawRoll = normX;
        state.rawPitch = normY;
      }
      updateStickVisuals();
    };

    const releaseStick = (e) => {
      if (activePointerId !== e.pointerId) return;
      activePointerId = null;
      baseEl.classList.remove("active");
      if (isLeftStick) {
        state.rawYaw = 0;
        // In active GUIDED flight, release snaps vertical velocity stick back to 1500 (hover)
        if (!state.loiterEnabled && !state.calibrationMode && state.armed) {
          state.rawThrottle = 0;
        }
      } else {
        state.rawRoll = 0;
        state.rawPitch = 0;
      }
      updateStickVisuals();
    };

    baseEl.addEventListener("pointerdown", (e) => {
      if (state.editMode || activePointerId !== null) return;
      e.preventDefault();
      activePointerId = e.pointerId;
      baseEl.classList.add("active");
      baseEl.setPointerCapture(e.pointerId);
      updateFromPointer(e.clientX, e.clientY);
    });
    baseEl.addEventListener("pointermove", (e) => {
      if (state.editMode || activePointerId !== e.pointerId) return;
      e.preventDefault();
      updateFromPointer(e.clientX, e.clientY);
    });
    baseEl.addEventListener("pointerup", releaseStick);
    baseEl.addEventListener("pointercancel", releaseStick);
  }

  // ============================================================================
  // SPEED CONTROL, TACTICAL BUTTONS & SETTINGS DRAWER
  // ============================================================================
  function initSpeedAndSettings() {
    const syncSpeedButtons = () => {
      document.querySelectorAll(".speed-btn").forEach((btn) => {
        btn.classList.toggle("active", btn.dataset.speed === state.speedMode);
      });
    };

    document.querySelectorAll(".speed-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        if (state.editMode) return;
        state.speedMode = btn.dataset.speed;
        saveTxConfig();
        syncSpeedButtons();
        updateStickVisuals();
        showToast(`Speed Mode: ${state.speedMode.toUpperCase()}`);
      });
    });
    syncSpeedButtons();

    el.btnSettings.addEventListener("click", () => {
      state.settingsOpen = !state.settingsOpen;
      el.settingsDrawer.classList.toggle("open", state.settingsOpen);
      el.btnSettings.classList.toggle("active", state.settingsOpen);
    });
    el.btnCloseSettings.addEventListener("click", () => {
      state.settingsOpen = false;
      el.settingsDrawer.classList.remove("open");
      el.btnSettings.classList.remove("active");
    });

    el.chkCalMode.addEventListener("change", () => {
      state.calibrationMode = el.chkCalMode.checked;
      updateStickVisuals();
      if (state.linkState === "connected" && state.ws && state.ws.readyState === WebSocket.OPEN) {
        state.cmdQueue.push(state.calibrationMode ? 13 : 14);
        sendRcPacket();
      }
      showToast(state.calibrationMode
        ? "QGC/MP Calibration Mode ON (100% raw 1000–2000)"
        : "Calibration Mode OFF (Speed & trims active)");
    });

    const syncTrimUi = (axis) => {
      const rng = document.getElementById(`rng-trim-${axis}`);
      const val = document.getElementById(`val-trim-${axis}`);
      const v = state.trims[axis];
      if (rng) rng.value = String(v);
      if (val) val.textContent = `${v > 0 ? "+" : ""}${v} µs`;
      updateStickVisuals();
    };

    ["roll", "pitch", "throttle", "yaw"].forEach((axis) => {
      const rng = document.getElementById(`rng-trim-${axis}`);
      rng.addEventListener("input", () => {
        state.trims[axis] = Number(rng.value);
        saveTxConfig();
        syncTrimUi(axis);
      });
      syncTrimUi(axis);
    });

    document.querySelectorAll(".trim-step-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        const axis = btn.dataset.trim;
        const delta = Number(btn.dataset.delta);
        state.trims[axis] = Math.round(clampNum(state.trims[axis] + delta, -100, 100, 0));
        saveTxConfig();
        syncTrimUi(axis);
      });
    });

    el.btnResetTrims.addEventListener("click", () => {
      state.trims = { roll: 0, pitch: 0, throttle: 0, yaw: 0 };
      saveTxConfig();
      ["roll", "pitch", "throttle", "yaw"].forEach(syncTrimUi);
      showToast("All control trims reset to 0 µs");
    });
  }

  function initCommandButtons() {
    el.flightDeck.querySelectorAll(".cmd-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        if (state.editMode) return;
        // Link Gate: NEVER save or queue button taps while Wi-Fi is disconnected
        if (state.linkState !== "connected" || !state.ws || state.ws.readyState !== WebSocket.OPEN) {
          state.cmdQueue.length = 0;
          showToast("Wi-Fi not LIVE — command ignored", 2000);
          return;
        }
        let cmdId = Number(btn.dataset.cmd || 0);
        if (!cmdId) return;
        const nowMs = Date.now();

        if (cmdId === 7) {
          // 2-way LOITER toggle: ON -> LOITER (7), OFF -> GUIDED (11)
          state.loiterEnabled = !state.loiterEnabled;
          state.takeoffActive = false;
          state.landActive = false;
          state.rtlActive = false;
          state.modeTapHoldUntilMs = nowMs + 1500;
          cmdId = state.loiterEnabled ? 7 : 11;
          if (!state.loiterEnabled && state.armed) {
            state.rawThrottle = 0;
            updateStickVisuals();
          }
          showToast(state.loiterEnabled ? "Mode: LOITER (Manual RC)" : "Mode: GUIDED (Velocity)");
        } else if (cmdId === 3) {
          // 2-way TAKEOFF toggle: Tap 1 -> Climb 2.0m; Tap 2 -> Cancel climb & hover
          if (state.takeoffActive) {
            state.takeoffActive = false;
            state.landActive = false;
            state.rtlActive = false;
            state.modeTapHoldUntilMs = nowMs + 1200;
            cmdId = 11;
            if (!state.calibrationMode) {
              state.rawThrottle = 0;
              updateStickVisuals();
            }
            showToast("Takeoff stopped — Hovering on sticks");
          } else {
            state.loiterEnabled = false;
            state.takeoffActive = true;
            state.landActive = false;
            state.rtlActive = false;
            state.modeTapHoldUntilMs = nowMs + 1500;
            if (!state.calibrationMode) {
              state.rawThrottle = 0;
              updateStickVisuals();
            }
            showToast("GUIDED Takeoff (2.0m) — tap again to hold");
          }
        } else if (cmdId === 4) {
          // 2-way LAND toggle: Tap 1 -> Land; Tap 2 -> Reject landing & hover on sticks
          const currentlyLanding = state.landActive || (state.fcAlive && state.customMode === 9);
          if (currentlyLanding) {
            state.landActive = false;
            state.takeoffActive = false;
            state.rtlActive = false;
            state.modeTapHoldUntilMs = nowMs + 1500;
            cmdId = state.loiterEnabled ? 7 : 11;
            if (!state.calibrationMode) {
              state.rawThrottle = 0;
              updateStickVisuals();
            }
            showToast(state.loiterEnabled ? "Landing cancelled — Hovering in LOITER" : "Landing cancelled — Hovering in GUIDED");
          } else {
            state.loiterEnabled = false;
            state.takeoffActive = false;
            state.landActive = true;
            state.rtlActive = false;
            state.modeTapHoldUntilMs = nowMs + 1500;
            showToast("Mode: LAND (tap again to cancel & hover)");
          }
        } else if (cmdId === 8) {
          // 2-way RTL toggle: Tap 1 -> RTL; Tap 2 -> Cancel RTL & hover on sticks
          const currentlyRtl = state.rtlActive || (state.fcAlive && state.customMode === 6);
          if (currentlyRtl) {
            state.rtlActive = false;
            state.takeoffActive = false;
            state.landActive = false;
            state.modeTapHoldUntilMs = nowMs + 1500;
            cmdId = state.loiterEnabled ? 7 : 11;
            if (!state.calibrationMode) {
              state.rawThrottle = 0;
              updateStickVisuals();
            }
            showToast("RTL cancelled — Hovering on sticks");
          } else {
            state.loiterEnabled = false;
            state.takeoffActive = false;
            state.landActive = false;
            state.rtlActive = true;
            state.modeTapHoldUntilMs = nowMs + 1500;
            showToast("Mode: RTL (tap again to cancel)");
          }
        } else if (cmdId === 1 || cmdId === 2) {
          const wantDisarm = (cmdId === 2) || state.armed;
          if (!wantDisarm) {
            cmdId = 1;
            el.btnArm.classList.add("active");
            state.landActive = false;
            state.rtlActive = false;
            state.lastDisarmTapMs = 0;
            if (!state.loiterEnabled) {
              state.cmdQueue.push(11);
            }
          } else {
            const isDoubleTap = state.lastDisarmTapMs > 0 && (nowMs - state.lastDisarmTapMs) <= 3000;
            const stickAtBottom = state.throttle <= 1100;
            if (isDoubleTap || stickAtBottom) {
              cmdId = 12; // CMD_FORCE_DISARM (21196)
              state.lastDisarmTapMs = 0;
              showToast("FORCE DISARM sent");
            } else {
              cmdId = 2;
              state.lastDisarmTapMs = nowMs;
              showToast("DISARM sent (tap again within 3s to FORCE)");
            }
            state.takeoffActive = false;
            state.landActive = false;
            state.rtlActive = false;
            if (!state.calibrationMode && stickAtBottom) {
              state.rawThrottle = -1;
              updateStickVisuals();
            }
          }
        } else if (cmdId === 9) {
          state.auxPwm = 2000;
          state.servoOpen = true;
          updateServoButtons();
        } else if (cmdId === 10) {
          state.auxPwm = 1000;
          state.servoOpen = false;
          updateServoButtons();
        }

        updateTelemetryUi();
        state.cmdQueue.push(cmdId);
        sendRcPacket();
      });
    });
  }

  function updateServoButtons() {
    el.btnServoOpen.classList.toggle("servo-active", state.servoOpen);
    el.btnServoClose.classList.toggle("servo-active", !state.servoOpen);
  }

  // ============================================================================
  // WEBSOCKET BINARY LINK & TELEMETRY
  // ============================================================================
  function getWsUrl() {
    const host = window.location.hostname || "192.168.4.1";
    const proto = window.location.protocol === "https:" ? "wss:" : "ws:";
    return `${proto}//${host}/ws`;
  }

  function updateLinkUi() {
    el.btnConnect.classList.remove("connected", "connecting");
    if (state.linkState === "connected") {
      el.btnConnect.classList.add("connected");
      const pingText = state.pingMs !== null ? `${state.pingMs}ms` : "--ms";
      el.connectLabel.textContent = `LIVE • ${pingText}`;
    } else if (state.linkState === "connecting") {
      el.btnConnect.classList.add("connecting");
      el.connectLabel.textContent = "CONNECTING...";
    } else {
      el.connectLabel.textContent = "CONNECT";
    }
  }

  function connectWebSocket() {
    if (state.ws && (state.ws.readyState === WebSocket.OPEN || state.ws.readyState === WebSocket.CONNECTING)) return;
    clearTimeout(state.reconnectTimer);
    state.cmdQueue.length = 0;
    state.userInitiatedDisconnect = false;
    state.linkState = "connecting";
    state.pingMs = null;
    updateLinkUi();

    const ws = new WebSocket(getWsUrl());
    ws.binaryType = "arraybuffer";
    state.ws = ws;

    ws.onopen = () => {
      state.cmdQueue.length = 0;
      state.lastWsRxMs = Date.now();
      state.linkState = "connected";
      updateLinkUi();
      if (state.calibrationMode) {
        state.cmdQueue.push(13);
      }
      sendPingPacket();
    };

    ws.onmessage = (event) => {
      if (!(event.data instanceof ArrayBuffer)) return;
      state.lastWsRxMs = Date.now();
      const buf = event.data;
      if (buf.byteLength === 14) {
        parseTelemetryFrame(buf);
      } else if (buf.byteLength === 5) {
        const dv = new DataView(buf);
        if (dv.getUint8(0) === 0xAA) {
          state.pingMs = Math.max(1, Math.round(performance.now() - state.lastPingSentMs));
          updateLinkUi();
        }
      } else if (buf.byteLength >= 16) {
        const dv = new DataView(buf);
        if (dv.getUint8(0) === 0xBB && dv.getUint8(1) === 0x55) {
          const sev = dv.getUint8(2);
          const text = new TextDecoder().decode(new Uint8Array(buf, 3)).trim();
          if (text) pushFcMessage(sev, text);
        }
      }
    };

    ws.onclose = () => {
      state.ws = null;
      state.cmdQueue.length = 0;
      state.lastWsRxMs = 0;
      state.linkState = "disconnected";
      state.pingMs = null;
      state.takeoffActive = false;
      state.landActive = false;
      state.rtlActive = false;
      updateLinkUi();
      updateTelemetryUi();
      if (!state.userInitiatedDisconnect) {
        state.reconnectTimer = setTimeout(connectWebSocket, 600);
      }
    };
  }

  function disconnectWebSocket() {
    state.userInitiatedDisconnect = true;
    clearTimeout(state.reconnectTimer);
    state.cmdQueue.length = 0;
    state.lastWsRxMs = 0;
    if (state.ws) { state.ws.close(1000, "User Disconnect"); state.ws = null; }
    state.linkState = "disconnected";
    state.pingMs = null;
    state.takeoffActive = false;
    state.landActive = false;
    state.rtlActive = false;
    updateLinkUi();
    updateTelemetryUi();
  }

  function sendRcPacket() {
    if (state.editMode) return;
    if (!state.ws || state.ws.readyState !== WebSocket.OPEN) return;
    const cmdId = state.cmdQueue.length > 0 ? state.cmdQueue.shift() : 0;
    rcView.setUint16(0, state.roll, true);
    rcView.setUint16(2, state.pitch, true);
    rcView.setUint16(4, state.throttle, true);
    rcView.setUint16(6, state.yaw, true);
    rcView.setUint16(8, state.auxPwm, true);
    rcView.setUint8(10, cmdId);
    state.ws.send(rcBuf);
  }

  function sendPingPacket() {
    if (!state.ws || state.ws.readyState !== WebSocket.OPEN) return;
    if (state.lastWsRxMs > 0 && (Date.now() - state.lastWsRxMs) > 1500) {
      try { state.ws.close(); } catch (_) {}
      return;
    }
    pingView.setUint8(0, 0xAA);
    pingView.setUint32(1, state.pingSeq++, true);
    state.lastPingSentMs = performance.now();
    state.ws.send(pingBuf);
  }

  function parseTelemetryFrame(buf) {
    const dv = new DataView(buf);
    const wasArmed = state.armed;
    state.voltageMv = dv.getUint16(6, true);
    state.sats = dv.getUint8(8);
    state.fixType = dv.getUint8(9);
    const flags = dv.getUint8(10);
    state.armed = (flags & 0x01) !== 0;
    state.fcAlive = (flags & 0x02) !== 0;
    state.failsafe = (flags & 0x04) !== 0;
    state.customMode = dv.getUint16(11, true);
    if (state.fcAlive && Date.now() >= state.modeTapHoldUntilMs) {
      state.loiterEnabled = (state.customMode === 5);
      state.rtlActive = (state.customMode === 6);
      state.landActive = (state.customMode === 9);
      if (state.customMode !== 4 || !state.armed) {
        state.takeoffActive = false;
      }
    }
    if (wasArmed && !state.armed && !state.calibrationMode) {
      state.takeoffActive = false;
      state.rawThrottle = -1;
      updateStickVisuals();
    }
    updateTelemetryUi();
  }

  function updateTelemetryUi() {
    el.sats.textContent = String(state.sats).padStart(2, "0");
    el.fix.textContent = GPS_FIX_LABELS[state.fixType] || `FIX ${state.fixType}`;
    el.fix.className = "fix-tag";
    if (state.fixType >= 3) el.fix.classList.add("good");
    else if (state.fixType === 2) el.fix.classList.add("warn");

    const volts = state.voltageMv > 0 ? (state.voltageMv / 1000).toFixed(1) : "00.0";
    el.volt.textContent = `${volts}V`;

    const modeName = ARDUCOPTER_MODES[state.customMode] || `M${state.customMode}`;
    el.fcPill.textContent = `${state.armed ? "ARMED" : "DISARMED"} • ${modeName}`;
    el.fcPill.classList.toggle("armed", state.armed);
    el.btnArm.classList.toggle("active", state.armed);
    el.btnTakeoff.classList.toggle("active", state.takeoffActive);
    el.btnLand.classList.toggle("active", state.landActive || (state.fcAlive && state.customMode === 9));
    el.btnLoiter.classList.toggle("mode-active", state.loiterEnabled);
    el.btnLoiter.textContent = state.loiterEnabled ? "LOITER • ON" : "LOITER";
    el.btnRtl.classList.toggle("active", state.rtlActive || (state.fcAlive && state.customMode === 6));
  }

  // ============================================================================
  // FLIGHT CONTROLLER MESSAGES & ERROR CONSOLE
  // ============================================================================
  function getSeverityInfo(sev) {
    if (sev <= 3) return { tag: sev <= 2 ? "CRIT" : "ERR", cls: "sev-err", isErr: true, isWarn: false };
    if (sev === 4) return { tag: "WARN", cls: "sev-warn", isErr: false, isWarn: true };
    return { tag: "INFO", cls: "", isErr: false, isWarn: false };
  }

  function pushFcMessage(severity, text) {
    const timeStr = new Date().toTimeString().slice(0, 8);
    const info = getSeverityInfo(severity);
    state.messages.unshift({ time: timeStr, severity, text, info });
    if (state.messages.length > 60) state.messages.length = 60;
    if (!state.msgDrawerOpen) {
      state.unreadCount += 1;
      if (info.isErr) state.unreadHasError = true;
      else if (info.isWarn) state.unreadHasWarn = true;
    }
    if (info.isErr) showToast(`FC ERROR: ${text}`, 3200);
    renderMessagesUi();
  }

  function renderMessagesUi() {
    el.btnMessages.classList.remove("has-error", "has-warn");
    if (state.unreadHasError) {
      el.btnMessages.classList.add("has-error");
      el.msgPillLabel.textContent = "⚠ ERR";
    } else if (state.unreadHasWarn) {
      el.btnMessages.classList.add("has-warn");
      el.msgPillLabel.textContent = "⚠ MSG";
    } else {
      el.msgPillLabel.textContent = "💬 MSG";
    }
    el.msgCount.textContent = String(state.msgDrawerOpen ? state.messages.length : state.unreadCount);

    const filtered = state.msgFilterErrorsOnly
      ? state.messages.filter((m) => m.info.isErr || m.info.isWarn)
      : state.messages;
    el.msgList.innerHTML = "";
    if (filtered.length === 0) {
      const empty = document.createElement("div");
      empty.className = "msg-empty";
      empty.textContent = state.msgFilterErrorsOnly ? "No errors or warnings logged." : "No flight controller messages yet.";
      el.msgList.appendChild(empty);
      return;
    }
    filtered.forEach((m) => {
      const row = document.createElement("div");
      row.className = `msg-row ${m.info.cls}`.trim();
      row.innerHTML = `<span class="msg-sev-tag"></span><span class="msg-time"></span><span class="msg-text"></span>`;
      row.children[0].textContent = m.info.tag;
      row.children[1].textContent = m.time;
      row.children[2].textContent = m.text;
      el.msgList.appendChild(row);
    });
  }

  function initMessagesConsole() {
    el.btnMessages.addEventListener("click", () => {
      state.msgDrawerOpen = !state.msgDrawerOpen;
      el.msgDrawer.classList.toggle("open", state.msgDrawerOpen);
      if (state.msgDrawerOpen) {
        state.unreadCount = 0; state.unreadHasError = false; state.unreadHasWarn = false;
      }
      renderMessagesUi();
    });
    el.btnMsgClose.addEventListener("click", () => {
      state.msgDrawerOpen = false; el.msgDrawer.classList.remove("open"); renderMessagesUi();
    });
    el.btnMsgAll.addEventListener("click", () => {
      state.msgFilterErrorsOnly = false;
      el.btnMsgAll.classList.add("active"); el.btnMsgErr.classList.remove("active");
      renderMessagesUi();
    });
    el.btnMsgErr.addEventListener("click", () => {
      state.msgFilterErrorsOnly = true;
      el.btnMsgErr.classList.add("active"); el.btnMsgAll.classList.remove("active");
      renderMessagesUi();
    });
    el.btnMsgClear.addEventListener("click", () => {
      state.messages = []; state.unreadCount = 0; state.unreadHasError = false; state.unreadHasWarn = false;
      renderMessagesUi();
    });
    renderMessagesUi();
  }

  function initPwaInstall() {
    window.addEventListener("beforeinstallprompt", (e) => { e.preventDefault(); state.deferredInstallPrompt = e; });
    el.btnInstall.addEventListener("click", async (e) => {
      e.preventDefault();
      if (state.deferredInstallPrompt) {
        state.deferredInstallPrompt.prompt();
        await state.deferredInstallPrompt.userChoice;
        state.deferredInstallPrompt = null;
        return;
      }
      try {
        if (!document.fullscreenElement && document.documentElement.requestFullscreen) {
          await document.documentElement.requestFullscreen();
        }
        if (screen.orientation && screen.orientation.lock) await screen.orientation.lock("landscape");
      } catch (_) {}
      showToast("Use Chrome ⋮ → Add to Home screen to install DTX Controller.");
    });
  }

  function init() {
    applyLayoutToAll();
    updateStickVisuals();
    updateServoButtons();
    updateTelemetryUi();
    updateLinkUi();

    bindJoystick(el.stickLeftBase, "stick-left", true);
    bindJoystick(el.stickRightBase, "stick-right", false);
    initSpeedAndSettings();
    initCommandButtons();
    initLayoutDrag();
    initMessagesConsole();
    initPwaInstall();

    el.btnConnect.addEventListener("click", () => {
      if (state.linkState === "connected" || state.linkState === "connecting") disconnectWebSocket();
      else connectWebSocket();
    });

    document.addEventListener("contextmenu", (e) => e.preventDefault());
    setInterval(sendRcPacket, TX_INTERVAL_MS);
    setInterval(sendPingPacket, PING_INTERVAL_MS);
    connectWebSocket();
  }

  init();
})();
