/* RescueSwarm GCS live fleet view. Talks only to this GCS server (relative paths); no external resources.
 * Polls /api/state every 500 ms (polling survives reloads and needs no long-lived server threads). */
(function () {
  "use strict";

  var POLL_MS = 500;
  var map = null;
  var markers = {};      // drone id -> L.marker
  var trails = {};       // drone id -> L.polyline
  var centred = false;
  var gcsOk = null;
  var planLayer = null;  // L.layerGroup with boundary / fence / safe area / scout path / pad
  var conflictLayer = null;
  var planKey = "";
  var fitKey = "";
  var summaryKey = "";
  var settingsDoc = null;
  var settingsEditable = null;
  var lastLocked = null;
  var COLORS = { boundary: "#ffd600", fence: "#ff1744", safe: "#40a9ff", path: "#ffffff", pad: "#e040fb" };

  function el(tag, cls, text) {
    var e = document.createElement(tag);
    if (cls) { e.className = cls; }
    if (text !== undefined && text !== null) { e.textContent = String(text); }
    return e;
  }

  function escapeHtml(s) {
    return String(s).replace(/[&<>"']/g, function (c) {
      return { "&": "&amp;", "<": "&lt;", ">": "&gt;", "\"": "&quot;", "'": "&#39;" }[c];
    });
  }

  function fmt(v, digits, unit) {
    if (v === null || v === undefined) { return "-"; }
    return (typeof v === "number" ? v.toFixed(digits) : String(v)) + (unit || "");
  }

  function mmss(s) {
    if (s === null || s === undefined) { return "--:--"; }
    var m = Math.floor(s / 60), r = Math.floor(s % 60);
    return (m < 10 ? "0" : "") + m + ":" + (r < 10 ? "0" : "") + r;
  }

  // ------------------------------------------------------------------ map
  var FIELD_ZOOM = 18;
  var fieldBounds = null;
  var fitButton = null;

  function fitField() {
    if (fieldBounds) {
      map.fitBounds(fieldBounds, { padding: [36, 36], maxZoom: FIELD_ZOOM, animate: false });
      centred = true;
    }
  }

  // A zoom directory may cover a different field. Try the actual XYZ tile,
  // then the matching portion of each coarser cached ancestor.
  async function paintTile(canvas, coords, levels, signal) {
    for (var z of levels) {
      if (z > coords.z) { continue; }
      var scale = Math.pow(2, coords.z - z);
      var x = Math.floor(coords.x / scale), y = Math.floor(coords.y / scale);
      try {
        var r = await fetch("/tiles/" + z + "/" + x + "/" + y, { signal: signal });
        if (!r.ok || r.headers.get("X-Tile-Fallback") === "1") { continue; }
        var img = await createImageBitmap(await r.blob());
        var w = img.width / scale, h = img.height / scale;
        canvas.getContext("2d").drawImage(img, (coords.x % scale) * w, (coords.y % scale) * h,
          w, h, 0, 0, canvas.width, canvas.height);
        img.close();
        canvas.dataset.sourceZoom = String(z);
        return;
      } catch (err) {
        if (signal.aborted) { return; }
        // A corrupt or unavailable image must not hide the plan or stop polling.
      }
    }
    canvas.classList.add("map-grid");
  }

  function initMap(info) {
    map = L.map("map", { maxZoom: 22 }).setView([0, 0], 2);
    map.attributionControl.setPrefix("Leaflet");
    L.control.scale({ imperial: false }).addTo(map);
    var levels = info && Array.isArray(info.zooms) ? info.zooms.slice().reverse() : [];
    var nativeMax = levels.length ? levels[0] : 22;
    var layer = L.gridLayer({
      maxNativeZoom: nativeMax, maxZoom: 22,
      attribution: escapeHtml((info && info.attribution) || "")
    });
    layer.createTile = function (coords, done) {
      var tile = el("canvas");
      tile.width = tile.height = 256;
      tile.dataset.xyz = [coords.x, coords.y, coords.z].join("/");
      tile.request = new AbortController();
      paintTile(tile, coords, levels, tile.request.signal).then(function () {
        if (!tile.request.signal.aborted) { done(null, tile); }
      });
      return tile;
    };
    layer.on("tileunload", function (e) { e.tile.request.abort(); });

    var controls = L.control({ position: "topright" });
    var status = el("span", "map-status");
    status.setAttribute("role", "status");
    fitButton = el("button", null, "Fit field");
    fitButton.type = "button";
    fitButton.disabled = true;
    fitButton.addEventListener("click", fitField);
    controls.onAdd = function () {
      var bar = el("div", "map-controls");
      bar.append(status, fitButton);
      L.DomEvent.disableClickPropagation(bar);
      return bar;
    };
    controls.addTo(map);

    function showCoverage() {
      var zoom = map.getZoom(), z = Math.min(zoom, nativeMax);
      var point = map.project(map.wrapLatLng(map.getCenter()), z).divideBy(256).floor();
      var key = [point.x, point.y, z].join("/");
      var tile = layer.getContainer().querySelector('.leaflet-tile-loaded[data-xyz="' + key + '"]');
      var text = "Checking imagery…";
      if (!info) { text = "Grid only · cache status unavailable"; }
      else if (!levels.length) { text = "Grid only · no cached imagery"; }
      else if (tile && tile.dataset.sourceZoom) {
        var source = Number(tile.dataset.sourceZoom);
        text = "Center · z" + source + " imagery" + (zoom > source ? " ×" + Math.pow(2, zoom - source) : "");
      } else if (tile || z < levels[levels.length - 1]) {
        text = "Grid · no imagery at center";
      }
      status.textContent = "z" + zoom + " · " + text;
    }
    layer.addTo(map);
    layer.on("load", showCoverage);
    map.on("moveend", showCoverage);
    showCoverage();
    planLayer = L.layerGroup().addTo(map);
    conflictLayer = L.layerGroup().addTo(map);
    new ResizeObserver(function () { map.invalidateSize(); }).observe(map.getContainer());
  }

  // ------------------------------------------------------------------ operator requests
  function setStatus(text, bad) {
    var e = document.getElementById("op-status");
    e.textContent = text;
    e.className = "op-status" + (bad ? " bad" : "");
  }

  function post(path, body, isForm) {
    var opts = { method: "POST", headers: { "X-RescueSwarm": "1" }, cache: "no-store" };
    if (isForm) {
      opts.body = body;
    } else {
      opts.headers["Content-Type"] = "application/json";
      opts.body = JSON.stringify(body);
    }
    return fetch(path, opts).then(function (r) {
      return r.json().catch(function () { return {}; }).then(function (j) { return { status: r.status, body: j }; });
    });
  }

  function failText(res) {
    var b = res.body || {};
    return "HTTP " + res.status + ": " + (b.error || "") + (b.detail ? " - " + b.detail : "");
  }

  // Keep a confirmation local to one action and one mission state.
  var confirmation = null;
  var missionState = null;
  var pending = new Set();

  function cancelConfirmation() {
    if (!confirmation) { return; }
    clearTimeout(confirmation.timer);
    confirmation.button.textContent = confirmation.label;
    confirmation.button.classList.remove("confirm");
    confirmation = null;
  }

  function initMissionActions() {
    ["prepare", "start", "recall", "abort"].forEach(function (action) {
      var button = document.getElementById("btn-" + action);
      var label = button.textContent;
      button.addEventListener("click", function () {
        var confirmed = confirmation && confirmation.button === button && performance.now() < confirmation.until;
        cancelConfirmation();
        if (action !== "prepare" && !confirmed) {
          confirmation = { button: button, label: label, until: performance.now() + 3000,
            timer: setTimeout(cancelConfirmation, 3000) };
          button.textContent = "Confirm " + label.toLowerCase();
          button.classList.add("confirm");
          return;
        }
        pending.add(action);
        button.disabled = true;
        setStatus(label + " requested…", false);
        post("/api/mission/" + action, action === "start" ? { confirm: true } : {}).then(function (res) {
          if (res.status === 202) {
            setStatus(res.body.pending ? label + " pending. Check the operator log." : res.body.message, false);
          } else {
            setStatus(label + " rejected. " + failText(res), true);
          }
        }).catch(function () {
          setStatus(label + " outcome unknown. Check the GCS connection and operator log.", true);
        }).finally(function () { pending.delete(action); });
      });
    });
    document.addEventListener("keydown", function (e) {
      if (e.key === "Escape") { cancelConfirmation(); }
    });
    window.addEventListener("blur", cancelConfirmation);
  }

  function initLoad() {
    var input = document.getElementById("file-input");
    document.getElementById("btn-load").addEventListener("click", function () {
      cancelConfirmation();
      input.value = "";
      input.click();
    });
    input.addEventListener("change", function () {
      var f = input.files && input.files[0];
      if (!f) { return; }
      var fd = new FormData();
      fd.append("file", f, f.name);
      setStatus("Loading " + f.name + " ...", false);
      post("/api/mission/load", fd, true).then(function (res) {
        if (res.status === 200) {
          setStatus(res.body.message || ("Loaded " + f.name), false);
          fitKey = "";
        } else if (res.status === 202) {
          setStatus("Loading " + f.name + ": still processing (see operator log)", false);
        } else {
          setStatus("Mission file rejected: " + failText(res), true);
        }
      }).catch(function () { setStatus("Mission file upload failed (GCS not responding)", true); });
    });
  }

  // ------------------------------------------------------------------ plan: boundaries, path, estimates
  function drawPlan(p, corners) {
    var radius = settingsDoc && settingsDoc.values.pad_radius_m;
    var key = JSON.stringify([p.boundary, p.fence, p.safe, p.scout_path, corners, p.pad, radius]);
    if (!planLayer || (key === planKey && fitKey)) { return; }
    planKey = key;
    planLayer.clearLayers();
    if (p.boundary.length) {
      L.polygon(p.boundary, { color: COLORS.boundary, weight: 3, fill: false, interactive: false }).addTo(planLayer);
    }
    if (p.fence.length) {
      L.polygon(p.fence, { color: COLORS.fence, weight: 2, dashArray: "8 6", fill: false, interactive: false }).addTo(planLayer);
    }
    if (p.safe.length) {
      L.polygon(p.safe, { color: COLORS.safe, weight: 2, dashArray: "3 6", fillOpacity: 0.06, interactive: false }).addTo(planLayer);
    }
    if (p.scout_path.length) {
      L.polyline(p.scout_path, { color: COLORS.path, weight: 2, opacity: 0.9, interactive: false }).addTo(planLayer);
    }
    if (p.pad && radius) {
      L.circle(p.pad, { className: "pad-zone", radius: radius, color: COLORS.pad, weight: 2,
        fillOpacity: 0.12, interactive: false }).addTo(planLayer);
    }
    if (corners && corners.length === 4) {
      L.polygon(corners, { className: "placement-square", color: COLORS.pad, weight: 2,
        fillOpacity: 0.16, interactive: false }).addTo(planLayer);
    }
    var bkey = JSON.stringify(p.boundary);
    if (bkey !== fitKey) {
      fitKey = bkey;
      fieldBounds = p.boundary.length ? L.latLngBounds(p.boundary) : null;
      fitButton.disabled = !fieldBounds;
      fitField();
    }
  }

  function updateSeparation(state) {
    var pad = state.pad;
    document.getElementById("pad-holder").textContent = pad.holder
      ? pad.holder + " · " + pad.holder_kind : "No pad holder";
    document.getElementById("pad-queue").replaceChildren(...pad.queue.map(function (q) {
      return el("li", null, q.drone + " · " + q.kind + " · waiting " + fmt(q.wait_s, 0, " s"));
    }));
    var positions = new Map();
    state.drones.forEach(function (d) {
      if (d.pos.lat !== null && d.pos.lon !== null) { positions.set(d.id, [d.pos.lat, d.pos.lon]); }
    });
    conflictLayer.clearLayers();
    var rows = state.conflicts.active.map(function (c) {
      if (positions.has(c.a) && positions.has(c.b)) {
        L.polyline([positions.get(c.a), positions.get(c.b)], {
          className: "conflict-line", color: "#ff3030", weight: 5, interactive: false
        }).addTo(conflictLayer);
      }
      return el("li", null, "Conflict " + c.a + " / " + c.b + " · " + fmt(c.horiz_m, 1, " m horizontal")
        + " · " + fmt(c.vert_m, 1, " m vertical") + (c.yielder ? " · " + c.yielder + " holds" : ""));
    });
    document.getElementById("conflicts").replaceChildren(...rows);
  }

  function issueList(cls, items) {
    var ul = el("ul", "issues " + cls);
    items.forEach(function (it) { ul.appendChild(el("li", null, (it.code ? it.code + ": " : "") + it.message)); });
    return ul;
  }

  function renderPlanSummary(state) {
    var m = state.mission, f = m.file || {}, p = state.plan, e = p.estimates;
    var key = JSON.stringify([f, e, p.validation, m.state]);
    if (key === summaryKey) { return; }
    summaryKey = key;
    var box = document.getElementById("plan-summary");
    var frag = document.createDocumentFragment();
    if (!f.name) {
      frag.appendChild(el("p", "muted", "Load the organisers' mission file (waypoints, poly, KML/KMZ, GeoJSON or CSV)."));
      box.replaceChildren(frag);
      return;
    }
    var dl = el("dl", "estimates");
    addField(dl, "File", f.name + " (" + (f.format || "?") + ")");
    addField(dl, "Area", f.area_m2 === null ? "-" : (f.area_m2 / 10000).toFixed(2) + " ha");
    addField(dl, "Scout time", e.scout_time_s === null ? "-" : mmss(e.scout_time_s));
    addField(dl, "Scout path", fmt(e.path_m, 0, " m"));
    addField(dl, "Swath", fmt(e.swath_m, 1, " m"));
    addField(dl, "Strip spacing", fmt(e.spacing_m, 1, " m"));
    addField(dl, "Photo every", fmt(e.trigger_m, 1, " m"));
    addField(dl, "Photos", fmt(e.photos, 0));
    frag.appendChild(dl);
    var errs = p.validation.errors || [], warns = (p.validation.warnings || []).slice();
    (f.warnings || []).forEach(function (w) { warns.push({ code: "", message: w }); });
    if (errs.length) {
      frag.appendChild(el("h3", "issue-h bad", "Plan errors (" + errs.length + ")"));
      frag.appendChild(issueList("error", errs));
    }
    if (warns.length) {
      frag.appendChild(el("h3", "issue-h", "Warnings (" + warns.length + ")"));
      frag.appendChild(issueList("warning", warns));
    }
    if (!errs.length) { frag.appendChild(el("p", "ok-text", "Plan valid: every scout segment inside the safe area.")); }
    box.replaceChildren(frag);
  }

  // ------------------------------------------------------------------ settings tab
  function fieldId(key) { return "set-" + key.replace(/[^A-Za-z0-9_-]/g, "_"); }

  function rangeText(s) {
    var parts = [];
    if (s.unit) { parts.push(s.unit); }
    if (s.min !== null && s.max !== null) { parts.push(s.min + " to " + s.max); }
    if (s.type === "float_or_null") { parts.push("empty = auto"); }
    return parts.join(", ");
  }

  function fieldRow(s, value) {
    var id = fieldId(s.key);
    var row = el("div", "field");
    var label = el("label", null, s.label);
    label.setAttribute("for", id);
    label.title = s.help;
    var input;
    if (s.type === "enum") {
      input = el("select");
      s.choices.forEach(function (c) {
        var o = el("option", null, c);
        o.value = c;
        if (c === value) { o.selected = true; }
        input.appendChild(o);
      });
    } else if (s.type === "bool") {
      input = el("input");
      input.type = "checkbox";
      input.checked = !!value;
    } else {
      input = el("input");
      input.type = "number";
      input.step = s.type === "int" ? "1" : "any";
      if (s.min !== null) { input.min = String(s.min); }
      if (s.max !== null) { input.max = String(s.max); }
      input.value = value === null || value === undefined ? "" : String(value);
      if (s.type === "float_or_null") { input.placeholder = "auto"; }
    }
    input.id = id;
    input.name = s.key;
    var hint = el("span", "hint", rangeText(s));
    hint.id = id + "-hint";
    var help = el("span", "help", s.help);
    help.id = id + "-help";
    var err = el("span", "field-error");
    err.id = id + "-err";
    input.setAttribute("aria-describedby", hint.id + " " + help.id + " " + err.id);
    row.appendChild(label);
    row.appendChild(input);
    row.appendChild(hint);
    row.appendChild(help);
    row.appendChild(err);
    return row;
  }

  function renderSettings(doc) {
    var box = document.getElementById("settings-fields");
    var frag = document.createDocumentFragment();
    var groups = [], byGroup = {};
    doc.schema.forEach(function (s) {
      if (!byGroup[s.group]) { byGroup[s.group] = []; groups.push(s.group); }
      byGroup[s.group].push(s);
    });
    groups.forEach(function (g) {
      var fs = el("fieldset");
      fs.appendChild(el("legend", null, g));
      byGroup[g].forEach(function (s) { fs.appendChild(fieldRow(s, doc.values[s.key])); });
      frag.appendChild(fs);
    });
    box.replaceChildren(frag);
    renderPresets(doc.presets);
    renderSettingsIssues(doc.validation, []);
    settingsEditable = null;
  }

  function renderPresets(p) {
    var sel = document.getElementById("preset-select");
    var frag = document.createDocumentFragment();
    [["Built-in", p.builtin], ["Saved", p.user]].forEach(function (pair) {
      if (!pair[1].length) { return; }
      var og = el("optgroup");
      og.label = pair[0];
      pair[1].forEach(function (n) { var o = el("option", null, n); o.value = n; og.appendChild(o); });
      frag.appendChild(og);
    });
    sel.replaceChildren(frag);
  }

  function clearFieldErrors() {
    document.querySelectorAll("#settings-fields .field-error").forEach(function (e) { e.textContent = ""; });
    document.querySelectorAll("#settings-fields [aria-invalid]").forEach(function (e) { e.removeAttribute("aria-invalid"); });
    document.querySelectorAll("#settings-fields .has-issue").forEach(function (e) { e.classList.remove("has-issue"); });
  }

  function markField(key, msg, invalid) {
    var input = document.getElementById(fieldId(key));
    if (!input) { return; }
    input.parentNode.classList.add("has-issue");
    if (invalid) {
      input.setAttribute("aria-invalid", "true");
      document.getElementById(fieldId(key) + "-err").textContent = msg;
    }
  }

  function renderSettingsIssues(validation, fieldErrors) {
    clearFieldErrors();
    var ul = document.getElementById("settings-issues");
    var frag = document.createDocumentFragment();
    fieldErrors.forEach(function (i) {
      frag.appendChild(el("li", "error", i.message));
      i.keys.forEach(function (k) { markField(k, i.message, true); });
    });
    var v = validation || { errors: [], warnings: [] };
    v.errors.forEach(function (i) {
      if (fieldErrors.length) { return; }
      frag.appendChild(el("li", "error", i.rule + ": " + i.message));
      i.keys.forEach(function (k) { markField(k, "", false); });
    });
    v.warnings.forEach(function (i) { frag.appendChild(el("li", "warning", i.rule + ": " + i.message)); });
    if (!fieldErrors.length && !v.errors.length) {
      frag.appendChild(el("li", "ok-text", "All cross-checks pass."));
    }
    ul.replaceChildren(frag);
  }

  function readField(s) {
    var e = document.getElementById(fieldId(s.key));
    if (s.type === "bool") { return { ok: true, v: e.checked }; }
    if (s.type === "enum") { return { ok: true, v: e.value }; }
    var t = e.value.trim();
    if (t === "") {
      if (s.type === "float_or_null") { return { ok: true, v: null }; }
      return { ok: false, msg: s.label + ": a value is required" };
    }
    var n = Number(t);
    if (!isFinite(n)) { return { ok: false, msg: s.label + ": must be a number" }; }
    if (s.type === "int" && Math.floor(n) !== n) { return { ok: false, msg: s.label + ": must be a whole number" }; }
    return { ok: true, v: n };
  }

  function loadSettings() {
    return fetch("/api/settings", { cache: "no-store" })
      .then(function (r) { if (!r.ok) { throw new Error("HTTP " + r.status); } return r.json(); })
      .then(function (doc) { settingsDoc = doc; renderSettings(doc); applySettingsEditable(lastAllowedSettings); })
      .catch(function () { setStatus("Could not read settings from the GCS", true); });
  }

  function afterSettingsOp(res, okText) {
    if (res.status === 200 || res.status === 201) {
      setStatus(okText, false);
      return loadSettings();
    }
    if (res.status === 202) { setStatus("Settings change still processing (see operator log)", false); return null; }
    var b = res.body || {};
    if (res.status === 400 && b.validation) {
      renderSettingsIssues(b.validation, b.validation.errors.filter(function (i) {
        return ["type", "range", "choice", "unknown_key"].indexOf(i.rule) >= 0;
      }));
    }
    setStatus("Settings rejected: " + failText(res), true);
    return null;
  }

  function initSettings() {
    document.getElementById("settings-form").addEventListener("submit", function (ev) {
      ev.preventDefault();
      if (!settingsDoc) { return; }
      var changes = {}, local = [];
      settingsDoc.schema.forEach(function (s) {
        var r = readField(s);
        if (!r.ok) { local.push({ rule: "type", keys: [s.key], message: r.msg }); return; }
        if (r.v !== settingsDoc.values[s.key]) { changes[s.key] = r.v; }
      });
      if (local.length) {
        renderSettingsIssues(settingsDoc.validation, local);
        setStatus("Fix the highlighted settings", true);
        return;
      }
      if (!Object.keys(changes).length) { setStatus("No settings changed", false); return; }
      post("/api/settings", { values: changes }).then(function (res) { afterSettingsOp(res, "Settings applied"); })
        .catch(function () { setStatus("Settings update failed (GCS not responding)", true); });
    });
    document.getElementById("btn-preset-load").addEventListener("click", function () {
      var name = document.getElementById("preset-select").value;
      if (!name) { return; }
      post("/api/settings/preset/load", { name: name })
        .then(function (res) { afterSettingsOp(res, "Preset " + name + " loaded"); })
        .catch(function () { setStatus("Preset load failed (GCS not responding)", true); });
    });
    document.getElementById("btn-preset-save").addEventListener("click", function () {
      var name = document.getElementById("preset-name").value.trim();
      if (!/^[A-Za-z0-9_-]{1,40}$/.test(name)) {
        setStatus("Preset name: 1-40 letters, digits, _ or -", true);
        return;
      }
      post("/api/settings/preset/save", { name: name })
        .then(function (res) { afterSettingsOp(res, "Preset " + name + " saved"); })
        .catch(function () { setStatus("Preset save failed (GCS not responding)", true); });
    });
  }

  var lastAllowedSettings = false;

  function applySettingsEditable(allowed) {
    lastAllowedSettings = allowed;
    var locked = settingsDoc ? settingsDoc.locked : false;
    var editable = allowed && !locked;
    document.getElementById("settings-lock").textContent = locked ?
      "Settings locked for this mission." :
      (editable ? "Editable until Start." : "Not editable in the current mission state.");
    if (editable === settingsEditable) { return; }
    settingsEditable = editable;
    document.querySelectorAll("#settings-form input, #settings-form select, #settings-form button, " +
      ".presets input, .presets select, .presets button").forEach(function (e) { e.disabled = !editable; });
  }

  function updateSettingsState(state) {
    var m = state.mission;
    if (lastLocked !== null && m.settings_locked !== lastLocked) { loadSettings(); }
    lastLocked = m.settings_locked;
    if (settingsDoc) { settingsDoc.locked = m.settings_locked; }
    applySettingsEditable((m.allowed_actions || []).indexOf("settings") >= 0);
  }

  function droneIcon(d) {
    var stale = d.link && d.link.stale;
    var heading = (d.pos && d.pos.heading_deg) || 0;
    var wrap = el("div");
    var arrow = el("div", "drone-arrow");
    arrow.style.background = d.color;
    arrow.style.transform = "rotate(" + heading + "deg)";
    wrap.appendChild(arrow);
    wrap.appendChild(el("span", "drone-label", d.name));
    return L.divIcon({
      className: "drone-icon" + (stale ? " stale" : ""),
      html: wrap.innerHTML,
      iconSize: [22, 22],
      iconAnchor: [11, 11]
    });
  }

  function updateMap(drones) {
    drones.forEach(function (d) {
      var p = d.pos || {};
      if (p.lat === null || p.lat === undefined) { return; }
      var ll = [p.lat, p.lon];
      if (!markers[d.id]) {
        markers[d.id] = L.marker(ll, { icon: droneIcon(d), keyboard: false, title: d.name }).addTo(map);
        trails[d.id] = L.polyline([], { color: d.color, weight: 2, opacity: 0.8 }).addTo(map);
      } else {
        markers[d.id].setLatLng(ll);
        markers[d.id].setIcon(droneIcon(d));
      }
      trails[d.id].setLatLngs((d.trail || []).concat([ll]));
      if (!centred) { map.setView(ll, FIELD_ZOOM); centred = true; }
    });
  }

  // ------------------------------------------------------------------ fleet cards
  function linkClass(link) {
    if (link.status === "ok") { return "ok"; }
    if (link.status === "stale") { return "stale"; }
    return "bad";
  }

  function linkText(link) {
    var t = link.status.toUpperCase().replace("_", " ");
    if (link.age_s !== null && link.age_s !== undefined) { t += " " + link.age_s.toFixed(1) + " s"; }
    return t;
  }

  function addField(dl, label, value) {
    dl.appendChild(el("dt", null, label));
    dl.appendChild(el("dd", null, value));
  }

  function card(d) {
    var c = el("article", "card" + (d.link.stale ? " stale" : ""));
    c.style.borderLeftColor = d.color;
    c.setAttribute("aria-label", d.name + " status");
    var h = el("header");
    h.appendChild(el("span", "name", d.name));
    h.appendChild(el("span", "role", d.role + " / sysid " + d.sysid));
    h.appendChild(el("span", "link-badge " + linkClass(d.link), "LINK " + linkText(d.link)));
    c.appendChild(h);
    var badges = el("div", "fleet-status");
    var health = d.health === "ok" ? "pass" : (d.health === "stale" ? "warn" : "fail");
    badges.appendChild(el("strong", "check-status " + health, "Health " + d.health.toUpperCase()));
    if (d.phase) { badges.appendChild(el("strong", "check-status", d.phase)); }
    if (d.hold) { badges.appendChild(el("strong", "check-status warn", "HOLD · " + d.hold)); }
    c.appendChild(badges);
    var dl = el("dl");
    addField(dl, "Mode", d.mode || "-");
    addField(dl, "Armed", d.armed ? "ARMED" : "disarmed");
    addField(dl, "Battery", d.battery.pct === null ? "-" : d.battery.pct + "% " + fmt(d.battery.volt, 1, " V"));
    addField(dl, "GPS", "fix " + fmt(d.gps.fix, 0) + ", " + fmt(d.gps.sats, 0) + " sats, hdop " + fmt(d.gps.hdop, 1));
    addField(dl, "Alt", fmt(d.pos.alt_rel_m, 1, " m"));
    addField(dl, "Speed", fmt(d.pos.groundspeed_mps, 1, " m/s"));
    addField(dl, "Heading", fmt(d.pos.heading_deg, 0, "\u00b0"));
    addField(dl, "Port", d.link.connection);
    if (d.role === "scout") {
      addField(dl, "Companion", d.link.companion_status || "none");
    } else {
      addField(dl, "Kits", d.kits.left + "/" + d.kits.total);
    }
    addField(dl, "FW", d.fw || "-");
    c.appendChild(dl);
    if (d.warnings && d.warnings.length) {
      var ul = el("ul");
      d.warnings.forEach(function (w) { ul.appendChild(el("li", null, w)); });
      c.appendChild(ul);
    }
    return c;
  }

  function updateFleet(drones) {
    var box = document.getElementById("fleet");
    var frag = document.createDocumentFragment();
    drones.forEach(function (d) { frag.appendChild(card(d)); });
    box.replaceChildren(frag);
  }

  // ------------------------------------------------------------------ warnings / mission bar / log
  function updateWarnings(state) {
    var ul = document.getElementById("warnings");
    var items = [];
    (state.warnings || []).forEach(function (w) { items.push(w); });
    var frag = document.createDocumentFragment();
    if (!items.length) {
      frag.appendChild(el("li", "none", "none"));
    } else {
      items.forEach(function (w) { frag.appendChild(el("li", null, w)); });
    }
    var text = items.join("|");
    if (ul.getAttribute("data-text") !== text) {      // only touch the live region when content changes
      ul.setAttribute("data-text", text);
      ul.replaceChildren(frag);
    }
  }

  var refresh = document.getElementById("btn-diagnostics");
  var diagnosticError = document.getElementById("diagnostic-error");
  var diagnosticBusy = false;
  var diagnosticLabels = { pass: "PASS", warn: "WARNING", fail: "FAIL", pending: "PENDING" };

  refresh.addEventListener("click", function () {
    diagnosticBusy = true;
    refresh.disabled = true;
    refresh.textContent = "Checking…";
    diagnosticError.textContent = "";
    post("/api/preflight/diagnostics", {}).then(function (res) {
      if (res.status === 202) {
        setStatus("Diagnostics queued. See the operator log.", false);
      } else if (res.status !== 200 || !res.body.diagnostics) {
        diagnosticError.textContent = failText(res);
      }
    }).catch(function () {
      diagnosticError.textContent = "Refresh failed. Check the GCS connection.";
    }).finally(function () {
      diagnosticBusy = false;
      refresh.textContent = "Refresh diagnostics";
    });
  });

  function badge(status) {
    return el("strong", "check-status " + status, diagnosticLabels[status]);
  }

  var placement = document.getElementById("placement");
  var savingPlacement = false;
  placement.addEventListener("change", function () {
    savingPlacement = true;
    placement.disabled = true;
    diagnosticError.textContent = "";
    post("/api/preflight/placement", { run_id: placement.dataset.run, confirmed: placement.checked })
      .then(function (res) {
        if (res.status === 202) { setStatus("Placement check queued.", false); }
        else if (res.status !== 200) { diagnosticError.textContent = failText(res); }
      }).catch(function () {
        diagnosticError.textContent = "Could not save the placement check.";
      }).finally(function () { savingPlacement = false; });
  });

  function updatePlacement(pad) {
    var status = document.getElementById("placement-status");
    placement.disabled = !pad.run_id || savingPlacement || diagnosticBusy;
    placement.dataset.run = pad.run_id || "";
    if (!savingPlacement) { placement.checked = !!pad.confirmed; }
    status.textContent = pad.confirmed ? "CONFIRMED" : "PENDING";
    status.className = "check-status" + (pad.confirmed ? " pass" : "");
    var sources = { estimated: "Center estimated from homes", fixed: "Configured center", unknown: "Center unavailable" };
    document.getElementById("pad-reference").textContent = pad.run_id
      ? pad.side_ft + " × " + pad.side_ft + " ft · " + sources[pad.source] + " · " + pad.bearing + "°"
      : "Refresh diagnostics to check placement.";
  }

  function updateDiagnostics(state) {
    var report = state.diagnostics || { status: "pending", counts: {} };
    updatePlacement(report.placement || {});
    var loaded = ["LOADED", "READY"].indexOf(state.mission.state) >= 0;
    var prepared = state.mission.state === "PREPARING" ||
      (!placement.dataset.run && state.drones.some(function (d) { return d.checklist.length; }));
    document.getElementById("checklist-h").textContent = prepared ? "Preparation checklist" : "Preflight diagnostics";
    if (!loaded) { placement.disabled = true; }
    refresh.disabled = diagnosticBusy || !loaded;
    var summary = document.getElementById("diagnostic-summary");
    var counts = report.counts;
    var text = loaded ? "Refresh to check this configuration." :
      (state.mission.state === "PREPARING" ? "Preparing the fleet…" : "Load a mission to begin.");
    if (Object.keys(counts).length) {
      text = (prepared ? "Prepare" : "Telemetry") + " · " + (counts.pass || 0) + " passed · " + (counts.warn || 0)
        + (counts.warn === 1 ? " warning · " : " warnings · ") + (counts.fail || 0) + " failed";
    }
    if (summary.textContent !== diagnosticLabels[report.status] + text) {
      summary.replaceChildren(badge(report.status), el("span", null, text));
    }
    var panel = document.getElementById("checklists");
    state.drones.forEach(function (d, index) {
      var items = d.checklist || [];
      var status = ["fail", "pending", "warn", "pass"].find(function (key) {
        return items.some(function (i) { return i.status === key; });
      }) || "pending";
      var group = panel.children[index];
      if (!group) {
        group = el("details", "check-group");
        group.append(el("summary"), el("ul"));
        panel.appendChild(group);
      }
      var key = items.length ? JSON.stringify(items) : text;
      if (group.dataset.key === key) { return; }
      group.dataset.key = key;
      var heading = group.firstChild;
      heading.replaceChildren(el("span", null, d.name), badge(status));
      var rows = items.map(function (i) {
        var row = el("li");
        row.append(el("span", null, i.label), badge(i.status));
        if (i.detail) { row.appendChild(el("small", "muted", i.detail)); }
        return row;
      });
      if (!items.length) { rows.push(el("li", "muted", text)); }
      group.lastChild.replaceChildren(...rows);
      if (!items.length) { group.open = false; }
    });
  }

  function updateMission(m) {
    if (m.state !== missionState) { cancelConfirmation(); }
    missionState = m.state;
    document.getElementById("mission-state").textContent = m.state;
    document.getElementById("mission-countdown").textContent = m.countdown_s == null ? "" : Math.ceil(m.countdown_s) + " s";
    document.getElementById("mission-elapsed").textContent = mmss(m.elapsed_s);
    document.getElementById("mission-limit").textContent = mmss(m.time_limit_s);
    var f = m.file || {};
    document.getElementById("mission-file").textContent = f.name ? f.name : "none loaded";
    document.getElementById("mission-area").textContent = f.area_m2 == null ? "" : " · " + fmt(f.area_m2 / 10000, 2, " ha");
    var allowed = m.allowed_actions || [];
    ["load", "prepare", "start", "recall", "abort"].forEach(function (action) {
      var button = document.getElementById("btn-" + action);
      button.disabled = pending.has(action) || !allowed.includes(action);
      if (button.disabled && confirmation && confirmation.button === button) { cancelConfirmation(); }
    });
  }

  function updateEvents(state) {
    function render(id, rows) {
      var ul = document.getElementById(id);
      var key = JSON.stringify(rows);
      if (ul.dataset.key === key) { return; }
      ul.dataset.key = key;
      ul.replaceChildren(...rows.reverse().map(function (r) { return el("li", null, r); }));
    }
    render("operator-log", state.operator_log.map(function (e) {
      return e.t_wall + " " + e.action + (e.ok ? " · " : " rejected · ") + e.message;
    }));
    render("events", state.events.map(function (e) {
      return e.t_wall + " " + e.level + " " + e.source + " · " + e.message;
    }));
  }

  function setGcsLink(ok, text) {
    if (gcsOk === ok) { return; }
    gcsOk = ok;
    var e = document.getElementById("gcs-link");
    e.textContent = text;
    e.className = "gcs-link" + (ok ? "" : " bad");
  }

  // ------------------------------------------------------------------ polling
  function poll() {
    var request = new AbortController();
    var deadline = setTimeout(function () { request.abort(); }, 3000);
    fetch("/api/state", { cache: "no-store", signal: request.signal })
      .then(function (r) { if (!r.ok) { throw new Error("HTTP " + r.status); } return r.json(); })
      .then(function (state) {
        setGcsLink(true, "GCS connected");
        updateMission(state.mission);
        updateDiagnostics(state);
        updateWarnings(state);
        updateFleet(state.drones);
        drawPlan(state.plan, state.diagnostics && state.diagnostics.placement && state.diagnostics.placement.corners);
        renderPlanSummary(state);
        updateMap(state.drones);
        updateSeparation(state);
        updateEvents(state);
        updateSettingsState(state);
      })
      .catch(function () {
        cancelConfirmation();
        document.querySelectorAll(".mission-actions button").forEach(function (b) { b.disabled = true; });
        applySettingsEditable(false);
        refresh.disabled = true;
        updatePlacement({});
        document.getElementById("diagnostic-summary").replaceChildren(badge("pending"), "GCS unavailable");
        document.getElementById("checklists").replaceChildren();
        setGcsLink(false, "GCS SERVER NOT RESPONDING");
      })
      .finally(function () {
        clearTimeout(deadline);
        setTimeout(poll, POLL_MS);
      });
  }

  fetch("/api/tiles/info", { cache: "no-store" })
    .then(function (r) { return r.ok ? r.json() : null; })
    .catch(function () { return null; })
    .then(function (info) {
      initMap(info);
      initMissionActions();
      initLoad();
      initSettings();
      loadSettings();
      poll();
    });
})();
