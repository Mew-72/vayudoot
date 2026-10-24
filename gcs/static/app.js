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
  function initMap(info) {
    map = L.map("map", { zoomControl: true, attributionControl: true }).setView([0, 0], 2);
    map.attributionControl.setPrefix("Leaflet");
    var nativeMax = (info && info.max_zoom !== null && info.max_zoom !== undefined) ? info.max_zoom : 21;
    L.tileLayer("/tiles/{z}/{x}/{y}", {
      maxNativeZoom: nativeMax,
      maxZoom: 21,
      attribution: escapeHtml((info && info.attribution) || "")
    }).addTo(map);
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
      if (!centred) { map.setView(ll, 18); centred = true; }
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

  function updateMission(m) {
    document.getElementById("mission-state").textContent = m.state;
    document.getElementById("mission-elapsed").textContent = mmss(m.elapsed_s);
    var f = m.file || {};
    document.getElementById("mission-file").textContent = f.name ? f.name : "none loaded";
    var allowed = m.allowed_actions || [];
    [["btn-load", "load"], ["btn-prepare", "prepare"], ["btn-start", "start"], ["btn-recall", "recall"],
     ["btn-abort", "abort"]].forEach(function (pair) {
      document.getElementById(pair[0]).disabled = allowed.indexOf(pair[1]) < 0;
    });
  }

  function updateEvents(state) {
    var ul = document.getElementById("events");
    var rows = [];
    (state.operator_log || []).forEach(function (e) { rows.push(e.t_wall + " " + e.action + ": " + e.message); });
    (state.events || []).forEach(function (e) { rows.push(e.t_wall + " " + e.level + " " + e.source + ": " + e.message); });
    rows = rows.slice(-50);
    var text = rows.join("|");
    if (ul.getAttribute("data-text") === text) { return; }
    ul.setAttribute("data-text", text);
    var frag = document.createDocumentFragment();
    rows.forEach(function (r) { frag.appendChild(el("li", null, r)); });
    ul.replaceChildren(frag);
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
    fetch("/api/state", { cache: "no-store" })
      .then(function (r) { if (!r.ok) { throw new Error("HTTP " + r.status); } return r.json(); })
      .then(function (state) {
        setGcsLink(true, "GCS connected");
        updateMission(state.mission);
        updateWarnings(state);
        updateFleet(state.drones);
        updateMap(state.drones);
        updateEvents(state);
      })
      .catch(function () { setGcsLink(false, "GCS SERVER NOT RESPONDING"); })
      .then(function () { setTimeout(poll, POLL_MS); });
  }

  fetch("/api/tiles/info", { cache: "no-store" })
    .then(function (r) { return r.json(); })
    .catch(function () { return null; })
    .then(function (info) { initMap(info); poll(); });
})();
