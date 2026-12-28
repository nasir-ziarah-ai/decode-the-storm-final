/* Cinematic presentation layer for the Decode the Storm replay viewer.
 *
 * Purely cosmetic: it re-draws the stock viewer's map canvas through a post-processing chain.
 * It never touches replay data, scores, labels or playback. Press G to switch it off and on.
 *
 * One art direction at a time: "command center" (cool navy and cyan, the default) or "golden hour" (K switches).
 *   style     miniature diorama; optional tilt-shift depth of field for beauty shots (T)
 *   lighting  golden-hour directional light, emissive bloom, corner vignette
 *   post      ACES filmic tone curve, fine film grain
 *
 * Engineering rules followed here:
 *   - one requestAnimationFrame loop, grain stepped on a clamped, frame-rate independent clock
 *   - offscreen canvases, gradients and grain tiles are created once and reused
 *   - no per-frame allocations in the draw path
 *   - every look parameter lives in CINEMATIC.params and can be set from the URL
 *     (for example  cinematic.html?replay=final_04.json&bloom=0.3&grain=0.04&dof=0)
 */
(function () {
  "use strict";

  var params = {
    enabled: 1,
    clean: 1,         // declutter: waiting orders shrink to small markers, sector grid hidden (C toggles)
    exposure: 1.00,   // pre-exposure fed into the ACES curve
    aces: 1,          // ACES filmic tone curve on/off
    bloom: 0.16,      // strength of the emissive bloom (screen blend)
    bloomBlur: 7,     // px, measured on the quarter-size bloom buffer
    light: 0.30,      // golden-hour directional light strength (soft-light blend)
    vignette: 0.28,   // corner darkening
    dof: 0,           // tilt-shift depth of field; off by default so map text stays sharp (T toggles)
    dofBlur: 2.2,     // px, measured on the half-size depth-of-field buffer
    dofBand: 0.22,    // share of the frame, top and bottom, that falls out of focus
    grain: 0.055,     // film grain opacity
    grainFps: 12      // grain refresh rate, independent of display frame rate
  };

  var qs = new URLSearchParams(window.location.search);
  Object.keys(params).forEach(function (k) {
    if (qs.has(k)) {
      var v = parseFloat(qs.get(k));
      if (isFinite(v)) params[k] = v;
    }
  });

  // look preset: "command" (cool navy and cyan, aerospace operations room) or "golden" (warm golden hour)
  var look = (qs.get("look") === "golden") ? "golden" : "command";

  var hasCtxFilter = (function () {
    var c = document.createElement("canvas").getContext("2d");
    return typeof c.filter === "string";
  })();

  // ---- ACES filmic tone curve as an SVG transfer table (runs on the GPU as a CSS filter) ----
  function acesFit(x) {
    // Narkowicz fit of the ACES filmic curve
    var y = (x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14);
    return y < 0 ? 0 : (y > 1 ? 1 : y);
  }
  function buildAcesFilter() {
    var steps = 32, vals = [];
    for (var i = 0; i <= steps; i++) {
      // work in approximately linear light, then return to display gamma
      var lin = Math.pow(i / steps, 2.2) * params.exposure * 1.9;
      vals.push(Math.pow(acesFit(lin), 1 / 2.2).toFixed(4));
    }
    var table = vals.join(" ");
    var ns = "http://www.w3.org/2000/svg";
    var svg = document.createElementNS(ns, "svg");
    svg.setAttribute("width", "0");
    svg.setAttribute("height", "0");
    svg.style.position = "absolute";
    svg.setAttribute("aria-hidden", "true");
    var filter = document.createElementNS(ns, "filter");
    filter.setAttribute("id", "cine-aces");
    filter.setAttribute("color-interpolation-filters", "sRGB");
    var ct = document.createElementNS(ns, "feComponentTransfer");
    ["feFuncR", "feFuncG", "feFuncB"].forEach(function (n) {
      var f = document.createElementNS(ns, n);
      f.setAttribute("type", "table");
      f.setAttribute("tableValues", table);
      ct.appendChild(f);
    });
    filter.appendChild(ct);
    svg.appendChild(filter);
    document.body.appendChild(svg);
  }

  // ---- film grain tiles, generated once and pooled ----
  var GRAIN_SIZE = 160, GRAIN_TILES = 6;
  var grainTiles = [];
  function buildGrain() {
    var seed = 1337;
    function rnd() { // small deterministic generator so the look is repeatable
      seed = (seed * 1664525 + 1013904223) >>> 0;
      return seed / 4294967296;
    }
    for (var t = 0; t < GRAIN_TILES; t++) {
      var c = document.createElement("canvas");
      c.width = GRAIN_SIZE;
      c.height = GRAIN_SIZE;
      var g = c.getContext("2d");
      var img = g.createImageData(GRAIN_SIZE, GRAIN_SIZE);
      for (var i = 0; i < img.data.length; i += 4) {
        // triangular noise around mid grey reads as fine grain under an overlay blend
        var v = 128 + (rnd() + rnd() - 1) * 110;
        img.data[i] = img.data[i + 1] = img.data[i + 2] = v;
        img.data[i + 3] = 255;
      }
      g.putImageData(img, 0, 0);
      grainTiles.push(c);
    }
  }

  // ---- one layer per map canvas (slot A and slot B in Compare Mode) ----
  function Layer(src) {
    this.src = src;
    this.out = document.createElement("canvas");
    this.out.className = "cine-layer";
    this.out.setAttribute("aria-hidden", "true");
    this.ctx = this.out.getContext("2d");
    this.bloom = document.createElement("canvas");
    this.bctx = this.bloom.getContext("2d");
    this.dof = document.createElement("canvas");
    this.dctx = this.dof.getContext("2d");
    this.w = 0;
    this.h = 0;
    this.light = null;
    this.vig = null;
    this.mask = null;
    this.patterns = [];
    src.parentNode.insertBefore(this.out, src.nextSibling);
  }

  Layer.prototype.resize = function (w, h) {
    this.w = w;
    this.h = h;
    this.out.width = w;
    this.out.height = h;
    this.bloom.width = Math.max(1, w >> 2);
    this.bloom.height = Math.max(1, h >> 2);
    this.dof.width = Math.max(1, w >> 1);
    this.dof.height = Math.max(1, h >> 1);
    var c = this.ctx;

    // golden-hour key light from the upper left, cool fill in the lower right
    var lg = c.createLinearGradient(0, 0, w, h);
    if (look === "golden") {
      lg.addColorStop(0.0, "rgba(255,196,120,1)");
      lg.addColorStop(0.45, "rgba(255,226,190,0.55)");
      lg.addColorStop(0.75, "rgba(128,128,128,0)");
      lg.addColorStop(1.0, "rgba(52,70,120,0.85)");
    } else {
      lg.addColorStop(0.0, "rgba(150,215,255,0.9)");
      lg.addColorStop(0.45, "rgba(170,200,225,0.35)");
      lg.addColorStop(0.75, "rgba(128,128,128,0)");
      lg.addColorStop(1.0, "rgba(14,26,58,0.95)");
    }
    this.light = lg;

    // vignette: neutral in the centre, warm-dark at the corners (multiply blend)
    var r = Math.sqrt(w * w + h * h) * 0.5;
    var vg = c.createRadialGradient(w * 0.5, h * 0.5, r * 0.58, w * 0.5, h * 0.5, r);
    vg.addColorStop(0, "rgb(255,255,255)");
    vg.addColorStop(1, look === "golden" ? "rgb(96,78,70)" : "rgb(58,72,104)");
    this.vig = vg;

    // tilt-shift focus mask on the half-size buffer: opaque at top and bottom, clear in the middle
    var dh = this.dof.height;
    var band = Math.min(0.45, Math.max(0.05, params.dofBand));
    var mg = this.dctx.createLinearGradient(0, 0, 0, dh);
    mg.addColorStop(0, "rgba(0,0,0,1)");
    mg.addColorStop(band, "rgba(0,0,0,0)");
    mg.addColorStop(1 - band, "rgba(0,0,0,0)");
    mg.addColorStop(1, "rgba(0,0,0,1)");
    this.mask = mg;

    this.patterns.length = 0;
    for (var i = 0; i < grainTiles.length; i++) {
      this.patterns.push(c.createPattern(grainTiles[i], "repeat"));
    }
  };

  Layer.prototype.draw = function (grainIndex, gx, gy) {
    var src = this.src;
    var w = src.width, h = src.height;
    var visible = w > 0 && h > 0 && src.offsetParent !== null;
    if (!visible) {
      if (this.out.style.display !== "none") this.out.style.display = "none";
      return;
    }
    if (this.out.style.display === "none") this.out.style.display = "";
    if (w !== this.w || h !== this.h) this.resize(w, h);

    var c = this.ctx;
    c.setTransform(1, 0, 0, 1, 0, 0);
    c.globalAlpha = 1;
    c.globalCompositeOperation = "source-over";
    c.imageSmoothingEnabled = false;
    c.drawImage(src, 0, 0);

    // 1. tilt-shift depth of field: soften the top and bottom bands only
    if (params.dof > 0 && hasCtxFilter) {
      var d = this.dctx;
      d.setTransform(1, 0, 0, 1, 0, 0);
      d.globalCompositeOperation = "source-over";
      d.clearRect(0, 0, this.dof.width, this.dof.height);
      d.filter = "blur(" + params.dofBlur + "px)";
      d.imageSmoothingEnabled = true;
      d.drawImage(src, 0, 0, this.dof.width, this.dof.height);
      d.filter = "none";
      d.globalCompositeOperation = "destination-in";
      d.fillStyle = this.mask;
      d.fillRect(0, 0, this.dof.width, this.dof.height);
      c.imageSmoothingEnabled = true;
      c.drawImage(this.dof, 0, 0, w, h);
    }

    // 2. emissive bloom: isolate bright pixels on a quarter-size buffer, blur, add back
    if (params.bloom > 0 && hasCtxFilter) {
      var b = this.bctx;
      b.setTransform(1, 0, 0, 1, 0, 0);
      b.globalCompositeOperation = "copy";
      b.filter = "brightness(0.62) contrast(2.4) saturate(1.25) blur(" + params.bloomBlur + "px)";
      b.imageSmoothingEnabled = true;
      b.drawImage(src, 0, 0, this.bloom.width, this.bloom.height);
      b.filter = "none";
      c.globalCompositeOperation = "screen";
      c.globalAlpha = params.bloom;
      c.imageSmoothingEnabled = true;
      c.drawImage(this.bloom, 0, 0, w, h);
      c.globalAlpha = 1;
    }

    // 3. golden-hour directional light
    if (params.light > 0) {
      c.globalCompositeOperation = "soft-light";
      c.globalAlpha = params.light;
      c.fillStyle = this.light;
      c.fillRect(0, 0, w, h);
      c.globalAlpha = 1;
    }

    // 4. vignette
    if (params.vignette > 0) {
      c.globalCompositeOperation = "multiply";
      c.globalAlpha = params.vignette;
      c.fillStyle = this.vig;
      c.fillRect(0, 0, w, h);
      c.globalAlpha = 1;
    }

    // 5. film grain
    if (params.grain > 0 && this.patterns.length) {
      c.globalCompositeOperation = "overlay";
      c.globalAlpha = params.grain;
      c.fillStyle = this.patterns[grainIndex % this.patterns.length];
      c.translate(gx, gy);
      c.fillRect(-gx, -gy, w, h);
      c.setTransform(1, 0, 0, 1, 0, 0);
      c.globalAlpha = 1;
    }
    c.globalCompositeOperation = "source-over";
  };

  // ---- page wiring ----
  var layers = [];
  var badge = null;
  var badgeTimer = 0;

  function showBadge(text) {
    if (!badge) return;
    badge.textContent = text;
    badge.classList.add("show");
    window.clearTimeout(badgeTimer);
    badgeTimer = window.setTimeout(function () { badge.classList.remove("show"); }, 1800);
  }

  function applyEnabled() {
    var on = params.enabled > 0;
    for (var i = 0; i < layers.length; i++) {
      layers[i].out.style.visibility = on ? "visible" : "hidden";
    }
    document.documentElement.classList.toggle("cine-on", on);
  }

  function injectStyle() {
    var css =
      "canvas.cine-layer{position:absolute;inset:0;display:block;width:100%;height:100%;" +
      "pointer-events:none;image-rendering:auto;}" +
      "html.cine-aces canvas.cine-layer{filter:url(#cine-aces);}" +
      ".cine-badge{position:fixed;left:50%;bottom:18px;transform:translateX(-50%);z-index:9999;" +
      "padding:6px 12px;border-radius:999px;background:rgba(8,16,32,.82);color:#8fd8ff;" +
      "border:1px solid rgba(120,200,255,.28);" +
      "font:500 12px/1 ui-sans-serif,system-ui,sans-serif;letter-spacing:.04em;opacity:0;" +
      "transition:opacity .25s ease;pointer-events:none;}" +
      ".cine-badge.show{opacity:1;}";
    var st = document.createElement("style");
    st.textContent = css;
    document.head.appendChild(st);
  }

  var grainClock = 0, grainIndex = 0, gx = 0, gy = 0, lastTs = 0, gseed = 99;

  function frame(ts) {
    var dt = lastTs ? (ts - lastTs) / 1000 : 0;
    lastTs = ts;
    if (dt > 0.1) dt = 0.1; // clamp so a background tab does not jump the grain clock
    if (params.enabled > 0) {
      grainClock += dt;
      var step = 1 / Math.max(1, params.grainFps);
      if (grainClock >= step) {
        grainClock = grainClock % step;
        grainIndex = (grainIndex + 1) % GRAIN_TILES;
        gseed = (gseed * 1103515245 + 12345) >>> 0;
        gx = gseed % GRAIN_SIZE;
        gy = (gseed >>> 8) % GRAIN_SIZE;
      }
      for (var i = 0; i < layers.length; i++) layers[i].draw(grainIndex, gx, gy);
    }
    window.requestAnimationFrame(frame);
  }

  function start() {
    injectStyle();
    if (params.aces > 0) {
      buildAcesFilter();
      document.documentElement.classList.add("cine-aces");
    }
    buildGrain();
    var sources = document.querySelectorAll("canvas.radar-canvas");
    for (var i = 0; i < sources.length; i++) layers.push(new Layer(sources[i]));
    badge = document.createElement("div");
    badge.className = "cine-badge";
    document.body.appendChild(badge);
    applyEnabled();
    showBadge("Cinematic  \u00b7  G stock look  \u00b7  K colour look  \u00b7  C map detail  \u00b7  T tilt-shift");

    window.addEventListener("keydown", function (e) {
      if (e.ctrlKey || e.metaKey || e.altKey) return;
      var el = document.activeElement;
      var tag = el && el.tagName;
      if (tag === "TEXTAREA" || tag === "SELECT" || (tag === "INPUT" && el.type !== "range")) return;
      if (e.key === "g" || e.key === "G") {
        params.enabled = params.enabled > 0 ? 0 : 1;
        applyEnabled();
        showBadge(params.enabled > 0 ? "Cinematic grade on" : "Stock viewer");
      } else if (e.key === "c" || e.key === "C") {
        params.clean = params.clean > 0 ? 0 : 1;
        window.CINE_CLEAN = params.clean > 0;
        showBadge(params.clean > 0 ? "Clean map: waiting orders shown small" : "Full map detail");
      } else if (e.key === "k" || e.key === "K") {
        look = look === "golden" ? "command" : "golden";
        for (var li = 0; li < layers.length; li++) layers[li].w = 0; // rebuild gradients on the next frame
        document.documentElement.classList.toggle("cine-golden", look === "golden");
        showBadge(look === "golden" ? "Look: golden hour" : "Look: command center");
      } else if (e.key === "t" || e.key === "T") {
        params.dof = params.dof > 0 ? 0 : 1;
        showBadge(params.dof > 0 ? "Tilt-shift on (map edges soften)" : "Tilt-shift off");
      }
    });
    window.requestAnimationFrame(frame);
  }

  window.CINE_CLEAN = params.clean > 0;
  window.CINEMATIC = { params: params };
  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", start);
  } else {
    start();
  }
})();
