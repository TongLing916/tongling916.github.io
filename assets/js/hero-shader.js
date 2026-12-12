/* Hero background: domain-warped fbm in WebGL.
   - No dependencies, fragment shader only.
   - Degrades to the CSS gradient when WebGL is missing, the user prefers
     reduced motion, or the connection asks for data saving. */
(function () {
  "use strict";

  var canvas = document.querySelector("[data-shader]");
  if (!canvas) return;

  var reduceMotion = window.matchMedia("(prefers-reduced-motion: reduce)");
  var saveData = navigator.connection && navigator.connection.saveData;
  if (reduceMotion.matches || saveData) return;

  var gl = canvas.getContext("webgl", {
    antialias: false,
    alpha: false,
    depth: false,
    stencil: false,
    powerPreference: "low-power",
    preserveDrawingBuffer: false
  });
  if (!gl) return;

  var VERT = [
    "attribute vec2 a;",
    "void main(){ gl_Position = vec4(a, 0.0, 1.0); }"
  ].join("\n");

  var FRAG = [
    "precision mediump float;",
    "uniform vec2 u_res;",
    "uniform float u_time;",
    "uniform vec2 u_mouse;",
    "uniform vec3 u_bg;",
    "uniform vec3 u_a;",
    "uniform vec3 u_b;",
    "uniform vec3 u_c;",
    "",
    "float hash(vec2 p){",
    "  p = fract(p * vec2(123.34, 456.21));",
    "  p += dot(p, p + 45.32);",
    "  return fract(p.x * p.y);",
    "}",
    "float noise(vec2 p){",
    "  vec2 i = floor(p), f = fract(p);",
    "  vec2 u = f * f * (3.0 - 2.0 * f);",
    "  return mix(mix(hash(i), hash(i + vec2(1.0, 0.0)), u.x),",
    "             mix(hash(i + vec2(0.0, 1.0)), hash(i + vec2(1.0, 1.0)), u.x), u.y);",
    "}",
    "float fbm(vec2 p){",
    "  float v = 0.0, a = 0.5;",
    "  mat2 rot = mat2(0.8, 0.6, -0.6, 0.8);",
    "  for (int i = 0; i < 5; i++){",
    "    v += a * noise(p);",
    "    p = rot * p * 2.02;",
    "    a *= 0.5;",
    "  }",
    "  return v;",
    "}",
    "void main(){",
    "  vec2 p = (gl_FragCoord.xy - 0.5 * u_res) / min(u_res.x, u_res.y);",
    "  float t = u_time * 0.028;",
    "  vec2 q = vec2(fbm(p * 1.5 + t), fbm(p * 1.5 + vec2(5.2, 1.3) - t));",
    "  vec2 r = vec2(fbm(p * 2.1 + q * 1.7 + vec2(1.7, 9.2) + t * 0.8),",
    "                fbm(p * 2.1 + q * 1.7 + vec2(8.3, 2.8) - t * 0.6));",
    "  float f = fbm(p * 2.4 + r * 1.5);",
    "  vec3 col = mix(u_bg, u_a, smoothstep(0.12, 0.92, f) * 0.55);",
    "  col = mix(col, u_b, smoothstep(0.35, 1.0, length(r)) * 0.55);",
    "  col = mix(col, u_c, pow(smoothstep(0.62, 1.0, q.x), 2.0) * 0.30);",
    "  vec2 m = (u_mouse - 0.5) * vec2(u_res.x / u_res.y, 1.0);",
    "  float d = length(p - m);",
    "  col += u_a * 0.10 * exp(-d * d * 3.5);",
    "  col *= 1.0 - 0.30 * pow(min(length(p) * 0.8, 1.0), 2.0);",
    "  gl_FragColor = vec4(col, 1.0);",
    "}"
  ].join("\n");

  function compile(type, source) {
    var shader = gl.createShader(type);
    gl.shaderSource(shader, source);
    gl.compileShader(shader);
    if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) {
      gl.deleteShader(shader);
      return null;
    }
    return shader;
  }

  var vs = compile(gl.VERTEX_SHADER, VERT);
  var fs = compile(gl.FRAGMENT_SHADER, FRAG);
  if (!vs || !fs) return;

  var program = gl.createProgram();
  gl.attachShader(program, vs);
  gl.attachShader(program, fs);
  gl.linkProgram(program);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) return;
  gl.useProgram(program);

  var buffer = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([-1, -1, 3, -1, -1, 3]), gl.STATIC_DRAW);
  var aLoc = gl.getAttribLocation(program, "a");
  gl.enableVertexAttribArray(aLoc);
  gl.vertexAttribPointer(aLoc, 2, gl.FLOAT, false, 0, 0);

  var uRes = gl.getUniformLocation(program, "u_res");
  var uTime = gl.getUniformLocation(program, "u_time");
  var uMouse = gl.getUniformLocation(program, "u_mouse");
  var uBg = gl.getUniformLocation(program, "u_bg");
  var uA = gl.getUniformLocation(program, "u_a");
  var uB = gl.getUniformLocation(program, "u_b");
  var uC = gl.getUniformLocation(program, "u_c");

  var mouse = [0.5, 0.62];
  var target = [0.5, 0.62];
  var start = performance.now();
  var visible = true;
  var running = false;
  var raf = 0;
  var frameSkip = 0;

  function readVar(name, fallback) {
    var value = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
    return value || fallback;
  }

  function hexToRgb(hex) {
    var h = hex.replace("#", "");
    if (h.length === 3) h = h.split("").map(function (c) { return c + c; }).join("");
    var n = parseInt(h, 16);
    return [((n >> 16) & 255) / 255, ((n >> 8) & 255) / 255, (n & 255) / 255];
  }

  function palette() {
    var dark = document.documentElement.getAttribute("data-theme") !== "light";
    return {
      bg: hexToRgb(readVar("--hero-bg", dark ? "#05070f" : "#eef2f8")),
      a: hexToRgb(readVar("--hero-a", dark ? "#22d3ee" : "#0e7f99")),
      b: hexToRgb(readVar("--hero-b", dark ? "#8b5cf6" : "#6d28d9")),
      c: hexToRgb(readVar("--hero-c", dark ? "#34d399" : "#0f766e"))
    };
  }

  var colors = palette();

  function resize() {
    var dpr = Math.min(window.devicePixelRatio || 1, 1.5);
    var scale = window.innerWidth < 640 ? 0.62 : 0.78;
    var w = Math.max(1, Math.round(canvas.clientWidth * dpr * scale));
    var h = Math.max(1, Math.round(canvas.clientHeight * dpr * scale));
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    gl.viewport(0, 0, canvas.width, canvas.height);
  }

  function draw(now) {
    if (!visible || document.hidden) {
      running = false;
      return;
    }
    raf = requestAnimationFrame(draw);
    frameSkip = (frameSkip + 1) % 2;
    if (frameSkip) return; /* ~30fps */

    mouse[0] += (target[0] - mouse[0]) * 0.06;
    mouse[1] += (target[1] - mouse[1]) * 0.06;

    gl.uniform2f(uRes, canvas.width, canvas.height);
    gl.uniform1f(uTime, (now - start) / 1000);
    gl.uniform2f(uMouse, mouse[0], mouse[1]);
    gl.uniform3fv(uBg, colors.bg);
    gl.uniform3fv(uA, colors.a);
    gl.uniform3fv(uB, colors.b);
    gl.uniform3fv(uC, colors.c);
    gl.drawArrays(gl.TRIANGLES, 0, 3);
  }

  function loop() {
    if (running) return;
    running = true;
    raf = requestAnimationFrame(draw);
  }

  window.addEventListener("resize", function () {
    resize();
    if (!running) loop();
  }, { passive: true });

  window.addEventListener("pointermove", function (e) {
    var rect = canvas.getBoundingClientRect();
    target[0] = (e.clientX - rect.left) / Math.max(rect.width, 1);
    target[1] = 1 - (e.clientY - rect.top) / Math.max(rect.height, 1);
  }, { passive: true });

  document.addEventListener("visibilitychange", function () {
    if (!document.hidden) loop();
  });

  if ("IntersectionObserver" in window) {
    new IntersectionObserver(function (entries) {
      visible = entries[0].isIntersecting;
      if (visible) loop();
    }, { threshold: 0 }).observe(canvas);
  }

  if (window.matchMedia("(prefers-color-scheme: light)").matches || document.documentElement.getAttribute("data-theme") === "light") {
    colors = palette();
  }

  document.addEventListener("themechange", function () {
    colors = palette();
    if (!running) loop();
  });

  reduceMotion.addEventListener("change", function (e) {
    if (e.matches) {
      cancelAnimationFrame(raf);
      running = false;
      canvas.style.display = "none";
    } else {
      canvas.style.display = "";
      loop();
    }
  });

  resize();
  loop();
})();