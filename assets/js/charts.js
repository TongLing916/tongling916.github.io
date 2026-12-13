/* Interactive charts for rich/HTML posts.
 *
 * Markup:
 *   <div class="rich-chart" data-chart data-chart-src="/assets/data/x.json">
 *     <div class="rich-chart__bar">... <button data-chart-reset>...</button></div>
 *     <div class="rich-chart__canvas"></div>
 *     <p class="rich-chart__status" data-chart-status>加载中…</p>
 *   </div>
 *
 * The JSON payload is produced by scripts/build_gold_chart_data.py (line
 * charts) or written by hand for bar charts. ECharts is loaded only on pages
 * with `charts: true` in the front matter.
 */
(function () {
  "use strict";

  if (typeof window.echarts === "undefined") return;

  var chartItems = [];
  var payloadCache = new Map();

  var DARK_PALETTE = [
    "#22d3ee", "#8b5cf6", "#34d399", "#fbbf24", "#f87171", "#60a5fa",
    "#c084fc", "#2dd4bf", "#f59e0b", "#fb7185", "#38bdf8", "#a3e635",
    "#f97316", "#e879f9", "#94a3b8", "#facc15"
  ];
  var LIGHT_PALETTE = [
    "#0c7488", "#5b21b6", "#067a5b", "#b45309", "#b91c1c", "#1d4ed8",
    "#7e22ce", "#0f766e", "#c2410c", "#be123c", "#0369a1", "#4d7c0f",
    "#9a3412", "#a21caf", "#475569", "#a16207"
  ];

  function css(name, fallback) {
    var value = getComputedStyle(document.documentElement).getPropertyValue(name);
    value = (value || "").trim();
    return value || fallback || "";
  }

  function isDark() {
    return document.documentElement.getAttribute("data-theme") === "dark";
  }

  function palette() {
    return isDark() ? DARK_PALETTE : LIGHT_PALETTE;
  }

  function rgba(hex, alpha) {
    var h = String(hex || "").replace("#", "");
    if (h.length === 3) h = h[0] + h[0] + h[1] + h[1] + h[2] + h[2];
    if (h.length !== 6) return "rgba(34, 211, 238, " + alpha + ")";
    var n = parseInt(h, 16);
    return "rgba(" + ((n >> 16) & 255) + ", " + ((n >> 8) & 255) + ", " + (n & 255) + ", " + alpha + ")";
  }

  function tokens() {
    return {
      text: css("--text", isDark() ? "#e8eef8" : "#0a1220"),
      text2: css("--text-2", isDark() ? "#aab8cd" : "#35435a"),
      muted: css("--muted", isDark() ? "#7d8ca6" : "#5f6f88"),
      border: css("--border", "rgba(148,163,184,.2)"),
      surface: css("--surface", isDark() ? "#0b1221" : "#ffffff"),
      surface2: css("--surface-2", isDark() ? "#101a2e" : "#f7f9fd"),
      accent: css("--accent", "#22d3ee"),
      accent2: css("--accent-2", "#8b5cf6"),
      font: getComputedStyle(document.body).fontFamily || "sans-serif"
    };
  }

  function fmt(value, format) {
    if (value === null || value === undefined || !isFinite(value)) return "—";
    if (format === "percent") return Number(value).toFixed(1) + "%";
    if (format === "wan") return Number(value).toFixed(2).replace(/\.?0+$/, "") + " 万";
    if (format === "money") {
      if (Math.abs(value) >= 10000) return "¥ " + (value / 10000).toFixed(1) + " 万";
      return "¥ " + Math.round(value).toLocaleString("zh-CN");
    }
    if (Math.abs(value) >= 100) return Number(value).toFixed(0);
    return Number(value).toFixed(1);
  }

  function axisFormatter(format) {
    return function (value) {
      if (format === "percent") return value + "%";
      if (format === "wan") return value + "万";
      if (format === "money") return value >= 10000 ? value / 10000 + "万" : value;
      return value;
    };
  }

  function tooltipFormatter(format) {
    return function (params) {
      if (!params || !params.length) return "";
      var list = params.slice().sort(function (a, b) {
        var av = Array.isArray(a.value) ? a.value[1] : a.value;
        var bv = Array.isArray(b.value) ? b.value[1] : b.value;
        if (format === "percent") return av - bv;
        return bv - av;
      });
      var max = 7;
      var rows = list.slice(0, max).map(function (p) {
        var v = Array.isArray(p.value) ? p.value[1] : p.value;
        return p.marker + " " + p.seriesName + "：<b>" + fmt(v, format) + "</b>";
      });
      if (list.length > max) {
        rows.push('<span style="opacity:.65">… 还有 ' + (list.length - max) + " 条，点击图例可隐藏</span>");
      }
      var date = params[0].axisValueLabel || params[0].axisValue || "";
      return "<div style=\"margin-bottom:.35rem;font-weight:600\">" + date + "</div>" + rows.join("<br>");
    };
  }

  function lineOption(payload) {
    var t = tokens();
    var colors = palette();
    var series = (payload.series || []).map(function (s, i) {
      return {
        name: s.name,
        type: "line",
        data: s.data,
        showSymbol: false,
        symbol: "circle",
        symbolSize: 5,
        sampling: "lttb",
        connectNulls: false,
        lineStyle: { width: 1.5, color: colors[i % colors.length] },
        itemStyle: { color: colors[i % colors.length] },
        emphasis: { focus: "series" }
      };
    });
    return {
      animation: false,
      color: colors,
      textStyle: { fontFamily: t.font },
      aria: { enabled: true },
      grid: { left: 8, right: 18, top: 18, bottom: 104, containLabel: true },
      legend: {
        type: "scroll",
        bottom: 42,
        left: 0,
        right: 0,
        itemWidth: 14,
        itemHeight: 8,
        itemGap: 10,
        textStyle: { color: t.text2, fontSize: 10 },
        pageTextStyle: { color: t.muted },
        pageIconColor: t.accent,
        pageIconInactiveColor: t.border
      },
      tooltip: {
        trigger: "axis",
        confine: true,
        backgroundColor: t.surface,
        borderColor: t.border,
        textStyle: { color: t.text, fontSize: 12, fontFamily: t.font },
        axisPointer: {
          type: "cross",
          label: { backgroundColor: t.surface2, color: t.text2, borderColor: t.border }
        },
        formatter: tooltipFormatter(payload.yFormat)
      },
      xAxis: {
        type: "time",
        axisLine: { lineStyle: { color: t.border } },
        axisTick: { show: false },
        axisLabel: { color: t.muted, hideOverlap: true, fontSize: 10 },
        splitLine: { show: false },
        axisPointer: { label: { backgroundColor: t.surface2, color: t.text2, borderColor: t.border } }
      },
      yAxis: {
        type: "value",
        scale: true,
        axisLine: { show: false },
        axisTick: { show: false },
        axisLabel: {
          color: t.muted,
          fontSize: 10,
          formatter: axisFormatter(payload.yFormat)
        },
        splitLine: { lineStyle: { color: t.border, opacity: 0.55 } }
      },
      dataZoom: [
        {
          type: "inside",
          xAxisIndex: 0,
          filterMode: "none",
          zoomOnMouseWheel: true,
          moveOnMouseMove: true,
          moveOnMouseWheel: false,
          throttle: 50
        },
        {
          type: "slider",
          xAxisIndex: 0,
          filterMode: "none",
          height: 22,
          bottom: 6,
          borderColor: t.border,
          backgroundColor: "transparent",
          fillerColor: rgba(t.accent, 0.14),
          handleStyle: { color: t.accent, borderColor: t.accent },
          moveHandleStyle: { color: t.accent },
          dataBackground: { lineStyle: { color: t.muted }, areaStyle: { color: rgba(t.accent, 0.08) } },
          selectedDataBackground: { lineStyle: { color: t.accent }, areaStyle: { color: rgba(t.accent, 0.16) } },
          textStyle: { color: t.muted, fontSize: 9 }
        }
      ],
      media: [
        {
          query: { maxWidth: 600 },
          option: {
            grid: { left: 4, right: 10, top: 12, bottom: 112, containLabel: true },
            legend: { bottom: 46, itemWidth: 10, itemHeight: 7, itemGap: 8, textStyle: { fontSize: 9 } },
            dataZoom: [{}, { height: 20, bottom: 4 }],
            yAxis: { axisLabel: { fontSize: 9 } },
            xAxis: { axisLabel: { fontSize: 9 } }
          }
        }
      ],
      series: series
    };
  }

  function shortCategory(value) {
    var parts = String(value).split(/\s+/);
    return parts.length > 1 ? parts[0] : value;
  }

  function barOption(payload) {
    var t = tokens();
    var colors = palette();
    var series = (payload.series || []).map(function (s, i) {
      return {
        name: s.name,
        type: "bar",
        data: s.data,
        barMaxWidth: 26,
        itemStyle: {
          color: colors[i % colors.length],
          borderRadius: [4, 4, 0, 0]
        },
        emphasis: { focus: "series" }
      };
    });
    return {
      animation: false,
      color: colors,
      textStyle: { fontFamily: t.font },
      aria: { enabled: true },
      grid: { left: 8, right: 16, top: 18, bottom: 58, containLabel: true },
      legend: {
        bottom: 8,
        left: 0,
        right: 0,
        itemWidth: 12,
        itemHeight: 8,
        textStyle: { color: t.text2, fontSize: 10 }
      },
      tooltip: {
        trigger: "axis",
        confine: true,
        backgroundColor: t.surface,
        borderColor: t.border,
        textStyle: { color: t.text, fontSize: 12, fontFamily: t.font },
        valueFormatter: function (value) {
          return fmt(value, payload.yFormat);
        }
      },
      xAxis: {
        type: "category",
        data: payload.categories || [],
        axisLine: { lineStyle: { color: t.border } },
        axisTick: { show: false },
        axisLabel: { color: t.muted, fontSize: 10, interval: 0, hideOverlap: true }
      },
      yAxis: {
        type: "value",
        axisLine: { show: false },
        axisTick: { show: false },
        axisLabel: { color: t.muted, fontSize: 10, formatter: axisFormatter(payload.yFormat) },
        splitLine: { lineStyle: { color: t.border, opacity: 0.55 } }
      },
      media: [
        {
          query: { maxWidth: 600 },
          option: {
            legend: { itemWidth: 10, itemHeight: 7, itemGap: 8, textStyle: { fontSize: 9 } },
            xAxis: {
              axisLabel: {
                fontSize: 9,
                interval: 0,
                hideOverlap: false,
                formatter: shortCategory
              }
            },
            yAxis: { axisLabel: { fontSize: 9 } }
          }
        }
      ],
      series: series
    };
  }

  function makeOption(payload) {
    return payload.type === "bar" ? barOption(payload) : lineOption(payload);
  }

  function setStatus(wrap, message, isError) {
    var status = wrap.querySelector("[data-chart-status]");
    if (!status) return;
    status.textContent = message;
    status.classList.toggle("is-error", !!isError);
    status.hidden = !message;
  }

  function resetChart(item) {
    if (item.chart && item.payload.type === "line") {
      item.chart.dispatchAction({ type: "dataZoom", start: 0, end: 100 });
    }
  }

  function mount(wrap, payload) {
    var el = wrap.querySelector(".rich-chart__canvas");
    if (!el) return;
    wrap.setAttribute("data-chart-ready", "true");
    wrap.setAttribute("data-chart-type", payload.type || "line");
    var title = wrap.querySelector(".rich-chart__title");
    if (title && payload.title) title.textContent = payload.title;
    setStatus(wrap, "");

    var item = {
      wrap: wrap,
      el: el,
      payload: payload,
      chart: null
    };
    function create() {
      item.chart = echarts.init(el, null, { renderer: "canvas" });
      item.chart.setOption(makeOption(payload));
      if (typeof ResizeObserver !== "undefined") {
        var ro = new ResizeObserver(function () {
          if (item.chart) item.chart.resize();
        });
        ro.observe(el);
        item.resizeObserver = ro;
      }
    }
    create();
    chartItems.push(item);

    var reset = wrap.querySelector("[data-chart-reset]");
    if (reset) {
      reset.addEventListener("click", function () {
        resetChart(item);
      });
    }
  }

  function load(wrap) {
    var src = wrap.getAttribute("data-chart-src");
    if (!src) {
      setStatus(wrap, "图表数据地址缺失", true);
      return;
    }
    setStatus(wrap, "加载中…");
    var promise = payloadCache.get(src);
    if (!promise) {
      promise = fetch(src, { credentials: "same-origin" }).then(function (response) {
        if (!response.ok) throw new Error("HTTP " + response.status);
        return response.json();
      });
      payloadCache.set(src, promise);
    }
    promise.then(function (payload) {
      mount(wrap, payload);
    }).catch(function () {
      setStatus(wrap, "图表加载失败；关键数字见正文表格。", true);
    });
  }

  function init() {
    var nodes = document.querySelectorAll("[data-chart]");
    Array.prototype.forEach.call(nodes, load);
  }

  function refreshTheme() {
    chartItems = chartItems.filter(function (item) {
      if (!document.documentElement.contains(item.el)) return false;
      if (!item.chart) return true;
      item.chart.dispose();
      item.chart = echarts.init(item.el, null, { renderer: "canvas" });
      item.chart.setOption(makeOption(item.payload));
      return true;
    });
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", init);
  } else {
    init();
  }

  if (typeof MutationObserver !== "undefined") {
    new MutationObserver(function (mutations) {
      mutations.forEach(function (m) {
        if (m.attributeName === "data-theme") refreshTheme();
      });
    }).observe(document.documentElement, { attributes: true, attributeFilter: ["data-theme"] });
  }
})();
