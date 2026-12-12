/* Render kramdown's math wrappers with KaTeX.
   kramdown (math_engine: nil) leaves <span class="kdmath">$…$</span> and
   <div class="kdmath">$$…$$</div> in the HTML, which CSS keeps hidden until
   this script marks them as rendered — no flash of raw LaTeX. */
(function () {
  "use strict";

  var wrappers = Array.prototype.slice.call(document.querySelectorAll(".kdmath"));

  function reveal(element, text) {
    element.textContent = text;
    element.classList.add("is-rendered");
  }

  if (!wrappers.length) return;

  if (typeof window.katex === "undefined") {
    /* KaTeX failed to load: show the source rather than nothing. */
    wrappers.forEach(function (element) {
      element.classList.add("is-rendered");
    });
    return;
  }

  wrappers.forEach(function (element) {
    var raw = (element.textContent || "").trim();
    var display = element.tagName === "DIV" || raw.indexOf("$$") === 0;
    var tex = raw;
    if (tex.indexOf("$$") === 0 && tex.lastIndexOf("$$") > 1) {
      tex = tex.slice(2, tex.lastIndexOf("$$"));
    } else if (tex.charAt(0) === "$" && tex.charAt(tex.length - 1) === "$" && tex.length > 2) {
      tex = tex.slice(1, -1);
    }
    var host = document.createElement(display ? "div" : "span");
    try {
      window.katex.render(tex, host, {
        displayMode: display,
        throwOnError: false,
        strict: false,
        output: "htmlAndMathml",
        trust: false
      });
    } catch (error) {
      reveal(element, raw);
      return;
    }
    if (display) {
      host.className = "kdmath is-rendered";
    } else {
      host.className = "kdmath is-rendered kdmath--inline";
    }
    element.replaceWith(host);
  });

})();