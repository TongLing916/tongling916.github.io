/* Site interactions: navigation, theme, TOC, code copy, tables, lightbox,
   reveal-on-scroll and the command-palette style search. */
(function () {
  "use strict";

  var doc = document;
  var root = doc.documentElement;
  var ZH = root.lang === "zh";
  var S = function (en, zh) { return ZH ? zh : en; };
  var reduceMotion = window.matchMedia("(prefers-reduced-motion: reduce)");

  /* ---------- Theme ---------- */
  function currentTheme() {
    return root.getAttribute("data-theme") === "light" ? "light" : "dark";
  }

  function setTheme(theme, persist) {
    root.setAttribute("data-theme", theme);
    var meta = doc.querySelector('meta[name="theme-color"]');
    if (meta) meta.setAttribute("content", theme === "light" ? "#f6f8fc" : "#05070f");
    if (persist) {
      try {
        localStorage.setItem("theme", theme);
      } catch (e) {
        /* ignore */
      }
    }
    doc.querySelectorAll("[data-theme-toggle]").forEach(function (btn) {
      btn.setAttribute("aria-pressed", theme === "light" ? "true" : "false");
      btn.setAttribute("aria-label", theme === "light" ? S("Switch to dark theme", "切换到夜间模式") : S("Switch to light theme", "切换到日间模式"));
    });
    doc.dispatchEvent(new CustomEvent("themechange", { detail: { theme: theme } }));
  }

  doc.querySelectorAll("[data-theme-toggle]").forEach(function (btn) {
    btn.addEventListener("click", function () {
      setTheme(currentTheme() === "light" ? "dark" : "light", true);
    });
    btn.setAttribute("aria-pressed", currentTheme() === "light" ? "true" : "false");
  });

  /* ---------- Navigation ---------- */
  var nav = doc.querySelector(".nav");
  var navToggle = doc.querySelector("[data-nav-toggle]");
  if (navToggle && nav) {
    navToggle.addEventListener("click", function () {
      var open = nav.classList.toggle("is-open");
      navToggle.setAttribute("aria-expanded", open ? "true" : "false");
      navToggle.setAttribute("aria-label", open ? S("Close menu", "关闭菜单") : S("Open menu", "打开菜单"));
    });
    nav.addEventListener("click", function (e) {
      if (e.target.closest("a") && nav.classList.contains("is-open")) {
        nav.classList.remove("is-open");
        navToggle.setAttribute("aria-expanded", "false");
      }
    });
  }
  if (nav) {
    var onScroll = function () {
      nav.classList.toggle("is-scrolled", window.scrollY > 12);
    };
    onScroll();
    window.addEventListener("scroll", onScroll, { passive: true });
  }

  /* ---------- Reading progress ---------- */
  var progress = doc.querySelector("[data-progress]");
  if (progress) {
    var updateProgress = function () {
      var h = doc.documentElement.scrollHeight - window.innerHeight;
      var value = h > 0 ? Math.min(1, window.scrollY / h) : 0;
      progress.style.transform = "scaleX(" + value + ")";
    };
    updateProgress();
    window.addEventListener("scroll", updateProgress, { passive: true });
    window.addEventListener("resize", updateProgress, { passive: true });
  }

  /* ---------- Code blocks ---------- */
  doc.querySelectorAll(".prose pre").forEach(function (pre) {
    var wrapper = doc.createElement("div");
    wrapper.className = "code-block";
    var bar = doc.createElement("div");
    bar.className = "code-block__bar";
    var dots = doc.createElement("div");
    dots.className = "code-block__dots";
    dots.innerHTML = "<span></span><span></span><span></span>";
    var code = pre.querySelector("code");
    var lang = "";
    if (code) {
      var cls = Array.prototype.find.call(code.classList, function (c) {
        return c.indexOf("language-") === 0;
      });
      if (cls) lang = cls.replace("language-", "");
    }
    var label = doc.createElement("span");
    label.className = "code-block__lang";
    label.textContent = lang || "code";
    var copy = doc.createElement("button");
    copy.type = "button";
    copy.className = "copy-btn";
    copy.textContent = S("copy", "复制");
    copy.addEventListener("click", function () {
      var text = pre.innerText;
      var done = function () {
        copy.textContent = "copied";
        setTimeout(function () {
          copy.textContent = S("copy", "复制");
        }, 1600);
      };
      if (navigator.clipboard && window.isSecureContext) {
        navigator.clipboard.writeText(text).then(done, done);
      } else {
        var area = doc.createElement("textarea");
        area.value = text;
        area.style.position = "fixed";
        area.style.opacity = "0";
        doc.body.appendChild(area);
        area.select();
        try {
          doc.execCommand("copy");
        } catch (e) {
          /* ignore */
        }
        doc.body.removeChild(area);
        done();
      }
    });
    bar.appendChild(dots);
    bar.appendChild(label);
    bar.appendChild(copy);
    var host = pre.closest(".highlight") || pre;
    host.parentNode.insertBefore(wrapper, host);
    wrapper.appendChild(bar);
    wrapper.appendChild(host);
    pre.setAttribute("tabindex", "0");
  });

  /* ---------- Tables ---------- */
  doc.querySelectorAll(".prose table").forEach(function (table) {
    if (!table.parentElement.classList.contains("table-wrap")) {
      var wrap = doc.createElement("div");
      wrap.className = "table-wrap";
      table.parentNode.insertBefore(wrap, table);
      wrap.appendChild(table);
    }
    // Count columns (colspan-aware) so CSS can give wide tables a readable
    // minimum width instead of squeezing every cell into the phone viewport.
    var cols = 0;
    Array.prototype.forEach.call(table.rows, function (row) {
      var n = 0;
      Array.prototype.forEach.call(row.cells, function (cell) {
        n += cell.colSpan || 1;
      });
      if (n > cols) cols = n;
    });
    table.style.setProperty("--table-cols", String(cols));
    if (cols >= 4) table.classList.add("table-wide");
  });

  /* ---------- Heading anchors ---------- */
  doc.querySelectorAll(".prose :is(h2, h3, h4, h5)[id]").forEach(function (heading) {
    var link = doc.createElement("a");
    link.className = "anchor-link";
    link.href = "#" + heading.id;
    link.textContent = "#";
    link.setAttribute("aria-label", "Link to " + heading.textContent.trim());
    heading.appendChild(link);
  });

  /* ---------- Table of contents ---------- */
  var toc = doc.querySelector("[data-toc]");
  var tocToggle = doc.querySelector("[data-toc-toggle]");
  var tocBackdrop = doc.querySelector("[data-toc-backdrop]");
  var tocPill = doc.querySelector("[data-toc-pill]");
  var removeTocChrome = function () {
    if (tocToggle) tocToggle.remove();
    if (tocBackdrop) tocBackdrop.remove();
    if (tocPill) tocPill.remove();
    root.classList.remove("toc-open");
  };
  if (toc) {
    var headings = Array.prototype.slice.call(doc.querySelectorAll(".prose h2[id], .prose h3[id]"));
    if (headings.length < 3) {
      var aside = toc.closest("aside");
      if (aside) aside.remove();
      removeTocChrome();
      toc = null;
    } else {
      var tocMq = window.matchMedia("(min-width: 1080px)");
      var labelsById = {};
      var labelNodes = Array.prototype.slice.call(doc.querySelectorAll("[data-toc-label]"));
      var fallbackLabel = labelNodes.length ? labelNodes[0].textContent.trim() : "";
      var openLabel = tocToggle ? tocToggle.getAttribute("data-toc-open-label") || "" : "";
      var jumpLabel = tocPill ? tocPill.getAttribute("data-toc-jump-label") || "" : "";
      var navEl = doc.querySelector(".nav");
      var navH = navEl ? navEl.getBoundingClientRect().height : 64;
      var postHead = doc.querySelector(".post-head");
      var list = doc.createElement("ol");
      headings.forEach(function (heading) {
        var li = doc.createElement("li");
        li.className = heading.tagName === "H3" ? "toc__l3" : "toc__l2";
        var a = doc.createElement("a");
        a.href = "#" + heading.id;
        a.textContent = heading.textContent.replace(/#\s*$/, "").trim();
        labelsById[heading.id] = a.textContent;
        li.appendChild(a);
        list.appendChild(li);
      });
      toc.appendChild(list);
      if (tocToggle) tocToggle.hidden = false;
      if (tocPill) tocPill.hidden = false;

      var links = Array.prototype.slice.call(list.querySelectorAll("a"));
      var lastActiveId;
      var keepLinkVisible = function (a) {
        if (!tocMq.matches) return;
        var box = toc.getBoundingClientRect();
        var rect = a.getBoundingClientRect();
        if (rect.top < box.top + 8) toc.scrollTop += rect.top - box.top - 8;
        else if (rect.bottom > box.bottom - 8) toc.scrollTop += rect.bottom - box.bottom + 8;
      };
      var setActive = function (id) {
        if (id === lastActiveId) return;
        lastActiveId = id;
        var activeLink = null;
        links.forEach(function (a) {
          var on = id !== null && a.getAttribute("href") === "#" + id;
          a.classList.toggle("is-active", on);
          if (on) {
            activeLink = a;
            a.setAttribute("aria-current", "location");
          } else {
            a.removeAttribute("aria-current");
          }
        });
        var label = (id && labelsById[id]) || fallbackLabel;
        labelNodes.forEach(function (node) {
          node.textContent = label;
        });
        if (tocToggle) {
          tocToggle.setAttribute("aria-label", openLabel ? label + " · " + openLabel : label);
        }
        if (tocPill) {
          tocPill.setAttribute("aria-label", jumpLabel ? label + " · " + jumpLabel : label);
        }
        if (activeLink) keepLinkVisible(activeLink);
      };
      var syncActive = function () {
        var line = (window.innerHeight || doc.documentElement.clientHeight) * 0.32;
        var current = null;
        for (var i = 0; i < headings.length; i++) {
          if (headings[i].getBoundingClientRect().top <= line) current = headings[i];
          else break;
        }
        var showPill = !postHead || postHead.getBoundingClientRect().bottom <= navH;
        setActive(current ? current.id : null);
        if (tocPill) {
          tocPill.classList.toggle("is-on", showPill || doc.activeElement === tocPill);
        }
      };
      syncActive();
      var activeTicking = false;
      window.addEventListener("scroll", function () {
        if (activeTicking) return;
        activeTicking = true;
        requestAnimationFrame(function () {
          syncActive();
          activeTicking = false;
        });
      }, { passive: true });
      window.addEventListener("resize", syncActive);

      /* Desktop inline title: jumps to the always-visible sidebar TOC */
      if (tocPill) {
        tocPill.addEventListener("click", function () {
          var target = toc.querySelector("a.is-active") || links[0];
          if (!target) return;
          keepLinkVisible(target);
          target.focus({ preventScroll: true });
          target.classList.add("is-flash");
          setTimeout(function () {
            target.classList.remove("is-flash");
          }, 1200);
        });
      }

      /* Drawer: the same toc becomes a bottom sheet under 1080px */
      var tocAside = toc.closest("aside");
      var tocClose = tocAside ? tocAside.querySelector("[data-toc-close]") : null;
      var tocOpen = false;
      var setTocOpen = function (open) {
        tocOpen = open;
        if (tocAside) {
          tocAside.classList.toggle("is-open", open);
          if (open) {
            tocAside.setAttribute("role", "dialog");
            tocAside.setAttribute("aria-modal", "true");
          } else {
            tocAside.removeAttribute("role");
            tocAside.removeAttribute("aria-modal");
          }
        }
        if (tocToggle) tocToggle.setAttribute("aria-expanded", open ? "true" : "false");
        if (tocBackdrop) tocBackdrop.hidden = !open;
        doc.documentElement.classList.toggle("toc-open", open);
        if (open) {
          var active = toc.querySelector("a.is-active");
          if (active) active.scrollIntoView({ block: "nearest" });
          if (tocClose) {
            requestAnimationFrame(function () {
              tocClose.focus({ preventScroll: true });
            });
          }
        } else if (tocToggle && tocToggle.getClientRects().length) {
          tocToggle.focus({ preventScroll: true });
        }
      };
      if (tocToggle && tocAside) {
        tocToggle.addEventListener("click", function () {
          setTocOpen(!tocOpen);
        });
      }
      if (tocClose) {
        tocClose.addEventListener("click", function () {
          setTocOpen(false);
        });
      }
      if (tocBackdrop) {
        tocBackdrop.addEventListener("click", function () {
          setTocOpen(false);
        });
      }
      if (tocAside) {
        tocAside.addEventListener("click", function (e) {
          if (e.target.closest("a")) setTocOpen(false);
        });
      }
      doc.addEventListener("keydown", function (e) {
        if (!tocOpen) return;
        if (e.key === "Escape") {
          setTocOpen(false);
          return;
        }
        if (e.key !== "Tab") return;
        var focusables = (tocClose ? [tocClose] : []).concat(links);
        if (!focusables.length) return;
        var first = focusables[0];
        var last = focusables[focusables.length - 1];
        if (e.shiftKey && document.activeElement === first) {
          e.preventDefault();
          last.focus();
        } else if (!e.shiftKey && document.activeElement === last) {
          e.preventDefault();
          first.focus();
        }
      });
      var onTocMq = function () {
        if (tocMq.matches) setTocOpen(false);
      };
      if (tocMq.addEventListener) tocMq.addEventListener("change", onTocMq);
      else if (tocMq.addListener) tocMq.addListener(onTocMq);
    }
  } else {
    removeTocChrome();
  }

  /* ---------- Reveal ---------- */
  var revealables = Array.prototype.slice.call(doc.querySelectorAll("[data-reveal]"));
  if (revealables.length) {
    if (reduceMotion.matches || !("IntersectionObserver" in window)) {
      revealables.forEach(function (el) {
        el.classList.add("is-visible");
      });
    } else {
      var revealObserver = new IntersectionObserver(function (entries, obs) {
        entries.forEach(function (entry) {
          if (entry.isIntersecting) {
            entry.target.classList.add("is-visible");
            obs.unobserve(entry.target);
          }
        });
      }, { rootMargin: "0px 0px -8% 0px", threshold: 0.05 });
      revealables.forEach(function (el, i) {
        el.style.setProperty("--reveal-delay", (i % 6) * 55 + "ms");
        revealObserver.observe(el);
      });
    }
  }

  /* ---------- Lightbox ---------- */
  var figures = Array.prototype.slice.call(doc.querySelectorAll(".prose img"));
  if (figures.length && typeof HTMLDialogElement !== "undefined") {
    var dialog = doc.createElement("dialog");
    dialog.className = "lightbox";
    var close = doc.createElement("button");
    close.className = "lightbox__close";
    close.type = "button";
    close.setAttribute("aria-label", S("Close image", "关闭图片"));
    close.innerHTML = "&times;";
    var big = doc.createElement("img");
    big.alt = "";
    dialog.appendChild(close);
    dialog.appendChild(big);
    doc.body.appendChild(dialog);
    close.addEventListener("click", function () {
      dialog.close();
    });
    dialog.addEventListener("click", function (e) {
      if (e.target === dialog) dialog.close();
    });
    figures.forEach(function (img) {
      img.addEventListener("click", function () {
        big.src = img.currentSrc || img.src;
        big.alt = img.alt || "";
        dialog.showModal();
      });
    });
  }

  /* ---------- Tag filter ---------- */
  var tagFilter = doc.querySelector("[data-tag-filter]");
  if (tagFilter) {
    var groups = Array.prototype.slice.call(doc.querySelectorAll("[data-tag-group]"));
    var status = doc.querySelector("[data-tag-status]");
    var empty = doc.querySelector("[data-tag-empty]");
    var apply = function () {
      var q = tagFilter.value.trim().toLowerCase();
      var visible = 0;
      groups.forEach(function (group) {
        var name = group.getAttribute("data-tag-name") || "";
        var rows = Array.prototype.slice.call(group.querySelectorAll("[data-tag-row]"));
        var matchedRows = rows.filter(function (row) {
          return !q || row.textContent.toLowerCase().indexOf(q) > -1;
        });
        var show = (!q || name.indexOf(q) > -1) ? rows.length > 0 : matchedRows.length > 0;
        group.hidden = !show;
        rows.forEach(function (row) {
          row.hidden = q && name.indexOf(q) === -1 && !matchedRows.includes(row);
        });
        if (show) visible++;
      });
      if (empty) empty.hidden = visible > 0;
      if (status) status.textContent = q ? (ZH ? visible + " / " + groups.length + " 个标签匹配" : visible + " of " + groups.length + " tags match") : "";
    };
    tagFilter.addEventListener("input", apply);
  }

  /* ---------- Search ---------- */
  var searchDialog = doc.querySelector("[data-search-dialog]");
  if (searchDialog) {
    var input = searchDialog.querySelector("input[type='search']");
    var results = searchDialog.querySelector("[data-search-results]");
    var index = null;
    var loading = false;
    var active = -1;
    var hintText = results.getAttribute("data-hint") || S("Type to search notes by title, tag or summary.", "输入标题、标签或摘要开始搜索。");
    var emptyLabel = searchDialog.getAttribute("data-empty-label") || S("No notes match “%s”.", "没有匹配“%s”的笔记。");

    var openSearch = function () {
      if (!searchDialog.open) searchDialog.showModal();
      input.value = "";
      render("");
      setTimeout(function () {
        input.focus();
      }, 20);
    };

    doc.querySelectorAll("[data-search-open]").forEach(function (btn) {
      btn.addEventListener("click", openSearch);
    });

    doc.addEventListener("keydown", function (e) {
      var typing = /^(INPUT|TEXTAREA|SELECT)$/.test(doc.activeElement.tagName);
      if ((e.key === "k" || e.key === "K") && (e.metaKey || e.ctrlKey)) {
        e.preventDefault();
        openSearch();
      } else if (e.key === "/" && !typing) {
        e.preventDefault();
        openSearch();
      }
    });

    function loadIndex() {
      if (index || loading) return;
      loading = true;
      fetch("/search.json")
        .then(function (r) {
          return r.json();
        })
        .then(function (data) {
          index = Array.isArray(data) ? data : data.notes || [];
          render(input.value);
        })
        .catch(function () {
          index = [];
        });
    }

    function score(item, q) {
      var title = (item.title || "").toLowerCase();
      var desc = (item.description || "").toLowerCase();
      var tags = (item.tags || []).join(" ").toLowerCase();
      var s = 0;
      if (title.indexOf(q) === 0) s += 8;
      else if (title.indexOf(q) > -1) s += 5;
      if (tags.indexOf(q) > -1) s += 3;
      if (desc.indexOf(q) > -1) s += 2;
      return s;
    }

    function render(query) {
      var q = (query || "").trim().toLowerCase();
      results.innerHTML = "";
      active = -1;
      if (!q) {
        var hint = doc.createElement("li");
        hint.className = "search-empty";
        hint.textContent = hintText;
        results.appendChild(hint);
        return;
      }
      var pageLang = doc.documentElement.lang || "en";
      var hits = (index || [])
        .filter(function (item) {
          return (item.lang || "en") === pageLang;
        })
        .map(function (item) {
          return { item: item, s: score(item, q) };
        })
        .filter(function (hit) {
          return hit.s > 0;
        })
        .sort(function (a, b) {
          return b.s - a.s;
        })
        .slice(0, 8);

      if (!hits.length) {
        var empty = doc.createElement("li");
        empty.className = "search-empty";
        empty.textContent = emptyLabel.replace("%s", query);
        results.appendChild(empty);
        return;
      }
      hits.forEach(function (hit, i) {
        var li = doc.createElement("li");
        var a = doc.createElement("a");
        a.href = hit.item.url;
        a.dataset.index = i;
        var strong = doc.createElement("strong");
        strong.textContent = hit.item.title;
        var span = doc.createElement("span");
        span.textContent = [hit.item.date, (hit.item.tags || []).join(" \u00b7 ")].filter(Boolean).join("  \u2014  ");
        a.appendChild(strong);
        a.appendChild(span);
        li.appendChild(a);
        results.appendChild(li);
      });
    }

    input.addEventListener("input", function () {
      loadIndex();
      render(input.value);
    });

    input.addEventListener("focus", loadIndex);

    input.addEventListener("keydown", function (e) {
      var links = Array.prototype.slice.call(results.querySelectorAll("a"));
      if (!links.length) return;
      if (e.key === "ArrowDown") {
        e.preventDefault();
        active = (active + 1) % links.length;
      } else if (e.key === "ArrowUp") {
        e.preventDefault();
        active = (active - 1 + links.length) % links.length;
      } else if (e.key === "Enter" && active > -1) {
        e.preventDefault();
        links[active].click();
        return;
      } else {
        return;
      }
      links.forEach(function (a, i) {
        a.classList.toggle("is-selected", i === active);
      });
      links[active].scrollIntoView({ block: "nearest" });
    });

    searchDialog.addEventListener("click", function (e) {
      if (e.target === searchDialog) searchDialog.close();
    });
  }

  /* ---------- Wide math and tables ---------- */
  var markScrollables = function () {
    var nodes = Array.prototype.slice.call(doc.querySelectorAll(".katex-display, .table-wrap"));
    if (!nodes.length) return;
    var any = false;
    nodes.forEach(function (node) {
      var scrollable = node.scrollWidth > node.clientWidth + 2;
      node.classList.toggle("is-scrollable", scrollable);
      if (scrollable) any = true;
    });
    var prose = doc.querySelector(".prose");
    if (!prose) return;
    var hint = prose.querySelector(".scroll-hint");
    if (any && !hint) {
      hint = doc.createElement("p");
      hint.className = "scroll-hint";
      hint.textContent = S(
        "Some formulas and tables are wider than the screen; swipe horizontally to see them.",
        "部分公式和表格较宽，可左右滑动查看。"
      );
      prose.insertBefore(hint, prose.firstChild);
    } else if (!any && hint) {
      hint.remove();
    }
  };
  markScrollables();
  window.addEventListener("load", markScrollables);
  window.addEventListener("resize", markScrollables);

  /* ---------- Restore reading position ---------- */
  if (doc.querySelector("[data-content]")) {
    var scrollKey = "scroll:" + location.pathname + location.search;
    var scrollTarget = 0;
    var userMoved = false;
    var canRestore = !location.hash;
    var lastScrollSave = 0;
    var saveScroll = function () {
      var y = window.scrollY || window.pageYOffset || 0;
      lastScrollSave = Date.now();
      try {
        sessionStorage.setItem(scrollKey, String(y));
        localStorage.setItem(scrollKey, JSON.stringify({ y: y, t: lastScrollSave }));
      } catch (e) {}
    };
    var readScroll = function () {
      try {
        var raw = sessionStorage.getItem(scrollKey);
        if (raw !== null) {
          var n = parseInt(raw, 10);
          if (!isNaN(n)) return n;
        }
        var stored = JSON.parse(localStorage.getItem(scrollKey) || "null");
        if (stored && typeof stored.y === "number" && Date.now() - stored.t < 7 * 864e5) {
          return stored.y;
        }
      } catch (e) {}
      return 0;
    };
    var maxScroll = function () {
      return Math.max(0, doc.documentElement.scrollHeight - window.innerHeight);
    };
    var applyScroll = function () {
      if (!canRestore || userMoved || scrollTarget < 40) return;
      var top = Math.min(scrollTarget, maxScroll());
      if (Math.abs((window.scrollY || 0) - top) > 4) window.scrollTo(0, top);
    };
    if (canRestore) {
      scrollTarget = readScroll();
      if ("scrollRestoration" in history) history.scrollRestoration = "manual";
      if (doc.readyState === "loading") {
        doc.addEventListener("DOMContentLoaded", applyScroll);
      } else {
        applyScroll();
      }
      window.addEventListener("load", applyScroll, { once: true });
      window.setTimeout(applyScroll, 350);
      window.setTimeout(applyScroll, 1200);
      ["wheel", "touchstart", "keydown"].forEach(function (evt) {
        window.addEventListener(evt, function () {
          userMoved = true;
        }, { once: true, passive: true });
      });
    }
    var scrollTicking = false;
    window.addEventListener("scroll", function () {
      if (scrollTicking) return;
      scrollTicking = true;
      requestAnimationFrame(function () {
        scrollTicking = false;
        if (Date.now() - lastScrollSave < 250) return;
        saveScroll();
      });
    }, { passive: true });
    doc.addEventListener("visibilitychange", function () {
      if (doc.visibilityState === "hidden") saveScroll();
    });
    window.addEventListener("pagehide", saveScroll);
    window.addEventListener("beforeunload", saveScroll);
  }
})();