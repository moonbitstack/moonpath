(function () {
  "use strict";
  const input = document.getElementById("api-search");
  if (!input) return;
  const items = Array.from(document.querySelectorAll(".api-item"));
  const packages = Array.from(document.querySelectorAll(".api-pkg"));
  const match = document.getElementById("api-match");
  const empty = document.getElementById("api-empty");
  const total = items.length;

  const apply = function () {
    const query = input.value.trim().toLowerCase();
    let shown = 0;
    items.forEach(function (item) {
      const text = item.textContent.toLowerCase();
      const hit = !query || text.indexOf(query) >= 0;
      item.hidden = !hit;
      if (hit) shown += 1;
    });
    packages.forEach(function (section) {
      const any = Array.from(section.querySelectorAll(".api-item")).some(function (item) { return !item.hidden; });
      section.hidden = !any;
    });
    if (empty) empty.classList.toggle("is-visible", shown === 0);
    const zh = document.documentElement.lang && document.documentElement.lang.indexOf("zh") === 0;
    if (match) {
      match.textContent = query
        ? (zh ? shown + " / " + total + " 条" : shown + " / " + total + " entries")
        : (zh ? total + " 条" : total + " entries");
    }
  };
  input.addEventListener("input", apply);
  input.addEventListener("keydown", function (ev) {
    if (ev.key === "Escape") {
      input.value = "";
      apply();
    }
  });
  document.addEventListener("moonpath:lang", apply);
  apply();
})();
