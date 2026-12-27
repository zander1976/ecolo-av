// ---- The little robot (docs/hud.md, a tribute to WALL-E; Ben, 26 Dec: "I love cute things") ----
// Its eyes peek over the bottom of the side bar when all is quiet. The screens' own rules
// (hud-core robot.rs): only while the car stands, nothing warns and nobody touches the page;
// never over a word (only where the side bar has empty room), never in the way of a tap.
// ?robot=now: after 1 s, for a look. ?robot=off: never.
(() => {
  const asked = new URLSearchParams(location.search).get("robot");
  if (asked === "off") return;
  const AFTER = asked === "now" ? 1000 : 60000, HIGH = 96, GAP = 16;
  const box = document.createElement("div");
  box.id = "robot";
  box.setAttribute("aria-hidden", "true");
  box.innerHTML = `<style>
#robot{position:fixed;bottom:0;pointer-events:none;overflow:hidden;height:${HIGH}px;display:none;z-index:1}
#robot svg{display:block;margin:auto;height:100%;animation:robot-rise 1.2s ease-out}
#robot .look{animation:robot-look 10s infinite}
#robot .lid{transform:scaleY(0);transform-box:fill-box;transform-origin:top;animation:robot-blink 7s infinite}
@keyframes robot-rise{from{transform:translateY(100%)}}
@keyframes robot-look{0%,20%,80%,100%{transform:translateX(0)}30%,45%{transform:translateX(-7px)}55%,70%{transform:translateX(7px)}}
@keyframes robot-blink{0%,94%,100%{transform:scaleY(0)}96%,98%{transform:scaleY(1)}}
@media (prefers-reduced-motion:reduce){#robot *{animation:none!important}}
</style><svg viewBox="0 0 170 96"><g stroke="#11111b" stroke-width="1.5">
<rect x="76" y="58" width="18" height="38" fill="#7d8290"/><rect x="38" y="88" width="94" height="12" rx="3" fill="#f4b321"/>
${[45, 125].map(x => `<circle cx="${x}" cy="50" r="38" fill="#c3c6cf"/><g class="look"><circle cx="${x}" cy="50" r="25" fill="#11111b"/><circle cx="${x + 9}" cy="40" r="7" fill="#fff" stroke="none"/></g><circle class="lid" cx="${x}" cy="50" r="38" fill="#9a9eab"/>`).join("")}
</g></svg>`;
  document.body.append(box);
  let since = Date.now(), scene = "";
  const hide = () => { since = Date.now(); box.style.display = "none"; };
  for (const e of ["pointerdown", "pointermove", "keydown", "wheel", "scroll", "resize", "touchstart"])
    addEventListener(e, hide, {passive: true, capture: true});
  // Where the side bar has room under its last line, or null (a phone: its bar is a row).
  function room() {
    const side = document.querySelector(".side").getBoundingClientRect();
    const end = Math.max(...[...document.querySelectorAll(".side > *")].map(x => x.getBoundingClientRect().bottom));
    return side.width >= 170 && side.width < innerWidth / 2 && innerHeight - end >= HIGH + GAP ? side : null;
  }
  setInterval(() => {
    const quiet = last && last.calm && Date.now() - lastOk < 2000 && !estopTrouble && !document.hidden;
    const now = last ? [tab, last.source, last.estop, last.esp32].join() : "";
    if (!quiet || now !== scene) { scene = now; hide(); return; }
    if (Date.now() - since < AFTER) return;
    const r = room();
    if (!r) { box.style.display = "none"; return; }
    box.style.left = r.left + "px"; box.style.width = r.width + "px"; box.style.display = "block";
  }, 250);
})();
