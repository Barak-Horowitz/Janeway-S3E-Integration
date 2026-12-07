"""The HTML page served by belief_view_node (polls /snapshot)."""

PAGE_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>S3E state estimation</title>
<style>
  :root { --bg:#fafafa; --card:#fff; --text:#1f2328; --muted:#656d76; --line:#d0d7de;
          --bar:#8c96a0; --argmax:#0969da; --truth:#1a7f37; --wrong:#cf222e; }
  @media (prefers-color-scheme: dark) {
    :root { --bg:#0d1117; --card:#161b22; --text:#e6edf3; --muted:#8d96a0; --line:#30363d;
            --bar:#6e7681; --argmax:#4493f8; --truth:#3fb950; --wrong:#f85149; }
  }
  body { margin:0; padding:20px; background:var(--bg); color:var(--text);
         font:14px/1.4 system-ui, sans-serif; }
  h1 { font-size:18px; margin:0 0 4px; }
  .meta { color:var(--muted); margin-bottom:16px; }
  .legend span { margin-right:16px; }
  .swatch { display:inline-block; width:10px; height:10px; border-radius:2px;
            margin-right:4px; vertical-align:middle; }
  .grid { display:grid; grid-template-columns:repeat(auto-fill, minmax(360px, 1fr)); gap:12px; }
  .card { background:var(--card); border:1px solid var(--line); border-radius:8px; padding:12px; }
  .card.wrong { border-color:var(--wrong); }
  .name { font-weight:600; margin-bottom:8px; }
  .status { font-weight:400; color:var(--muted); margin-left:6px; }
  .status.wrong { color:var(--wrong); }
  .row { display:grid; grid-template-columns:150px 1fr 52px; align-items:center; gap:8px; margin:3px 0; }
  .value { overflow:hidden; text-overflow:ellipsis; white-space:nowrap; }
  .track { height:14px; background:var(--bg); border-radius:3px; }
  .fill { height:100%; border-radius:3px; background:var(--bar); }
  .fill.argmax { background:var(--argmax); }
  .p { text-align:right; font-variant-numeric:tabular-nums; color:var(--muted); }
  .truth-mark { color:var(--truth); font-weight:600; }
  .absent { color:var(--muted); font-style:italic; padding:6px 0; }
  table { width:100%; border-collapse:collapse; margin-top:10px; font-variant-numeric:tabular-nums; }
  th, td { text-align:right; padding:2px 4px; border-top:1px solid var(--line); }
  th { color:var(--muted); font-weight:400; }
  th:first-child, td:first-child { text-align:left; }
  h2 { font-size:16px; margin:24px 0 8px; }
  .section { background:var(--card); border:1px solid var(--line); border-radius:8px; padding:12px; }
  .section table { margin-top:0; }
  .section td, .section th { text-align:left; padding:4px 8px; }
  .ok { color:var(--truth); }
  .bad { color:var(--wrong); font-weight:600; }
  .tiles { display:flex; gap:12px; flex-wrap:wrap; margin-bottom:12px; }
  .tile { background:var(--bg); border:1px solid var(--line); border-radius:6px; padding:8px 14px; min-width:120px; }
  .tile .n { font-size:24px; font-weight:600; font-variant-numeric:tabular-nums; }
  .tile .l { color:var(--muted); }
  .tile.highlight .n { color:var(--wrong); }
  .current { border-left:4px solid var(--argmax); padding:8px 12px; margin-bottom:12px;
             background:var(--bg); border-radius:4px; }
  .current .title { font-weight:600; font-size:15px; }
  .current.late { border-left-color:var(--wrong); }
  .pill { display:inline-block; padding:1px 8px; border-radius:10px; font-size:12px;
          border:1px solid var(--line); color:var(--muted); }
  .pill.running { border-color:var(--argmax); color:var(--argmax); }
  .pill.ended { border-color:var(--truth); color:var(--truth); }
  .pill.bad { border-color:var(--wrong); color:var(--wrong); }
  tr.running td { background:var(--bg); }
  .effects { color:var(--muted); font-size:12px; }
</style>
</head>
<body>
<h1>S3E state estimation</h1>
<div class="meta" id="meta">Waiting for frames…</div>

<h2 style="margin-top:8px">Plan</h2>
<div class="section" id="plan" style="margin-bottom:20px"></div>

<h2>State estimates</h2>
<div class="meta legend">
  <span><i class="swatch" style="background:var(--argmax)"></i>collapsed (argmax)</span>
  <span><i class="swatch" style="background:var(--bar)"></i>other values</span>
  <span class="truth-mark">✓ true value</span>
  <span style="color:var(--wrong)">red border: argmax ≠ truth</span>
</div>
<div class="grid" id="grid"></div>

<h2>Current state</h2>
<div class="section" id="state-table"></div>

<h2>Replans</h2>
<div class="section" id="replans"></div>
<script>
// Values keep their JSON types (false/true vs strings); compare type-aware.
const same = (a, b) => typeof a === typeof b && a === b;
const label = v => typeof v === "string" ? v : JSON.stringify(v);
const pct = (n, d) => d ? (100 * n / d).toFixed(1) + "%" : "–";
const esc = s => String(s).replace(/[&<>"]/g, c => ({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]));

function card(variable, pairs, truth, hasTruth, counters) {
  let body, wrong = false, status = "";
  if (pairs === undefined) {
    body = '<div class="absent">no frame yet</div>';
  } else if (pairs === null) {
    body = '<div class="absent">not detected this frame (absent)</div>';
    status = "absent";
  } else {
    const argmax = pairs.reduce((best, pair) => pair[1] > best[1] ? pair : best)[0];
    wrong = hasTruth && !same(argmax, truth);
    status = wrong ? "argmax ≠ truth" : "";
    body = pairs.map(([value, p]) => `
      <div class="row">
        <div class="value">${hasTruth && same(value, truth) ? '<span class="truth-mark">✓ </span>' : ''}${esc(label(value))}</div>
        <div class="track"><div class="fill ${same(value, argmax) ? 'argmax' : ''}" style="width:${(100 * p).toFixed(1)}%"></div></div>
        <div class="p">${p.toFixed(3)}</div>
      </div>`).join("");
  }
  const c = counters || {frames: 0, misses: 0, wrong_argmax: 0, updates_sent: 0};
  const detected = c.frames - c.misses;
  return `<div class="card ${wrong ? 'wrong' : ''}">
    <div class="name">${esc(variable)}<span class="status ${wrong ? 'wrong' : ''}">${status}</span></div>
    ${body}
    <table>
      <tr><th>frames</th><th>misses</th><th>wrong argmax</th><th>updates sent</th></tr>
      <tr><td>${c.frames}</td><td>${c.misses} (${pct(c.misses, c.frames)})</td>
          <td>${c.wrong_argmax} (${pct(c.wrong_argmax, detected)})</td><td>${c.updates_sent}</td></tr>
    </table>
  </div>`;
}

// Plan: mission status, the running action(s), and every action's timing.
// Times are relative to the plan's start event (t = 0).
const effects = e => Object.entries(e || {}).map(([k, v]) => `${esc(k)} = ${esc(label(v))}`).join(", ") || "–";
const secs = s => s === null || s === undefined ? "–" : s.toFixed(1) + "s";

function planSection(plan) {
  if (!plan || !plan.actions.length) return '<div class="absent">no plan yet</div>';
  const now = Date.now() / 1000;
  const t0 = plan.plan_start_time;
  const rel = t => t === null || t0 === null || t0 === undefined ? null : t - t0;
  const statusClass = {running: "running", completed: "ended", replanning: "running"}[plan.mission_status]
    || (plan.mission_status.startsWith("failed") ? "bad" : "");
  // Like the dispatcher (and the sensor), an uncontrollable action with no end
  // event by start + upper bound is assumed to have ended.
  const assumedEnded = a => a.start_time !== null && a.end_time === null &&
    a.uncontrollable && now - a.start_time > a.upper_bound;
  const running = plan.actions.filter(a => a.start_time !== null && a.end_time === null && !assumedEnded(a));

  const current = running.length ? running.map(a => {
    const elapsed = now - a.start_time;
    return `<div class="current">
      <div class="title">${esc(a.name)}</div>
      <div>running ${elapsed.toFixed(1)}s of [${a.lower_bound}, ${a.upper_bound}]s</div>
      <div class="effects">waiting for end effects: ${effects(a.end_effects)}</div>
    </div>`;
  }).join("") : `<div class="current"><div class="title">No action running</div></div>`;

  const rows = plan.actions.map(a => {
    let status, duration = null;
    if (a.start_time === null) status = '<span class="pill">pending</span>';
    else if (assumedEnded(a)) status = '<span class="pill bad">assumed ended at upper bound (end not observed)</span>';
    else if (a.end_time === null) { status = '<span class="pill running">running</span>'; duration = now - a.start_time; }
    else { status = '<span class="pill ended">ended</span>'; duration = a.end_time - a.start_time; }
    const outOfBounds = duration !== null && a.end_time !== null &&
      (duration < a.lower_bound || duration > a.upper_bound);
    return `<tr class="${running.includes(a) ? 'running' : ''}">
      <td>${esc(a.name)}</td><td>${status}</td>
      <td>${secs(rel(a.start_time))}</td><td>${secs(rel(a.end_time))}</td>
      <td class="${outOfBounds ? 'bad' : ''}">${secs(duration)}</td>
      <td>[${a.lower_bound}, ${a.upper_bound}]${a.uncontrollable ? "" : " (controllable)"}</td>
      <td class="effects">start: ${effects(a.start_effects)}<br>end: ${effects(a.end_effects)}</td>
    </tr>`;
  }).join("");

  return `<div class="meta">Mission: <span class="pill ${statusClass}">${esc(plan.mission_status)}</span></div>
    ${current}
    <table>
      <tr><th>action</th><th>status</th><th>start</th><th>end</th><th>duration</th><th>bounds</th><th>effects</th></tr>
      ${rows}
    </table>`;
}

// Current state of every variable: truth, the sensor's collapsed value (an
// undetected variable keeps its last one), and the last value sent to the
// monitor (which receives NO_OPTION_SELECTED as false).
function stateTable(rows) {
  if (!rows.length) return '<div class="absent">no plan yet</div>';
  return `<table>
    <tr><th>variable</th><th>true</th><th>sensor (collapsed)</th><th>last sent to monitor</th><th></th></tr>
    ${rows.map(r => {
      const match = r.has_truth && same(r.collapsed, r.true);
      return `<tr>
        <td>${esc(r.variable)}</td>
        <td>${r.has_truth ? esc(label(r.true)) : "–"}</td>
        <td class="${match ? '' : 'bad'}">${esc(label(r.collapsed))}</td>
        <td>${r.last_sent === null || r.last_sent === undefined ? "–" : esc(label(r.last_sent))}</td>
        <td class="${match ? 'ok' : 'bad'}">${r.has_truth ? (match ? "✓" : "✗ sensor ≠ truth") : ""}</td>
      </tr>`;
    }).join("")}
  </table>`;
}

const CAUSE_LABEL = {sensor_error: "sensor error", real_change: "real change", other: "other"};

function replanSection(counters, replans, streamStatus) {
  const c = counters || {total: 0, sensor_error: 0, real_change: 0, other: 0};
  const tiles = `<div class="tiles">
    <div class="tile highlight"><div class="n">${c.sensor_error}</div><div class="l">sensor error</div></div>
    <div class="tile"><div class="n">${c.real_change}</div><div class="l">real change</div></div>
    <div class="tile"><div class="n">${c.other}</div><div class="l">other trigger</div></div>
    <div class="tile"><div class="n">${c.total}</div><div class="l">total replans</div></div>
  </div>`;
  const status = streamStatus === "connected" ? "" :
    `<div class="meta">Janeway violations stream: ${esc(streamStatus)}</div>`;
  if (!replans.length) return tiles + status + '<div class="absent">no replans since the plan was loaded</div>';
  const rows = replans.map(r => {
    const when = new Date(r.time * 1000).toLocaleTimeString();
    const violations = r.violations.length
      ? r.violations.map(v => `${esc(v.variable)}: expected ${esc(label(v.expected))}, observed ` +
          `<span class="${v.observed_was_true ? '' : 'bad'}">${esc(label(v.observed))}</span>, ` +
          `true ${esc(label(v.truth))}`).join("<br>")
      : esc(r.source || "");
    return `<tr><td>#${r.attempt ?? "?"}</td><td>${when}</td>
      <td class="${r.cause === 'sensor_error' ? 'bad' : ''}">${CAUSE_LABEL[r.cause] || r.cause}</td>
      <td>${violations}</td></tr>`;
  }).join("");
  return tiles + status + `<table>
    <tr><th>replan</th><th>time</th><th>cause</th><th>trigger</th></tr>${rows}</table>`;
}

async function refresh() {
  try {
    const snapshot = await (await fetch("/snapshot")).json();
    const frame = snapshot.frame;
    const counters = snapshot.counters || {};
    const distributions = frame ? frame.probability_distribution : {};
    const truth = (frame && frame.true_state) || {};
    const variables = [...new Set([...Object.keys(distributions), ...Object.keys(counters)])].sort();
    document.getElementById("meta").textContent = frame
      ? `Frame captured ${new Date(frame.capture_time * 1000).toLocaleTimeString()}` +
        (frame.true_state ? "" : " · no truth yet") +
        (snapshot.plan_loaded_at ? ` · counters since plan loaded ${snapshot.plan_loaded_at}` : "")
      : "Waiting for frames…";
    document.getElementById("grid").innerHTML = variables.map(v =>
      card(v, distributions[v], truth[v], v in truth, counters[v])).join("");
    document.getElementById("plan").innerHTML = planSection(snapshot.plan);
    document.getElementById("state-table").innerHTML = stateTable(snapshot.current_state || []);
    document.getElementById("replans").innerHTML = replanSection(
      snapshot.replan_counters, snapshot.recent_replans || [], snapshot.stream_status);
  } catch (err) {
    document.getElementById("meta").textContent = "Lost connection to belief_view: " + err;
  }
}
refresh();
setInterval(refresh, 300);
</script>
</body>
</html>
"""
