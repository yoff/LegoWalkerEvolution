const assert = require("node:assert/strict");
const {readFileSync} = require("node:fs");
const {resolve} = require("node:path");
const {test} = require("node:test");
const vm = require("node:vm");

const script = readFileSync(resolve(__dirname, "../../simulator/legowalkers_sim/dashboard.js"), "utf8");
const cardCode = script.slice(script.indexOf("    function constructionLive("), script.indexOf("    function startupCard("));
class Element {
  constructor(tag) { this.tagName = tag; this.children = []; this.dataset = {}; this.textContent = ""; }
  append(...children) {
    this.children.push(...children.map(child => {
      if (typeof child !== "string") return child;
      const node = new Element("#text");
      node.textContent = child;
      return node;
    }));
  }
  setAttribute(name, value) { (this.attributes ||= {})[name] = value; }
}
const nodes = root => [root, ...root.children.flatMap(nodes)];
const text = root => nodes(root).map(node => node.textContent).join(" ");
function render(trace, stage = "building", animation = null, geometry = null, details = {}) {
  const context = vm.createContext({document: {createElement: tag => new Element(tag),
    createElementNS: (_, tag) => new Element(tag)}});
  vm.runInContext(cardCode, context);
  return context.pipelineCard({key: "proposal-3", proposal: 3, birth: 1, category: "4-feet",
    stage, animation, geometry, history: "forest.html#proposal-3", visuals: {}, parentPreview: true,
    construction: trace, ...details}, "/versions/v0042/");
}

test("saved images do not hide failed preview refreshes or paused candidate readiness", () => {
  const card = render(null, "paused", null, {preview: {matchesCandidate: false}}, {
    lifecycle: "ready", parentPreview: false, visuals: {assembly: "saved.png"},
    activities: [{kind: "assembly-preview", status: "failed", error: "Blender stopped"}]
  });
  assert.match(text(card), /candidate ready/);
  assert.match(text(card), /Assembly preview failed: Blender stopped/);
  assert.match(text(card), /different candidate files—not current geometry/);
  assert.equal(nodes(card).find(node => node.tagName === "img").src, "/versions/v0042/saved.png");
});
test("planning trace exposes rejected builder attempts and correctly scoped report links", () => {
  const card = render({tracked: true, operation: "gear-reduction", counts: {
    realizationAttempts: 2, exported: 1, rejected: 1, duplicates: 0},
    events: [{stage: "building", status: "rejected", attempt: 1, detail: "<unsafe> mesh"}],
    report: "proposals/000003/candidates.json"});
  assert.match(text(card), /Planning and builder attempts/);
  assert.match(text(card), /attempt 1: <unsafe> mesh/);
  assert.match(text(card), /Builder attempts: 2; exported: 1; rejected: 1/);
  assert.match(text(card), /not simulation trials/);
  assert.equal(nodes(card).find(node => node.textContent === "Recorded proposal / construction report (JSON)").href,
    "/versions/v0042/proposals/000003/candidates.json");
});
test("legacy proposals explicitly distinguish saved results from live planning", () => {
  const card = render({tracked: false, events: [], operation: null, counts: null, report: null});
  assert.match(text(card), /no live planning trace/);
  assert.match(text(card), /no stages are inferred/);
});

test("animation badges preserve evaluation stage and expose render failures separately", () => {
  for (const [status, label] of [["queued","Animation queued"], ["rendering","Animation rendering"],
      ["complete","Animation ready"], ["failed","Animation rendering failed"]]) {
    const card = render(null, "complete", {status, error:status === "failed" ? "Blender failed." : null});
    assert.match(text(card), /4-feet · complete/);
    assert(text(card).includes(label));
    const badge = nodes(card).find(node => node.dataset.liveKey === "animation-activity");
    assert.equal(badge.textContent, label);
    if (status === "failed") {
      assert.match(text(card), /Blender failed/);
      assert.match(badge.className, /bad/);
    }
  }
});

test("live construction shows actual proof, scoped geometry, conflicts and stopped snapshot status", () => {
  const box = (part, low, high) => ({part, body:"chassis",
    low:{x:low,y:low,z:low}, high:{x:high,y:high,z:high}});
  const live = {workerRunning:false, status:"productions-exhausted", updated:new Date().toISOString(),
    detail:"No witness", authority:"Partial sampled constraints; no physics.", openGoals:[{id:"oracle"}],
    search:{visited:16, maximumStates:512, frontier:1, pruned:3},
    proof:{goals:[{id:"support",kind:"mount",requires:[],external:false},
      {id:"oracle",kind:"exact-admission",requires:["support"],external:true}],
      steps:[{goal:"support",rule:"two-beam-route",choice:"a".repeat(64)}]},
    inspection:{goal:"support",rule:"route-clearance",checked:12,rejected:8,cacheHits:2,
      fixed:[box("frame",0,10)], reserved:[box("moving",-100,100)],
      candidate:[box("<candidate>",20,30)],
      conflicts:[{part:"<candidate>",obstacle:"moving",body:"leg",inputAngleRadians:1.25}]}};
  const card = render({live, tracked:true, events:[], counts:null, operation:null,
    liveReport:"motion-builds/000001/attempt-001/construction-live.json",
    eventLog:"motion-builds/000001/attempt-001/construction-events.jsonl",
    attempts:[{directory:"attempt-003",placement:"inherited",layers:1,status:"duplicate-request",requestId:"a".repeat(64)}]});
  assert.match(text(card), /Saved snapshot; worker stopped/);
  assert.match(text(card), /16\/512 states/);
  assert.match(text(card), /12 placement checks, 8 rejected, 2 route-cache hits/);
  assert.match(text(card), /two-beam-route/);
  assert.match(text(card), /awaiting external verification/);
  assert.match(text(card), /<candidate> \/ moving at input 1.250 rad/);
  assert.match(text(card), /duplicate-request/);
  const svgs = nodes(card).filter(node => node.tagName === "svg");
  assert.equal(svgs.length, 2);
  assert.equal(svgs[0].attributes.viewBox, "-120 -120 240 240");
  const rectangles = nodes(svgs[0]).filter(node => node.tagName === "rect");
  assert.equal(rectangles.length, 3);
  assert.equal(rectangles[2].attributes.x, "20");
  assert.equal(rectangles[2].attributes.fill, "#ff7979");
  assert.equal(rectangles[0].attributes["stroke-dasharray"], "4 3");
  assert.equal(nodes(card).find(node => node.textContent === "Latest proof and constraint snapshot (JSON)").href,
    "/versions/v0042/motion-builds/000001/attempt-001/construction-live.json");
  assert(!nodes(card).some(node => node.tagName === "script"));
});

function liveSnapshot(overrides = {}) {
  return {workerRunning:true, status:"searching", node:"b".repeat(64), updated:new Date().toISOString(),
    detail:"Expanding targets.", authority:"Partial sampled constraints; no physics.",
    openGoals:[{id:"targets"}], search:{visited:107, maximumStates:512, frontier:63, pruned:0},
    proof:{goals:[{id:"frame",kind:"scaffold",requires:[],external:false},
      {id:"targets",kind:"hardware",requires:["frame"],external:false}],
      steps:[{goal:"frame",rule:"selected-frame",choice:"c".repeat(64)}]},
    inspection:null,
    activity:{phase:"enumerating",goal:"targets",rule:"place-hardware",elapsedSeconds:8.2,
      checked:37,rejected:31,cacheHits:2,current:"Motor on shaft 4, reversed facing",applicable:null},
    ...overrides};
}

test("enumeration keeps the current term open and distinguishes retained geometry from the current proof", () => {
  const live = liveSnapshot({chosenProduction:{goal:"frame",rule:"selected-frame",choice:"c".repeat(64),index:2,total:6},
    previousInspection:{node:"a".repeat(64),updated:"2026-11-28T15:00:00Z",
    inspection:{goal:"old-support",rule:"old-route",checked:5,rejected:2,cacheHits:0,conflicts:[],
      fixed:[],reserved:[],candidate:[{part:"old-candidate",body:"chassis",
        low:{x:0,y:0,z:0},high:{x:10,y:10,z:10}}]}}});
  const card = render({live, tracked:true, events:[], counts:null, operation:null}, "building", null,
    {checkpoint:{role:"retained-proof",node:"a".repeat(64),updated:"2026-11-28T15:00:00Z"}});
  assert.match(text(card), /Live construction worker/);
  assert.match(text(card), /Enumerating choices · targets · 8\.\ds/);
  assert.match(text(card), /37 checks completed; 31 rejected; 2 cache hits/);
  assert.match(text(card), /Motor on shaft 4, reversed facing/);
  assert.match(text(card), /Exploring frame choice 2 of 6 in its enumerated domain/);
  assert.match(text(card), /proof aaaaaaaaaaaa.*Previous proof geometry—not the current term/);
  assert.match(text(card), /selected-frame/);
  const term = nodes(card).find(node => node.dataset.liveKey === "construction-term");
  assert.equal(term.open, true);
  const all = nodes(card);
  assert(all.indexOf(term) < all.findIndex(node => node.tagName === "svg"));
  assert(!text(card).includes("applicable productions"));
  const other = render({live:liveSnapshot(), tracked:true, events:[], counts:null, operation:null});
  assert.equal(nodes(other).filter(node => node.tagName === "svg").length, 0);
  assert(!text(other).includes("aaaaaaaaaaaa"));
});

test("legacy geometry without projected provenance is not labeled as the current proof", () => {
  const live = liveSnapshot({inspection:{goal:"support",rule:"route",checked:0,rejected:0,cacheHits:0,
    fixed:[],reserved:[],candidate:[],conflicts:[]}});
  const card = render({live, tracked:true, events:[], counts:null, operation:null});
  assert.match(text(card), /without projected proof provenance—not asserted to be the current term/);
  assert(!text(card).includes("Geometry checkpoint during current proof"));
});

test("completed enumeration reports an actual production count, not a percentage", () => {
  const live = liveSnapshot();
  live.activity.phase = "choices-ready";
  live.activity.applicable = 6;
  const card = render({live, tracked:true, events:[], counts:null, operation:null});
  assert.match(text(card), /Choices ready/);
  assert.match(text(card), /6 applicable productions; enumeration finished/);
  assert(!text(card).includes("%"));
});

test("screening and locally completed construction expose collapsed history, never live expansion", () => {
  for (const [stage, status] of [["screening","awaiting-oracle"], ["screening","searching"],
      ["building","awaiting-oracle"]]) {
    const live = liveSnapshot({status, detail:"Search stopped: " + status});
    const card = render({live, tracked:true, events:[], counts:null, operation:null}, stage);
    const history = nodes(card).find(node => node.dataset.liveKey === "construction-history");
    assert(history);
    assert(!history.open);
    assert.match(text(card), /Saved construction term and constraints/);
    assert.match(text(card), /No geometry checkpoint was saved/);
    assert(!text(card).includes("Live construction worker"));
    assert(!text(card).includes("Enumerating choices"));
    assert(!text(card).includes("solver is expanding"));
    if (status === "awaiting-oracle") assert.match(text(card), /Local construction finished; external screening/);
  }
});
