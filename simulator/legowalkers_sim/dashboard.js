(() => {
    function toggleZoom(view, x, y) {
        const scale = Number(view.style.getPropertyValue("--forest-scale") || 1);
        const next = scale === 1 ? 0.4 : 1;
        const left = (view.scrollLeft + x) / scale;
        const top = (view.scrollTop + y) / scale;
        view.style.setProperty("--forest-scale", next);
        view.style.setProperty("--forest-cursor", next === 1 ? "zoom-out" : "zoom-in");
        view.scrollLeft = left * next - x;
        view.scrollTop = top * next - y;
    }
    document.addEventListener("click", event => {
        const view = event.target.closest?.(".forest-scroll");
        if (!view || event.defaultPrevented || event.button !== 0 ||
            event.ctrlKey || event.metaKey || event.shiftKey || event.altKey ||
            event.target.closest("a, button, input, select, textarea, summary, [role='button']") ||
            !getSelection().isCollapsed) return;
        const bounds = view.getBoundingClientRect();
        toggleZoom(view, event.clientX - bounds.left - view.clientLeft,
            event.clientY - bounds.top - view.clientTop);
    });
    document.addEventListener("keydown", event => {
        if (!event.target.matches?.(".forest-scroll") || event.defaultPrevented ||
            event.ctrlKey || event.metaKey || event.shiftKey || event.altKey ||
            !["Enter", " "].includes(event.key)) return;
        event.preventDefault();
        if (!event.repeat) toggleZoom(event.target, event.target.clientWidth / 2, event.target.clientHeight / 2);
    });
    function prepareCategories(root) {
        for (const card of root.querySelectorAll(".card[data-live-key]")) {
            if (card.querySelector(":scope > details.category")) continue;
            const [label, heading] = card.children;
            const summary = document.createElement("summary");
            summary.style.cursor = "pointer";
            summary.append(label, heading);
            const content = document.createElement("div");
            content.append(...card.childNodes);
            const details = document.createElement("details");
            details.className = "category";
            details.open = true;
            details.style.margin = "0";
            details.append(summary, content);
            card.append(details);
            card.style.alignSelf = "start";
        }
    }
    prepareCategories(document);
    function revealCategory(hash, smooth = false) {
        const card = document.getElementById(hash.slice(1));
        if (!card?.matches(".card[data-live-key]")) return false;
        const details = card.querySelector(":scope > details.category");
        if (details) details.open = true;
        card.focus({preventScroll: true});
        card.scrollIntoView({behavior: smooth && !matchMedia("(prefers-reduced-motion: reduce)").matches
            ? "smooth" : "auto", block: "center"});
        return true;
    }
    revealCategory(location.hash);
    addEventListener("hashchange", () => revealCategory(location.hash, true));
    document.addEventListener("click", event => {
        const link = event.target.closest?.("a[data-champion-link]");
        if (!link || event.button !== 0 || event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
        const target = new URL(link.getAttribute("href"), location.href);
        const pagePath = path => path.replace(/(?:index|preview)\.html$/, "");
        if (target.origin !== location.origin || pagePath(target.pathname) !== pagePath(location.pathname)) return;
        if (!revealCategory(target.hash, true)) return;
        event.preventDefault();
        location.hash = target.hash;
    });
    document.addEventListener("toggle", event => {
        if (event.target.matches("details.category") && !event.target.open) {
            for (const video of event.target.querySelectorAll("video")) video.pause();
        }
    }, true);
    if (!["http:", "https:"].includes(location.protocol) || !document.getElementById("start-episode")) return;
    if (location.pathname.startsWith("/archives/") || location.pathname.startsWith("/versions/")) return;
    // Older generated pages still place rendering below the pipeline.
    const renderingPanel = document.getElementById("animation-rendering");
    const episodeControls = document.getElementById("live-controls");
    if (renderingPanel && episodeControls) episodeControls.before(renderingPanel);
    const button = document.getElementById("start-episode");
    const pause = document.getElementById("pause-episode") || document.createElement("button");
    if (!pause.id) {
        pause.id = "pause-episode";
        pause.type = "button";
        pause.hidden = pause.disabled = true;
        pause.textContent = "Pause episode";
        button.after(pause);
    }
    pause.title = "Stop episode workers. Interrupted trials restart on Resume in the same slots without another charge. Rendering has separate controls.";
    const status = document.getElementById("worker-status");
    const error = document.getElementById("worker-error");
    const log = document.getElementById("worker-log");
    const candidatePipeline = document.getElementById("candidate-pipeline");
    const previewStatus = document.getElementById("assembly-preview-status");
    const previewError = document.getElementById("assembly-preview-error");
    const previewLog = document.getElementById("assembly-preview-log");
    const previewRetry = document.getElementById("retry-assembly-previews");
    const renderStart = document.getElementById("start-rendering");
    const renderStop = document.getElementById("stop-rendering");
    const renderStatus = document.getElementById("render-status");
    const renderError = document.getElementById("render-error");
    const renderLog = document.getElementById("render-log");
    const renderLinks = document.getElementById("render-links");
    const recentRenders = document.getElementById("recent-renders");
    const upgrade = document.getElementById("prepare-upgrade");
    const upgradeStatus = document.getElementById("upgrade-status");
    const runtimeStatus = document.getElementById("runtime-status");
    const experimentHistory = document.getElementById("experiment-history");
    let revision = null;
    let forestRevision = null;
    let forestUpdatedAt = -Infinity;
    let token = null;
    let starting = false;
    let pausing = false;
    let deferred = false;
    let running = false;
    let canStart = true;
    let renderingAction = false;
    let recentRendering = null;
    let upgrading = false;
    let pendingSectionHash = location.hash;

    function revealSection(hash) {
        const target = document.getElementById(hash.slice(1));
        if (!target) return false;
        for (let ancestor = target; ancestor; ancestor = ancestor.parentElement) {
            if (ancestor.tagName === "DETAILS") ancestor.open = true;
        }
        target.focus?.({preventScroll: true});
        target.scrollIntoView({block: "start"});
        return true;
    }
    addEventListener("hashchange", () => revealSection(location.hash));
    document.addEventListener("click", event => {
        const link = event.target.closest?.("#dashboard-navigation a, a[data-pipeline-link]");
        if (link && event.button === 0 && !event.ctrlKey && !event.metaKey && !event.shiftKey && !event.altKey) {
            revealSection(link.hash);
        }
    });

    function updateNavigation() {
        const navigation = document.getElementById("dashboard-navigation");
        if (!navigation) return;
        const incoming = navigation.cloneNode(false);
        const targets = [
            [document.getElementById("animation-rendering"), "Rendering"],
            [document.getElementById("live-controls"), "Episode / pipeline"],
            [document.getElementById("qualified-walkers"), "Qualified walkers"],
            [document.getElementById("pipeline-board"), "Walker board"],
        ];
        for (const section of candidatePipeline.querySelectorAll(".pipeline-stage")) {
            section.id = `pipeline-${section.dataset.liveKey}`;
            targets.push([section, section.querySelector("summary,h4").textContent]);
        }
        const names = new Map();
        for (const heading of document.querySelectorAll("#dashboard-content h2")) {
            const name = "section-" + heading.textContent.toLowerCase().replace(/[^a-z0-9]+/g, "-").replace(/-$/, "");
            const count = (names.get(name) || 0) + 1;
            names.set(name, count);
            if (!heading.id) heading.id = name + (count > 1 ? `-${count}` : "");
            targets.push([heading, heading.textContent]);
        }
        for (const [target, label] of targets) {
            if (!target) continue;
            const link = document.createElement("a");
            link.href = `#${target.id}`;
            link.textContent = label;
            incoming.append(link);
        }
        patch(navigation, incoming);
        if (pendingSectionHash && revealSection(pendingSectionHash)) pendingSectionHash = "";
    }

    function archiveLinks(root) {
        for (const link of root.querySelectorAll("[data-archive-link]")) {
            link.setAttribute("href", "/archives/" + link.dataset.archiveLink);
        }
    }
    archiveLinks(document);

    function patch(current, incoming) {
        if (current.isEqualNode(incoming)) return current;
        if (current.nodeType !== incoming.nodeType || current.nodeName !== incoming.nodeName) {
            current.replaceWith(incoming);
            return incoming;
        }
        if (current.nodeType !== Node.ELEMENT_NODE) {
            current.textContent = incoming.textContent;
            return current;
        }
        if (current.matches(".forest-explorer")) return current;
        // Keep the existing media element and decoder when its source is unchanged.
        if (current.matches(".motion-player") && current.dataset.motionSource === incoming.dataset.motionSource) return current;
        if (current.tagName === "VIDEO" &&
            current.querySelector("source")?.getAttribute("src") === incoming.querySelector("source")?.getAttribute("src")) return current;
        if (current.matches(".card") && [...current.querySelectorAll("video")].some(video => !video.paused)) {
            deferred = true;
            return current;
        }
        for (const attribute of [...current.attributes]) {
            if (current.tagName === "DETAILS" && attribute.name === "open") continue;
            if (current.matches(".forest-scroll") && attribute.name === "style") continue;
            if (!incoming.hasAttribute(attribute.name)) current.removeAttribute(attribute.name);
        }
        for (const attribute of incoming.attributes) {
            if (current.tagName === "DETAILS" && attribute.name === "open") continue;
            if (current.matches(".forest-scroll") && attribute.name === "style") continue;
            if (current.getAttribute(attribute.name) !== attribute.value) current.setAttribute(attribute.name, attribute.value);
        }
        const keyed = new Map([...current.children].filter(child => child.dataset.liveKey)
            .map(child => [child.dataset.liveKey, child]));
        let cursor = current.firstChild;
        for (const child of [...incoming.childNodes]) {
            const key = child.nodeType === Node.ELEMENT_NODE && child.dataset.liveKey;
            const match = key ? keyed.get(key) : cursor;
            let updated;
            if (match && (!key || match.dataset.liveKey === key)) {
                updated = patch(match, child);
                if (match === cursor) cursor = updated;
            } else {
                updated = child;
            }
            if (updated !== cursor) current.insertBefore(updated, cursor);
            cursor = updated.nextSibling;
        }
        while (cursor) {
            const next = cursor.nextSibling;
            cursor.remove();
            cursor = next;
        }
        return current;
    }

    async function request(url, options = {}) {
        const response = await fetch(url, {cache: "no-store", ...options});
        const value = await response.json();
        if (!response.ok) throw new Error(value.error || `Request failed (${response.status})`);
        return value;
    }

    function constructionLive(card, trace, prefix, stage, checkpoint) {
        const live = trace.live;
        const active = live.workerRunning && live.status === "searching" && ["planning", "building"].includes(stage);
        const section = document.createElement("section");
        section.dataset.liveKey = "live-construction";
        const heading = document.createElement("h5");
        heading.textContent = `${active ? "Current" : "Saved"} construction term and constraints`;
        const status = document.createElement("p");
        const age = Math.max(0, Math.floor((Date.now() - Date.parse(live.updated)) / 1000));
        const lifecycle = active ? "Live construction worker" : live.status === "awaiting-oracle"
            ? "Local construction finished; external screening/admission is separate"
            : "Saved snapshot; worker stopped";
        status.textContent = `${lifecycle} · ${live.status} · snapshot ${age}s ago · ${live.search.visited}/${live.search.maximumStates} states; ${live.search.frontier} queued; ${live.search.pruned} pruned. ${live.detail}`;
        section.append(heading, status);
        if (active && live.chosenProduction) {
            const choice = live.chosenProduction;
            const selection = document.createElement("p");
            selection.textContent = `Exploring ${choice.goal} choice ${choice.index} of ${choice.total} in its enumerated domain · ${choice.rule} [${choice.choice.slice(0,12)}]. This identifies the selected alternative, not the number of alternatives already tried.`;
            section.append(selection);
        }
        if (active && live.activity) {
            const activity = live.activity;
            const phases = {enumerating:"Enumerating choices", preparing:"Preparing motion",
                planning:"Planning joint supports", verifying:"Verifying local witness",
                checking:"Checking constraints", "choices-ready":"Choices ready"};
            const progress = document.createElement("p");
            progress.dataset.liveKey = "construction-activity";
            const elapsed = activity.elapsedSeconds + Math.max(0, (Date.now() - Date.parse(live.updated)) / 1000);
            progress.textContent = `${phases[activity.phase] || activity.phase} · ${activity.goal} · ${elapsed.toFixed(1)}s. ${activity.checked} checks completed; ${activity.rejected} rejected; ${activity.cacheHits} cache hits. ${activity.current}`;
            if (activity.applicable !== null && activity.applicable !== undefined)
                progress.textContent += ` ${activity.applicable} applicable productions; enumeration finished.`;
            section.append(progress);
        }
        const term = document.createElement("details");
        term.dataset.liveKey = "construction-term";
        term.open = active;
        const title = document.createElement("summary");
        title.textContent = `Construction term: ${live.proof.steps.length} chosen productions; ${live.openGoals.length} open goals`;
        term.append(title);
        const selected = new Map(live.proof.steps.map(step => [step.goal, step]));
        const goals = document.createElement("ol");
        for (const goal of live.proof.goals) {
            const line = document.createElement("li");
            const step = selected.get(goal.id);
            line.textContent = `${goal.id} (${goal.kind}): ${step ? `${step.rule} [${step.choice.slice(0,12)}]`
                : goal.external ? "awaiting external verification" : "open"}${goal.requires.length ? `; requires ${goal.requires.join(", ")}` : ""}`;
            goals.append(line);
        }
        term.append(goals); section.append(term);
        const inspection = live.inspection || live.previousInspection?.inspection;
        if (inspection) {
            const provenance = document.createElement("p");
            provenance.dataset.liveKey = "construction-geometry-source";
            if (checkpoint?.role === "retained-proof")
                provenance.textContent = `Last geometry checkpoint · proof ${checkpoint.node.slice(0,12)} · ${checkpoint.updated}. Previous proof geometry—not the current term.`;
            else if (checkpoint?.role === "current-proof")
                provenance.textContent = `Geometry checkpoint during ${active ? "current" : "saved"} proof expansion · proof ${checkpoint.node.slice(0,12)}${checkpoint.updated ? ` · ${checkpoint.updated}` : ""}.`;
            else if (checkpoint?.role === "counterfactual")
                provenance.textContent = `Counterfactual axle check · proof ${checkpoint.node.slice(0,12)}. Not committed geometry or admission evidence.`;
            else
                provenance.textContent = "Saved geometry without projected proof provenance—not asserted to be the current term.";
            section.append(provenance);
            const counters = document.createElement("p");
            counters.textContent = `${inspection.goal} · ${inspection.rule}. At this checkpoint: ${inspection.checked} placement checks, ${inspection.rejected} rejected, ${inspection.cacheHits} route-cache hits.`;
            section.append(counters);
            const colors = {fixed: "#98a8bc", reserved: "#bd93f9", candidate: "#65c8ff", conflict: "#ff7979"};
            const conflicts = new Set(inspection.conflicts.flatMap(hit => [hit.part, hit.obstacle]));
            const views = document.createElement("div");
            views.className = "construction-projections";
            for (const [axis, label] of [["y", "Side view (X/Y)"], ["z", "Top view (X/Z)"]]) {
                const figure = document.createElement("figure");
                const svg = document.createElementNS("http://www.w3.org/2000/svg", "svg");
                const shapes = [
                    ...inspection.reserved.map(box => ({...box, kind:"reserved"})),
                    ...inspection.fixed.map(box => ({...box, kind:"fixed"})),
                    ...inspection.candidate.map(box => ({...box, kind:"candidate"})),
                ];
                const values = shapes.flatMap(box => [box.low.x, box.high.x, box.low[axis], box.high[axis]]);
                if (!values.every(Number.isFinite)) throw new Error("Invalid construction envelope coordinates.");
                if (shapes.length) {
                    const left = Math.min(...shapes.map(box => box.low.x)) - 20;
                    const top = Math.min(...shapes.map(box => box.low[axis])) - 20;
                    const right = Math.max(...shapes.map(box => box.high.x)) + 20;
                    const bottom = Math.max(...shapes.map(box => box.high[axis])) + 20;
                    svg.setAttribute("viewBox", `${left} ${top} ${right-left} ${bottom-top}`);
                    svg.setAttribute("role", "img");
                    svg.setAttribute("aria-label", `${label}: sampled gait reservations and candidate stock envelopes`);
                    for (const box of shapes) {
                        const rect = document.createElementNS("http://www.w3.org/2000/svg", "rect");
                        const color = conflicts.has(box.part) ? colors.conflict : colors[box.kind];
                        for (const [name, value] of Object.entries({
                            x:box.low.x, y:box.low[axis], width:Math.max(0.5, box.high.x-box.low.x),
                            height:Math.max(0.5, box.high[axis]-box.low[axis]),
                            fill:color, stroke:color, "fill-opacity":box.kind === "reserved" ? 0.08 : 0.25,
                            "stroke-width":1, "vector-effect":"non-scaling-stroke",
                        })) rect.setAttribute(name, String(value));
                        if (box.kind === "reserved") rect.setAttribute("stroke-dasharray", "4 3");
                        const title = document.createElementNS("http://www.w3.org/2000/svg", "title");
                        title.textContent = `${box.part} · ${box.body} · ${box.kind}`;
                        rect.append(title); svg.append(rect);
                    }
                    const caption = document.createElement("figcaption");
                    caption.textContent = label;
                    figure.append(svg, caption); views.append(figure);
                }
            }
            section.append(views);
            const legend = document.createElement("p");
            legend.textContent = "Gray: fixed/selected stock. Purple dashed: sampled swept bounds. Blue: candidate at this checkpoint. Red: reported conflict. Projected bounding boxes can overlap without a 3D collision.";
            section.append(legend);
            for (const hit of inspection.conflicts) {
                const line = document.createElement("p");
                line.className = "bad";
                line.textContent = `${hit.part} / ${hit.obstacle} at input ${hit.inputAngleRadians.toFixed(3)} rad (${hit.body}).`;
                section.append(line);
            }
        } else {
            const note = document.createElement("p");
            note.textContent = active
                ? "The current term remains visible while the solver works; no geometry checkpoint has been emitted for it yet."
                : "No geometry checkpoint was saved for this construction proof.";
            section.append(note);
        }
        const authority = document.createElement("p");
        authority.className = "muted";
        authority.textContent = live.authority;
        section.append(authority);
        for (const [url, label] of [[trace.liveReport, "Latest proof and constraint snapshot (JSON)"],
            [trace.eventLog, "Recorded search events (JSONL)"]]) {
            const line = document.createElement("p"), link = document.createElement("a");
            link.href = prefix + url; link.textContent = label; line.append(link); section.append(line);
        }
        card.append(section);
    }

    function animationBadge(animation) {
        const badge = document.createElement("span");
        badge.dataset.liveKey = "animation-activity";
        badge.className = `pill${animation.status === "failed" ? " bad" : ""}`;
        const labels = {queued:"Animation queued", rendering:"Animation rendering", running:"Animation rendering",
            paused:"Animation paused",
            complete:"Animation ready", failed:"Animation rendering failed"};
        badge.textContent = labels[animation.status] || `Animation: ${animation.status}`;
        badge.title = animation.error || "Animation activity is independent of evaluation and qualification.";
        return badge;
    }

    function pipelineCard(item, prefix, recent = false) {
        const card = document.createElement("li");
        card.className = "active-trial-card";
        card.dataset.liveKey = `pipeline-${prefix}-${item.key}`;
        const heading = document.createElement("h4");
        const link = document.createElement(item.history ? "a" : "span");
        if (item.history) link.href = prefix + item.history;
        link.textContent = item.name || (item.proposal ? `Proposal ${item.proposal} · parent birth ${item.birth}`
            : `${item.trial ? `Trial ${item.trial} · ` : ""}Birth ${item.birth}`);
        heading.append(link);
        const description = document.createElement("p");
        description.className = "muted";
        description.textContent = `${item.category} · ${item.stage}${item.pid ? ` · process ${item.pid}` : ""}`;
        if (item.stage === "paused" && item.lifecycle)
            description.textContent += ` · candidate ${item.lifecycle}`;
        card.append(heading, description);
        const animation = item.activities?.find(activity => activity.kind === "animation") || item.animation;
        const preview = item.activities?.find(activity => activity.kind === "assembly-preview");
        if (animation) {
            const activity = document.createElement("p");
            activity.dataset.liveKey = "animation-status";
            activity.append(animationBadge(animation));
            if (animation.error) activity.append(` ${animation.error}`);
            card.append(activity);
        }
        if (preview) {
            const activity = document.createElement("p");
            activity.dataset.liveKey = "preview-activity";
            activity.className = preview.status === "failed" ? "bad" : "muted";
            const labels = {queued:"queued", running:"rendering", paused:"paused", complete:"ready", failed:"failed"};
            activity.textContent = `Assembly preview ${labels[preview.status] || preview.status}${preview.error ? `: ${preview.error}` : ""}.`;
            card.append(activity);
        }
        if (item.repairs?.length) {
            const repairs = document.createElement("p");
            repairs.dataset.liveKey = "repair-births";
            repairs.append("Repair attempts: ");
            for (const [index, repair] of item.repairs.entries()) {
                if (index) repairs.append(" · ");
                const link = document.createElement("a");
                link.href = prefix + repair.history;
                link.textContent = `Birth ${repair.birth} (${repair.status})`;
                repairs.append(link);
            }
            card.append(repairs);
        }
        screeningChecks(card, item.screening, recent);
        if (item.parentPreview) {
            const note = document.createElement("p");
            note.textContent = "Parent shown below; the child has not been realized yet.";
            card.append(note);
        } else if (["constructing", "admission"].includes(item.lifecycle)) {
            const note = document.createElement("p");
            note.textContent = "Saved candidate preview below—not the current construction term or admission evidence.";
            card.append(note);
        }
        const visuals = document.createElement("div");
        visuals.className = "pipeline-visuals";
        for (const [kind, url] of Object.entries(item.visuals)) {
            if (!url) continue;
            const figure = document.createElement("figure");
            const imageLink = document.createElement("a");
            imageLink.href = prefix + url;
            const image = document.createElement("img");
            image.src = prefix + url;
            image.alt = `${item.parentPreview ? "Parent: " : ""}${kind === "assembly" ? "LEGO assembly preview" : "Solved motion diagram"} for birth ${item.birth}`;
            imageLink.append(image);
            const caption = document.createElement("figcaption");
            caption.textContent = kind === "assembly" ? "Initial LEGO assembly; not measured motion."
                : "Solved kinematics; not the full LEGO assembly or live physics.";
            if (kind === "diagram") {
                const player = document.createElement("div");
                player.className = "motion-player";
                player.dataset.motionSource = (prefix + url).replace(/cycle\.svg$/, "motion.json");
                player.append(imageLink);
                figure.append(player, caption);
            } else figure.append(imageLink, caption);
            visuals.append(figure);
        }
        if (!visuals.children.length) {
            visuals.className = "empty";
            visuals.textContent = "Preview unavailable; design files remain linked from the birth page.";
        }
        card.append(visuals);
        const artifact = item.geometry?.preview;
        if (item.visuals.assembly && artifact && "matchesCandidate" in artifact) {
            const note = document.createElement("p");
            note.dataset.liveKey = "saved-media-provenance";
            note.textContent = artifact.matchesCandidate === true
                ? "Saved media matches the saved candidate files—not construction-proof or admission evidence."
                : artifact.matchesCandidate === false
                    ? "Saved media belongs to different candidate files—not current geometry."
                    : "Legacy saved media without a candidate source binding—not asserted to be current geometry.";
            card.append(note);
        }
        if (!preview && !item.parentPreview && !item.visuals.assembly) {
            const note = document.createElement("p");
            note.className = item.previewError ? "bad" : "muted";
            note.textContent = item.previewError ? `Assembly preview failed: ${item.previewError}`
                : `Assembly preview: ${item.previewStatus || "not queued yet"}.`;
            card.append(note);
        }
        if (item.detail) {
            const detail = document.createElement("p");
            detail.textContent = item.detail;
            card.append(detail);
        }
        if (item.construction) {
            if (item.construction.live) {
                const live = item.construction.live;
                if (live.workerRunning && live.status === "searching" && ["planning", "building"].includes(item.stage)) {
                    constructionLive(card, item.construction, prefix, item.stage, item.geometry?.checkpoint);
                } else {
                    const history = document.createElement("details");
                    history.dataset.liveKey = "construction-history";
                    const title = document.createElement("summary");
                    title.textContent = "Construction history (saved snapshot)";
                    history.append(title);
                    constructionLive(history, item.construction, prefix, item.stage, item.geometry?.checkpoint);
                    card.append(history);
                }
            }
            const evidence = document.createElement("details");
            evidence.dataset.liveKey = `construction-${item.key}`;
            const title = document.createElement("summary");
            title.textContent = "Planning and builder attempts";
            evidence.append(title);
            const trace = item.construction;
            const note = document.createElement("p");
            note.className = "muted";
            note.textContent = trace.tracked
                ? "Recorded generator stages and bounded physical realization attempts. These are not simulation trials."
                : "This version has no live planning trace. Only saved proposal results are shown; no stages are inferred.";
            evidence.append(note);
            if (trace.operation) {
                const operation = document.createElement("p");
                operation.textContent = `Selected operation: ${trace.operation}`;
                evidence.append(operation);
            }
            const list = document.createElement("ol");
            for (const event of trace.events) {
                const entry = document.createElement("li");
                entry.textContent = `${event.stage} · ${event.status}${event.attempt ? ` · attempt ${event.attempt}` : ""}: ${event.detail}`;
                list.append(entry);
            }
            evidence.append(list);
            for (const attempt of trace.attempts || []) {
                const line = document.createElement("p");
                line.textContent = `${attempt.directory}: ${attempt.placement || "recorded placement"}, ${attempt.layers} plate layer(s) · ${attempt.status}${attempt.requestId ? ` · request ${attempt.requestId.slice(0,12)}` : ""}.`;
                evidence.append(line);
            }
            if (trace.counts) {
                const counts = document.createElement("p");
                counts.textContent = `Builder attempts: ${trace.counts.realizationAttempts}; exported: ${trace.counts.exported}; rejected: ${trace.counts.rejected}; duplicates: ${trace.counts.duplicates}.`;
                evidence.append(counts);
            }
            if (trace.report) {
                const report = document.createElement("a");
                report.href = prefix + trace.report;
                report.textContent = "Recorded proposal / construction report (JSON)";
                evidence.append(report);
            }
            card.append(evidence);
        }
        if (item.qualification) {
            const verdict = document.createElement("p");
            const {qualified, rejectionReasons} = item.qualification;
            verdict.className = qualified ? "good" : "bad";
            verdict.textContent = qualified ? "Qualified walker."
                : rejectionReasons.length ? `Not qualified: ${rejectionReasons.join(", ")}.`
                : "Not qualified. See the trial result for details.";
            card.append(verdict);
        }
        if (item.report) {
            const reportLine = document.createElement("p");
            const reportLink = document.createElement("a");
            reportLink.href = prefix + item.report;
            reportLink.textContent = "Detailed screening report (JSON)";
            reportLine.append(reportLink);
            card.append(reportLine);
        }
        if (item.log) {
            const logLine = document.createElement("p");
            const logLink = document.createElement("a");
            logLink.href = prefix + item.log;
            logLink.textContent = "Worker log";
            logLine.append(logLink);
            card.append(logLine);
        }
        return card;
    }

    function screeningChecks(card, screening, collapsed = false) {
        if (!screening) return;
        if (collapsed) {
            const details = document.createElement("details");
            details.dataset.liveKey = "screening-diagnostics";
            const summary = document.createElement("summary");
            summary.textContent = "Screening diagnostics";
            details.append(summary);
            card.append(details);
            card = details;
        }
        const detail = document.createElement("p");
        detail.className = "muted";
        const checks = screening.checks || [];
        const passed = checks.filter(check => check.status === "pass").length;
        detail.textContent = `Checks passed: ${passed}. ${screening.detail}`;
        card.append(detail);
        if (!checks.length) return;
        const list = document.createElement("ol");
        for (const check of checks) {
            const line = document.createElement("li");
            line.textContent = `${check.label}: ${check.status}${check.detail ? ` — ${check.detail}` : ""}`;
            line.className = ["failed", "rejected", "reject", "interrupted"].includes(check.status) ? "bad" : "muted";
            if (check.started) {
                const end = check.completed ? Date.parse(check.completed) : Date.now();
                line.textContent += ` (${Math.max(0, Math.floor((end - Date.parse(check.started)) / 1000))}s)`;
            }
            list.append(line);
        }
        card.append(list);
    }

    function startupCard(item, prefix) {
        const card = document.createElement("li");
        card.className = "active-trial-card";
        card.dataset.liveKey = item.key;
        const heading = document.createElement("h4");
        heading.textContent = item.label;
        const description = document.createElement("p");
        const status = item.status === "complete" ? "completed" : item.status;
        description.textContent = `${item.kind === "admission" ? "Contribution admission" : "Startup"} · ${status}`;
        if (item.elapsedSeconds !== null) {
            const elapsed = Math.floor(item.elapsedSeconds);
            description.textContent += ` · ${Math.floor(elapsed / 60)}m ${elapsed % 60}s elapsed`;
        }
        description.className = ["failed", "rejected", "interrupted"].includes(item.status) ? "bad" : "muted";
        card.append(heading, description);
        screeningChecks(card, item.screening);
        if (item.detail) {
            const detail = document.createElement("p");
            detail.textContent = item.detail;
            card.append(detail);
        }
        if (item.history) {
            const line = document.createElement("p");
            const link = document.createElement("a");
            link.href = prefix + item.history;
            link.textContent = `Continue with birth ${item.birth}`;
            line.append(link);
            card.append(line);
        }
        if (item.log) {
            const line = document.createElement("p");
            const link = document.createElement("a");
            link.href = prefix + item.log;
            link.textContent = "Episode log";
            line.append(link);
            card.append(line);
        }
        return card;
    }

    function pipelineNotice(state) {
        if (!state.pipeline.tracked) {
            return "This frozen version does not record exact screening/preflight stages. Pending is not necessarily idle; detailed tracking applies after the implementation update.";
        }
        if (state.running && !state.pipeline.startup?.tracked && state.pipeline.stages.every(stage => stage.count === 0)) {
            return "The episode worker is running, but no candidate-stage activity is currently recorded. Startup work such as contribution admission happens before candidates enter this pipeline. See the episode log for details.";
        }
        return null;
    }

    function renderQualified(qualified) {
        const current = document.getElementById("qualified-walkers-content");
        if (!current) return;
        const incoming = current.cloneNode(false);
        const note = document.createElement("p");
        note.textContent = qualified.count
            ? `Showing ${qualified.items.length} of ${qualified.count} qualified designs, newest qualification first. Each result uses its source version's rules; historical qualification is not approval under current rules. Reused observations are not counted twice.`
            : "No recorded qualified walkers yet. Screening passes and unqualified prototypes do not count.";
        incoming.append(note);
        const cards = document.createElement("ul");
        cards.className = "grid active-trial-gallery";
        for (const item of qualified.items) {
            const card = pipelineCard(item, item.prefix, true);
            const measurement = document.createElement("p");
            const pointing = item.forwardConvention ? ` · point at yaw ${item.forwardConvention.pointRobotYawDegrees}°` : "";
            measurement.textContent = `${item.version ? `${item.version} · ` : ""}${item.speedMmPerSecond.toFixed(2)} mm/s · ${item.forwardMeters.toFixed(3)} m forward${pointing} · measured ${item.updated}`;
            card.append(measurement);
            if (item.video) {
                const line = document.createElement("p");
                const video = document.createElement("a");
                video.href = item.prefix + item.video;
                const artifact = item.geometry?.animation;
                video.textContent = artifact?.matchesCandidate === true
                    && artifact.evaluation?.trial === item.trial ? `Saved-pose animation from trial ${item.trial}; not qualification evidence`
                    : "Saved animation—not source-bound to this result";
                line.append(video);
                card.append(line);
            }
            cards.append(card);
        }
        incoming.append(cards);
        patch(current, incoming);
    }

    function renderPipeline(state) {
        const incoming = document.createElement("div");
        incoming.id = "candidate-pipeline";
        const prefix = state.campaign ? `/versions/${state.version}/` : "";
        const startup = state.pipeline.startup;
        let recent = state.pipeline.finished || {
            count: state.pipeline.recent.length, walkers: state.pipeline.recent,
        };
        // Frozen snapshots may still label and place the initial queue after Building.
        const pipelineStages = state.pipeline.stages.map(stage => stage.id === "queued"
            ? {...stage, label: "Queued / awaiting processing"} : stage)
            .map(stage => ({...stage, items: [...stage.items], walkers: [...(stage.walkers || stage.items)]}))
            .sort((a, b) => Number(b.id === "queued") - Number(a.id === "queued"));
        let recentItems = [...state.pipeline.recent];
        recent = {...recent, walkers: [...recent.walkers]};
        if (startup?.tracked && !state.pipeline.ownershipVersion) {
            const owned = [...pipelineStages.flatMap(stage => stage.walkers), ...recent.walkers];
            for (const item of startup.items.filter(item => item.kind === "admission")) {
                if (owned.some(owner => owner.key === item.key || item.birth != null && owner.birth === item.birth && !owner.parentPreview)) continue;
                const stageId = item.status === "running"
                    ? ["planning", "building", "screening"].find(stage => item.detail?.startsWith(stage + ":")) || "planning"
                    : {queued: "queued", complete: "user-parent", interrupted: "paused"}[item.status] || item.status;
                const card = {...item, name: item.label, stage: stageId, visuals: item.visuals || {},
                    category: "Contribution admission", qualification: null};
                const stage = pipelineStages.find(stage => stage.id === stageId);
                if (stage) {
                    stage.items.push(card); stage.walkers.push(card); stage.count++;
                } else {
                    recentItems.push(card); recent.walkers.push(card); recent.count++;
                }
            }
        }
        const stages = [...pipelineStages.map(stage => ({
            ...stage, walkers: stage.walkers || stage.items,
        })), {id: "recent", label: "Recently finished / rejected", count: recent.count,
            walkers: recent.walkers, items: recentItems, recent: true}];
        const summary = document.createElement("nav");
        summary.className = "pipeline-summary";
        summary.setAttribute("aria-label", "Pipeline stage overview");
        for (const stage of stages) {
            const count = document.createElement("a");
            count.className = "pill";
            count.textContent = `${stage.label}: ${stage.count}`;
            count.href = `#pipeline-board-${stage.id}`;
            count.title = `View ${stage.label} on the walker board`;
            count.dataset.pipelineLink = "";
            summary.append(count);
        }
        incoming.append(summary);
        const board = document.createElement("section");
        board.id = "pipeline-board";
        board.dataset.liveKey = "walker-board";
        const boardTitle = document.createElement("h4");
        boardTitle.textContent = "Walker board";
        const boardNote = document.createElement("p");
        boardNote.className = "muted pipeline-board-note";
        boardNote.textContent = "Overview → stage column → walker details. Pictures are saved assembly previews or solved diagrams, not proof of walking. Each walker appears below; detailed stage galleries show a bounded selection. Proposal pictures show the parent, not an unrealized child.";
        const columns = document.createElement("div");
        columns.className = "pipeline-board";
        const empty = document.createElement("details");
        empty.dataset.liveKey = "empty-pipeline-stages";
        const emptyTitle = document.createElement("summary");
        emptyTitle.textContent = `Empty stages (${stages.filter(stage => !stage.count).length})`;
        const emptyColumns = document.createElement("div");
        emptyColumns.className = "pipeline-board";
        for (const stage of stages) {
            const lane = document.createElement("section");
            lane.id = `pipeline-board-${stage.id}`;
            lane.className = "pipeline-lane";
            lane.tabIndex = -1;
            lane.dataset.liveKey = `board-${stage.id}`;
            lane.setAttribute("aria-label", stage.label);
            const title = document.createElement("h5"), zoom = document.createElement("a");
            zoom.href = `#pipeline-${stage.id}`;
            zoom.dataset.pipelineLink = "";
            zoom.textContent = `${stage.label} (${stage.count})`;
            zoom.title = "Open detailed stage view";
            title.append(zoom); lane.append(title);
            const list = document.createElement("ul");
            const detailed = new Set(stage.items.map(item => item.key));
            for (const item of stage.walkers) {
                const row = document.createElement("li"), link = document.createElement("a");
                row.dataset.liveKey = item.key;
                link.className = "pipeline-mini";
                link.href = detailed.has(item.key) ? `#pipeline-card-${stage.id}-${item.key}`
                    : item.history ? prefix + item.history : `#pipeline-${stage.id}`;
                if (detailed.has(item.key)) link.dataset.pipelineLink = "";
                const name = item.name || (item.proposal ? `Proposal ${item.proposal} (parent B${item.birth})` : `Birth ${item.birth}`);
                link.title = `${name} · ${item.stage}${item.parentPreview ? " · parent picture" : ""}`;
                const picture = item.visuals.assembly || item.visuals.diagram;
                const pictureBox = document.createElement("span");
                pictureBox.className = "pipeline-mini-picture";
                const fallback = document.createElement("span");
                fallback.className = "pipeline-mini-placeholder";
                fallback.textContent = "No preview";
                if (picture) {
                    const image = document.createElement("img");
                    image.src = prefix + picture;
                    image.alt = `${item.parentPreview ? "Parent: " : ""}${item.visuals.assembly ? "Saved LEGO assembly" : "Solved diagram"} for ${name}`;
                    image.loading = "lazy";
                    image.dataset.previewKind = item.visuals.assembly ? "assembly" : "diagram";
                    image.addEventListener("error", () => image.replaceWith(fallback));
                    pictureBox.append(image);
                } else pictureBox.append(fallback);
                if (stage.recent) {
                    let outcome, description, symbol;
                    if (item.stage === "rejected" || item.stage.endsWith("-rejected")) {
                        [outcome, description, symbol] = ["rejected", "Rejected", "\u00d7"];
                    } else if (item.stage === "complete" && item.qualification?.qualified === true) {
                        [outcome, description, symbol] = ["qualified", "Qualified", "\u2713"];
                    } else if (item.stage === "complete" && item.qualification?.qualified === false) {
                        [outcome, description, symbol] = ["unqualified", "Evaluated, not qualified", "!"];
                    } else if (item.stage === "failed") {
                        [outcome, description, symbol] = ["failed", "Failed", "!"];
                    } else if (item.stage === "interrupted") {
                        [outcome, description, symbol] = ["interrupted", "Interrupted", "\u2016"];
                    } else {
                        [outcome, description, symbol] = ["unknown", "No recorded qualification outcome", "?"];
                    }
                    const badge = document.createElement("span");
                    badge.className = "pipeline-outcome";
                    badge.dataset.outcome = outcome;
                    badge.setAttribute("role", "img");
                    badge.setAttribute("aria-label", description);
                    badge.title = description; badge.textContent = symbol;
                    pictureBox.append(badge);
                    link.title += ` \u00b7 ${description}`;
                }
                const label = document.createElement("span");
                label.className = "pipeline-mini-label";
                label.textContent = name;
                link.append(pictureBox, label);
                if (item.animation) link.append(animationBadge(item.animation));
                row.append(link); list.append(row);
            }
            if (!stage.walkers.length) {
                const note = document.createElement("p");
                note.className = "muted"; note.textContent = "No walkers in this stage.";
                lane.append(note);
            } else lane.append(list);
            (stage.count ? columns : emptyColumns).append(lane);
        }
        empty.append(emptyTitle, emptyColumns);
        board.append(boardTitle, boardNote, columns, empty);
        incoming.append(board);
        const notice = pipelineNotice(state);
        if (notice) {
            const note = document.createElement("p");
            note.className = "muted";
            note.textContent = notice;
            incoming.append(note);
        }
        if (startup?.tracked) {
            const section = document.createElement("details");
            section.dataset.liveKey = "startup";
            section.className = "pipeline-stage";
            section.open = startup.items.some(item => ["queued", "running", "failed", "interrupted"].includes(item.status));
            const title = document.createElement("summary");
            title.textContent = "Episode startup and contribution admission";
            for (const [status, count] of Object.entries(startup.counts)) {
                title.textContent += ` · ${status === "complete" ? "completed" : status}: ${count}`;
            }
            const cards = document.createElement("ul");
            cards.className = "grid active-trial-gallery";
            for (const item of startup.items) {
                const card = startupCard(item, prefix);
                card.id = `pipeline-card-startup-${item.key}`;
                card.tabIndex = -1;
                cards.append(card);
            }
            section.append(title, cards);
            incoming.append(section);
        }
        function group(key, label, items, count, recent = false) {
            const section = document.createElement(recent ? "details" : "section");
            section.id = `pipeline-${key}`;
            section.tabIndex = -1;
            section.className = "pipeline-stage";
            section.dataset.liveKey = key;
            if (recent) section.open = true;
            const title = document.createElement(recent ? "summary" : "h4");
            title.textContent = label + (count > items.length ? ` (showing ${items.length} of ${count})` : "");
            section.append(title);
            const cards = document.createElement("ul");
            cards.className = "grid active-trial-gallery";
            for (const item of items) {
                const card = pipelineCard(item, prefix, recent);
                card.id = `pipeline-card-${key}-${item.key}`;
                card.tabIndex = -1;
                cards.append(card);
            }
            if (!items.length) {
                const note = document.createElement("p");
                note.className = "muted"; note.textContent = "No walkers in this stage.";
                section.append(note);
            }
            section.append(cards);
            incoming.append(section);
        }
        for (const stage of pipelineStages) group(stage.id, stage.label, stage.items, stage.count);
        group("recent", "Recently finished / rejected", recentItems, recent.count, true);
        patch(candidatePipeline, incoming);
        const previews = state.assemblyPreviews;
        previewStatus.textContent = !previews.available ? "Assembly previews unavailable: configure a Blender executable."
            : `Automatic assembly previews: ${previews.running ? "worker active" : "idle"}. ${previews.counts.queued || 0} queued; ${previews.counts.rendering || 0} rendering; ${previews.counts.complete || 0} complete; ${previews.counts.failed || 0} failed.`;
        previewError.textContent = previews.error || "";
        previewLog.hidden = !previews.log;
        if (previews.log) previewLog.href = prefix + previews.log;
        previewRetry.hidden = !previews.error && !previews.counts.failed;
        previewRetry.disabled = !previews.available;
    }

    async function update() {
        const state = await request("/api/status");
        token = state.csrfToken;
        running = state.running;
        canStart = state.canStart !== false;
        const migration = state.migration;
        const preparing = migration?.status === "running";
        const restartRequired = state.coordinator?.restartRequired === true;
        const requiresPreparation = Boolean(state.campaign && (preparing || state.updateAvailable || restartRequired));
        runtimeStatus.textContent = state.campaign
            ? restartRequired
                ? `Experiment ${state.version}. Coordinator restart required. Active frozen results and authorization are retained; restarting does not prepare or start an episode.`
                : `Experiment ${state.version}. Simulation capacity: ${state.simulationWorkers}. Screening/preflight capacity: ${state.screeningWorkers ?? 1}. Freeze the runtime before Resume; walker construction runs in the pipeline.`
            : state.pinnedRuntime
            ? "This experiment resumes using its verified, frozen implementation."
            : "This experiment uses its recorded evaluation and search policy.";
        upgrade.hidden = false;
        upgrade.textContent = state.campaign ? restartRequired ? "Restart coordinator required" : preparing ? "Preparation running" : "Prepare runtime" : "Prepare discovery/cycle upgrade";
        upgrade.disabled = upgrading || restartRequired || preparing || state.running || Boolean(state.campaign &&
            (!state.updateAvailable || (state.rendering.running && (state.rendering.busy ?? true))));
        experimentHistory.hidden = !state.campaign;
        if (state.campaign && !upgrading) {
            if (restartRequired) {
                upgradeStatus.textContent = `${state.coordinator.reason} Restart is a separate operator action; then explicitly prepare and Resume. No trials authorized or started.`;
            } else if (preparing) {
                const elapsed = Math.max(0, Math.floor((Date.now()-Date.parse(migration.started))/1000));
                upgradeStatus.textContent = `${migration.stage}${migration.targetVersion ? ` Target ${migration.targetVersion}.` : ""} Elapsed ${Math.floor(elapsed/60)}m ${elapsed%60}s. No trials started.`;
            } else {
                upgradeStatus.textContent = migration?.status === "failed" || state.updateError
                    ? `Preparation failed; previous version retained: ${migration?.error || state.updateError}`
                    : state.updateAvailable ? "Explicit preparation required before Resume. Preparation starts no episode."
                    : "Ready to resume the prepared version. No episode starts automatically.";
            }
            if (migration?.log) {
                const link = document.createElement("a");
                link.href = migration.log;
                link.textContent = "Preparation log";
                upgradeStatus.append(" ", link);
            }
        }
        button.hidden = false;
        button.disabled = starting || state.running || !canStart;
        button.textContent = state.running ? "Episode running" : restartRequired ? "Resume (restart required)" : requiresPreparation ? preparing ? "Resume (preparation running)" : "Resume (preparation required)" : !canStart ? "Prepared episode finished"
            : state.remaining > 0 ? `Resume episode (${state.remaining} trials remaining)`
            : state.finiteQueue ? `Run prepared episode (${state.nextEpisodeTrials} trial${state.nextEpisodeTrials === 1 ? "" : "s"})`
            : `Run next episode (${state.nextEpisodeTrials} trial${state.nextEpisodeTrials === 1 ? "" : "s"})`;
        pause.hidden = false;
        pause.disabled = pausing || state.pausing || !state.running;
        pause.textContent = pausing || state.pausing ? "Pausing episode..." : state.pauseFailed ? "Retry pause" : "Pause episode";
        status.textContent = state.pausing
            ? "Pausing episode. Keep the computer awake until all episode workers have stopped."
            : state.pauseFailed
            ? "Pause failed. Keep the computer awake and retry; Resume is blocked until shutdown and recovery finish."
            : state.running
            ? `Episode running in dispatcher ${state.pid}. ${state.activeTrials.length} full simulations${state.cheapGate ? ` and ${state.cheapGate.counts.running ?? 0} cheap prefixes` : ""}; ${state.simulationWorkers} worker slots available. Chat can remain idle or be closed.`
            : `${state.paused ? "Episode paused." : "Worker idle."} ${state.used} of ${state.budget} authorized ${state.cheapGate ? "full-simulation" : "trial"} slots allocated.${state.retryableTrials ? ` ${state.retryableTrials} interrupted trial(s) will restart on Resume without another charge.` : ""} No episode starts automatically.`;
        if (state.notice && !state.running) status.textContent += ` ${state.notice}`;
        renderPipeline(state);
        renderQualified(state.pipeline.qualified);
        updateNavigation();
        error.textContent = state.error || "";
        log.hidden = !state.log;
        if (state.log) log.href = state.log;
        const rendering = state.rendering;
        renderStart.hidden = renderStop.hidden = false;
        renderStart.disabled = preparing || renderingAction || rendering.running || !rendering.available;
        renderStop.disabled = renderingAction || !rendering.running || rendering.status === "stopping";
        renderStatus.textContent = `${rendering.status === "stopping" ? "Stopping" : rendering.running
            ? rendering.current === null ? "Watching for saved trials" : `Rendering trial ${rendering.current}`
            : "Rendering worker stopped"}. ${rendering.complete} complete; ${rendering.queued} queued; ${rendering.failed} failed.`;
        renderError.textContent = rendering.error || (!rendering.available
            ? "Blender is unavailable. Restart the dashboard with --blender PATH." : "");
        renderLog.hidden = !rendering.log;
        if (rendering.log) renderLog.href = rendering.log;
        const recent = JSON.stringify(rendering.recent);
        if (recent !== recentRendering) {
            const incoming = renderLinks.cloneNode(false);
            for (const item of rendering.recent) {
                const entry = document.createElement("li");
                const video = document.createElement("a");
                video.href = item.video;
                video.textContent = item.artifact?.matchesCandidate === true
                    && item.artifact.evaluation?.trial === item.trial ? `Saved-pose animation from trial ${item.trial}`
                    : `Saved animation—not source-bound to trial ${item.trial}`;
                const history = document.createElement("a");
                history.href = item.history;
                history.textContent = "Result and lineage";
                entry.append(video, " \u00b7 ", history);
                incoming.append(entry);
            }
            patch(renderLinks, incoming);
            recentRenders.hidden = rendering.recent.length === 0;
            recentRendering = recent;
        }
        if (state.revision !== revision) {
            const response = await fetch("index.html", {cache: "no-store"});
            if (!response.ok) throw new Error(`Dashboard update failed (${response.status})`);
            const incoming = new DOMParser().parseFromString(await response.text(), "text/html").getElementById("dashboard-content");
            if (!incoming) throw new Error("Dashboard update has no content region.");
            prepareCategories(incoming);
            archiveLinks(incoming);
            deferred = false;
            patch(document.getElementById("dashboard-content"), incoming);
            revision = deferred ? null : state.revision;
        }
        updateNavigation();
        const forest = document.getElementById("proposal-forest");
        if (forest && (state.revision !== forestRevision || performance.now() - forestUpdatedAt >= 10000)) {
            const snapshot = await request("/api/forest");
            const incoming = new DOMParser().parseFromString(snapshot.html, "text/html").getElementById("proposal-forest");
            if (!incoming) throw new Error("Proposal forest update has no content region.");
            patch(forest, incoming);
            forestRevision = state.revision;
            forestUpdatedAt = performance.now();
        }
    }

    previewRetry.addEventListener("click", async () => {
        previewRetry.disabled = true;
        try {
            await request("/api/previews/retry", {method: "POST", headers: {"Content-Type": "application/json"},
                body: JSON.stringify({csrfToken: token})});
            await update();
        } catch (failure) {
            previewError.textContent = failure.message;
        } finally {
            previewRetry.disabled = false;
        }
    });

    pause.addEventListener("click", async () => {
        pausing = true;
        pause.disabled = true;
        pause.textContent = "Pausing episode...";
        try {
            await request("/api/episode/pause", {method: "POST", headers: {"Content-Type": "application/json"},
                body: JSON.stringify({csrfToken: token})});
            await update();
        } catch (failure) {
            error.textContent = failure.message;
            pause.disabled = !running;
            pause.textContent = "Pause episode";
        } finally {
            pausing = false;
        }
    });

    button.addEventListener("click", async () => {
        starting = true;
        button.disabled = true;
        try {
            await request("/api/episode", {method: "POST", headers: {"Content-Type": "application/json"},
                body: JSON.stringify({csrfToken: token})});
            await update();
        } catch (failure) {
            error.textContent = failure.message;
        } finally {
            starting = false;
            button.disabled = running || !canStart;
        }
    });

    async function renderingControl(action) {
        renderingAction = true;
        renderStart.disabled = renderStop.disabled = true;
        try {
            await request(`/api/render/${action}`, {method: "POST",
                headers: {"Content-Type": "application/json"}, body: JSON.stringify({csrfToken: token})});
            renderingAction = false;
            await update();
        } catch (failure) {
            renderError.textContent = failure.message;
        } finally {
            renderingAction = false;
        }
    }
    renderStart.addEventListener("click", () => renderingControl("start"));
    renderStop.addEventListener("click", () => renderingControl("stop"));
    upgrade.addEventListener("click", async () => {
        upgrading = true;
        upgrade.disabled = true;
        upgradeStatus.textContent = "Preparing and validating the update; no trials will start.";
        try {
            const prepared = await request("/api/upgrade", {method: "POST",
                headers: {"Content-Type": "application/json"}, body: JSON.stringify({csrfToken: token})});
            if (prepared.preparing) {
                upgrading = false;
                await update();
                return;
            }
            if (prepared.version) {
                upgradeStatus.textContent = prepared.updated ? `Updated to ${prepared.version}. No trials started.` : "Already up to date.";
                await update();
                return;
            }
            const link = document.createElement("a");
            link.href = prepared.url;
            link.target = "_blank";
            link.rel = "noopener";
            link.textContent = `Open ${prepared.archive} (zero trials authorized)`;
            upgradeStatus.replaceChildren(link);
        } catch (failure) {
            upgradeStatus.textContent = `Upgrade failed: ${failure.message}`;
        } finally {
            upgrading = false;
            upgrade.disabled = true;
        }
    });

    async function poll() {
        try {
            if (!document.hidden) await update();
        } catch (failure) {
            error.textContent = `Live update failed: ${failure.message}. Retrying; this page will not reload.`;
            button.disabled = true;
            renderStart.disabled = renderStop.disabled = true;
            upgrade.disabled = true;
        }
        setTimeout(poll, document.hidden ? 10000 : 2000);
    }
    updateNavigation();
    poll();
})();
