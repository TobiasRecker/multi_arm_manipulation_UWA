const dateFmt = new Intl.DateTimeFormat("en-AU", {
  dateStyle: "medium",
  timeStyle: "short",
  timeZone: "Australia/Perth",
});

const compatMeta = {
  compatible: { label: "Compatible", tone: "valid" },
  visual_only: { label: "Visual only", tone: "neutral" },
  draft: { label: "Draft", tone: "warn" },
  needs_check: { label: "Needs check", tone: "warn" },
  incompatible: { label: "Incompatible", tone: "danger" },
  partial: { label: "Partial", tone: "warn" },
  outdated: { label: "Recheck required", tone: "warn" },
  empty: { label: "No entries", tone: "neutral" },
};

const jobMeta = {
  running: { label: "Agent running", tone: "running" },
  needs_input: { label: "Input needed", tone: "input" },
  completed: { label: "Completed", tone: "valid" },
  branch_ready: { label: "Branch ready", tone: "warn" },
  failed: { label: "Failed", tone: "danger" },
  reverted: { label: "Reverted", tone: "neutral" },
};

let activeView = null;

function el(tag, className, text) {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text != null) node.textContent = text;
  return node;
}

function link(href, className, label) {
  const node = el("a", className, label);
  node.href = href;
  return node;
}

function btn(label, style, onClick) {
  const node = el("button", `button ${style}`, label);
  node.type = "button";
  if (onClick) node.addEventListener("click", onClick);
  return node;
}

function fmtDate(value) {
  if (!value) return "";
  const parsed = new Date(value);
  return Number.isNaN(parsed.getTime()) ? String(value) : `${dateFmt.format(parsed)} AWST`;
}

function statusPill(meta, fallback = "Unknown") {
  const info = meta || { label: fallback, tone: "neutral" };
  return el("span", `cell-pill ${info.tone}`, info.label);
}

function hashChip(shortVal, fullVal, label = "Copy") {
  if (!shortVal) return el("span", "cell-muted", "Unavailable");
  const wrap = el("span", "cell-hash-wrap");
  const code = el("code", "cell-hash", shortVal);
  if (fullVal) code.title = fullVal;
  wrap.append(code);
  if (fullVal && navigator.clipboard?.writeText) {
    const copyBtn = el("button", "cell-copy-btn", label);
    copyBtn.type = "button";
    copyBtn.addEventListener("click", async () => {
      try {
        await navigator.clipboard.writeText(fullVal);
        copyBtn.textContent = "Copied";
        setTimeout(() => { copyBtn.textContent = label; }, 1400);
      } catch {
        copyBtn.textContent = "Copy failed";
      }
    });
    wrap.append(copyBtn);
  }
  return wrap;
}

function heading(title, subtitle, actions = []) {
  const header = el("header", "page-heading");
  const copy = el("div", "page-heading-copy");
  copy.append(link("#library", "text-link back-link", "← Program library"));
  copy.append(el("h1", "", title));
  if (subtitle) copy.append(el("p", "", subtitle));
  header.append(copy);
  if (actions.length) {
    const bar = el("div", "page-heading-actions");
    bar.append(...actions);
    header.append(bar);
  }
  return header;
}

function renderRevisionPanel(view, data) {
  const rev = data.revision || {};
  const n100 = data.n100 || {};
  const section = el("section", "panel cell-overview-panel");
  const top = el("div", "cell-panel-header");
  const titleWrap = el("div", "");
  titleWrap.append(
    el("h2", "", `Current cell revision · ${rev.revision_id || "unknown"}`),
    el("p", "", rev.active_profile_application || "Active calibrated ROSmini layout and kinematics profile.")
  );
  const refreshBtn = btn(view.refreshingN100 ? "Refreshing N100…" : "Refresh N100 status", "secondary", () => refreshN100(view));
  refreshBtn.disabled = Boolean(view.refreshingN100);
  top.append(titleWrap, refreshBtn);
  section.append(top);

  const grid = el("div", "cell-kpi-grid");

  const card = (label, valueNode, detail) => {
    const box = el("div", "cell-kpi");
    box.append(el("span", "cell-kpi-label", label), valueNode);
    if (detail) box.append(el("small", "cell-kpi-detail", detail));
    return box;
  };

  grid.append(
    card("Active profile", el("strong", "cell-kpi-val", rev.active_profile_id || "nominal"), rev.layout_file || ""),
    card("ROSmini model signature", hashChip(rev.model_signature_short, rev.model_signature), rev.model_signature_source || "not cached"),
    card("Last catalog checker", hashChip(rev.checker_identity_short, rev.checker_identity), rev.right_table_mount_in_urdf ? "Right table mount in URDF" : "Standard URDF"),
    card("Git HEAD", hashChip(rev.head_short, rev.head_commit), rev.dirty_description_files?.length ? `${rev.dirty_description_files.length} uncommitted description file(s)` : "Description tree clean")
  );
  section.append(grid);

  const n100Box = el("div", `cell-n100-box state-${n100.state || "not_checked"}`);
  const n100Head = el("div", "cell-n100-head");
  const badgeMap = {
    match: { label: "N100 MATCH", tone: "valid" },
    geometry_match: { label: "COLLISION GEOMETRY MATCHES", tone: "valid" },
    mismatch: { label: "N100 MODEL DIFFERS", tone: "danger" },
    snapshot: { label: "N100 ARCHIVED SNAPSHOT", tone: "neutral" },
    not_checked: { label: "N100 NOT CHECKED", tone: "warn" },
    error: { label: "N100 QUERY ERROR", tone: "danger" },
    known: { label: "N100 KNOWN", tone: "neutral" },
  };
  n100Head.append(
    el("strong", "", "N100 minimal protection signature"),
    statusPill(badgeMap[n100.state], "N100"),
    hashChip(n100.model_signature_short, n100.model_signature)
  );
  n100Box.append(n100Head);
  const metaText = n100.error
    ? n100.error
    : n100.checked_at
    ? `Read-only check (${n100.source}) at ${fmtDate(n100.checked_at)}.`
    : n100.model_signature
    ? `From run snapshot ${n100.run_id || "cache"}. Click "Refresh N100 status" for live check.`
    : 'No live N100 check cached yet. Click "Refresh N100 status" to query the N100 read-only.';
  const note = el("p", "cell-n100-note", metaText);
  if (n100.error) note.setAttribute("role", "status");
  n100Box.append(note);
  if (n100.state === "geometry_match") {
    n100Box.append(el("p", "cell-n100-note",
      "The joints, collision bodies, mesh contents and excluded pairs agree across both hosts. Runtime signatures are shown above."));
  }
  if (n100.collision_comparison_error) {
    n100Box.append(el("p", "cell-n100-note", n100.collision_comparison_error));
  }
  if (n100.collision_data_available === false) {
    const arms = (n100.unavailable_arms || []).map(arm => arm.replaceAll("_", " "));
    const message = arms.length ? `Live collision data unavailable for ${arms.join(", ")}.` :
      "Live collision data unavailable.";
    n100Box.append(el("p", "feedback", message));
  }

  if (n100.todos?.length) {
    const todoDetails = el("details", "cell-details");
    todoDetails.append(el("summary", "", `Open N100 protection TODOs (${n100.todos.length}) — docs/n100_protection_todos.md`));
    const list = el("ul", "cell-list");
    for (const item of n100.todos) {
      const li = el("li", "");
      li.append(el("strong", "", item.title));
      if (item.details?.length) {
        const sub = el("ul", "cell-list");
        for (const d of item.details) sub.append(el("li", "", d));
        li.append(sub);
      }
      list.append(li);
    }
    todoDetails.append(list);
    n100Box.append(todoDetails);
  }
  section.append(n100Box);

  if (view.n100Notice) {
    const alert = el("p", "feedback", view.n100Notice);
    alert.setAttribute("role", "status");
    section.append(alert);
  }

  const timeline = el("div", "cell-revisions");
  timeline.append(el("h3", "", "Calibration revisions & recent changes"));
  const revList = el("ul", "cell-revision-list");
  for (const item of rev.revisions || []) {
    const li = el("li", item.current ? "cell-rev-item is-current" : "cell-rev-item");
    const rowTop = el("div", "cell-rev-top");
    rowTop.append(el("strong", "", item.profile_id));
    if (item.current) rowTop.append(statusPill({ label: "CURRENT", tone: "valid" }));
    if (item.created_at) rowTop.append(el("span", "cell-muted", fmtDate(item.created_at) || item.created_at));
    li.append(rowTop);
    if (item.application) li.append(el("p", "cell-rev-app", item.application));
    if (item.changes_vs_previous?.length) {
      const changes = el("ul", "cell-change-bullets");
      for (const ch of item.changes_vs_previous) changes.append(el("li", "", ch));
      li.append(changes);
    }
    revList.append(li);
  }
  timeline.append(revList);

  if (rev.git_changes?.length) {
    const gitDet = el("details", "cell-details");
    gitDet.append(el("summary", "", `Recent cell Git commits (${rev.git_changes.length})`));
    const gitUl = el("ul", "cell-git-list");
    for (const c of rev.git_changes) {
      const li = el("li", "");
      li.append(el("code", "cell-hash", c.short), el("span", "cell-muted", c.date), el("span", "", c.subject));
      gitUl.append(li);
    }
    gitDet.append(gitUl);
    timeline.append(gitDet);
  }

  section.append(timeline);
  return section;
}

function assetJobMeta(asset) {
  if (asset.agent_job?.status === "failed" && asset.compatibility === "compatible") {
    return { label: "Previous agent check failed", tone: "neutral" };
  }
  return jobMeta[asset.agent_job?.status];
}

function renderAssetsSection(view, data) {
  const section = el("section", "panel cell-assets-panel");
  section.id = "cell-assets-section";
  const assets = data.assets || [];
  const head = el("div", "cell-panel-header");
  const copy = el("div", "");
  copy.append(
    el("h2", "", "Asset compatibility matrix"),
    el("p", "", "Repo assets and Object-Scan drafts checked against the active cell revision. Start a Gemini check/update agent or reply when input is needed.")
  );
  head.append(copy);

  const controls = el("div", "cell-toolbar");
  const filterGroup = el("div", "cell-filter-pills");
  const filters = [
    ["all", `All (${assets.length})`],
    ["attention", `Needs attention (${assets.filter(a => a.compatibility !== "compatible").length})`],
    ["input", `Input needed (${assets.filter(a => a.agent_job?.status === "needs_input").length})`],
    ["compatible", `Compatible (${assets.filter(a => a.compatibility === "compatible").length})`],
  ];
  for (const [key, label] of filters) {
    const pill = el("button", `cell-filter-btn${view.filter === key ? " active" : ""}`, label);
    pill.type = "button";
    pill.addEventListener("click", () => {
      view.filter = key;
      renderBody(view);
    });
    filterGroup.append(pill);
  }
  const search = el("input", "cell-search");
  search.type = "search";
  search.placeholder = "Filter assets or findings…";
  search.value = view.query || "";
  search.addEventListener("input", () => {
    view.query = search.value;
    applyAssetFilter(view);
  });
  controls.append(filterGroup, search);
  section.append(head, controls);

  appendCheckError(section, view, "assets");

  const tableWrap = el("div", "cell-table-wrap");
  const table = el("table", "cell-table");
  const thead = el("thead");
  const trHead = el("tr");
  for (const col of ["Asset", "Status", "Revision & Findings", "Agent / Git", "Actions"]) {
    trHead.append(el("th", "", col));
  }
  thead.append(trHead);
  const tbody = el("tbody");
  tbody.id = "cell-asset-tbody";

  for (const asset of assets) {
    const job = asset.agent_job;
    const needsInput = job?.status === "needs_input";
    const tr = el("tr", needsInput ? "cell-row-needs-input" : "");
    tr.dataset.assetId = asset.id;
    tr.dataset.compat = asset.compatibility;
    tr.dataset.needsInput = needsInput ? "1" : "0";
    tr.dataset.searchText = `${asset.name} ${asset.id} ${asset.path} ${(asset.findings || []).join(" ")}`.toLowerCase();

    const tdName = el("td", "cell-col-name");
    tdName.append(
      el("strong", "", asset.name),
      el("div", "cell-submeta", `${asset.kind === "object_scan" ? "Object Scan" : "Repo Asset"} · ${asset.path}`)
    );

    const tdStatus = el("td", "cell-col-status");
    tdStatus.append(statusPill(compatMeta[asset.compatibility], asset.compatibility));
    if (needsInput) tdStatus.append(statusPill(jobMeta.needs_input));

    const tdFindings = el("td", "cell-col-findings");
    if (asset.verified_revision_id) {
      tdFindings.append(el("div", "cell-submeta", `Checked rev: ${asset.verified_revision_id}`));
    }
    const fList = el("ul", "cell-findings-list");
    for (const f of asset.findings || []) fList.append(el("li", "", f));
    if (!asset.findings?.length && asset.compatibility === "compatible") {
      fList.append(el("li", "cell-ok-text", "Verified for active cell revision."));
    }
    tdFindings.append(fList);

    const tdAgent = el("td", "cell-col-agent");
    if (job) {
      tdAgent.append(statusPill(assetJobMeta(asset), job.status));
      if (job.escalated) tdAgent.append(statusPill({ label: "Escalated", tone: "escalated" }));
      tdAgent.append(el("div", "cell-submeta", job.model_label || ""));
      if (job.git?.apply_commit_sha && !job.git?.reverted) {
        tdAgent.append(el("div", "cell-submeta", `Commit ${job.git.apply_commit_sha.slice(0, 7)}`));
      } else if (job.git?.branch && job.git?.changed_files?.length) {
        tdAgent.append(el("div", "cell-submeta", `Branch ${job.git.branch}`));
      }
      if (needsInput && job.needs_input_prompt) {
        tdAgent.append(el("p", "cell-input-preview", job.needs_input_prompt));
      }
    } else {
      tdAgent.append(el("span", "cell-muted", "No agent check"));
    }

    const tdActions = el("td", "cell-col-actions");
    tdActions.append(renderCheckActions(view, "assets", asset));

    tr.append(tdName, tdStatus, tdFindings, tdAgent, tdActions);
    tbody.append(tr);
  }

  table.append(thead, tbody);
  tableWrap.append(table);
  section.append(tableWrap);
  applyAssetFilter(view);
  return section;
}

function applyAssetFilter(view) {
  const tbody = document.querySelector("#cell-asset-tbody");
  if (!tbody) return;
  const query = (view.query || "").trim().toLowerCase();
  for (const row of tbody.querySelectorAll("tr")) {
    const matchQuery = !query || row.dataset.searchText.includes(query);
    let matchTab = true;
    if (view.filter === "attention") matchTab = row.dataset.compat !== "compatible";
    else if (view.filter === "input") matchTab = row.dataset.needsInput === "1";
    else if (view.filter === "compatible") matchTab = row.dataset.compat === "compatible";
    row.hidden = !(matchQuery && matchTab);
  }
}

function appendCheckError(section, view, collection) {
  if (!view.actionError || view.actionCollection !== collection) return;
  const err = el("p", "feedback", view.actionError);
  err.setAttribute("role", "alert");
  section.append(err);
}

function renderCheckActions(view, collection, item) {
  const job = item.agent_job;
  const needsInput = job?.status === "needs_input";
  const openChat = (confirmRevert = false) => {
    view.actionCollection = collection;
    openJobModal(view, job.id, confirmRevert);
  };
  const actions = el("div", "cell-row-buttons");
  if (needsInput) {
    actions.append(btn("Reply to agent", "primary", () => openChat()));
  } else if (job) {
    actions.append(btn(job.status === "running" ? "View progress" : "Open chat", "secondary", () => openChat()));
  }
  const compatible = item.compatibility === "compatible";
  const check = btn(compatible ? "Re-check" : "Check / Update", needsInput || compatible ? "secondary" : "primary",
    () => startCheck(view, collection, item.id));
  check.disabled = job?.status === "running" || view.startingChecks.has(`${collection}:${item.id}`);
  actions.append(check);
  if (job?.git?.applied_to_main && !job.git.reverted && job.status !== "running") {
    actions.append(btn("Revert", "danger-outline", () => openChat(true)));
  }
  return actions;
}

function renderProgramName(view, item) {
  const cell = el("td", "");
  const name = item.name || item.program;
  const heading = el("div", "cell-program-title");
  const list = el("ul", "cell-list cell-program-info");
  list.id = `cell-program-info-${encodeURIComponent(item.id)}`;
  for (const line of item.info || []) list.append(el("li", "", line));
  const info = el("button", "cell-info-btn", "i");
  info.type = "button";
  info.setAttribute("aria-label", `About ${name}, ${item.phase} phase`);
  info.setAttribute("aria-controls", list.id);
  const show = expanded => {
    list.hidden = !expanded;
    info.setAttribute("aria-expanded", String(expanded));
  };
  show(view.openProgramInfo.has(item.id));
  info.addEventListener("click", () => {
    if (list.hidden) view.openProgramInfo.add(item.id);
    else view.openProgramInfo.delete(item.id);
    show(view.openProgramInfo.has(item.id));
  });
  heading.append(el("strong", "", name), info);
  const phase = name === item.program ? item.phase : `${item.phase} · ${item.program}`;
  cell.append(heading, el("div", "cell-submeta", phase), list);
  return cell;
}

function renderProgramsSection(view, data) {
  const progData = data.programs || {};
  const entries = progData.catalog_entries || [];
  const section = el("section", "panel cell-programs-panel");
  section.id = "cell-programs-section";
  section.append(
    el("h2", "", "Program & trajectory catalog compatibility"),
    el("p", "", "References with matching ROSmini model and intact controller data are available for planning. The planner checks the checker version and the specific start before reusing a path.")
  );
  appendCheckError(section, view, "programs");
  if (progData.published_references?.length) {
    const published = el("ul", "cell-list");
    for (const item of progData.published_references) {
      const row = el("li", "");
      row.append(link(item.href, "text-link", item.name), " ", statusPill(compatMeta[item.compatibility]),
        el("div", "cell-submeta", item.info));
      published.append(row);
    }
    section.append(el("h3", "", "Published offline plans"), published);
  }
  if (!entries.length) {
    section.append(el("p", "cell-muted", "No saved trajectory catalog entries found yet."));
    return section;
  }
  const tableWrap = el("div", "cell-table-wrap");
  const table = el("table", "cell-table");
  const thead = el("thead");
  const trH = el("tr");
  for (const col of ["Program · Phase", "Status", "Model-matched references", "Recorded model signatures", "Agent", "Actions"]) {
    trH.append(el("th", "", col));
  }
  thead.append(trH);
  const tbody = el("tbody");
  for (const item of entries) {
    const tr = el("tr");
    const job = item.agent_job;
    if (job?.status === "needs_input") tr.classList.add("cell-row-needs-input");
    const status = el("td", "cell-col-status");
    status.append(statusPill(compatMeta[item.compatibility], item.compatibility));
    const agent = el("td", "cell-col-agent");
    if (job) {
      agent.append(statusPill(jobMeta[job.status], job.status));
      if (job.needs_input_prompt) {
        agent.append(el("p", "cell-input-preview", job.needs_input_prompt));
      } else if (job.summary) {
        agent.append(el("div", "cell-submeta", job.summary));
      }
    } else {
      agent.append(el("span", "cell-muted", "Not checked yet"));
    }
    const actions = el("td", "cell-col-actions");
    actions.append(renderCheckActions(view, "programs", item));
    const counts = el("td", "", `${item.matching_current} / ${item.total_entries}`);
    if (item.outdated_entries) {
      counts.append(el("div", "cell-submeta", `${item.outdated_entries} on other model versions`));
    }
    if (item.unverified_entries) {
      counts.append(el("div", "cell-submeta", `${item.unverified_entries} with missing or changed files`));
    }
    tr.append(
      renderProgramName(view, item),
      status,
      counts,
      el("td", "", (item.signatures || []).join(", ") || "—"),
      agent,
      actions
    );
    tbody.append(tr);
  }
  table.append(thead, tbody);
  tableWrap.append(table);
  section.append(tableWrap);
  return section;
}

function ensureModal(view) {
  if (view.modal && view.modal.isConnected) return view.modal;
  const dialog = el("dialog", "cell-modal");
  dialog.addEventListener("close", () => {
    view.activeJobId = null;
    clearTimeout(view.jobTimer);
  });
  dialog.addEventListener("click", event => {
    if (event.target === dialog) dialog.close();
  });
  document.body.append(dialog);
  view.modal = dialog;
  return dialog;
}

function renderJobModal(view, job, confirmRevert = false) {
  const dialog = ensureModal(view);
  const body = el("div", "cell-modal-shell");

  const header = el("div", "cell-modal-header");
  const titleBox = el("div", "");
  titleBox.append(
    el("h2", "", `Cell Registry Agent · ${job.asset_name}`),
    el("div", "cell-modal-badges", "")
  );
  const badges = titleBox.querySelector(".cell-modal-badges");
  badges.append(
    statusPill(jobMeta[job.status], job.status),
    statusPill({ label: job.model_label || "Gemini 4 Hydrogen", tone: job.escalated ? "escalated" : "neutral" })
  );
  if (job.escalated) badges.append(statusPill({ label: "Escalated", tone: "escalated" }));

  const closeBtn = el("button", "cell-modal-close", "×");
  closeBtn.type = "button";
  closeBtn.setAttribute("aria-label", "Close agent dialog");
  closeBtn.addEventListener("click", () => dialog.close());
  header.append(titleBox, closeBtn);
  body.append(header);

  if (job.escalation_history?.length) {
    const lastEsc = job.escalation_history[job.escalation_history.length - 1];
    const banner = el("div", "cell-escalation-banner");
    banner.append(
      el("strong", "", `Escalated (${lastEsc.triggered_by}): ${lastEsc.from_model} → ${lastEsc.to_model}`),
      el("p", "", lastEsc.reason)
    );
    body.append(banner);
  }

  if (job.status === "needs_input" && job.needs_input_prompt) {
    const promptBox = el("div", "cell-needs-input-box");
    promptBox.append(
      el("strong", "", "Operator input required"),
      el("p", "", job.needs_input_prompt)
    );
    body.append(promptBox);
  }

  const ctx = job.context_preview || {};
  const ctxDet = el("details", "cell-details");
  ctxDet.append(el("summary", "", `Context package sent (${ctx.cell_revision_id || "?"} · ${ctx.active_profile_id || "nominal"})`));
  const ctxList = el("ul", "cell-list");
  ctxList.append(el("li", "", `ROSmini model signature: ${ctx.model_signature_short || "none"}`));
  for (const f of ctx.findings || []) ctxList.append(el("li", "", `Finding: ${f}`));
  if (ctx.excluded_active_files?.length) {
    ctxList.append(el("li", "", `Protected active-agent files excluded: ${ctx.excluded_active_files.join(", ")}`));
  }
  ctxDet.append(ctxList);
  body.append(ctxDet);

  const chat = el("div", "cell-chat-log");
  for (const msg of job.messages || []) {
    const bubble = el("div", `cell-chat-msg role-${msg.role || "system"}`);
    const meta = el("div", "cell-chat-meta");
    meta.append(
      el("strong", "", msg.role === "user" ? "You" : msg.role === "assistant" ? (msg.model || "Agent") : "System"),
      el("span", "cell-muted", fmtDate(msg.at))
    );
    bubble.append(meta, el("p", "", msg.text));
    if (msg.actions_taken?.length) {
      const actUl = el("ul", "cell-change-bullets");
      for (const act of msg.actions_taken) actUl.append(el("li", "", act));
      bubble.append(actUl);
    }
    chat.append(bubble);
  }
  body.append(chat);

  if (job.n100_todos?.length) {
    const todoBox = el("div", "cell-todo-notice");
    todoBox.append(el("strong", "", "Logged N100 protection TODOs (docs/n100_protection_todos.md):"));
    const ul = el("ul", "cell-change-bullets");
    for (const t of job.n100_todos) ul.append(el("li", "", t));
    todoBox.append(ul);
    body.append(todoBox);
  }

  const git = job.git || {};
  if (git.branch && (git.changed_files?.length || git.apply_commit_sha || git.reverted)) {
    const gitBox = el("div", "cell-git-box");
    gitBox.append(
      el("strong", "", git.reverted ? "Git changes reverted" : git.applied_to_main ? "Git commit applied (reversible)" : "Git branch created (kept isolated)")
    );
    const details = [];
    details.push(`Branch: ${git.branch}`);
    if (git.apply_commit_sha) details.push(`Main commit: ${git.apply_commit_sha.slice(0, 10)}`);
    if (git.revert_commit_sha) details.push(`Revert commit: ${git.revert_commit_sha.slice(0, 10)}`);
    if (git.changed_files?.length) details.push(`Files: ${git.changed_files.join(", ")}`);
    if (git.conflict_reason) details.push(`Note: ${git.conflict_reason}`);
    if (git.rollback_command && !git.reverted) details.push(`Rollback CLI: ${git.rollback_command}`);
    for (const line of details) gitBox.append(el("div", "cell-submeta", line));

    if (git.applied_to_main && !git.reverted && job.status !== "running") {
      const row = el("div", "cell-row-buttons");
      if (confirmRevert) {
        row.append(
          btn("Confirm Git revert", "danger", () => revertJob(view, job.id)),
          btn("Cancel", "secondary", () => renderJobModal(view, job, false))
        );
      } else {
        row.append(btn("Revert Git commit", "danger-outline", () => renderJobModal(view, job, true)));
      }
      gitBox.append(row);
    }
    body.append(gitBox);
  }

  if (job.error) {
    const err = el("p", "feedback", job.error);
    err.setAttribute("role", "alert");
    body.append(err);
  }

  if (job.status !== "reverted") {
    const form = el("form", "cell-reply-form");
    const textarea = el("textarea", "");
    textarea.rows = 3;
    textarea.placeholder = job.status === "needs_input"
      ? "Answer the agent's question or provide measurements/approval…"
      : "Send follow-up instructions to this agent…";
    textarea.disabled = job.status === "running";
    const controls = el("div", "cell-modal-actions");
    const sendBtn = btn(job.status === "running" ? "Agent is working…" : "Send reply", "primary");
    sendBtn.type = "submit";
    sendBtn.disabled = job.status === "running";
    controls.append(sendBtn);
    if (!job.escalated && job.status !== "running") {
      controls.append(btn("Escalate to stronger model", "secondary", () => escalateJob(view, job.id)));
    }
    form.append(textarea, controls);
    form.addEventListener("submit", async event => {
      event.preventDefault();
      const text = textarea.value.trim();
      if (!text) return;
      await sendMessage(view, job.id, text);
    });
    body.append(form);
  }

  dialog.replaceChildren(body);
  if (!dialog.open) dialog.showModal();
  chat.scrollTop = chat.scrollHeight;
}

async function openJobModal(view, jobId, confirmRevert = false) {
  view.activeJobId = jobId;
  try {
    const job = await view.request(`/api/cell/jobs/${encodeURIComponent(jobId)}`);
    if (activeView !== view) return;
    renderJobModal(view, job, confirmRevert);
    if (job.status === "running") scheduleJobPoll(view, jobId);
  } catch (error) {
    view.actionError = error.message;
    renderBody(view);
  }
}

function scheduleJobPoll(view, jobId) {
  clearTimeout(view.jobTimer);
  view.jobTimer = setTimeout(async () => {
    if (activeView !== view) return;
    try {
      const job = await view.request(`/api/cell/jobs/${encodeURIComponent(jobId)}`);
      if (activeView !== view) return;
      if (view.activeJobId === jobId && view.modal?.open) renderJobModal(view, job);
      if (job.status === "running") {
        scheduleJobPoll(view, jobId);
      } else {
        await loadOverview(view);
      }
    } catch {
      if (activeView === view) scheduleJobPoll(view, jobId);
    }
  }, 1500);
}

async function startCheck(view, collection, id) {
  const key = `${collection}:${id}`;
  view.actionError = "";
  view.actionCollection = collection;
  view.startingChecks.add(key);
  renderBody(view);
  try {
    const job = await view.request(`/api/cell/${collection}/${encodeURIComponent(id)}/check`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({}),
    });
    view.startingChecks.delete(key);
    await loadOverview(view);
    if (activeView === view) {
      view.actionCollection = collection;
      openJobModal(view, job.id);
    }
  } catch (error) {
    view.startingChecks.delete(key);
    view.actionCollection = collection;
    view.actionError = error.message;
    renderBody(view);
  }
}

async function sendMessage(view, jobId, message) {
  try {
    const job = await view.request(`/api/cell/jobs/${encodeURIComponent(jobId)}/message`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ message }),
    });
    renderJobModal(view, job);
    await loadOverview(view);
    scheduleJobPoll(view, jobId);
  } catch (error) {
    view.actionError = error.message;
    renderBody(view);
  }
}

async function escalateJob(view, jobId) {
  try {
    const job = await view.request(`/api/cell/jobs/${encodeURIComponent(jobId)}/escalate`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ reason: "Operator escalated to stronger model from Cell Registry." }),
    });
    renderJobModal(view, job);
    await loadOverview(view);
    scheduleJobPoll(view, jobId);
  } catch (error) {
    view.actionError = error.message;
    renderBody(view);
  }
}

async function revertJob(view, jobId) {
  try {
    const job = await view.request(`/api/cell/jobs/${encodeURIComponent(jobId)}/revert`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({}),
    });
    renderJobModal(view, job, false);
    await loadOverview(view);
  } catch (error) {
    view.actionError = error.message;
    renderBody(view);
  }
}

async function refreshN100(view) {
  view.refreshingN100 = true;
  view.n100Notice = "";
  renderBody(view);
  try {
    const n100 = await view.request("/api/cell/n100/refresh", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({}),
    });
    if (view.data) view.data.n100 = n100;
    if (!n100.error) view.n100Notice = "N100 status refreshed (read-only).";
  } catch (error) {
    view.n100Notice = `N100 refresh failed: ${error.message}`;
  } finally {
    view.refreshingN100 = false;
    renderBody(view);
  }
}

function renderBody(view) {
  if (!view.data) return;
  const data = view.data;
  const title = "Cell Registry";
  document.title = `${title} · UWA Robot Power`;
  const intro = heading(
    title,
    "Track calibrated cell revisions, compare N100 protection signatures, and verify or update assets and programs.",
    [btn("Reload registry", "secondary", () => loadOverview(view))]
  );
  const stack = el("div", "stack cell-stack");
  const sec = view.route.section;
  if (sec === "overview") {
    stack.append(renderRevisionPanel(view, data), renderAssetsSection(view, data), renderProgramsSection(view, data));
  } else if (sec === "assets") {
    stack.append(renderAssetsSection(view, data));
  } else if (sec === "programs") {
    stack.append(renderProgramsSection(view, data));
  }
  view.root.replaceChildren(intro, stack);
}

async function loadOverview(view) {
  try {
    const data = await view.request("/api/cell");
    if (activeView !== view) return;
    view.data = data;
    view.onSummary?.(data);
    renderBody(view);
    const anyRunning = (data.jobs || []).some(job => job.status === "running");
    clearTimeout(view.bgTimer);
    if (anyRunning) {
      view.bgTimer = setTimeout(() => {
        if (activeView === view) loadOverview(view);
      }, 2500);
    }
  } catch (error) {
    if (activeView !== view) return;
    view.root.replaceChildren(
      heading("Cell Registry", ""),
      el("section", "panel", (() => {
        const p = el("p", "feedback", `Could not load Cell Registry. ${error.message}`);
        p.setAttribute("role", "alert");
        return p;
      })())
    );
  }
}

export function cellRoute(hash) {
  if (hash === "#cell") return { section: "overview" };
  if (hash === "#cell/assets") return { section: "assets" };
  if (hash === "#cell/programs") return { section: "programs" };
  return null;
}

export function leaveCellView() {
  if (activeView) {
    clearTimeout(activeView.jobTimer);
    clearTimeout(activeView.bgTimer);
    if (activeView.modal?.open) activeView.modal.close();
  }
  activeView = null;
}

export function renderCellView(root, route, request, onSummary) {
  if (activeView?.route.section === route.section && activeView.data) {
    return;
  }
  leaveCellView();
  document.title = "Cell Registry · UWA Robot Power";
  const loading = el("p", "feedback pending", "Loading Cell Registry…");
  loading.setAttribute("role", "status");
  root.replaceChildren(heading("Cell Registry", ""), loading);
  activeView = {
    root,
    route,
    request,
    onSummary,
    filter: "all",
    query: "",
    data: null,
    modal: null,
    activeJobId: null,
    jobTimer: null,
    bgTimer: null,
    refreshingN100: false,
    n100Notice: "",
    startingChecks: new Set(),
    openProgramInfo: new Set(),
    actionCollection: "assets",
    actionError: "",
  };
  loadOverview(activeView);
}
