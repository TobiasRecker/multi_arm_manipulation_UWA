const content = document.querySelector("#content");
const main = document.querySelector("main");
const navigation = document.querySelector("#program-navigation");
const assetNavigation = document.querySelector("#asset-navigation");
const cellNavigation = document.querySelector("#cell-navigation");
const assetNavGroup = document.querySelector("#asset-nav-group");
const programNavToggle = document.querySelector("#program-nav-toggle");
const assetNavToggle = document.querySelector("#asset-nav-toggle");
const cellNavToggle = document.querySelector("#cell-nav-toggle");
const programSubnav = document.querySelector("#program-subnav");
const assetSubnav = document.querySelector("#asset-subnav");
const cellSubnav = document.querySelector("#cell-subnav");
const cellInputBadge = document.querySelector("#cell-input-badge");
let scanUI;
let cellUI = null;
let cellLoadFailed = false;
const cameraProgramId = "oak4-camera-calibration-v1";
const reducedMotion = window.matchMedia?.("(prefers-reduced-motion: reduce)")?.matches ?? false;
const timestamp = new Intl.DateTimeFormat("en-AU", {
  hour: "2-digit", minute: "2-digit", second: "2-digit", hour12: false,
  timeZone: "Australia/Perth",
});
const expiryDate = new Intl.DateTimeFormat("en-AU", {
  day: "numeric", month: "short", hour: "2-digit", minute: "2-digit", hour12: false,
  timeZone: "Australia/Perth",
});
const workflowPhase = {
  oak_capture: "capture",
  oak_registration: "registration",
  usb_capture: "capture",
  usb_unavailable: "registration",
  multiview_registration: "registration",
  multiview_decision: "registration",
  usb_calibration: "oak_calibration",
  usb_calibration_unavailable: "camera_publish",
  offline_plan: "planning",
  offline_followup: "planning",
  n100_approach: "motion_review",
  wrist_diagnostic: "wrist",
  oak_entry_capture: "wrist",
  n100_contact: "contact_review",
  weighing_complete: "weigh",
  pen_positioning: "motion_review",
  pen_grasp_lift: "contact_review",
  entry_capture: "contact_review",
};
const state = {
  programs: [], assets: [], assetsLoaded: false, catalogError: "", loading: true,
  run: null, pending: "", actionError: "", connectionError: "", timer: null,
  syncRun: null, syncConnectionError: "", syncStandoffMm: null, syncCartonRaise: false, syncCloseOnReturn: false,
  syncReopenLeft: false, polling: false,
  cellInputCount: 0, heldDrawingConfirmation: null,
  nav: { programsOpen: true, assetsOpen: false, cellOpen: false },
};
const syncCurrentHeightStandoffs = [20, 10, 0];

function element(tag, className, text) {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text != null) node.textContent = text;
  return node;
}

function link(href, className, label) {
  const node = element("a", className, label);
  node.href = href;
  return node;
}

function programRoute(id) {
  return `#program/${encodeURIComponent(id)}`;
}

function selectedProgram() {
  const route = window.location.hash.slice(1);
  if (!route.startsWith("program/")) return null;
  return state.programs.find(program => programRoute(program.id).slice(1) === route) ?? null;
}

function visibleRun(program = selectedProgram()) {
  if (state.syncRun && state.syncRun.program === program?.id) return state.syncRun;
  return state.run;
}

function programsFromCatalog(programs) {
  // An already-open Robot Power window can keep an older server process.
  // Its existing calibration action runs the same current camera-only worker.
  if (programs.some(program => program.id === cameraProgramId)) return programs;
  const source = programs.find(program => program.id === "carton-supported-v1" && program.calibrate_available);
  if (!source) return programs;
  return [{ ...source, id: cameraProgramId, execution_program: source.id, kind: "camera_calibration",
    title: "OAK4 camera calibration", device: "Ethernet OAK4", object: "Right table ChArUco board", arms: [],
    description: "Determine the OAK4 camera pose and share the right table reference with other programs for 12 hours.",
    demo_available: false, live_available: false,
    stages: [{ id: "oak_calibration", title: "Capture and determine the camera pose",
      description: "Search focus and exposure, fit the right table board and save the checked reference for 12 hours." }],
  }, ...programs.map(program => ({ ...program, camera_program: cameraProgramId }))];
}

function normalizeRun(run) {
  return run?.mode === "calibrate" && run.program === "carton-supported-v1"
    ? { ...run, program: cameraProgramId, legacy_camera_api: true } : run;
}

async function request(url, options) {
  const response = await fetch(url, { cache: "no-store", ...options });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || `Request failed (${response.status}).`);
  return result;
}

function heading(title, description, back = null, headerActions = []) {
  const header = element("header", "page-heading");
  const copy = element("div", "page-heading-copy");
  if (back) copy.append(link(back[0], "text-link back-link", `← ${back[1]}`));
  copy.append(element("h1", "", title));
  if (description) copy.append(element("p", "", description));
  header.append(copy);
  if (headerActions.length) {
    const bar = element("div", "page-heading-actions");
    bar.append(...headerActions);
    header.append(bar);
  }
  return header;
}

function programPreviewMeta(program) {
  if (program.preview?.video) return program.preview;
  if (program.id === "carton-supported-v1") {
    const isAir = /air trial/i.test(program.title || "");
    return isAir
      ? { video: "/assets/carton-air-trial.mp4", poster: "/assets/carton-air-trial-poster.jpg", caption: "Simulation · Grasp, turn & draw" }
      : { video: "/assets/carton-grasp.mp4", poster: "/assets/carton-grasp-poster.jpg", caption: "Simulation · Two-arm grasp & lift" };
  }
  const byKind = {
    return_to_home: { video: "/assets/return-home.mp4", poster: "/assets/return-home-poster.jpg", caption: "Simulation · Set down & return home" },
    pen_grasp: { video: "/assets/pen-grasp.mp4", poster: "/assets/pen-grasp-poster.jpg", caption: "Simulation · Left-rear pen pickup" },
    camera_calibration: { video: "/assets/oak-calibration.mp4", poster: "/assets/oak-calibration-poster.jpg", caption: "Simulation · Board pose reference" },
    multi_camera_capture: { video: "/assets/multi-camera.mp4", poster: "/assets/multi-camera-poster.jpg", caption: "Simulation · 4-arm observation & board" },
    object_scan: { video: "/assets/object-scan.mp4", poster: "/assets/object-scan-poster.jpg", caption: "Simulation · Multi-camera object scan" },
  };
  return byKind[program.kind] || null;
}

function cartonMedia(program, detailed = false) {
  const meta = programPreviewMeta(program);
  if (!meta) return null;
  const figure = element("figure", "program-media");
  const video = element("video");
  video.src = meta.video;
  video.poster = meta.poster;
  video.muted = true;
  video.loop = true;
  video.playsInline = true;
  video.preload = "metadata";
  if (detailed) video.controls = true;
  if (!reducedMotion) video.autoplay = true;
  video.setAttribute("aria-label", `${program.title} simulation preview`);

  const fallbackImage = () => {
    if (!figure.isConnected && !video.parentNode) return;
    if (program.id === "carton-supported-v1") {
      const img = element("img");
      img.src = "/assets/carton.png";
      img.alt = "Avocado carton on the worktable in the UWA cell model";
      figure.replaceChildren(img, element("figcaption", "", "Cell model"));
    } else {
      figure.remove();
    }
  };
  video.addEventListener("error", fallbackImage, { once: true });

  figure.append(video);
  if (!detailed) {
    figure.append(element("figcaption", "", meta.caption || "Simulation preview"));
    const toggle = element("button", "media-toggle", reducedMotion ? "Play" : "Pause");
    toggle.type = "button";
    toggle.setAttribute("aria-label", reducedMotion ? "Play preview animation" : "Pause preview animation");
    const syncLabel = () => {
      const paused = video.paused;
      toggle.textContent = paused ? "Play" : "Pause";
      toggle.setAttribute("aria-label", paused ? "Play preview animation" : "Pause preview animation");
    };
    toggle.addEventListener("click", event => {
      event.preventDefault();
      event.stopPropagation();
      if (video.paused) video.play().catch(() => {});
      else video.pause();
    });
    video.addEventListener("play", syncLabel);
    video.addEventListener("pause", syncLabel);
    figure.append(toggle);
  }
  return figure;
}

function details(program) {
  const list = element("dl", "facts");
  const facts = program.kind === "camera_calibration"
    ? [["Device", program.device], ["Reference", program.object], ["Validity", "12 h from capture"], ["Operation", "Camera only"]]
    : program.kind === "multi_camera_capture"
    ? [["Cameras", program.device], ["Board", program.object], ["Motion", "Four arms · 0.09 rad/s"], ["Result", "Calibration dataset"]]
    : program.kind === "object_scan"
    ? [["Cameras", "OAK4 · OAK Pro · Wrists"], ["Result", "Scan & 3D asset draft"]]
    : [["Workpiece", program.object], ["Arms", (program.arms || []).join(" · ")]];
  for (const [term, value] of facts) {
    const item = element("div");
    item.append(element("dt", "", term), element("dd", "", value));
    list.append(item);
  }
  return list;
}

function programCategory(program) {
  if (["camera_calibration", "multi_camera_capture", "object_scan"].includes(program.kind)) {
    return "calibration";
  }
  return "manipulation";
}

function programBadgeLabel(program) {
  if (program.kind === "camera_calibration") return "Camera calibration";
  if (program.kind === "multi_camera_capture") return "6-camera capture";
  if (program.kind === "object_scan") return "3D object scan";
  if (program.kind === "pen_grasp") return "Single-arm grasp";
  if (program.kind === "return_to_home") return "Cell return";
  if (program.kind === "carton_drawing_continuation") return "Carton continuation";
  if (program.kind === "carton_corner_contact") return "Corner contact";
  if (program.kind === "directional_probe") return "Force probing";
  if (program.kind === "carton_sync_grasp") return "Synchronized grasp";
  if (program.kind === "offline_model") return "Checked offline model";
  return /air trial/i.test(program.title || "") ? "Cooperative trial" : "Two-arm grasp";
}

function programCardStatus(program) {
  const run = visibleRun(program);
  if (run?.program === program.id && run.state === "running") {
    return { label: "Running", tone: "running" };
  }
  if (program.kind === "camera_calibration") {
    const valid = !program.live_blocker && Boolean(program.camera_valid_until || program.camera_valid_from);
    return valid
      ? { label: "Calibrated", tone: "valid" }
      : { label: "Calibration needed", tone: "warn" };
  }
  if (program.id === "carton-supported-v1") {
    return program.live_available
      ? { label: "Cell ready", tone: "valid" }
      : { label: "Demo · Calibrate for cell", tone: "warn" };
  }
  return null;
}

function groupedPrograms(programs) {
  const manipulationOrder = ["carton-supported-v1", "carton-turn-draw-v1", "carton-sync-grasp-v1", "directional-probe-v1", "pen-left-rear-v1", "return-to-home-v1"];
  const calibrationOrder = [cameraProgramId, "multi-camera-calibration-capture-v1", "object-scan-v1"];
  const rank = (order, id) => {
    const index = order.indexOf(id);
    return index === -1 ? 99 : index;
  };
  const manipulation = programs
    .filter(program => programCategory(program) === "manipulation")
    .sort((a, b) => rank(manipulationOrder, a.id) - rank(manipulationOrder, b.id));
  const calibration = programs
    .filter(program => programCategory(program) === "calibration")
    .sort((a, b) => rank(calibrationOrder, a.id) - rank(calibrationOrder, b.id));
  return [
    { id: "manipulation", title: "Manipulation", programs: manipulation },
    { id: "calibration", title: "Calibration & Scanning", programs: calibration },
  ].filter(group => group.programs.length);
}

function cardStepPreview(program) {
  const stages = Array.isArray(program.stages) ? program.stages : [];
  if (!stages.length) return null;
  const limit = 4;
  const list = element("ol", "card-steps");
  for (const stage of stages.slice(0, limit)) {
    list.append(element("li", "", stage.title));
  }
  if (stages.length > limit) {
    list.append(element("li", "card-steps-more", `+ ${stages.length - limit} more steps`));
  }
  return list;
}

function programCard(program) {
  const card = element("article", "program-card");
  const bar = element("div", "program-card-bar");
  bar.append(element("span", "program-badge", programBadgeLabel(program)));
  const pill = programCardStatus(program);
  if (pill) {
    const node = element("span", `card-pill ${pill.tone}`, pill.label);
    if (program.kind === "camera_calibration") node.dataset.referenceBadge = program.id;
    bar.append(node);
  }
  card.append(bar);

  const figure = cartonMedia(program, false);
  if (figure) card.append(figure);

  const copy = element("div", "program-copy");
  copy.append(element("h3", "", program.title), element("p", "", program.description), details(program));
  if (!figure) {
    const previewSteps = cardStepPreview(program);
    if (previewSteps) copy.append(previewSteps);
  }
  const footer = element("div", "program-card-footer");
  footer.append(link(programRoute(program.id), "button primary", "Open program"));
  copy.append(footer);
  card.append(copy);
  return card;
}

function cameraReference(program) {
  const running = state.run?.mode === "calibrate" && state.run.state === "running";
  const valid = !running && !program.live_blocker && Boolean(program.camera_valid_until || program.camera_valid_from);
  const text = running ? "CALIBRATION RUNNING · Capturing new reference."
    : valid ? "REFERENCE VALID · Shared until recalibrated"
    : "CALIBRATION REQUIRED · No valid camera reference available.";
  const node = element("p", "camera-reference", text);
  node.dataset.referenceProgram = program.id;
  node.setAttribute("role", "status");
  return node;
}

function workflow(program) {
  const section = element("section", "panel workflow");
  section.append(element("h2", "", "Program steps"));
  const steps = element("ol", "steps");
  const run = visibleRun(program);
  const activeRun = run?.program === program.id ? run : null;
  for (const stage of program.stages) {
    const item = element("li");
    const body = element("div", "step-body");
    body.append(element("h3", "", stage.title), element("p", "", stage.description));
    item.dataset.phase = stage.id;
    if (activeRun?.state === "running" && stage.id === (workflowPhase[activeRun.phase] || activeRun.phase)) {
      item.setAttribute("aria-current", "step");
    }
    item.append(body);
    steps.append(item);
  }
  section.append(steps);
  return section;
}

function startButton(program, mode, label, style, options) {
  const button = element("button", `button ${style}`, label);
  button.type = "button";
  button.dataset.mode = mode;
  button.disabled = !confirmedCartonStart(program, mode) && !program[`${mode}_available`];
  button.addEventListener("click", () => start(program, mode, options));
  return button;
}

function drawingStart(program, mode) {
  return program?.kind === "carton_drawing_continuation" && (mode === "plan" || mode === "live");
}

function confirmedCartonStart(program, mode) {
  return drawingStart(program, mode) || (program?.kind === "carton_sync_grasp" && ["plan", "live"].includes(mode));
}

function backgroundPlanning(program, mode) {
  return (program?.kind === "carton_sync_grasp" && ["plan", "demo", "video", "mock"].includes(mode)) ||
    (program?.kind === "directional_probe" && ["plan", "demo"].includes(mode));
}

function syncStandoff(program) {
  const distances = program.pilot_standoffs_mm ?? [100];
  return distances.includes(state.syncStandoffMm) ? state.syncStandoffMm : distances[0];
}

function syncFullGrasp(program) {
  return program?.kind === "carton_sync_grasp" && state.syncStandoffMm === "full";
}

function syncCartonRaiseAvailable(program) {
  return program.pilot_carton_raise_available && !syncFullGrasp(program) && syncStandoff(program) === 30;
}

function syncCloseAvailable(program) {
  return program?.pilot_close_on_return_available && !syncFullGrasp(program) && syncStandoff(program) === 0;
}

function syncPilotLabel(program, mode) {
  const action = mode === "live" ? "Review" : "Prepare";
  if (syncFullGrasp(program)) return `${action} full moving grasp`;
  const distance = syncStandoff(program);
  if (syncCloseAvailable(program) && state.syncCloseOnReturn) return `${action} first moving grasp`;
  if (distance === 0) return `${action} open grasp position (0 mm)`;
  const raised = syncCartonRaiseAvailable(program) && state.syncCartonRaise ? "raised " : "";
  return `${action} ${raised}${distance} mm pilot`;
}

function startBlocked(program, mode) {
  if (state.pending) return true;
  if (backgroundPlanning(program, mode)) {
    const run = visibleRun(program);
    return run?.program === program.id && run.state === "running";
  }
  return state.run?.state === "running" || state.syncRun?.state === "running";
}

function drawingConfirmationKey(program) {
  if (program?.kind === "carton_drawing_continuation") {
    return `drawing:${program.held_drawing_run ?? program.grasp_run ?? program.id}`;
  }
  if (program?.kind === "carton_sync_grasp") {
    return `sync:${program.held_drawing_run ?? program.grasp_run ?? program.id}`;
  }
  if (program?.kind === "carton_corner_contact") {
    return `corners:${program.held_drawing_run ?? program.grasp_run ?? program.id}`;
  }
}

const homeArms = ["left_front", "left_rear", "right_front", "right_rear"];

function homeArmChoices(selected = []) {
  const group = element("div", "run-buttons");
  for (const arm of homeArms) {
    const label = element("label", "");
    const input = element("input", "");
    input.type = "checkbox";
    input.value = arm;
    input.checked = selected.includes(arm);
    label.append(input, document.createTextNode(" " + arm.replaceAll("_", " ")));
    group.append(label);
  }
  return group;
}

function homeInput(name, title, placeholder = "") {
  const label = element("label", "", title);
  const input = element("input", "");
  input.name = name;
  input.placeholder = placeholder;
  label.append(input);
  return label;
}

function homeSelect(name, labelText, values, placeholder = null) {
  const label = element("label", "", labelText);
  const input = element("select", "");
  input.name = name;
  if (placeholder) input.append(element("option", "", placeholder));
  for (const [value, caption] of values) {
    const option = element("option", "", caption);
    option.value = value;
    input.append(option);
  }
  if (placeholder) input.options[0].value = "";
  label.append(input);
  return label;
}

function homeForm(program) {
  const form = element("div", "home-form");
  form.id = "home-scene";
  const targets = homeArmChoices();
  targets.id = "home-target-arms";
  form.append(element("h3", "", "Arms to return"), targets);
  const objects = element("div", "home-objects");
  const add = element("button", "button secondary", "Add held object");
  add.type = "button";
  const addObject = recorded => {
    if (objects.childElementCount >= 4) return;
    const group = element("fieldset", "home-object");
    const legend = element("legend", "", recorded ? "Recorded Avocado carton lift" : "Measured held object");
    group.dataset.recorded = recorded ? program.recorded_carton.id : "";
    const members = homeArmChoices(recorded ? program.recorded_carton.arms : []);
    if (recorded) for (const input of members.querySelectorAll("input")) input.disabled = true;
    group.append(legend, members, homeSelect("action", "Handling", [
      ["place", "Put down"], ["keep", "Keep holding"],
    ], "Choose handling"), homeSelect("release", "Release method", [
      ["support", "Supported release"], ["drop", "Bounded drop"],
      ["force", "Force-based placement"],
    ]));
    if (recorded) {
      group.querySelector('[name="action"]').value = "place";
      group.querySelector('[name="release"]').value = "drop";
      const label = element("label", "");
      const probe = element("input", "");
      probe.type = "checkbox";
      probe.name = "commissioning";
      label.append(probe, document.createTextNode(" Run the 3 mm commissioning descent only"));
      group.append(label);
    }
    if (!recorded) group.append(
      homeInput("name", "Object name"),
      homeInput("size", "Enclosing size XYZ (m)", "0.20, 0.12, 0.06"),
      homeInput("pose", "Measured world bottom-centre XYZ (m), yaw (°)", "0.3, 0.2, 0.92, 0"),
      homeInput("error", "Position and placement uncertainty (m)", "0.002"),
      homeInput("max-drop", "Maximum permitted drop height (mm)", "0 for supported placement"),
      homeSelect("table", "Support", [["left", "Left table"], ["right", "Right table"]], "Choose table"),
      homeInput("target", "Support centre world XY (m)", "0.3, 0.2"),
      homeInput("profile", "Local object profile ID, if applicable")
    );
    const remove = element("button", "button secondary", "Remove object");
    remove.type = "button";
    remove.addEventListener("click", () => group.remove());
    group.append(remove);
    objects.append(group);
  };
  add.addEventListener("click", () => addObject(false));
  const buttons = element("div", "run-buttons");
  buttons.append(add);
  if (program.recorded_carton) {
    const recorded = element("button", "button secondary", "Use recorded carton lift");
    recorded.type = "button";
    recorded.addEventListener("click", () => {
      if (objects.querySelector("[data-recorded='" + program.recorded_carton.id + "']")) return;
      addObject(true);
      for (const input of targets.querySelectorAll("input")) {
        if (program.recorded_carton.arms.includes(input.value)) input.checked = true;
      }
    });
    buttons.append(recorded);
  }
  const confirmed = element("label", "");
  const checkbox = element("input", "");
  checkbox.type = "checkbox";
  checkbox.id = "home-scene-confirmed";
  confirmed.append(checkbox, document.createTextNode(" I have identified every held object and the participating arms."));
  form.append(element("h3", "", "Held objects"), objects, buttons, confirmed);
  return form;
}

function homeOptions() {
  const form = document.querySelector("#home-scene");
  const arms = document.querySelector("#home-target-arms");
  const selected = root => [...root.querySelectorAll('input[type="checkbox"]:checked')].map(input => input.value);
  const measured = (value, count) => {
    const parts = value.split(",").map(value => value.trim());
    if (parts.length !== count || parts.some(value => !value || !Number.isFinite(Number(value)))) {
      throw new Error("Enter complete measured values for each held object.");
    }
    return parts.map(Number);
  };
  const objects = [...form.querySelectorAll("fieldset")].map(group => {
    const get = name => group.querySelector(`[name="${name}"]`).value.trim();
    const common = { arms: selected(group), action: get("action"), release: get("release") };
    if (group.dataset.recorded) {
      const carton = { ...common, source: "carton", run_id: group.dataset.recorded };
      if (group.querySelector("[name=commissioning]").checked) carton.commissioning = true;
      return carton;
    }
    return { ...common, source: "manual", name: get("name"), size_m: measured(get("size"), 3),
      pose_xyz_yaw_deg: measured(get("pose"), 4), position_error_m: measured(get("error"), 1)[0],
      max_drop_m: measured(get("max-drop"), 1)[0] / 1000,
      table: get("table"), target_xy_m: measured(get("target"), 2), profile: get("profile") };
  });
  return { arms: selected(arms), objects, scene_confirmed: document.querySelector("#home-scene-confirmed").checked };
}

function actions(program) {
  const section = element("section", "panel actions");
  const offlineModel = program.kind === "offline_model";
  section.append(element("h2", "", offlineModel ? "Offline model" : "Run program"));
  if (program.model_preview) {
    const buttons = element("div", "run-buttons");
    const preview = link(program.model_preview, "button secondary", "Compare model paths");
    preview.target = "_blank";
    preview.rel = "noopener";
    buttons.append(preview);
    if (program.model_plan) buttons.append(link(program.model_plan, "button secondary", "Download checked model plan"));
    section.append(buttons);
    if (Number.isFinite(program.model_duration_s)) {
      const source = offlineModel ? "Checked model" : "Preferred drawing reference at 0.1 rad/s";
      section.append(element("p", "", `${source} · ${program.model_duration_s.toFixed(1)} s`));
    }
  }
  if (offlineModel) return section;
  const cameraOnly = program.kind === "camera_calibration";
  const multiCamera = program.kind === "multi_camera_capture";
  const pen = program.kind === "pen_grasp";
  const home = program.kind === "return_to_home";
  const drawing = program.kind === "carton_drawing_continuation";
  const corners = program.kind === "carton_corner_contact";
  const probe = program.kind === "directional_probe";
  const synchronizedGrasp = program.kind === "carton_sync_grasp";
  if (drawing || corners || synchronizedGrasp) {
    const reference = program.held_drawing_run ?? program.grasp_run;
    if (reference) section.append(element("p", "", `${drawing ? "Drawing" : "Held-carton"} reference ${reference.slice(0, 8)}.`));
    section.append(element("p", "", "Confirm that both right grippers currently hold the carton at the saved grip points. You can confirm again after placing the carton back in the same position and orientation."));
    const confirmationKey = drawingConfirmationKey(program);
    if (confirmationKey) {
      const confirm = element("button", "button secondary", "Carton is still held");
      confirm.type = "button";
      confirm.id = "confirm-held-drawing";
      confirm.addEventListener("click", () => {
        state.heldDrawingConfirmation = state.heldDrawingConfirmation === confirmationKey ? null : confirmationKey;
        state.actionError = "";
        updateActions();
      });
      section.append(confirm);
    }
    if (drawing || synchronizedGrasp || program.plan_available) {
      const label = element("label", "home-check");
      const checkbox = element("input");
      checkbox.type = "checkbox";
      checkbox.id = "held-carton-confirmed";
      if (corners) checkbox.addEventListener("change", updateActions);
      const requirement = element("span", "", synchronizedGrasp
        ? " Both left grippers are empty and Left rear is open."
        : " Both left grippers are empty.");
      if (synchronizedGrasp) requirement.id = "sync-gripper-confirmation";
      label.append(checkbox, requirement);
      section.append(label);
    }
    if (corners && program.live_available) {
      const label = element("label", "home-check");
      const checkbox = element("input");
      checkbox.type = "checkbox";
      checkbox.id = "corner-gripper-closed";
      checkbox.addEventListener("change", updateActions);
      label.append(checkbox, document.createTextNode(" Left rear is closed with an empty gripper."));
      section.append(label);
    }
    if (corners) {
      section.append(element("p", "", "Both multi-corner reviews use the continuous Slow probe (10 mm/s) at rectangular wall targets. The eight-corner path includes a carton presentation for the opposite side."));
      if (program.live_available) section.append(probeWithdrawalInput("Withdrawal speed for four or eight corners (mm/s)"));
      if (program.contact_geometry === "nominal") {
        section.append(element("p", "", "The first contact uses the nominal closed gripper and carton geometry. The search follows the gripper approach axis for up to 30 mm."));
      }
      for (const blocker of new Set([program.plan_blocker, program.live_blocker].filter(Boolean))) {
        section.append(element("p", "feedback", blocker));
      }
    }
    if (synchronizedGrasp) {
      section.append(element("p", "", "Plan from the recorded grip and current arm positions. Motion Review shows the checked path and a current photo."));
      if (program.plan_available && program.pilot_standoffs_mm?.length > 1) {
        const label = homeSelect("sync-pilot-standoff", "Motion ",
          [...program.pilot_standoffs_mm.map(distance => [distance, distance === 0 ? "Open grasp position (0 mm)" : `${distance} mm pilot`]),
            ["full", "Full moving grasp (30 mm start)"]]);
        label.className = "home-check";
        const select = label.querySelector("select");
        select.value = syncFullGrasp(program) ? "full" : String(syncStandoff(program));
        select.addEventListener("change", () => {
          state.syncStandoffMm = select.value === "full" ? "full" : Number(select.value);
          state.syncCartonRaise = false;
          state.syncCloseOnReturn = false;
          state.syncReopenLeft = false;
          document.querySelector("#held-carton-confirmed").checked = false;
          updateActions();
        });
        section.append(label);
        const reopenLabel = element("label", "home-check");
        const reopen = element("input");
        reopen.type = "checkbox";
        reopen.id = "sync-reopen-left";
        reopen.addEventListener("change", () => {
          state.syncReopenLeft = reopen.checked;
          document.querySelector("#held-carton-confirmed").checked = false;
          updateActions();
        });
        reopenLabel.append(reopen, document.createTextNode(" Open Left rear at the start while all arms are stationary."));
        section.append(reopenLabel);
      }
      if (program.plan_available && program.pilot_standoffs_mm?.some(distance => syncCurrentHeightStandoffs.includes(distance))) {
        const note = element("p", "", "The carton stays at its current height and rotates ±10°. Left rear keeps its jaws open.");
        note.id = "sync-current-height";
        note.hidden = true;
        section.append(note);
      }
      if (program.plan_available && program.pilot_carton_raise_available) {
        const label = element("label", "home-check");
        const checkbox = element("input");
        checkbox.type = "checkbox";
        checkbox.id = "sync-carton-raise";
        checkbox.addEventListener("change", () => {
          state.syncCartonRaise = checkbox.checked;
          updateActions();
        });
        const availability = element("span");
        availability.id = "sync-carton-raise-availability";
        label.append(checkbox, document.createTextNode(" Raise carton 40 mm for ±10° rotation"), availability);
        section.append(label);
      }
      if (program.plan_available && program.pilot_close_on_return_available) {
        const label = element("label", "home-check");
        const checkbox = element("input");
        checkbox.type = "checkbox";
        checkbox.id = "sync-close-on-return";
        checkbox.addEventListener("change", () => {
          state.syncCloseOnReturn = checkbox.checked;
          updateActions();
        });
        label.append(checkbox, document.createTextNode(" Close Left rear during the return to upright"));
        section.append(label);
      }
      for (const blocker of new Set([program.plan_blocker, program.live_blocker, program.archive_blocker].filter(Boolean))) {
        section.append(element("p", "feedback", blocker));
      }
    }
  } else if (probe) {
    if (program.live_available) {
      section.append(element("p", "", "Both right arms hold the carton. Left rear probes with its closed, empty gripper. Review the full series in UWA Robot Power."));
    } else if (program.live_blocker) {
      section.append(element("p", "feedback", program.live_blocker));
    }
    const fields = element("fieldset", "home-object");
    fields.id = "probe-options";
    fields.append(element("legend", "", "Probe settings"));
    const speedPolicy = program.program_speed ?? {};
    for (const [name, caption] of [
      ["max_travel_mm", "Maximum travel (mm)"], ["speed_mm_s", "Approach speed (mm/s)"],
      ["force_threshold_n", "Trigger force (N)"], ["repetitions", "Centre contacts"],
    ]) {
      const label = homeInput(name, caption);
      const input = label.querySelector("input");
      input.type = "number";
      input.step = name === "repetitions" ? "1" : "any";
      input.min = name === "repetitions" ? "1" : "0";
      input.required = true;
      input.value = program.defaults[name];
      if (name === "speed_mm_s") {
        if (Number.isFinite(speedPolicy.max_mm_s)) input.max = speedPolicy.max_mm_s;
        const presets = Object.entries(speedPolicy.presets_mm_s ?? {});
        if (presets.length) {
          const speedPreset = homeSelect("probe-speed-preset", "Speed preset", [
            ...presets.map(([key, speed]) => [key, `${key[0].toUpperCase()}${key.slice(1)} (${speed} mm/s)`]),
            ["custom", "Custom"],
          ]);
          const select = speedPreset.querySelector("select");
          const selectCurrentSpeed = () => {
            select.value = presets.find(([, speed]) => speed === input.valueAsNumber)?.[0] ?? "custom";
          };
          selectCurrentSpeed();
          input.addEventListener("input", selectCurrentSpeed);
          select.addEventListener("change", () => {
            if (select.value === "custom") input.focus();
            else input.value = speedPolicy.presets_mm_s[select.value];
          });
          fields.append(speedPreset);
        }
      }
      fields.append(label);
    }
    fields.append(probeWithdrawalInput());
    section.append(fields);
  } else if (home) {
    if (program.plan_available) section.append(homeForm(program));
    if (program.live_blocker) section.append(element("p", "feedback", program.live_blocker));
  } else if (pen) {
    section.append(element("p", "", "Inspect pen uses only the OAK Pro camera. Start program plans the complete pickup from the current joints, then requests motion and contact reviews in UWA Robot Power. Only Left rear moves."));
    section.append(element("p", "", "Keep the pen fully seated. IDs 97 and 96 are both attached to the pen adapter. The centered CAD mounting and nominal gripper TCP are shown in the review. Prepare Left rear with UWA Robot Power and release the work area first."));
    if (program.live_blocker) section.append(element("p", "feedback", program.live_blocker));
  } else if (multiCamera) {
    section.append(element("p", "", "Start capture setup plans new paths from the current joints and moves the four unloaded arms to the saved observation poses, then opens the six-camera window. Prepare all four arms with UWA Robot Power and release the work area first."));
    section.append(element("p", "", "Open capture GUI uses the existing poses and sends no robot motion. An open six-camera window is reused. Record several stationary mobile-board views; solving and activating the joint calibration is a separate step."));
    if (!program.setup_available) section.append(element("p", "feedback", "Robot setup is available from the N100-enabled UWA Robot Power library."));
  } else if (cameraOnly) {
    section.append(element("p", "", "Keep the right table board fully visible and the camera still. The saved reference is shared with other programs until recalibrated."));
  } else if (program.live_available) {
    section.append(element("p", "", "Start with all four arms idle and unloaded. With Confident trust, a previously reviewed matching approach can proceed automatically. Inspect the current open-entry image in UWA Robot Power before closing."));
  } else if (program.live_blocker) {
    section.append(element("p", "", program.live_blocker));
  }
  if (program.calibrate_available) {
    section.append(cameraReference(program), element("p", "", "Recalibrate after moving the camera or the table board."));
    if (program.secondary_camera) {
      section.append(element("p", "camera-reference", program.secondary_camera.status === "valid"
        ? "OAK PRO REFERENCE VALID · Shared until recalibrated"
        : `OAK PRO UNAVAILABLE · ${program.secondary_camera.reason}`));
    }
  } else if (cameraOnly && program.live_blocker) {
    section.append(element("p", "feedback", program.live_blocker));
  }
  const demoText = "The offline demo uses saved inputs. It plans motion without connecting to the cell.";
  if (program.demo_available && !synchronizedGrasp) section.append(element("p", "", demoText));
  const buttons = element("div", "run-buttons");
  if (drawing) {
    buttons.append(startButton(program, "plan", "Plan held carton", "secondary"),
      startButton(program, "live", "Review dry run", "primary"));
    if (program.demo_available) buttons.append(startButton(program, "demo", "Run recorded drawing demo", "secondary"));
  } else if (corners) {
    buttons.append(startButton(program, "plan", "Plan corners", "secondary"),
      startButton(program, "live", "Review first corner", "secondary"),
      startButton(program, "live", "Review four facing corners", "primary", { facing_shift_mm: 0 }),
      startButton(program, "live", "Review eight corners", "secondary", { facing_shift_mm: 0, all_sides: true }));
    if (program.demo_available) buttons.append(startButton(program, "demo", "Plan from archived grasp", "secondary"));
  } else if (probe) {
    buttons.append(startButton(program, "plan", "Plan probe series", "secondary"),
      startButton(program, "live", "Review probe series", "primary"));
    if (program.demo_available) buttons.append(startButton(program, "demo", "Plan from archived grasp", "secondary"));
  } else if (synchronizedGrasp) {
    if (program.live_available) buttons.append(startButton(program, "live", syncPilotLabel(program, "live"), "primary"));
    buttons.append(startButton(program, "plan", syncPilotLabel(program, "plan"), "secondary"),
      startButton(program, "demo", "Plan and preview", "secondary"),
      startButton(program, "video", "Plan 100 mm preview", "secondary"),
      startButton(program, "mock", "Run mock", "secondary"));
  } else if (home) {
    buttons.append(startButton(program, "plan", "Plan only", "secondary"),
      startButton(program, "live", "Start program", "primary"));
    if (program.demo_available) buttons.append(startButton(program, "demo", "Run recorded carton demo", "secondary"));
  } else if (pen) {
    buttons.append(startButton(program, "inspect", "Inspect pen", "secondary"),
      startButton(program, "plan", "Plan pickup only", "secondary"),
      startButton(program, "live", "Start program", "primary"));
    buttons.append(link(programRoute(program.camera_program), "button secondary", "Open camera calibration"));
  } else if (multiCamera) {
    buttons.append(startButton(program, "setup", "Start capture setup", "primary"),
      startButton(program, "gui", "Open capture GUI", "secondary"));
  } else if (cameraOnly) {
    buttons.append(startButton(program, "calibrate", "Start calibration", "primary"));
  } else {
    buttons.append(startButton(program, "live", "Start program", "primary"));
    if (program.camera_program) buttons.append(link(programRoute(program.camera_program), "button secondary", "Open camera calibration"));
    if (program.demo_available) buttons.append(startButton(program, "demo", "Run offline demo", program.live_available ? "secondary" : "primary"));
    if (program.drawing_demo_available) buttons.append(startButton(program, "drawing_demo", "Replay drawing reuse", "secondary"));
  }
  section.append(buttons);
  const message = element("p", "feedback");
  message.id = "action-feedback";
  message.setAttribute("role", "status");
  section.append(message);
  return section;
}

function statusPanel() {
  const panel = element("section", "panel status-panel");
  panel.id = "run-status";
  panel.setAttribute("aria-label", "Run status");
  return panel;
}

function localTime(value) {
  const date = new Date(value);
  if (Number.isNaN(date.getTime())) return "";
  return timestamp.format(date);
}

function phaseTitle(run, phase) {
  const program = state.programs.find(candidate => candidate.id === run.program);
  if (phase === "snapshot") return "Read the robot state";
  if (phase === "oak_entry_capture") return "Capture the open entry";
  if (phase === "oak_calibration") return "Calibrate OAK4";
  if (phase === "n100_approach") return "Send the checked paths";
  const title = program?.stages.find(stage => stage.id === (workflowPhase[phase] || phase))?.title;
  if (title) return title;
  return (phase || "").replaceAll("_", " ").replaceAll("-", " ");
}

function runBadge(run) {
  const waiting = run.mode === "live" && run.state === "running" &&
    ["motion_review", "contact_review"].includes(run.phase);
  const incomplete = run.program === "carton-corners-v1" && run.state === "succeeded" && Boolean(run.result?.blocked_reason);
  const label = waiting ? "REVIEW REQUIRED" : incomplete ? "NO COMPLETE PATH" :
    ({ running: "RUNNING", succeeded: "COMPLETE", failed: "FAILED" }[run.state] || "UNKNOWN");
  const mode = { live: "CELL", demo: "OFFLINE DEMO", drawing_demo: "OFFLINE DRAWING", calibrate: "OAK4 CALIBRATION",
    setup: "CAPTURE SETUP", gui: "CAPTURE GUI", inspect: "CAMERA INSPECTION", plan: "PLANNING ONLY",
    mock: "LOCAL MOCK", video: "100 MM OFFLINE PREVIEW" }[run.mode];
  return element("strong", `status ${incomplete ? "failed" : run.state}`, `${mode} · ${label}`);
}

function verdict(code) {
  return {
    REVIEW_REQUIRED: "Review required",
    INVALID_INPUT: "Input unavailable",
    EXPECTED_RIM_OUT_OF_FRAME: "Projected rim out of frame",
    RIM_NOT_FOUND: "Rim not found",
    RIM_NOT_VISIBLE_AT_TARGET: "Rim not visible at the target",
    RIM_UNCERTAIN: "Rim detection uncertain",
    RIM_MEASURED: "Rim measured",
  }[code] || code;
}

function summarizeResult(result, mode) {
  const evidence = element("dl", "evidence");
  const rows = [
    ["Robot poses", result.motion],
    ["Capture window", result.gui],
    ["Capture session", result.session],
    ["Camera reference", result.calibration],
    ["Valid until", result.valid_until ? `${expiryDate.format(new Date(result.valid_until))} AWST` : null],
    ["Carton pose", result.pose],
    ["Motion plan", result.plan],
    ["Hydrogen strategy", result.strategy],
    ["Strategy source", result.strategy_source],
    ["Arms staying in place", result.kept_arms],
    ["Contact", result.contact],
    ["Wrist check", result.wrist],
  ];
  if (result.probe_settings) {
    const settings = result.probe_settings;
    rows.push(["Probe series", `${settings.repetitions} repeats · ${settings.force_threshold_n} N · ${settings.speed_mm_s} mm/s`]);
  }
  if (result.probe_model) {
    const model = result.probe_model;
    rows.push(["Planned contact stroke", `${model.forward_duration_s.toFixed(2)} s · ${model.plateau_mm_s.toFixed(2)} mm/s plateau`]);
    rows.push(["Minimum neighbour-arm clearance", `${model.minimum_neighbor_gap_mm.toFixed(1)} mm`]);
  }
  if (Number.isFinite(result.probe_summary?.contacts)) {
    const summary = result.probe_summary;
    rows.push(["Force triggers", `${summary.contacts} · ${summary.holder_confirmed} corroborated by holders`]);
    if (Number.isFinite(summary.peak_force_n?.max)) rows.push(["Highest measured force", `${summary.peak_force_n.max.toFixed(2)} N`]);
    if (Number.isFinite(summary.overtravel_m?.max)) rows.push(["Longest braking distance", `${(1000 * summary.overtravel_m.max).toFixed(2)} mm`]);
  }
  if (Array.isArray(result.corner_ids)) {
    const facing = mode === "live" && result.corner_ids.length === 4;
    const single = mode === "live" && result.corner_ids.length === 1;
    if (single) rows.push(["First corner", result.first_corner]);
    else rows.push(["Corner order", result.corner_ids.join(" → ")]);
    rows.push([facing ? "Facing-side path" : single ? "First-corner path" : "Eight-corner path",
      result.qualified === true ? "OFFLINE QUALIFIED" : "INCOMPLETE"]);
    rows.push(["Blocker", result.blocked_reason]);
    if (Number.isFinite(result.duration_s)) rows.push(["Nominal motion", `${result.duration_s.toFixed(1)} s`]);
    const outcomes = {
      contact_found: "CONFIRMED",
      contact_inconclusive: "INCONCLUSIVE",
      travel_exhausted: "SEARCH COMPLETED WITHOUT CONTACT",
      measurement_unavailable: "MEASUREMENT UNAVAILABLE",
    };
    if (typeof result.outcome === "string") rows.push(["First contact", outcomes[result.outcome] || result.outcome]);
    for (const [corner, outcome] of Object.entries(result.contacts || {})) {
      rows.push([corner, outcomes[outcome] || outcome]);
    }
  }
  if (typeof result.sync_qualified === "boolean") {
    rows.push(["Coordinated path", result.sync_qualified ? "OFFLINE QUALIFIED" : "INCOMPLETE"]);
    if (Number.isFinite(result.starting_standoff_mm)) {
      rows.push(["Starting stand-off", `${result.starting_standoff_mm.toFixed(0)} mm`]);
    }
    if (Number.isFinite(result.cycle_period_s)) {
      rows.push(["Rotation period", `${result.cycle_period_s.toFixed(1)} s`]);
    }
    if (Number.isFinite(result.duration_s)) {
      rows.push(["Nominal motion", `${result.duration_s.toFixed(1)} s`]);
    }
    if (Number.isFinite(result.min_neighbor_gap_mm)) {
      rows.push(["Smallest neighbour gap", `${result.min_neighbor_gap_mm.toFixed(1)} mm`]);
    }
  }
  if (typeof result.sync_mock_passed === "boolean") {
    rows.push(["Mock control", result.sync_mock_passed ? "PASSED" : "FAILED"]);
  }
  if (result.sync_preview_note) rows.push(["Motion preview", result.sync_preview_note]);
  const planning = result.operation_planning;
  if (planning) {
    const selection = {
      qualified_alternative: "Alternative qualified offline",
      reference_retained: "Checked reference retained",
      nominal: "Nominal tool pose used",
    }[planning.selection];
    if (selection && typeof planning.asset_id === "string" && typeof planning.operation === "string") {
      const operation = `${planning.asset_id} · ${planning.operation.replaceAll("_", " ")}`;
      rows.push(["Operation planning", `${operation} · ${selection}`]);
    }
    const durations = [];
    if (Number.isFinite(planning.selected_duration_s)) durations.push(`${planning.selected_duration_s.toFixed(1)} s selected`);
    if (Number.isFinite(planning.reference_duration_s)) durations.push(`${planning.reference_duration_s.toFixed(1)} s reference`);
    if (durations.length) rows.push(["Nominal controller time", durations.join(" · ")]);
    const search = [];
    if (Number.isInteger(planning.landmark_count)) search.push(`${planning.landmark_count} landmarks`);
    if (Number.isInteger(planning.edge_checks)) search.push(`${planning.edge_checks} connections checked`);
    if (search.length) rows.push(["Route search", search.join(" · ")]);
  }
  if (result.localization_quality) {
    const q = result.localization_quality;
    const mode = q.required_extended_limit ? " · extended limit used" : "";
    rows.push(["Carton corner fit", `${q.camera} · ${q.max_corner_error_mm.toFixed(1)} mm / ${q.corner_limit_mm} mm${mode}`]);
  }
  if (result.weighing) {
    const w = result.weighing;
    rows.push(["Estimated mass", Number.isFinite(w.mass_kg) ? `${w.mass_kg.toFixed(2)} kg (estimate)` : "UNAVAILABLE"]);
    rows.push(["Load observation", w.assessment]);
    for (const [arm, value] of Object.entries(w.arms || {})) {
      const fraction = Number.isFinite(value.load_fraction) ? ` · ${(100 * value.load_fraction).toFixed(0)}% of total` : "";
      rows.push([arm.replaceAll("_", " "), `${value.load_n.toFixed(2)} N additional vertical load${fraction}`]);
    }
    if (w.grip_wrench) {
      const grip = w.grip_wrench;
      rows.push(["Opposing axial force change", `${grip.opposing_axial_change_n.toFixed(1)} N`]);
      rows.push(["Moment change about the grip axis", `${grip.axial_moment_sum_change_nm.toFixed(3)} Nm`]);
    } else if (w.grip_wrench_error) {
      rows.push(["Grip wrench", `UNAVAILABLE · ${w.grip_wrench_error}`]);
    }
    rows.push(["Measurement limits", "Sample scatter is not absolute weighing accuracy. Positive load does not prove all four pad contacts or exclude slipping."]);
    if (w.warnings?.length) rows.push(["Measurement warnings", w.warnings.join("; ")]);
  } else if (result.measurement_error) {
    rows.push(["Weighing", `UNAVAILABLE · ${result.measurement_error}`]);
  }
  for (const [label, value] of rows) {
    if (typeof value === "string" && value) {
      evidence.append(element("dt", "", label), element("dd", "", value));
    } else if (label === "Wrist check" && value?.status) {
      const text = [verdict(value.status), value.reason].filter(Boolean).join(". ");
      const description = element("dd", "", text);
      const arms = element("ul", "arm-evidence");
      for (const [arm, record] of Object.entries(value.arms || {})) {
        const name = { right_front: "Right front", right_rear: "Right rear" }[arm] || arm;
        const offset = Number.isFinite(record.signed_image_offset_px)
          ? ` · ${record.signed_image_offset_px.toFixed(1)} px rim offset` : "";
        arms.append(element("li", "", `${name} · ${verdict(record.status)}${offset}`));
      }
      if (arms.childElementCount) description.append(arms);
      evidence.append(element("dt", "", label), description);
    }
  }
  return evidence.childElementCount ? evidence : null;
}

function artifactLinks(run) {
  if (!run.result?.artifacts) return null;
  const list = element("ul", "artifact-links");
  list.setAttribute("aria-label", "Saved run artifacts");
  for (const [key, label] of [
    ["drawing_preview", "Open drawing motion preview"],
    ["drawing_proof", "Open drawing qualification report"],
    ["corner_preview", "Open corner motion preview"],
    ["corner_proof", "Open corner qualification report"],
    ["corner_benchmark", "Open presentation comparison"],
    ["corner_result", "Open corner contact measurements"],
    ["corner_trace", "Open raw force trace"],
    ["probe_preview", "Open probe motion preview"],
    ["probe_proof", "Open probe qualification"],
    ["probe_result", "Open probe measurements"],
    ["probe_trace", "Open probe force trace"],
    ["sync_preview", "Open synchronized grasp preview"],
    ["sync_execution", "Open pilot execution report"],
    ["sync_proof", "Open synchronization qualification report"],
    ["sync_mock", "Open mock measurements"],
    ["sync_photo", "Open current carton photo"],
    ["sync_review", "Open pilot review package"],
    ["camera_preview", "Camera calibration preview"],
    ["oak_preview", "OAK4 pose preview"],
    ["usb_preview", "OAK Pro native view (inverted mount)"],
    ["pen_preview", "OAK Pro pen markers and pose"],
    ["cross_view_preview", "Second-view projected carton check"],
    ["right_front_preview", "Right front wrist"],
    ["right_rear_preview", "Right rear wrist"],
  ]) {
    if (run.legacy_camera_api && key === "camera_preview") continue;
    if (!run.result.artifacts[key]) continue;
    const item = element("li");
    const image = link(`/api/runs/${encodeURIComponent(run.id)}/artifacts/${key}`, "text-link", label);
    image.target = "_blank";
    image.rel = "noopener";
    item.append(image);
    list.append(item);
  }
  return list.childElementCount ? list : null;
}

function trajectoryReuse(report) {
  const section = element("section", "trajectory-reuse");
  section.append(element("h3", "", "Trajectory reuse"));
  const phases = {high: "High approach", entry: "Open entry", followup: "Turning and drawing"};
  const statuses = {reused: "REUSED 1:1", rechecked: "SAME COMMANDS · RECHECKED", new: "NEWLY PLANNED"};
  const evidence = {real_executed: "real run", offline_qualified: "offline qualification", simulated: "simulation",
    historical_offline: "historical offline proof", current: "current offline proof"};
  for (const [part, result] of Object.entries(report)) {
    if (!result) continue;
    const total = result.planned_duration_s;
    const reused = result.reused_duration_s;
    if (total > 0 && Number.isFinite(reused)) {
      const share = `${(100 * reused / total).toFixed(0)}% of ${total.toFixed(1)} s nominal motion reused 1:1`;
      const planning = Number.isFinite(result.planning_s) ? ` · ${result.planning_s.toFixed(1)} s offline planning and checks` : "";
      section.append(element("p", "", `${phases[part] || "Approach"} · ${share}${planning}`));
      if (reused > 0 && Number.isFinite(result.proof_reused_duration_s)) {
        section.append(element("p", "", `Existing proof retained for ${result.proof_reused_duration_s.toFixed(1)} s of nominal motion.`));
      }
    }
    for (const [phase, item] of Object.entries(result.phases || {})) {
      const list = element("ul", "arm-evidence");
      for (const group of item.groups || []) {
        const duration = Number.isFinite(group.duration_s) ? ` · ${group.duration_s.toFixed(1)} s` : "";
        const status = evidence[group.reference_status];
        const reference = group.reference_run ? ` · Reference ${group.reference_run}${status ? ` (${status})` : ""}` : "";
        const label = group.phase ? ` · ${group.phase.replaceAll("_", " ")}` : "";
        list.append(element("li", "", `${statuses[group.kind] || group.kind}${label}${duration}${reference}`));
      }
      for (const rejection of item.rejected || []) {
        const reference = rejection.reference_run ? `Reference ${rejection.reference_run} skipped` : "Reuse skipped";
        list.append(element("li", "", `${reference} · ${rejection.reason}`));
      }
      if (list.childElementCount) {
        const title = phases[phase] || phase.replaceAll("_", " ");
        const details = element("details", "");
        details.append(element("summary", "", title), list);
        section.append(details);
      }
    }
  }
  return section;
}

function eventList(run) {
  const list = element("ol", "events");
  for (const event of [...(run.events || [])].reverse()) {
    const item = element("li");
    const time = element("time", "", localTime(event.at));
    if (time.textContent) time.dateTime = event.at;
    const body = element("div");
    body.append(element("strong", "", phaseTitle(run, event.phase)));
    if (event.message) body.append(element("p", "", event.message));
    item.append(time, body);
    list.append(item);
  }
  return list;
}

function updateStatus() {
  const panel = document.querySelector("#run-status");
  if (!panel) return;
  const run = visibleRun();
  const title = element("h2", "", "Run status");
  if (!run) {
    panel.replaceChildren(title, element("p", "", "No program has been started."));
    return;
  }
  const program = state.programs.find(candidate => candidate.id === run.program);
  const badge = runBadge(run);
  const summary = element("div", "run-summary");
  summary.setAttribute("role", "status");
  summary.append(badge, element("h3", "", program?.title || run.program));
  if (run.message) summary.append(element("p", "", run.message));
  const connectionError = run === state.syncRun ? state.syncConnectionError : state.connectionError;
  if (connectionError) summary.append(element("p", "feedback", connectionError));

  const next = [title, summary];
  if (run.perception) {
    const p = run.perception;
    const names = {two_view_mean: "TWO ACCEPTED VIEWS · Equal pose average (previous policy)",
      primary_checked: "OAK4 POSE · Second view checked · Centre limit 30 mm",
      single_confirmed: "SINGLE POSE · Confirmed in the second view",
      single_view: "SINGLE POSE · Existing strict image-fit criteria"};
    next.push(element("p", "camera-reference", `${names[p.mode] || "POSE REJECTED"} · ${p.primary_camera || p.error || "No accepted measurement"}`));
    if (p.verification) next.push(element("p", "", `Second view: ${p.verification.status} · ${p.verification.reason || ""}`));
  }
  const evidence = run.result && summarizeResult(run.result, run.mode);
  if (evidence) next.push(evidence);
  if (run.trajectory_reuse) next.push(trajectoryReuse(run.trajectory_reuse));
  if (run.program === "carton-turn-draw-v1" && run.result?.join) {
    const result = run.result;
    const method = {
      reused: `${result.reused_phases} phases reused`,
      adapted: "Saved geometry adapted to the held grip",
      retimed: "Saved geometry timed for the selected speed",
      replanned: "Replanned for the held grip",
      optimized: "Faster checked route for the held grip",
    }[result.kind];
    next.push(element("p", "", `${method} · ${result.phases} phases · ${result.duration_s.toFixed(1)} s nominal · ${result.min_neighbor_gap_mm.toFixed(1)} mm minimum neighbour gap`));
    if (result.rejected_references?.length) {
      const details = element("details");
      details.append(element("summary", "", "Why saved entries were skipped"));
      for (const reference of result.rejected_references) details.append(element("p", "", reference.reason));
      next.push(details);
    }
  }
  if (run.result?.trajectory_catalog_error) {
    next.push(element("p", "feedback", `TRAJECTORY CATALOG UPDATE FAILED · ${run.result.trajectory_catalog_error}`));
  }
  const artifacts = artifactLinks(run);
  if (artifacts) next.push(artifacts);
  if (run.events?.length) next.push(eventList(run));
  if (program && selectedProgram()?.id !== program.id) {
    next.push(link(programRoute(program.id), "text-link", "Open this program"));
  }
  if (panel.textContent !== next.map(node => node.textContent).join("")) panel.replaceChildren(...next);

  for (const step of document.querySelectorAll(".steps li")) {
    if (selectedProgram()?.id === run.program && run.state === "running" &&
        step.dataset.phase === (workflowPhase[run.phase] || run.phase)) {
      step.setAttribute("aria-current", "step");
    } else {
      step.removeAttribute("aria-current");
    }
  }
}

function parseCellRoute(hash) {
  if (cellUI?.cellRoute) return cellUI.cellRoute(hash);
  if (hash === "#cell") return { section: "overview" };
  if (hash === "#cell/assets") return { section: "assets" };
  if (hash === "#cell/programs") return { section: "programs" };
  return null;
}

async function ensureCellUI() {
  if (cellUI) return cellUI;
  try {
    cellUI = await import("./cell-registry.js");
    cellLoadFailed = false;
    return cellUI;
  } catch {
    cellLoadFailed = true;
    return null;
  }
}

function renderSidebar() {
  const program = selectedProgram();
  const scan = scanUI?.scanRoute(window.location.hash);
  const cell = parseCellRoute(window.location.hash);
  const inAssets = scan?.kind === "assets" || scan?.kind === "session";
  const inProgramScan = scan?.kind === "program";
  const inCell = Boolean(cell);

  if (assetNavGroup) assetNavGroup.hidden = !scanUI;

  if (inCell) {
    navigation.removeAttribute("aria-current");
    assetNavigation.removeAttribute("aria-current");
    cellNavigation?.setAttribute("aria-current", cell.section === "overview" ? "page" : "location");
  } else if (inAssets) {
    navigation.removeAttribute("aria-current");
    cellNavigation?.removeAttribute("aria-current");
    assetNavigation.setAttribute("aria-current", scan.kind === "assets" && !scan.id ? "page" : "location");
  } else {
    navigation.setAttribute("aria-current", program || inProgramScan ? "location" : "page");
    assetNavigation.removeAttribute("aria-current");
    cellNavigation?.removeAttribute("aria-current");
  }

  programNavToggle.setAttribute("aria-expanded", String(state.nav.programsOpen));
  programSubnav.hidden = !state.nav.programsOpen;
  assetNavToggle.setAttribute("aria-expanded", String(state.nav.assetsOpen));
  assetSubnav.hidden = !state.nav.assetsOpen;
  if (cellNavToggle && cellSubnav) {
    cellNavToggle.setAttribute("aria-expanded", String(state.nav.cellOpen));
    cellSubnav.hidden = !state.nav.cellOpen;
  }
  if (cellInputBadge) {
    cellInputBadge.hidden = state.cellInputCount <= 0;
    cellInputBadge.textContent = String(state.cellInputCount);
    cellInputBadge.title = `${state.cellInputCount} agent(s) need input`;
  }

  const orderedPrograms = groupedPrograms(state.programs).flatMap(group => group.programs);
  const programItems = [];
  for (const item of orderedPrograms) {
    const li = element("li");
    const a = link(programRoute(item.id), "nav-sublink", "");
    a.append(element("span", "nav-sublink-label", item.title));
    const isCurrent = program?.id === item.id || (inProgramScan && item.kind === "object_scan");
    if (isCurrent) a.setAttribute("aria-current", "page");

    let dotClass = "";
    let dotTitle = "";
    const run = visibleRun(item);
    if (run?.program === item.id && run.state === "running") {
      dotClass = "running";
      dotTitle = "Program running";
    } else if (item.kind === "camera_calibration") {
      const valid = item.camera_valid_until && new Date(item.camera_valid_until).getTime() > Date.now();
      dotClass = valid ? "ok" : "warn";
      dotTitle = valid ? "Camera reference valid" : "Calibration required";
    }
    if (dotClass) {
      const dot = element("span", `nav-dot ${dotClass}`);
      dot.title = dotTitle;
      dot.setAttribute("aria-label", dotTitle);
      a.append(dot);
    }
    li.append(a);
    programItems.push(li);
  }
  if (!programItems.length) {
    programItems.push(element("li", "nav-subempty", state.loading ? "Loading…" : "No programs"));
  }
  programSubnav.replaceChildren(...programItems);

  const assetItems = [];
  if (scanUI) {
    if (!state.assetsLoaded) {
      assetItems.push(element("li", "nav-subempty", "Loading assets…"));
    } else if (!state.assets.length) {
      assetItems.push(element("li", "nav-subempty", "No saved assets yet"));
    } else {
      for (const asset of state.assets) {
        const li = element("li");
        const a = link(scanUI.assetUrl(asset), "nav-sublink", "");
        a.append(element("span", "nav-sublink-label", asset.name));
        if (a.hash === window.location.hash) a.setAttribute("aria-current", "page");
        li.append(a);
        assetItems.push(li);
      }
    }
    const newScanItem = element("li");
    newScanItem.append(link("#program/object-scan-v1", "nav-sublink nav-subaction", "+ New object scan"));
    assetItems.push(newScanItem);
  }
  assetSubnav.replaceChildren(...assetItems);

  if (cellSubnav) {
    const cellLinks = [
      ["#cell", "Overview & revisions", cell?.section === "overview"],
      ["#cell/assets", "Asset compatibility", cell?.section === "assets"],
      ["#cell/programs", "Program compatibility", cell?.section === "programs"],
    ];
    const cellItems = cellLinks.map(([href, label, active]) => {
      const li = element("li");
      const a = link(href, "nav-sublink", "");
      a.append(element("span", "nav-sublink-label", label));
      if (active) a.setAttribute("aria-current", "page");
      li.append(a);
      return li;
    });
    cellSubnav.replaceChildren(...cellItems);
  }
}

function updateLibraryBanner() {
  const host = document.querySelector("#library-run-banner");
  if (!host) return;
  const run = state.run;
  if (!run) {
    host.hidden = true;
    host.replaceChildren();
    return;
  }
  const program = state.programs.find(candidate => candidate.id === run.program);
  const mainPart = element("div", "status-banner-main");
  mainPart.append(
    runBadge(run),
    element("strong", "", program?.title || run.program),
  );
  if (run.message) mainPart.append(element("span", "", run.message));
  const next = [mainPart];
  if (program) next.push(link(programRoute(program.id), "text-link", "Open run details →"));
  host.hidden = false;
  host.replaceChildren(...next);
}

function updateActions() {
  const program = selectedProgram();
  for (const node of document.querySelectorAll("[data-reference-program]")) {
    const owner = state.programs.find(item => item.id === node.dataset.referenceProgram);
    if (owner) {
      const updated = cameraReference(owner);
      if (updated.textContent !== node.textContent) node.replaceWith(updated);
    }
  }
  for (const node of document.querySelectorAll("[data-reference-badge]")) {
    const owner = state.programs.find(item => item.id === node.dataset.referenceBadge);
    if (owner) {
      const pill = programCardStatus(owner);
      if (pill) {
        node.className = `card-pill ${pill.tone}`;
        node.textContent = pill.label;
      }
    }
  }
  const blocked = startBlocked(program, "live");
  const confirm = document.querySelector("#confirm-held-drawing");
  const repeatConfirmed = drawingConfirmationKey(program) === state.heldDrawingConfirmation;
  if (confirm) {
    confirm.disabled = !confirmedCartonStart(program, "plan") && blocked;
    confirm.setAttribute("aria-pressed", String(repeatConfirmed));
    confirm.textContent = repeatConfirmed ? "HELD CARTON CONFIRMED" : "Carton is still held";
  }
  const atCurrentHeight = program?.kind === "carton_sync_grasp" && syncCurrentHeightStandoffs.includes(syncStandoff(program));
  const fullGrasp = syncFullGrasp(program);
  const reopen = document.querySelector("#sync-reopen-left");
  if (reopen) {
    reopen.parentElement.hidden = !fullGrasp;
    reopen.checked = fullGrasp && state.syncReopenLeft;
    document.querySelector("#sync-gripper-confirmation").textContent = reopen.checked
      ? " Left front is empty and Left rear still holds the carton."
      : " Both left grippers are empty and Left rear is open.";
  }
  const closeOnReturn = syncCloseAvailable(program) && state.syncCloseOnReturn;
  const currentHeightNote = document.querySelector("#sync-current-height");
  if (currentHeightNote) currentHeightNote.hidden = fullGrasp || !atCurrentHeight || closeOnReturn;
  const closeCarton = document.querySelector("#sync-close-on-return");
  if (closeCarton) {
    closeCarton.parentElement.hidden = !syncCloseAvailable(program);
    closeCarton.checked = Boolean(closeOnReturn);
  }
  const raiseCarton = document.querySelector("#sync-carton-raise");
  if (raiseCarton) {
    const available = syncCartonRaiseAvailable(program);
    raiseCarton.parentElement.hidden = fullGrasp || atCurrentHeight;
    raiseCarton.disabled = !available;
    raiseCarton.checked = available && state.syncCartonRaise;
    document.querySelector("#sync-carton-raise-availability").textContent = available ? "" : " (select 30 mm)";
  }
  for (const button of document.querySelectorAll("[data-mode]")) {
    if (confirmedCartonStart(program, button.dataset.mode)) {
      if (program.kind === "carton_sync_grasp") button.textContent = syncPilotLabel(program, button.dataset.mode);
      button.disabled = false;
      continue;
    }
    const cornerConfirmationNeeded = program.kind === "carton_corner_contact" && button.dataset.mode === "live" && (
      !repeatConfirmed || document.querySelector("#held-carton-confirmed")?.checked !== true ||
      document.querySelector("#corner-gripper-closed")?.checked !== true
    );
    button.disabled = startBlocked(program, button.dataset.mode) || cornerConfirmationNeeded || !program[`${button.dataset.mode}_available`];
  }
  const feedback = document.querySelector("#action-feedback");
  if (feedback) {
    feedback.classList.toggle("pending", Boolean(state.pending) && !state.actionError);
    feedback.textContent = state.actionError || (state.pending ? "Sending start request…" : "");
  }
  updateLibraryBanner();
  renderSidebar();
}

async function loadAssets() {
  if (!scanUI) return;
  try {
    const result = await request("/api/assets");
    state.assets = Array.isArray(result.assets) ? result.assets : [];
  } catch {
    state.assets = [];
  } finally {
    state.assetsLoaded = true;
    renderSidebar();
  }
}

async function loadCellSummary() {
  const loaded = await ensureCellUI();
  if (!loaded) return;
  try {
    const result = await request("/api/cell");
    state.cellInputCount = Number(result.needs_input_count || 0);
    renderSidebar();
  } catch {
    // Cell summary badge is best-effort when browsing other views.
  }
}

function render(syncNav = false) {
  const program = selectedProgram();
  const scan = scanUI?.scanRoute(window.location.hash);
  const cell = parseCellRoute(window.location.hash);
  if (syncNav) {
    if (cell) state.nav.cellOpen = true;
    else if (scan?.kind === "assets" || scan?.kind === "session") state.nav.assetsOpen = true;
    else state.nav.programsOpen = true;
  }
  renderSidebar();
  if (cell) {
    scanUI?.leaveScanView();
    if (cellUI) {
      cellUI.renderCellView(content, cell, request, summary => {
        state.cellInputCount = Number(summary?.needs_input_count || 0);
        renderSidebar();
      });
    } else if (cellLoadFailed) {
      document.title = "Cell Registry · UWA Robot Power";
      const intro = heading("Cell Registry", "", ["#library", "Program library"]);
      const panel = element("section", "panel");
      const msg = element(
        "p",
        "feedback",
        "Cell Registry requires restarting the local library server. Restart UWA Robot Power, then reload this page."
      );
      msg.setAttribute("role", "alert");
      const retry = element("button", "button secondary", "Try again");
      retry.type = "button";
      retry.addEventListener("click", async () => {
        cellLoadFailed = false;
        await ensureCellUI();
        if (parseCellRoute(window.location.hash)) render(false);
      });
      panel.append(msg, retry);
      content.replaceChildren(intro, panel);
    } else {
      document.title = "Cell Registry · UWA Robot Power";
      const intro = heading("Cell Registry", "", ["#library", "Program library"]);
      const msg = element("p", "feedback pending", "Loading Cell Registry…");
      msg.setAttribute("role", "status");
      content.replaceChildren(intro, msg);
      ensureCellUI().then(() => {
        if (parseCellRoute(window.location.hash)) render(false);
      });
    }
    return;
  }
  cellUI?.leaveCellView();
  if (scan) {
    scanUI.renderScanView(content, scan, request, assets => {
      state.assets = Array.isArray(assets) ? assets : [];
      state.assetsLoaded = true;
      renderSidebar();
    });
    return;
  }
  scanUI?.leaveScanView();
  document.title = `${program?.title || "Program library"} · UWA Robot Power`;
  if (program) {
    const intro = heading(program.title, program.description, ["#library", "Program library"]);
    const columns = element("div", "columns");
    const left = element("div", "stack");
    const right = element("div", "stack");
    const figure = cartonMedia(program, true);
    const identity = element("section", "panel program-identity");
    if (figure) identity.append(figure);
    identity.append(details(program));
    left.append(actions(program), workflow(program));
    right.append(identity, statusPanel());
    columns.append(left, right);
    content.replaceChildren(intro, columns);
  } else {
    const intro = heading("Program library", "Select a saved program to review steps, check camera status or start a run.");
    const banner = element("section", "status-banner");
    banner.id = "library-run-banner";
    banner.setAttribute("aria-label", "Latest run status");
    banner.hidden = true;

    const body = element("div", "program-groups");
    if (state.loading) {
      const message = element("p", "", "Loading saved programs…");
      message.setAttribute("role", "status");
      body.append(message);
    } else if (state.catalogError) {
      const message = element("p", "feedback", state.catalogError);
      message.setAttribute("role", "alert");
      const retry = element("button", "button secondary", "Reload library");
      retry.type = "button";
      retry.addEventListener("click", loadCatalog);
      body.append(message, retry);
    } else if (!state.programs.length) {
      body.append(element("p", "", "No saved programs are available."));
    } else {
      for (const group of groupedPrograms(state.programs)) {
        const section = element("section", "program-group");
        const header = element("div", "group-heading");
        header.append(element("h2", "", group.title), element("span", "", `${group.programs.length} programs`));
        const grid = element("div", "program-grid");
        grid.append(...group.programs.map(programCard));
        section.append(header, grid);
        body.append(section);
      }
    }
    content.replaceChildren(intro, banner, body);
  }
  updateActions();
  updateStatus();
}

async function poll() {
  clearTimeout(state.timer);
  if (state.polling) return;
  const runs = [["run", "connectionError"], ["syncRun", "syncConnectionError"]]
    .filter(([slot]) => state[slot]?.state === "running");
  if (!runs.length) return;
  state.polling = true;
  let refreshCatalog = false;
  await Promise.all(runs.map(async ([slot, errorField]) => {
    const run = state[slot];
    try {
      const next = normalizeRun(await request(`/api/runs/${encodeURIComponent(run.id)}`));
      if (state[slot]?.id !== run.id) return;
      state[slot] = next;
      state[errorField] = "";
      if (next.state !== "running" && (run.mode === "calibrate" || (run.mode === "live" &&
        ["carton-turn-draw-v1", "carton-corners-v1", "carton-sync-grasp-v1"].includes(run.program)))) {
        refreshCatalog = true;
      }
    } catch (error) {
      if (state[slot]?.id === run.id) state[errorField] = `Run status unavailable. Retrying. ${error.message}`;
    }
  }));
  state.polling = false;
  if (refreshCatalog) {
    await loadCatalog({ preserveRuns: true });
    return;
  }
  updateActions();
  updateStatus();
  if (state.run?.state === "running" || state.syncRun?.state === "running") state.timer = setTimeout(poll, 1250);
}

function probeWithdrawalInput(caption = "Withdrawal speed (mm/s)") {
  const label = homeInput("withdrawal_speed_mm_s", caption);
  const input = label.querySelector("input");
  input.type = "number";
  input.step = "any";
  input.min = "0";
  input.placeholder = "Twice approach speed";
  return label;
}

async function start(program, mode, cornerOptions) {
  const heldStart = confirmedCartonStart(program, mode);
  const cornerStart = program.kind === "carton_corner_contact" && mode !== "demo";
  const synchronizedPilot = program.kind === "carton_sync_grasp" && ["plan", "live"].includes(mode);
  if (startBlocked(program, mode) || (!heldStart && !program[`${mode}_available`])) {
    if (heldStart) {
      state.actionError = "Wait for the current program run to finish.";
      updateActions();
    }
    return;
  }
  state.actionError = "";
  state.pending = mode;
  updateActions();
  try {
    const payload = { program: program.execution_program || program.id, mode };
    if (program.kind === "return_to_home" && mode !== "demo") payload.options = homeOptions();
    if (program.kind === "directional_probe") {
      const fields = [...document.querySelectorAll("#probe-options input")]
        .filter(input => input.name !== "withdrawal_speed_mm_s" || input.value !== "" || input.validity.badInput);
      const speed = fields.find(input => input.name === "speed_mm_s");
      if (speed?.validity.rangeOverflow) throw new Error(`Choose an approach speed at or below ${speed.max} mm/s.`);
      if (fields.some(input => !input.checkValidity() || input.valueAsNumber <= 0)) {
        throw new Error("Enter positive probe settings and a whole number of contacts.");
      }
      payload.options = Object.fromEntries(fields.map(input => [input.name, input.valueAsNumber]));
    }
    if (heldStart || cornerStart) {
      if (mode === "live") {
        if (state.heldDrawingConfirmation !== drawingConfirmationKey(program)) {
          throw new Error("Confirm the current carton grip above.");
        }
        const confirmed = document.querySelector("#held-carton-confirmed")?.checked === true;
        if (!confirmed) {
          throw new Error(synchronizedPilot ? "Confirm the current left-gripper state above."
            : "Confirm that both left grippers are empty above.");
        }
        payload.options = { held_carton_confirmed: true, left_grippers_empty: true };
        if (synchronizedPilot) payload.options.left_rear_open = true;
        if (cornerStart) {
          if (document.querySelector("#corner-gripper-closed")?.checked !== true) {
            throw new Error("Confirm that the left-rear gripper is closed and empty.");
          }
          payload.options.worker_gripper_closed = true;
          Object.assign(payload.options, cornerOptions);
          const withdrawal = document.querySelector('input[name="withdrawal_speed_mm_s"]');
          if (cornerOptions?.facing_shift_mm !== undefined && withdrawal && (withdrawal.value !== "" || withdrawal.validity.badInput)) {
            if (!withdrawal.checkValidity() || !(withdrawal.valueAsNumber > 0)) {
              throw new Error("Enter a positive withdrawal speed in mm/s.");
            }
            payload.options.withdrawal_speed_mm_s = withdrawal.valueAsNumber;
          }
        }
      } else {
        payload.options = {};
      }
      if (program.held_drawing_run && (!synchronizedPilot || mode === "live")) {
        payload.options.held_drawing_run = program.held_drawing_run;
      }
      if (synchronizedPilot && program.pilot_standoffs_mm) {
        const fullGrasp = syncFullGrasp(program);
        payload.options.pilot_standoff_mm = fullGrasp ? 30 : syncStandoff(program);
        if (fullGrasp) {
          payload.options.full_grasp = true;
          if (state.syncReopenLeft) {
            payload.options.reopen_left_first = true;
            if (mode === "live") Object.assign(payload.options, { left_grippers_empty: false, left_rear_open: false });
          }
        }
        if (syncCartonRaiseAvailable(program) && state.syncCartonRaise) payload.options.raise_carton = true;
        if (syncCloseAvailable(program) && state.syncCloseOnReturn) payload.options.close_on_return = true;
      }
    }
    const run = normalizeRun(await request("/api/runs", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    }));
    if (backgroundPlanning(program, mode) && state.run?.program !== program.id && state.run?.state === "running") {
      state.syncRun = run;
      state.syncConnectionError = "";
    } else {
      state.run = run;
      state.connectionError = "";
      if (state.syncRun?.program === program.id) state.syncRun = null;
    }
    updateStatus();
    poll();
  } catch (error) {
    state.actionError = `Start failed. ${error.message}`;
  } finally {
    state.pending = "";
    updateActions();
  }
}

async function loadCatalog({ preserveRuns = false } = {}) {
  state.loading = true;
  state.catalogError = "";
  render();
  try {
    const catalog = await request("/api/catalog");
    if (catalog.programs.some(program => program.kind === "object_scan")) {
      scanUI ??= await import("./object-scan.js");
    }
    state.programs = programsFromCatalog(catalog.programs);
    if (!preserveRuns) {
      const latest = normalizeRun(catalog.active_run);
      const concurrentLive = normalizeRun(catalog.concurrent_live_run);
      state.run = concurrentLive ?? latest;
      state.syncRun = concurrentLive ? latest : null;
    }
  } catch (error) {
    state.catalogError = `Could not load the library. ${error.message}`;
  } finally {
    state.loading = false;
    render(true);
    if (scanUI && !state.assetsLoaded) loadAssets();
    loadCellSummary();
    poll();
  }
}

programNavToggle.addEventListener("click", () => {
  state.nav.programsOpen = !state.nav.programsOpen;
  renderSidebar();
});

assetNavToggle.addEventListener("click", () => {
  state.nav.assetsOpen = !state.nav.assetsOpen;
  if (state.nav.assetsOpen && scanUI && !state.assetsLoaded) loadAssets();
  renderSidebar();
});

cellNavToggle?.addEventListener("click", () => {
  state.nav.cellOpen = !state.nav.cellOpen;
  renderSidebar();
});

cellNavigation?.addEventListener("click", event => {
  const onCellRoot = window.location.hash === "#cell";
  if (onCellRoot) {
    event.preventDefault();
    state.nav.cellOpen = !state.nav.cellOpen;
    renderSidebar();
  } else {
    state.nav.cellOpen = true;
  }
});

navigation.addEventListener("click", event => {
  const onLibraryRoot = !window.location.hash || window.location.hash === "#library";
  if (onLibraryRoot) {
    event.preventDefault();
    state.nav.programsOpen = !state.nav.programsOpen;
    renderSidebar();
  } else {
    state.nav.programsOpen = true;
  }
});

assetNavigation.addEventListener("click", event => {
  const onAssetsRoot = window.location.hash === "#assets";
  if (onAssetsRoot) {
    event.preventDefault();
    state.nav.assetsOpen = !state.nav.assetsOpen;
    if (state.nav.assetsOpen && scanUI && !state.assetsLoaded) loadAssets();
    renderSidebar();
  } else {
    state.nav.assetsOpen = true;
    if (scanUI && !state.assetsLoaded) loadAssets();
  }
});

document.querySelector(".skip-link").addEventListener("click", event => {
  event.preventDefault();
  main.focus();
});
window.addEventListener("hashchange", () => {
  state.actionError = "";
  render(true);
  main.focus();
});
loadCatalog();
