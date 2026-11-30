const content = document.querySelector("#content");
const main = document.querySelector("main");
const navigation = document.querySelector("#program-navigation");
const assetNavigation = document.querySelector("#asset-navigation");
let scanUI;
const cameraProgramId = "oak4-camera-calibration-v1";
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
  programs: [], catalogError: "", loading: true, run: null, pending: "", actionError: "",
  connectionError: "", timer: null,
};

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

function heading(title, description) {
  const header = element("header", "page-heading");
  header.append(element("h1", "", title));
  if (description) header.append(element("p", "", description));
  return header;
}

function cartonImage(program) {
  if (program.id !== "carton-supported-v1") return null;
  const figure = element("figure", "program-image");
  const image = element("img");
  image.src = "/assets/carton.png";
  image.alt = "Avocado carton on the worktable in the UWA cell model";
  image.width = 912;
  image.height = 808;
  figure.append(image, element("figcaption", "", "Cell model"));
  return figure;
}

function details(program) {
  const list = element("dl", "facts");
  const facts = program.kind === "camera_calibration"
    ? [["Device", program.device], ["Reference", program.object], ["Validity", "12 hours from capture"], ["Operation", "Camera only"]]
    : program.kind === "multi_camera_capture"
    ? [["Cameras", program.device], ["Board", program.object], ["Motion", "Four arms in sequence · 0.09 rad/s"], ["Result", "Calibration images and robot states"]]
    : program.kind === "object_scan"
    ? [["Cameras", "OAK4 · OAK Pro · Wrist cameras"], ["Result", "Scan session and asset draft"]]
    : [["Workpiece", program.object], ["Arms", program.arms.join(" · ")]];
  for (const [term, value] of facts) {
    const item = element("div");
    item.append(element("dt", "", term), element("dd", "", value));
    list.append(item);
  }
  return list;
}

function programCard(program) {
  const card = element("article", "program-card");
  const figure = cartonImage(program);
  if (figure) card.append(figure);
  else card.classList.add("text-only");
  const copy = element("div", "program-copy");
  copy.append(element("h2", "", program.title), element("p", "", program.description), details(program));
  if (program.kind === "camera_calibration") copy.append(cameraReference(program));
  copy.append(link(programRoute(program.id), "button primary", "Open program"));
  card.append(copy);
  return card;
}

function cameraReference(program) {
  const running = state.run?.mode === "calibrate" && state.run.state === "running";
  const valid = !running && program.camera_valid_until && new Date(program.camera_valid_until).getTime() > Date.now();
  const text = running ? "CALIBRATION RUNNING · The previous reference is revoked."
    : valid ? `REFERENCE VALID · Until ${expiryDate.format(new Date(program.camera_valid_until))} AWST`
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
  const activeRun = state.run?.program === program.id ? state.run : null;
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

function startButton(program, mode, label, style) {
  const button = element("button", `button ${style}`, label);
  button.type = "button";
  button.dataset.mode = mode;
  button.disabled = !program[`${mode}_available`];
  button.addEventListener("click", () => start(program, mode));
  return button;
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
  section.append(element("h2", "", "Run program"));
  const cameraOnly = program.kind === "camera_calibration";
  const multiCamera = program.kind === "multi_camera_capture";
  const pen = program.kind === "pen_grasp";
  const home = program.kind === "return_to_home";
  if (home) {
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
    section.append(element("p", "", "Keep the right table board fully visible and the camera still. The saved reference is shared with other programs for 12 hours from capture."));
  } else if (program.live_available) {
    section.append(element("p", "", "Start with all four arms idle and unloaded. Start program requests any missing arm holds before planning. With Confident trust, a previously reviewed matching approach can proceed automatically. Inspect the current open-entry image in UWA Robot Power before closing."));
  } else if (program.live_blocker) {
    section.append(element("p", "", program.live_blocker));
  }
  if (program.calibrate_available) {
    section.append(cameraReference(program), element("p", "", "Recalibrate after moving the camera or the table board."));
    if (program.secondary_camera) {
      section.append(element("p", "camera-reference", program.secondary_camera.status === "valid"
        ? `OAK PRO REFERENCE VALID · Until ${expiryDate.format(new Date(program.secondary_camera.valid_until))} AWST`
        : `OAK PRO UNAVAILABLE · ${program.secondary_camera.reason}`));
    }
  } else if (cameraOnly && program.live_blocker) {
    section.append(element("p", "feedback", program.live_blocker));
  }
  const demoText = "The offline demo uses saved inputs. It plans motion without connecting to the cell.";
  if (program.demo_available) section.append(element("p", "", demoText));
  const buttons = element("div", "run-buttons");
  if (home) {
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

function runState(run) {
  const waiting = run.mode === "live" && run.state === "running" &&
    ["motion_review", "contact_review"].includes(run.phase);
  const label = waiting ? "REVIEW REQUIRED" :
    ({ running: "RUNNING", succeeded: "COMPLETE", failed: "FAILED" }[run.state] || "UNKNOWN");
  const mode = { live: "CELL", demo: "OFFLINE DEMO", drawing_demo: "OFFLINE DRAWING", calibrate: "OAK4 CALIBRATION",
    setup: "CAPTURE SETUP", gui: "CAPTURE GUI", inspect: "CAMERA INSPECTION", plan: "PLANNING ONLY" }[run.mode];
  return `${mode} · ${label}`;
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

function summarizeResult(result) {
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
  if (result.weighing) {
    const w = result.weighing;
    rows.push(["Estimated mass", Number.isFinite(w.mass_kg) ? `${w.mass_kg.toFixed(2)} kg (estimate)` : "UNAVAILABLE"]);
    rows.push(["Load observation", w.assessment]);
    for (const [arm, value] of Object.entries(w.arms || {})) {
      const fraction = Number.isFinite(value.load_fraction) ? ` · ${(100 * value.load_fraction).toFixed(0)}% of total` : "";
      rows.push([arm.replaceAll("_", " "), `${value.load_n.toFixed(2)} N additional vertical load${fraction}`]);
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
  list.setAttribute("aria-label", "Saved camera previews");
  for (const [key, label] of [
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
  const run = state.run;
  const title = element("h2", "", "Run status");
  if (!run) {
    panel.replaceChildren(title, element("p", "", "No program has been started."));
    return;
  }
  const program = state.programs.find(candidate => candidate.id === run.program);
  const badge = element("strong", `status ${run.state}`, runState(run));
  const summary = element("div", "run-summary");
  summary.setAttribute("role", "status");
  summary.append(badge, element("h3", "", program?.title || run.program));
  if (run.message) summary.append(element("p", "", run.message));
  if (state.connectionError) summary.append(element("p", "feedback", state.connectionError));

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
  const evidence = run.result && summarizeResult(run.result);
  if (evidence) next.push(evidence);
  if (run.trajectory_reuse) next.push(trajectoryReuse(run.trajectory_reuse));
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

function updateActions() {
  const program = selectedProgram();
  for (const node of document.querySelectorAll("[data-reference-program]")) {
    const owner = state.programs.find(item => item.id === node.dataset.referenceProgram);
    if (owner) {
      const updated = cameraReference(owner);
      if (updated.textContent !== node.textContent) node.replaceWith(updated);
    }
  }
  const blocked = Boolean(state.pending) || state.run?.state === "running";
  for (const button of document.querySelectorAll("[data-mode]")) {
    button.disabled = blocked || !program[`${button.dataset.mode}_available`];
  }
  const feedback = document.querySelector("#action-feedback");
  if (feedback) {
    feedback.classList.toggle("pending", Boolean(state.pending) && !state.actionError);
    feedback.textContent = state.actionError || (state.pending ? "Sending start request…" : "");
  }
}

function render() {
  const program = selectedProgram();
  const scan = scanUI?.scanRoute(window.location.hash);
  assetNavigation.hidden = !scanUI;
  if (scan?.kind === "assets") {
    navigation.removeAttribute("aria-current");
    assetNavigation.setAttribute("aria-current", "page");
  } else {
    navigation.setAttribute("aria-current", program || scan ? "location" : "page");
    assetNavigation.removeAttribute("aria-current");
  }
  if (scan) {
    scanUI.renderScanView(content, scan, request);
    return;
  }
  scanUI?.leaveScanView();
  document.title = `${program?.title || "Program library"} · UWA Robot Power`;
  if (program) {
    const intro = heading(program.title, program.description);
    intro.prepend(link("#library", "text-link back-link", "Program library"));
    const columns = element("div", "columns");
    const left = element("div", "stack");
    const right = element("div", "stack");
    const figure = cartonImage(program);
    const identity = element("section", "panel program-identity");
    if (figure) identity.append(figure);
    identity.append(details(program));
    left.append(actions(program), workflow(program));
    right.append(identity, statusPanel());
    columns.append(left, right);
    content.replaceChildren(intro, columns);
  } else {
    const intro = heading("Program library", "Open a saved program to review its steps or start a run.");
    const cards = element("div", "program-list");
    if (state.loading) {
      const message = element("p", "", "Loading saved programs…");
      message.setAttribute("role", "status");
      cards.append(message);
    } else if (state.catalogError) {
      const message = element("p", "feedback", state.catalogError);
      message.setAttribute("role", "alert");
      const retry = element("button", "button secondary", "Reload library");
      retry.type = "button";
      retry.addEventListener("click", loadCatalog);
      cards.append(message, retry);
    } else if (!state.programs.length) {
      cards.append(element("p", "", "No saved programs are available."));
    } else {
      cards.append(...state.programs.map(programCard));
    }
    content.replaceChildren(intro, cards);
    if (state.run) content.append(statusPanel());
    if (scanUI) content.append(scanUI.renderAssetLink());
  }
  updateActions();
  updateStatus();
}

async function poll() {
  clearTimeout(state.timer);
  const run = state.run;
  if (!run || run.state !== "running") return;
  try {
    state.run = normalizeRun(await request(`/api/runs/${encodeURIComponent(run.id)}`));
    state.connectionError = "";
  } catch (error) {
    state.connectionError = `Run status unavailable. Retrying. ${error.message}`;
  }
  updateActions();
  updateStatus();
  if (state.run?.state === "running") state.timer = setTimeout(poll, 1250);
  else if (run.mode === "calibrate") await loadCatalog();
}

async function start(program, mode) {
  if (state.pending || state.run?.state === "running" || !program[`${mode}_available`]) return;
  state.actionError = "";
  state.pending = mode;
  updateActions();
  try {
    const payload = { program: program.execution_program || program.id, mode };
    if (program.kind === "return_to_home" && mode !== "demo") payload.options = homeOptions();
    state.run = normalizeRun(await request("/api/runs", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    }));
    state.connectionError = "";
    updateStatus();
    poll();
  } catch (error) {
    state.actionError = `Start failed. ${error.message}`;
  } finally {
    state.pending = "";
    updateActions();
  }
}

async function loadCatalog() {
  state.loading = true;
  state.catalogError = "";
  render();
  try {
    const catalog = await request("/api/catalog");
    if (catalog.programs.some(program => program.kind === "object_scan")) {
      scanUI ??= await import("./object-scan.js");
    }
    state.programs = programsFromCatalog(catalog.programs);
    state.run = normalizeRun(catalog.active_run);
  } catch (error) {
    state.catalogError = `Could not load the library. ${error.message}`;
  } finally {
    state.loading = false;
    render();
    poll();
  }
}

document.querySelector(".skip-link").addEventListener("click", event => {
  event.preventDefault();
  main.focus();
});
window.addEventListener("hashchange", () => {
  state.actionError = "";
  render();
  main.focus();
});
let lastExpiryRefresh = 0;
setInterval(() => {
  if (!state.loading && Date.now() - lastExpiryRefresh > 30000 && state.programs.some(program => program.camera_valid_until &&
      new Date(program.camera_valid_until).getTime() <= Date.now())) {
    lastExpiryRefresh = Date.now();
    loadCatalog();
  }
}, 1000);
loadCatalog();
