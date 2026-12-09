import { textureEditor } from "./scan-textures.js";

const programUrl = "#program/object-scan-v1";
const cameraNames = {
  oak4: "OAK4",
  oak_pro: "OAK Pro",
  wrist_left_front: "Left front wrist",
  wrist_left_rear: "Left rear wrist",
  wrist_right_front: "Right front wrist",
  wrist_right_rear: "Right rear wrist",
};
const pending = {
  capturing: "Capturing a new view",
  analyzing: "Gemini is reviewing the selected images",
  assessing: "Gemini is assessing coverage",
  publishing: "Saving the asset draft",
  reconstructing: "Running 3D reconstruction",
};
const dateFormat = new Intl.DateTimeFormat("en-AU", {
  dateStyle: "medium", timeStyle: "short", timeZone: "Australia/Perth",
});
const faceNames = {
  "+x": "+X end", "-x": "−X end", "+y": "+Y side", "-y": "−Y side",
  "+z": "+Z face", "-z": "−Z face",
};
const probingRoles = { target: "Object being probed", probe: "Object used as a probe" };
const probingSuitability = {
  suitable: "Suitable", limited: "Limited suitability", unsuitable: "Unsuitable", unknown: "Suitability unknown",
};
const probingAssessment = {
  measured: "Measured", operator: "Operator assessment", estimated: "Estimated", unknown: "Assessment unknown",
};
const probingLimits = [
  ["approach_speed_mm_s", "Maximum approach speed", "mm/s"],
  ["peak_force_n", "Maximum peak force", "N"],
  ["trigger_force_n", "Maximum trigger force", "N"],
];
const probingNumber = new Intl.NumberFormat("en-AU", { maximumFractionDigits: 3 });
let activeView;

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

function button(label, style, action) {
  const node = el("button", `button ${style}`, label);
  node.type = "button";
  if (action) node.addEventListener("click", action);
  return node;
}

function panel(title, ...children) {
  const section = el("section", "panel scan-panel");
  section.append(el("h2", "", title), ...children);
  return section;
}

function heading(title, caption, back, actions = []) {
  const header = el("header", "page-heading");
  const copy = el("div", "page-heading-copy");
  if (back) copy.append(link(back[0], "text-link back-link", `← ${back[1]}`));
  copy.append(el("h1", "", title));
  if (caption) copy.append(el("p", "", caption));
  header.append(copy);
  if (actions.length) {
    const bar = el("div", "page-heading-actions");
    bar.append(...actions);
    header.append(bar);
  }
  return header;
}

function feedback(text = "", error = false) {
  const node = el("p", `feedback${error ? "" : " pending"}`, text);
  node.setAttribute("role", error ? "alert" : "status");
  return node;
}

function dateLabel(value) {
  const date = new Date(value);
  return value && !Number.isNaN(date.getTime()) ? `${dateFormat.format(date)} AWST` : "";
}

function smallList(items, className = "scan-list") {
  const list = el("ul", className);
  for (const item of items) list.append(el("li", "", item));
  return list;
}

function field(caption, input, description) {
  const node = el("label", "scan-field");
  node.append(el("span", "", caption), input);
  if (description) node.append(el("small", "", description));
  return node;
}

function options(entries) {
  const node = el("select");
  for (const [value, text] of entries) {
    const option = el("option", "", text);
    option.value = value;
    node.append(option);
  }
  return node;
}

function cameraSelection(selected, title) {
  const group = el("fieldset", "scan-cameras");
  group.append(el("legend", "", title));
  for (const [id, name] of Object.entries(cameraNames)) {
    const label = el("label", "scan-choice");
    const input = el("input");
    input.type = "checkbox";
    input.value = id;
    input.name = "camera";
    input.checked = selected.includes(id);
    label.append(input, el("span", "", name));
    group.append(label);
  }
  return group;
}

function selectedCameras(group) {
  const cameras = [...group.querySelectorAll(":checked")].map(input => input.value);
  if (!cameras.length) throw new Error("Select at least one camera.");
  return cameras;
}

function bindAction(view, container, message, action) {
  const notice = feedback();
  container.append(notice);
  return async () => {
    if (view.busy || activeView !== view) return;
    view.busy = true;
    const buttons = [...view.root.querySelectorAll("button:not(:disabled)")];
    for (const control of buttons) control.disabled = true;
    notice.setAttribute("role", "status");
    notice.classList.add("pending");
    notice.textContent = message;
    try {
      await action();
    } catch (error) {
      notice.setAttribute("role", "alert");
      notice.classList.remove("pending");
      notice.textContent = error.message;
    } finally {
      view.busy = false;
      for (const control of buttons) control.disabled = false;
    }
  };
}

function submit(form, label, style = "primary") {
  const node = button(label, style);
  node.type = "submit";
  form.append(node);
}

function post(view, suffix, payload) {
  const base = view.scan ? `/api/scans/${view.scan.id}` : "/api/scans";
  return view.request(`${base}${suffix}`, {
    method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(payload),
  });
}

function scanUrl(id) {
  return `#scan/${encodeURIComponent(id)}`;
}

export function assetUrl(asset) {
  return asset.status === "draft" ? scanUrl(asset.scan_id || asset.id) : `#assets/${encodeURIComponent(asset.id)}`;
}

function newScanForm(view) {
  const form = el("form", "scan-form");
  const name = el("input");
  name.required = true;
  name.maxLength = 100;
  name.placeholder = "Wooden beam";
  const description = el("textarea");
  description.required = true;
  description.maxLength = 2000;
  description.rows = 3;
  description.placeholder = "Rectangular timber on the right table, pale wood with a dark knot at one end.";
  const count = options([["", "Ask Gemini to discuss"], ["1", "One arm"], ["2", "Two arms"],
    ["3", "Three arms"], ["4", "Four arms"]]);
  const shape = options([["other", "Other or unknown"], ["box", "Rectangular solid (cuboid)"]]);
  const dimensions = el("fieldset", "scan-dimensions");
  dimensions.hidden = true;
  dimensions.append(el("legend", "", "Measured outer dimensions (optional)"));
  const measurements = [["X length", "mm"], ["Y width", "mm"], ["Z height", "mm"]].map(([axis, unit]) => {
    const input = el("input");
    input.type = "number";
    input.min = "1";
    input.max = "5000";
    input.step = "any";
    dimensions.append(field(`${axis} (${unit})`, input));
    return input;
  });
  shape.addEventListener("change", () => { dimensions.hidden = shape.value !== "box"; });
  const cameras = cameraSelection(["oak4"], "Default cameras");
  form.append(field("Object name", name), field("Object description", description), cameras,
    field("How many robots should hold it?", count), field("Object shape", shape), dimensions);
  submit(form, "Create scan session");
  const action = bindAction(view, form, "Creating scan session…", async () => {
    const data = { name: name.value.trim(), description: description.value.trim(),
      camera_ids: selectedCameras(cameras), robot_count: count.value ? Number(count.value) : null, shape: shape.value };
    if (!data.name || !data.description) throw new Error("Enter an object name and description.");
    if (shape.value === "box" && measurements.some(input => input.value)) {
      if (measurements.some(input => !input.value || !(input.valueAsNumber > 0))) {
        throw new Error("Enter all three measured dimensions or leave them empty.");
      }
      data.dimensions_mm = measurements.map(input => input.valueAsNumber);
    }
    const result = await post(view, "", data);
    if (activeView === view) window.location.hash = scanUrl(result.id);
  });
  form.addEventListener("submit", event => { event.preventDefault(); action(); });
  return form;
}

function statusLabel(scan) {
  if (pending[scan.status]) return pending[scan.status];
  if (scan.error) return "Action failed";
  if (scan.asset) return "Asset draft available";
  if (scan.coverage) return "Coverage assessed";
  if (scan.proposal && scan.approval?.revision === scan.proposal.revision) return "Scan sequence approved";
  if (scan.proposal) return "Scan proposal ready for review";
  if (scan.captures?.length) return "Views captured";
  return "Ready to capture the first view";
}

function renderPrograms(view, scans) {
  const columns = el("div", "columns scan-columns");
  const sessions = panel("Scan sessions");
  if (!scans.length) sessions.append(el("p", "", "Saved sessions will appear here."));
  else {
    const list = el("ul", "scan-records");
    for (const scan of scans) {
      const item = el("li");
      item.append(link(scanUrl(scan.id), "text-link", scan.name),
        el("p", "", [statusLabel(scan), dateLabel(scan.updated_at)].filter(Boolean).join(" · ")));
      list.append(item);
    }
    sessions.append(list);
  }
  columns.append(panel("Start a scan", newScanForm(view)), sessions);
  view.root.replaceChildren(heading("Object scan",
    "Capture an object, review Gemini's scan proposal, and save the views and model draft to the Asset library.",
    ["#library", "Program library"]), columns);
}

function safeFileUrl(value) {
  return typeof value === "string" && value.startsWith("/api/") ? value : null;
}

function capturePhoto(file) {
  const figure = el("figure", "scan-photo");
  const caption = cameraNames[file.camera] || file.camera;
  const original = safeFileUrl(file.url);
  const preview = safeFileUrl(file.preview);
  if (file.error) figure.append(feedback(file.error, true));
  if (preview || original) {
    const photo = el("img");
    photo.alt = `${caption} capture`;
    photo.loading = "lazy";
    photo.src = preview || original;
    if (original) {
      const full = link(original, "", "");
      full.target = "_blank";
      full.rel = "noopener";
      full.append(photo);
      figure.append(full);
    } else figure.append(photo);
  }
  figure.append(el("figcaption", "", caption));
  return figure;
}

function scanAction(view, suffix, data) {
  return async () => {
    const result = await post(view, suffix, data());
    if (activeView === view) showSession(view, result);
  };
}

function captureSection(view, scan) {
  const form = el("form", "scan-form");
  const label = el("input");
  label.required = true;
  label.maxLength = 180;
  label.value = scan.captures.length ? "" : "Initial table view";
  label.placeholder = "Beam on its long side, grip marks visible";
  const notes = el("textarea");
  notes.maxLength = 1000;
  notes.rows = 2;
  notes.placeholder = "Rolled onto the broad side. The end facing OAK4 was previously under a gripper.";
  const oak4Mode = options([
    ["standard", "Fast 48 MP standard (~0.7 s warm / ~2.5 s PNG)"],
    ["rgbd_hq", "Aligned RGB-D HQ (~11.5 s)"],
    ["hdr_hq", "48 MP HDR HQ (~22 s)"],
  ]);
  const poseGroup = options([
    ["pose_a", "Pose A (initial placement)"],
    ["pose_b", "Pose B (flipped / second placement)"],
  ]);
  const warmWrap = el("div", "run-buttons");
  const warmActive = Boolean(scan.camera_session?.active);
  const useWarmInput = el("input");
  useWarmInput.type = "checkbox";
  useWarmInput.checked = warmActive;
  const useWarmLabel = el("label", "scan-choice");
  useWarmLabel.append(useWarmInput, el("span", "", "Use warm 6-camera session"));
  const openWarmBtn = button(warmActive ? "6-camera session active" : "Warm 6-camera session", "secondary");
  openWarmBtn.disabled = warmActive;
  const releaseWarmBtn = button("Release cameras", "secondary");
  releaseWarmBtn.disabled = !warmActive;
  openWarmBtn.addEventListener("click", bindAction(view, warmWrap, "Opening warm 6-camera streams…",
    scanAction(view, "/camera_session", () => ({ action: "open" }))));
  releaseWarmBtn.addEventListener("click", bindAction(view, warmWrap, "Releasing cameras…",
    scanAction(view, "/camera_session", () => ({ action: "release" }))));
  warmWrap.append(openWarmBtn, releaseWarmBtn);

  const cameras = cameraSelection(scan.camera_ids, "Cameras for this view");
  form.append(
    el("p", "", "Keep the object and arms still until capture finishes. Cameras trigger in parallel; wrists capture native 2592×1944 HD with VGA fallback."),
    warmWrap, useWarmLabel,
    field("View label", label),
    field("OAK4 mode", oak4Mode),
    field("Object placement group", poseGroup),
    field("Support, occlusion or repositioning notes (optional)", notes),
    cameras,
  );
  submit(form, "Capture view");
  const action = bindAction(view, form, "Starting parallel camera capture…", scanAction(view, "/capture", () => {
    if (!label.value.trim()) throw new Error("Enter a view label.");
    return {
      label: label.value.trim(),
      camera_ids: selectedCameras(cameras),
      oak4_mode: oak4Mode.value,
      pose_group: poseGroup.value,
      wrist_native: true,
      use_warm_session: useWarmInput.checked,
      ...(notes.value.trim() ? { notes: notes.value.trim() } : {}),
    };
  }));
  form.addEventListener("submit", event => { event.preventDefault(); action(); });
  const section = panel("Capture views", form);
  for (const capture of [...scan.captures].reverse()) {
    const group = el("article", "scan-capture");
    const images = el("div", "scan-photos");
    images.append(...(capture.files || []).map(capturePhoto));
    const groupTag = capture.pose_group ? ` · ${capture.pose_group}` : "";
    group.append(el("h3", "", capture.label), el("p", "", `${dateLabel(capture.at)}${groupTag}`));
    if (capture.notes) group.append(el("p", "", capture.notes));
    group.append(images);
    section.append(group);
  }
  return section;
}

function observationOverlay(observation, file) {
  const source = safeFileUrl(file?.preview);
  if (!source || !observation.box_2d) return null;
  const figure = el("figure", "scan-observation");
  const canvas = el("canvas");
  const context = canvas.getContext("2d");
  if (!context) return null;
  figure.hidden = true;
  canvas.setAttribute("role", "img");
  canvas.setAttribute("aria-label", "Image with Gemini's object box, visible axis and numbered grasp candidates");
  figure.append(canvas, el("figcaption", "", "Gemini image estimates · native camera orientation"));
  const image = new Image();
  image.addEventListener("load", () => {
    const scale = Math.min(1, 780 / image.naturalWidth, 600 / image.naturalHeight);
    const width = canvas.width = Math.max(1, Math.round(image.naturalWidth * scale));
    const height = canvas.height = Math.max(1, Math.round(image.naturalHeight * scale));
    context.drawImage(image, 0, 0, width, height);
    const pixel = ([y, x]) => [x / 1000 * width, y / 1000 * height];
    const [top, left, bottom, right] = observation.box_2d;
    const [x1, y1] = pixel([top, left]);
    const [x2, y2] = pixel([bottom, right]);
    context.beginPath();
    context.rect(x1, y1, x2 - x1, y2 - y1);
    if (observation.axis_2d) {
      context.moveTo(...pixel(observation.axis_2d[0]));
      context.lineTo(...pixel(observation.axis_2d[1]));
    }
    context.lineWidth = 6;
    context.strokeStyle = "#17232c";
    context.stroke();
    context.lineWidth = 3;
    context.strokeStyle = "#99f8e6";
    context.stroke();
    for (const [index, point] of (observation.grasp_points || []).entries()) {
      const [x, y] = pixel(point.point_2d);
      context.beginPath();
      context.arc(x, y, 13, 0, 2 * Math.PI);
      context.fillStyle = "#ffdd4a";
      context.fill();
      context.strokeStyle = "#17232c";
      context.stroke();
      context.fillStyle = "#17232c";
      context.font = "bold 16px sans-serif";
      context.textAlign = "center";
      context.textBaseline = "middle";
      context.fillText(String(index + 1), x, y);
    }
    figure.hidden = false;
  });
  image.src = source;
  return figure;
}

function addObservations(section, analysis, source) {
  if (!analysis) return;
  const names = { found: "Object found", uncertain: "Object detection uncertain", absent: "Object not found" };
  section.append(el("h3", "", names[analysis.status] || "Object observations"));
  for (const observation of analysis.observations || []) {
    const detail = el("div", "scan-detail");
    detail.append(el("strong", "", cameraNames[observation.camera] || observation.camera));
    if (observation.reason) detail.append(el("p", "", observation.reason));
    const overlay = observationOverlay(observation, source?.files?.find(file => file.camera === observation.camera));
    if (overlay) detail.append(overlay);
    if (observation.grasp_points?.length) {
      detail.append(smallList(observation.grasp_points.map((point, index) =>
        `Grasp candidate ${index + 1} · ${point.reason}`)));
    }
    section.append(detail);
  }
  for (const geometry of analysis.geometry || []) {
    const name = cameraNames[geometry.camera] || geometry.camera;
    if (geometry.obb?.size_m?.length === 3) {
      const size = geometry.obb.size_m.map(value => Math.round(value * 1000)).join(" × ");
      section.append(el("p", "", `${name} RGB-D bounding box estimate · ${size} mm · Frame ${geometry.obb.frame}`));
    } else if (geometry.reason) section.append(el("p", "", `${name} geometry · ${geometry.reason}`));
  }
}

function proposalSection(view, scan) {
  const section = panel("Identification and scan proposal");
  const source = scan.captures.find(capture => capture.id === scan.proposal?.source_capture_id);
  if (source) section.append(el("p", "", `Source view · ${source.label}`));
  addObservations(section, scan.analysis, source);
  const questions = scan.analysis?.questions || [];
  if (questions.length) section.append(el("h3", "", "Questions from Gemini"), smallList(questions));
  const form = el("form", "scan-form");
  form.append(el("p", "", "This sends images from this scan and your object description to Gemini through the configured Antigravity account."));
  const answer = el("textarea");
  answer.rows = 2;
  answer.maxLength = 1200;
  if (scan.analysis) form.append(field(questions.length ? "Answer Gemini (optional)" : "Additional context (optional)", answer));
  submit(form, scan.analysis ? "Update Gemini proposal" : "Analyze with Gemini", "secondary");
  const action = bindAction(view, form, "Requesting Gemini analysis…", scanAction(view, "/analyze", () => ({
    allow_gemini: true, ...(answer.value.trim() ? { answer: answer.value.trim() } : {}),
  })));
  form.addEventListener("submit", event => { event.preventDefault(); action(); });
  if (scan.captures.length) section.append(form);
  else section.append(el("p", "", "Capture an initial view to request identification and a scan proposal."));

  const proposal = scan.proposal;
  if (!proposal) return section;
  if (proposal.approach) section.append(el("h3", "", "Suggested approach"), el("p", "", proposal.approach));
  if (proposal.presentation_views?.length) {
    section.append(el("h3", "", "Suggested presentation views"), smallList(proposal.presentation_views));
  }
  if (proposal.motion_blocker) {
    section.append(el("p", "scan-callout", `Robot motion unavailable. ${proposal.motion_blocker}`));
  }
  const approved = scan.approval?.revision === proposal.revision;
  if (approved) section.append(el("strong", "status succeeded", "Scan sequence approved"));
  else {
    const review = el("div", "scan-form");
    review.append(el("p", "", "Approve this scan sequence for guidance. Robot movement requires a separate checked plan and Motion Review."));
    const approve = button("Approve scan sequence", "primary");
    review.append(approve);
    const approveAction = bindAction(view, review, "Recording scan sequence approval…",
      scanAction(view, "/approve", () => ({ revision: proposal.revision })));
    approve.addEventListener("click", approveAction);
    section.append(review);
  }
  return section;
}

function coverageSection(view, scan) {
  const section = panel("Coverage and next views");
  const coverage = scan.coverage;
  if (coverage) {
    const labels = { candidate: "Candidate coverage", more_views: "More views needed", uncertain: "Coverage uncertain" };
    section.append(el("strong", "status", labels[coverage.status] || "Gemini coverage assessment"));
    if (coverage.summary) section.append(el("p", "", coverage.summary));
    for (const face of coverage.faces || []) {
      const detail = el("div", "scan-detail");
      detail.append(el("strong", "", `${faceNames[face.face] || face.face} · ${face.status}`));
      if (face.reason) detail.append(el("p", "", face.reason));
      if (face.views?.length) detail.append(el("p", "", `Views · ${face.views.join(", ")}`));
      section.append(detail);
    }
    if (coverage.missing_views?.length) section.append(el("h3", "", "Missing views"), smallList(coverage.missing_views));
    if (coverage.repositioning?.length) {
      section.append(el("h3", "", "Repositioning suggestions"), smallList(coverage.repositioning));
    }
  }
  if (scan.captures.length) {
    const assessment = el("div", "scan-form");
    assessment.append(el("p", "", "Gemini compares scan photos for visibility, occlusion and texture coverage. This sends scan images through the configured Antigravity account."));
    const run = button(coverage ? "Reassess with Gemini" : "Assess coverage with Gemini", "secondary");
    assessment.append(run);
    run.addEventListener("click", bindAction(view, assessment, "Requesting coverage assessment…",
      scanAction(view, "/assess", () => ({ allow_gemini: true }))));
    section.append(assessment);
  } else section.append(el("p", "", "Capture views before asking Gemini to assess coverage."));
  return section;
}

function reconstructionSection(view, scan) {
  const section = panel("3D Reconstruction (titanpc)");
  const form = el("form", "scan-form");
  const mode = options([
    ["auto_cuboid", "Auto box / beam (metric OBB + auto face textures + STEP)"],
    ["dense_mesh", "Dense mesh (SAM 2 + VGGT + TSDF/2DGS)"],
    ["high_precision_1mm", "High-precision 1 mm (SAM 2 + VGGT + Metric BA + 2DGS/TSDF)"],
  ]);
  mode.value = scan.shape === "box" ? "auto_cuboid" : "dense_mesh";
  const backend = options([
    ["titanpc", "titanpc GPU (TITAN RTX)"],
    ["local", "Local CPU fallback (ChArUco / cuboid only)"],
  ]);
  const hasPoseB = (scan.captures || []).some(group => group.pose_group === "pose_b");
  const twoPoseInput = el("input");
  twoPoseInput.type = "checkbox";
  twoPoseInput.checked = hasPoseB;
  const twoPoseLabel = el("label", "scan-choice");
  twoPoseLabel.append(twoPoseInput, el("span", "", "Merge Pose A + Pose B (flipped underside)"));
  form.append(
    el("p", "", "Runs automatic SAM 2 masking, VGGT/MASt3R geometry, ChArUco metric scaling, and mesh/STEP export without manual corner clicks."),
    field("Reconstruction mode", mode),
    field("Compute target", backend),
    twoPoseLabel,
  );
  submit(form, "Run 3D reconstruction", "primary");
  const action = bindAction(view, form, "Running 3D reconstruction…", scanAction(view, "/reconstruct", () => ({
    mode: mode.value,
    backend: backend.value,
    two_pose: twoPoseInput.checked,
  })));
  form.addEventListener("submit", event => { event.preventDefault(); action(); });
  if (scan.captures?.length) section.append(form);
  else section.append(el("p", "", "Capture at least one view to run 3D reconstruction."));

  const rec = scan.reconstruction;
  if (rec) {
    const facts = [];
    if (rec.status) facts.push(`Status · ${rec.status}`);
    if (rec.mode) facts.push(`Mode · ${rec.mode}`);
    if (rec.backend) facts.push(`Backend · ${rec.backend}`);
    if (rec.dimensions_mm?.length === 3) {
      facts.push(`Dimensions · ${rec.dimensions_mm.map(v => Number(v).toFixed(1)).join(" × ")} mm`);
    }
    if (Number.isFinite(rec.scale_rmse_mm)) facts.push(`Scale RMSE · ${rec.scale_rmse_mm.toFixed(2)} mm`);
    if (Number.isFinite(rec.reproj_rmse_px)) facts.push(`Reprojection RMS · ${rec.reproj_rmse_px.toFixed(2)} px`);
    if (Number.isFinite(rec.duration_s)) facts.push(`Runtime · ${rec.duration_s.toFixed(1)} s`);
    if (rec.accuracy_tier) facts.push(`Accuracy tier · ${rec.accuracy_tier}`);
    if (facts.length) section.append(smallList(facts));
    if (rec.preview_url) {
      const img = el("img", "asset-preview");
      img.src = safeFileUrl(rec.preview_url) || "";
      img.alt = `${scan.name} 3D reconstruction preview`;
      img.loading = "lazy";
      section.append(img);
    }
  }
  return section;
}

function publishingSection(view, scan) {
  const section = panel("Save to Asset library");
  const controls = el("div", "scan-form");
  controls.append(el("p", "", scan.publish_available
    ? "Save the captured views and available model as a draft."
    : "Capture views to make a draft available."));
  const save = button(scan.asset ? "Update asset draft" : "Save asset draft", "primary");
  save.disabled = !scan.publish_available;
  controls.append(save);
  save.addEventListener("click", bindAction(view, controls, "Saving an asset draft…",
    scanAction(view, "/publish", () => ({}))));
  section.append(controls);
  if (scan.asset) section.append(link("#assets", "text-link", "View saved draft in Asset library"));
  return section;
}

function dimensionsSection(view, scan) {
  if (scan.shape !== "box") return null;
  const form = el("form", "scan-form");
  const dimensions = el("fieldset", "scan-dimensions");
  dimensions.append(el("legend", "", "Measured outer dimensions"));
  const inputs = ["X length", "Y width", "Z height"].map((axis, index) => {
    const input = el("input");
    input.type = "number";
    input.min = "1";
    input.max = "5000";
    input.step = "any";
    input.required = true;
    input.value = scan.dimensions_mm?.[index] ?? "";
    dimensions.append(field(`${axis} (mm)`, input));
    return input;
  });
  form.append(el("p", "", "Enter measured values to build a rectangular geometry draft."), dimensions);
  submit(form, "Save dimensions", "secondary");
  const action = bindAction(view, form, "Saving measured dimensions…", scanAction(view, "/dimensions", () => ({
    dimensions_mm: inputs.map(input => input.valueAsNumber),
  })));
  form.addEventListener("submit", event => { event.preventDefault(); action(); });
  const details = el("details", "scan-optional");
  const summary = scan.dimensions_mm ? `${scan.dimensions_mm.join(" × ")} mm · edit measurements` : "Add measurements";
  details.append(el("summary", "", summary), form);
  return panel("Rectangular model geometry", details);
}

function probingRoleEditor(key, original) {
  const group = el("fieldset", "scan-form");
  group.append(el("legend", "", probingRoles[key]));
  const suitability = options([["", "Not recorded"], ...Object.entries(probingSuitability)]);
  suitability.value = original?.suitability ?? "";
  const conditions = el("textarea");
  conditions.rows = 2;
  conditions.maxLength = 1000;
  conditions.value = original?.conditions ?? "";
  const limits = el("fieldset", "scan-dimensions");
  limits.append(el("legend", "", "Optional limits"));
  const inputs = probingLimits.map(([id, description, unit]) => {
    const input = el("input");
    input.type = "number";
    input.min = "0";
    input.step = "any";
    input.value = original?.limits?.[id] ?? "";
    limits.append(field(`${description} (${unit})`, input));
    return [id, input];
  });
  const details = el("div", "scan-form");
  details.append(field("Conditions (optional)", conditions), limits);
  const update = () => {
    details.hidden = suitability.value === "";
    conditions.disabled = details.hidden;
    for (const [, input] of inputs) input.disabled = details.hidden;
  };
  suitability.addEventListener("change", update);
  update();
  group.append(field("Suitability", suitability), details);

  return {
    group,
    value() {
      if (!suitability.value) return undefined;
      const byLimit = Object.fromEntries(inputs.filter(([, input]) => input.value !== "")
        .map(([id, input]) => [id, input.valueAsNumber]));
      const note = conditions.value.trim();
      if (original?.suitability === suitability.value && (original.conditions || "").trim() === note &&
          inputs.every(([id]) => (original.limits?.[id] ?? null) === (byLimit[id] ?? null))) {
        return original;
      }
      const values = Object.values(byLimit);
      if (values.some(value => !Number.isFinite(value) || value <= 0)) {
        throw new Error(`${probingRoles[key]} requires positive values for any entered limits.`);
      }
      if (values.length && !note) {
        throw new Error(`Describe when the limits for “${probingRoles[key]}” apply.`);
      }
      if (byLimit.trigger_force_n > byLimit.peak_force_n) {
        throw new Error(`The trigger force limit for “${probingRoles[key]}” must be at or below its peak force limit.`);
      }
      return {
        suitability: suitability.value, assessment: "operator",
        ...(note ? { conditions: note } : {}),
        ...(values.length ? { limits: byLimit } : {}),
      };
    },
  };
}

function probingSection(view, scan) {
  const form = el("form", "scan-form");
  const current = scan.tactile_probing || {};
  const editors = Object.keys(probingRoles).map(key => [key, probingRoleEditor(key, current[key])]);
  form.append(...editors.map(([, editor]) => editor.group));
  submit(form, "Save tactile probing properties", "secondary");
  const action = bindAction(view, form, "Saving tactile probing properties…", scanAction(view, "/tactile-probing", () => ({
    tactile_probing: Object.fromEntries(editors.map(([key, editor]) => [key, editor.value()])
      .filter(([, role]) => role !== undefined)),
  })));
  form.addEventListener("submit", event => { event.preventDefault(); action(); });
  const edit = el("details", "scan-optional");
  edit.append(el("summary", "", Object.keys(current).length ? "Edit probing properties" : "Add probing properties"), form);
  const section = panel("Tactile probing");
  const saved = probingProperties(current);
  if (saved) section.append(saved);
  if (scan.asset && JSON.stringify(current) !== JSON.stringify(scan.asset.properties?.tactile_probing || {})) {
    section.append(el("p", "", "Update the asset draft to publish these properties."));
  }
  section.append(edit);
  return section;
}

function showSession(view, scan) {
  clearTimeout(view.timer);
  if (view.scan?.status === scan.status && pending[scan.status] && view.scan.updated_at === scan.updated_at) {
    view.root.querySelector(".scan-poll-error")?.remove();
    view.timer = setTimeout(() => refreshSession(view), 1200);
    return;
  }
  view.scan = scan;
  const status = statusLabel(scan);
  const intro = heading(scan.name, scan.description, [programUrl, "Object scan"]);
  const state = el("p", `scan-callout${scan.error ? " scan-error" : ""}`, status);
  state.setAttribute("role", "status");
  intro.append(state);
  if (scan.robot_count) intro.append(el("p", "", `Planned holding arms · ${scan.robot_count}`));
  if (scan.error) intro.append(feedback(typeof scan.error === "string" ? scan.error : scan.error.message, true));
  const columns = el("div", "columns scan-columns");
  const left = el("div", "stack scan-stack");
  const right = el("div", "stack scan-stack");
  left.append(captureSection(view, scan), proposalSection(view, scan));
  right.append(coverageSection(view, scan), reconstructionSection(view, scan));
  const dimensions = dimensionsSection(view, scan);
  if (dimensions) right.append(dimensions);
  const editor = textureEditor(scan, {
    el, button, field, options, panel, submit, cameraNames, faceNames, safeFileUrl,
    action: (container, payload) => bindAction(view, container, "Saving face texture…",
      scanAction(view, "/texture", payload)),
  });
  if (editor) right.append(editor);
  right.append(probingSection(view, scan), publishingSection(view, scan));
  columns.append(left, right);
  if (pending[scan.status]) {
    for (const control of columns.querySelectorAll("button, input, select, textarea")) control.disabled = true;
  }
  document.title = `${scan.name} · Object scan · UWA Robot Power`;
  view.root.replaceChildren(intro, columns);
  if (pending[scan.status]) view.timer = setTimeout(() => refreshSession(view), 1200);
}

async function refreshSession(view) {
  try {
    const scan = await view.request(`/api/scans/${view.route.id}`);
    if (activeView === view) showSession(view, scan);
  } catch (error) {
    if (activeView !== view) return;
    if (!view.scan) showLoadError(view, error);
    else {
      const notice = view.root.querySelector(".scan-poll-error") || feedback("", true);
      notice.classList.add("scan-poll-error");
      notice.textContent = `Scan status unavailable. Retrying. ${error.message}`;
      if (!notice.isConnected) view.root.querySelector("header").append(notice);
      view.timer = setTimeout(() => refreshSession(view), 2500);
    }
  }
}

function assetProperties(asset) {
  const data = asset.properties;
  const dimensions = asset.physical_dimensions;
  const areas = {
    left_table: "Left table",
    right_table: "Right table",
    across_table_gap: "Across the table gap",
  };
  const rows = [];
  if (Number.isFinite(data.mass?.kg)) {
    const estimate = data.mass.assessment === "inconclusive" ? " · inconclusive weighing" : "";
    rows.push(["Mass", `${data.mass.kg.toFixed(2)} kg estimated${estimate}`]);
  }
  if (Number.isFinite(data.placement?.max_drop_m)) {
    rows.push(["Maximum drop height", `${data.placement.max_drop_m * 1000} mm including planning allowance`]);
  }
  if (data.placement?.allowed_areas?.length) {
    rows.push(["Allowed placement areas", data.placement.allowed_areas.map(area => areas[area] || area).join(" · ")]);
  }
  const compliance = data.relative_compliance;
  if (compliance) {
    const response = {
      object: "The object deforms more readily than the robot system.",
      robot_system: "The robot system gives way more readily than the object.",
    }[compliance.yields_first];
    if (response) rows.push(["Relative compliance", [response, compliance.scope,
      compliance.assessment === "operator_assessment" ? "Qualitative operator assessment." : ""].filter(Boolean).join(" ")]);
    if (compliance.admittance) rows.push(["Shared handling", compliance.admittance]);
  }
  if (dimensions) {
    const mm = value => Math.round(value * 1000);
    const range = values => values.map(mm).join("–");
    rows.push(["Measured outer dimensions",
      `${mm(dimensions.length_m)} × ${range(dimensions.width_range_m)} × ${range(dimensions.rim_height_range_m)} mm`]);
  }
  const properties = el("dl", "facts");
  for (const [label, value] of rows) {
    const item = el("div");
    item.append(el("dt", "", label), el("dd", "", value));
    properties.append(item);
  }
  return properties;
}

function probingQualification(record) {
  const facts = [];
  if (record.counterpart_asset_id) facts.push(`Contact counterpart · ${record.counterpart_asset_id}`);
  for (const [key, label, unit] of [
    ["command_speed_mm_s", "Commanded approach speed", "mm/s"],
    ["measured_speed_mm_s", "Measured approach speed", "mm/s"],
    ["measured_peak_force_n", "Measured peak force", "N"],
    ["trigger_force_n", "Trigger force in test", "N"],
    ["test_peak_limit_n", "Peak force limit in test", "N"],
    ["contact_count", "Contact attempts", ""],
    ["contacts_confirmed", "Confirmed contacts", ""],
    ["free_strokes", "Free strokes", ""],
    ["false_triggers", "False triggers", ""],
  ]) {
    const value = record[key];
    const display = Number.isFinite(value) ? probingNumber.format(value)
      : Array.isArray(value) && value.length === 2 && value.every(Number.isFinite)
        ? value.map(number => probingNumber.format(number)).join("–") : "";
    if (display) facts.push(`${label} · ${display}${unit ? ` ${unit}` : ""}`);
  }
  if (record.run_id) facts.push(`Run · ${record.run_id}`);
  if (!facts.length) return null;
  const details = el("details");
  details.append(el("summary", "", "Qualification run"), smallList(facts));
  return details;
}

function probingProperties(probing, heading = false) {
  const roles = Object.entries(probingRoles).filter(([key]) => probing?.[key]);
  if (!roles.length) return null;
  const section = el("section", heading ? "scan-detail" : "scan-form");
  if (heading) section.append(el("h3", "", "Tactile probing"));
  for (const [key, label] of roles) {
    const role = probing[key];
    const item = el("div", "scan-form");
    item.append(el("strong", "", label), el("p", "",
      [probingSuitability[role.suitability], probingAssessment[role.assessment]].filter(Boolean).join(" · ")));
    if (role.conditions) item.append(el("p", "", role.conditions));
    const limits = probingLimits.filter(([id]) => Number.isFinite(role.limits?.[id]))
      .map(([id, description, unit]) => `${description} · ${probingNumber.format(role.limits[id])} ${unit}`);
    if (limits.length) item.append(smallList(limits));
    const qualification = role.qualification && probingQualification(role.qualification);
    if (qualification) item.append(qualification);
    section.append(item);
  }
  return section;
}

function operationRange(freedom) {
  if (freedom.range === "periodic") return "Full turn";
  if (freedom.range == null) return "Bounds needed";
  const rotation = freedom.kind === "rotation";
  const factor = rotation ? 180 / Math.PI : 1000;
  const format = new Intl.NumberFormat("en-AU", { maximumFractionDigits: 2 });
  const unit = rotation ? "°" : " mm";
  return freedom.range.map(value => format.format(value * factor) + unit).join(" to ");
}

function toolOperations(profiles, detailed) {
  const section = el("section", "scan-detail");
  section.append(el("h3", "", "Operation profiles"));
  for (const profile of profiles) {
    const group = el("div");
    const heading = el("p");
    heading.append(el("strong", "", profile.label));
    group.append(heading);
    if (detailed && profile.feature) group.append(el("p", "", `Feature · ${profile.feature.replaceAll("_", " ")}`));
    const freedoms = profile.freedoms.map(freedom => {
      const range = operationRange(freedom);
      if (!detailed) return `${freedom.label} · ${range}`;
      const frame = freedom.frame === "task" ? "Task frame" : "Feature frame";
      const choice = freedom.selection === "acquisition" ? "Set at acquisition" : "Planner can vary along the path";
      return `${freedom.label} · ${range} · ${frame} ${freedom.axis.toUpperCase()} · ${choice}`;
    });
    group.append(freedoms.length ? smallList(freedoms) : el("p", "", "Fixed pose"));
    section.append(group);
  }
  return section;
}

function assetCard(asset, standalone = false) {
  const card = el("article", "panel scan-panel asset-card");
  const body = el("div", "asset-copy");
  if (asset.status === "draft") body.append(el("strong", "status", "ASSET DRAFT"));
  if (asset.status === "handling_profile") body.append(el("strong", "status", "HANDLING PROFILE"));
  if (!standalone) {
    const title = el("h2");
    title.append(asset.status === "draft" ? asset.name : link(assetUrl(asset), "text-link", asset.name));
    body.append(title);
  }
  if (asset.description) body.append(el("p", "", asset.description));
  const preview = safeFileUrl(asset.preview);
  if (preview) {
    const image = el("img", "asset-preview");
    image.src = preview;
    image.alt = `${asset.name} preview`;
    image.loading = "lazy";
    card.append(image);
  }
  if (asset.model?.dimensions_mm) {
    const size = `${asset.model.dimensions_mm.join(" × ")} mm`;
    body.append(el("p", "", ["Model dimensions", size, asset.model.dimension_source].filter(Boolean).join(" · ")));
  }
  if (asset.properties) {
    const properties = assetProperties(asset);
    if (properties.childElementCount) body.append(properties);
    const probing = probingProperties(asset.properties.tactile_probing, true);
    if (probing) body.append(probing);
  }
  if (asset.operation_profiles?.length) body.append(toolOperations(asset.operation_profiles, standalone));
  if (standalone && asset.geometry_note) body.append(el("p", "", asset.geometry_note));
  if (standalone && asset.sources?.length) {
    const sources = el("details");
    sources.append(el("summary", "", "Geometry sources"),
      smallList(asset.sources.map(source => `${source.path} · ${source.sha256.slice(0, 12)}`)));
    if (asset.revision) {
      const revision = el("p", "", `Asset revision · ${asset.revision.slice(0, 12)}`);
      revision.title = asset.revision;
      sources.append(revision);
    }
    body.append(sources);
  }
  if (asset.model?.textured_faces?.length) body.append(el("p", "", `Photo-textured faces · ${asset.model.textured_faces.length} of 6`));
  if (asset.coverage?.summary) body.append(el("p", "", asset.coverage.summary));
  if (asset.coverage?.missing_views?.length) {
    body.append(el("h3", "", "Missing views"), smallList(asset.coverage.missing_views));
  }
  const saved = dateLabel(asset.updated_at || asset.created_at);
  if (saved) body.append(el("p", "asset-date", `Saved ${saved}`));
  const files = el("div", "run-buttons");
  for (const file of asset.files || []) {
    const url = safeFileUrl(file.url);
    if (url) {
      const download = link(url, "button secondary", file.label);
      download.download = "";
      files.append(download);
    }
  }
  if (files.childElementCount) body.append(files);
  const source = asset.source_scan || (asset.status === "draft" ? asset.scan_id || asset.id : null);
  if (source) body.append(link(scanUrl(source), "text-link", "Open source scan"));
  card.append(body);
  return card;
}

function renderAssets(view, assets) {
  view.onAssets?.(assets);
  const start = link(programUrl, "button primary", "Open Object scan");
  const intro = heading("Asset library", "", ["#library", "Program library"], [start]);
  if (view.route.id) {
    const asset = assets.find(item => item.id === view.route.id);
    if (!asset) throw new Error("Asset not found.");
    view.root.replaceChildren(heading(asset.name, "", ["#assets", "Asset library"]), assetCard(asset, true));
    return;
  }
  if (!assets.length) {
    view.root.replaceChildren(intro, panel("No saved assets", el("p", "", "Create an Object scan to add the first asset.")));
    return;
  }
  const filter = el("input");
  filter.type = "search";
  filter.placeholder = "Name, description or operation";
  const toolbar = el("div", "asset-toolbar");
  const count = el("p", "asset-date");
  toolbar.append(field("Search assets", filter), count);
  const results = el("div", "asset-grid");
  const status = el("p", "asset-filter-result", "");
  status.setAttribute("role", "status");
  const cards = assets.map(asset => {
    const operations = (asset.operation_profiles || []).flatMap(profile => [profile.id, profile.label, profile.feature,
      ...profile.freedoms.flatMap(freedom => [freedom.id, freedom.label])]);
    const searchText = [asset.name, asset.description, asset.id, asset.kind, ...(asset.aliases || []), ...operations]
      .filter(Boolean).join(" ").toLowerCase();
    return [searchText, assetCard(asset)];
  });
  const update = () => {
    const query = filter.value.trim().toLowerCase();
    let shown = 0;
    for (const [searchText, card] of cards) {
      card.hidden = !searchText.includes(query);
      if (!card.hidden) shown++;
    }
    count.textContent = `${shown} of ${assets.length} shown`;
    status.textContent = shown ? "" : "No assets match this search.";
  };
  filter.addEventListener("input", update);
  results.append(...cards.map(([, card]) => card));
  view.root.replaceChildren(intro, toolbar, status, results);
  update();
}

function showLoadError(view, error) {
  const title = view.route.kind === "assets" ? "Asset library" : "Object scan";
  view.root.replaceChildren(heading(title, "", ["#library", "Program library"]),
    panel("Could not load this page", feedback(error.message, true), button("Try again", "secondary", () => load(view))));
}

async function load(view) {
  if (view.route.kind === "session") {
    await refreshSession(view);
    return;
  }
  try {
    const assets = view.route.kind === "assets";
    const result = await view.request(assets ? "/api/assets" : "/api/scans");
    if (activeView !== view) return;
    if (assets) renderAssets(view, result.assets);
    else renderPrograms(view, result.scans);
  } catch (error) {
    if (activeView === view) showLoadError(view, error);
  }
}

export function leaveScanView() {
  if (activeView) clearTimeout(activeView.timer);
  activeView = null;
}

export function scanRoute(hash) {
  if (hash === "#assets") return { kind: "assets" };
  if (/^#assets\/[a-z0-9_]+$/.test(hash)) return { kind: "assets", id: hash.slice(8) };
  if (hash === programUrl) return { kind: "program" };
  if (/^#scan\/[a-f0-9]{32}$/.test(hash)) return { kind: "session", id: hash.slice(6) };
  return null;
}

export function renderScanView(root, route, request, onAssets) {
  if (activeView?.route.kind === route.kind && activeView.route.id === route.id) return;
  leaveScanView();
  const title = route.kind === "assets" ? "Asset library" : "Object scan";
  document.title = `${title} · UWA Robot Power`;
  root.replaceChildren(heading(title, "", ["#library", "Program library"]), feedback("Loading…"));
  activeView = { root, route, request, onAssets };
  load(activeView);
}

export function renderAssetLink() {
  return panel("Asset library", link("#assets", "button secondary", "Open Asset library"));
}
