"""Automated Cell Registry compatibility agents with Git worktree isolation and Gemini escalation."""

import asyncio
import json
from pathlib import Path
import re
import shlex
from threading import Lock, Thread
from uuid import uuid4

from cell_registry import (
    JOB_ID_RE,
    PROGRAM_PHASE,
    REPO,
    WORKSPACE,
    active_work_claims,
    append_n100_todos,
    read_json,
    utc_now,
    write_json,
)


FORBIDDEN_PATH_TOKENS = (
    "setup/n100",
    "minimal_protection",
    "protection_bridge",
    "protection.sh",
    "safety",
    "hardware_model.py",
    "ur_power_gui.py",
    "uwa-minimal-protection",
)
TIER_LABELS = {
    "fast": "Gemini 4 Hydrogen (Low)",
    "escalated": "Gemini 4 Hydrogen (High)",
}
ALLOWED_WRITE_PREFIXES = ("uwa_cell_description/assets/", "uwa_cell_tasks/test/", "docs/")
ESCALATION_PREFERENCE = (
    ("gemini-4-neon", "high", "Gemini 4 Neon (High)"),
    ("gemini-4-pro", "high", "Gemini 4 Pro (High)"),
    ("gemini-4-hydrogen", "high", "Gemini 4 Hydrogen (High)"),
)


def _slug(value):
    cleaned = re.sub(r"[^a-zA-Z0-9._-]+", "-", str(value)).strip("-.").lower()
    return (cleaned[:32] or "asset")


def is_forbidden_path(rel_path, active_claims=()):
    norm = str(rel_path).replace("\\", "/").lstrip("./")
    lower = norm.lower()
    if any(token in lower for token in FORBIDDEN_PATH_TOKENS):
        return f"Path '{norm}' touches protected N100/safety/hardware files."
    for claim in active_claims:
        if norm in (claim.get("files") or []):
            return f"Path '{norm}' is currently claimed by active work entry {claim.get('work_file')}."
    return None


def _run_git(repo, args, *, check=True):
    import subprocess

    proc = subprocess.run(
        ["git", "-C", str(repo), *args],
        text=True, capture_output=True, timeout=30, check=False,
    )
    if check and proc.returncode != 0:
        msg = proc.stderr.strip() or proc.stdout.strip() or f"git {' '.join(args)} failed"
        raise RuntimeError(msg)
    return proc


def _git_identity_args(repo):
    name = _run_git(repo, ["config", "--get", "user.name"], check=False).stdout.strip()
    email = _run_git(repo, ["config", "--get", "user.email"], check=False).stdout.strip()
    args = []
    if not name:
        args.extend(["-c", "user.name=UWA Cell Registry Agent"])
    if not email:
        args.extend(["-c", "user.email=cell-registry@uwa.local"])
    return args


class GitWorktreeWorkflow:
    """Manage isolated Git worktrees, safe selective apply, and one-click commit revert."""

    @staticmethod
    def create_worktree(repo, worktrees_dir, job_id, asset_id):
        repo = Path(repo).resolve()
        if not (repo / ".git").exists():
            return None
        base_commit = _run_git(repo, ["rev-parse", "HEAD"]).stdout.strip()
        branch = f"cell-registry/{_slug(asset_id)}-{job_id[:8]}"
        worktree_path = Path(worktrees_dir).resolve() / job_id
        worktree_path.parent.mkdir(parents=True, exist_ok=True)
        _run_git(repo, ["worktree", "add", "-b", branch, str(worktree_path), "HEAD"])
        return dict(
            base_commit=base_commit,
            branch=branch,
            worktree_path=str(worktree_path),
        )

    @staticmethod
    def _parse_porcelain(output):
        entries = []
        for line in output.splitlines():
            if not line.strip():
                continue
            status_code = line[:2]
            raw_path = line[3:].strip()
            if " -> " in raw_path:
                raw_path = raw_path.split(" -> ", 1)[1].strip()
            raw_path = raw_path.strip('"')
            entries.append((status_code, raw_path))
        return entries

    @classmethod
    def finalize_changes(cls, repo, worktree_path, branch, asset_id, summary, active_claims=()):
        repo = Path(repo).resolve()
        wt = Path(worktree_path).resolve()
        porcelain = _run_git(wt, ["status", "--porcelain"]).stdout
        parsed = cls._parse_porcelain(porcelain)
        if not parsed:
            return dict(changed_files=[], blocked_files=[], commit_sha=None,
                        applied_to_main=False, diff_stat="", branch=branch)

        allowed = []
        deleted = []
        blocked = []
        for code, rel_path in parsed:
            reason = is_forbidden_path(rel_path, active_claims=active_claims)
            if reason:
                blocked.append(dict(path=rel_path, reason=reason))
                if "?" in code:
                    target = wt / rel_path
                    if target.is_file() or target.is_symlink():
                        target.unlink(missing_ok=True)
                else:
                    _run_git(wt, ["checkout", "--", rel_path], check=False)
                continue
            allowed.append(rel_path)
            if "D" in code:
                deleted.append(rel_path)

        if not allowed:
            return dict(changed_files=[], blocked_files=blocked, commit_sha=None,
                        applied_to_main=False, diff_stat="", branch=branch)

        _run_git(wt, ["add", "-A", "--", *allowed])
        short_summary = (summary or "Update asset compatibility").strip().splitlines()[0][:72]
        msg = f"cell-registry({asset_id}): {short_summary}"
        _run_git(wt, [*_git_identity_args(wt), "commit", "-m", msg, "--", *allowed])
        commit_sha = _run_git(wt, ["rev-parse", "HEAD"]).stdout.strip()
        diff_stat = _run_git(wt, ["show", "--stat", "--format=", commit_sha]).stdout.strip()

        dirty_main = _run_git(repo, ["status", "--porcelain", "--", *allowed], check=False).stdout.strip()
        if dirty_main:
            return dict(
                changed_files=allowed,
                blocked_files=blocked,
                commit_sha=commit_sha,
                applied_to_main=False,
                conflict_reason=f"Main checkout has uncommitted edits to touched files: {dirty_main}",
                diff_stat=diff_stat,
                branch=branch,
            )

        to_checkout = [p for p in allowed if p not in deleted]
        try:
            if to_checkout:
                _run_git(repo, ["checkout", commit_sha, "--", *to_checkout])
            if deleted:
                _run_git(repo, ["rm", "-f", "--", *deleted])
            _run_git(repo, [*_git_identity_args(repo), "commit", "-m", msg, "--", *allowed])
            apply_sha = _run_git(repo, ["rev-parse", "HEAD"]).stdout.strip()
        except Exception as exc:
            _run_git(repo, ["reset", "HEAD", "--", *allowed], check=False)
            _run_git(repo, ["checkout", "--", *allowed], check=False)
            return dict(
                changed_files=allowed,
                blocked_files=blocked,
                commit_sha=commit_sha,
                applied_to_main=False,
                conflict_reason=f"Could not apply commit cleanly onto main checkout: {exc}",
                diff_stat=diff_stat,
                branch=branch,
            )

        return dict(
            changed_files=allowed,
            blocked_files=blocked,
            commit_sha=commit_sha,
            apply_commit_sha=apply_sha,
            applied_to_main=True,
            diff_stat=diff_stat,
            branch=branch,
            rollback_command=f"git -C {repo} revert --no-edit {apply_sha}",
        )

    @staticmethod
    def revert_commit(repo, apply_commit_sha, changed_files=()):
        repo = Path(repo).resolve()
        if changed_files:
            dirty = _run_git(repo, ["status", "--porcelain", "--", *changed_files], check=False).stdout.strip()
            if dirty:
                raise RuntimeError(f"Cannot revert cleanly because local uncommitted edits exist: {dirty}")
        _run_git(repo, [*_git_identity_args(repo), "revert", "--no-edit", apply_commit_sha])
        return _run_git(repo, ["rev-parse", "HEAD"]).stdout.strip()

    @staticmethod
    def cleanup_worktree(repo, worktree_path):
        if not worktree_path:
            return
        wt = Path(worktree_path)
        if wt.exists() and (Path(repo) / ".git").exists():
            _run_git(repo, ["worktree", "remove", "--force", str(wt)], check=False)


class _ACPClient:
    """Minimal JSON-RPC client for `agy acp` with guarded permission handling."""

    READ_TOOLS = frozenset(("read_file", "list_dir", "grep_search", "find_by_name"))
    WRITE_TOOLS = frozenset(("write_file", "edit_file", "replace_file_content", "multi_replace_file_content"))

    def __init__(self, process, *, worktree_path=None, active_claims=(), read_only=False):
        self.process = process
        self.request_id = 0
        self.session_id = None
        self.text = []
        self.tool_events = []
        self.permission_denials = []
        self.worktree_path = Path(worktree_path).resolve() if worktree_path else None
        self.active_claims = active_claims
        self.read_only = read_only

    async def send(self, fields):
        self.process.stdin.write((json.dumps({"jsonrpc": "2.0", **fields}) + "\n").encode())
        await self.process.stdin.drain()

    def _permission_allowed(self, params):
        raw = json.dumps(params, ensure_ascii=False).lower()
        if any(bad in raw for bad in ("ssh ", "systemctl", "ros2 ", "rm -rf", "git push", "git reset --hard")):
            return False
        tool_call = (params or {}).get("toolCall") or {}
        kind = str(tool_call.get("kind") or "").lower()
        name = str(tool_call.get("name") or "").lower()
        if self.read_only:
            return name in self.READ_TOOLS or (kind in ("read", "search") and not name)
        if kind == "read" or name in self.READ_TOOLS:
            return True
        if kind == "edit" or name in self.WRITE_TOOLS:
            if any(token in raw for token in FORBIDDEN_PATH_TOKENS):
                return False
            for claim in self.active_claims:
                for claimed in claim.get("files") or []:
                    if claimed.lower() in raw:
                        return False
            return True
        # Execute / shell commands: block direct edits/touches to N100/safety paths, allow offline checks/pytest.
        if any(token in raw for token in FORBIDDEN_PATH_TOKENS):
            return False
        return True

    @staticmethod
    def _permission_reply(params, allowed):
        options = (params or {}).get("options") or []
        if allowed:
            preferred = ("allow_once", "allow_always")
            opt_id = next(
                (opt.get("optionId") for kind in preferred for opt in options
                 if isinstance(opt, dict) and opt.get("kind") == kind and opt.get("optionId")),
                None,
            ) or next(
                (opt.get("optionId") for opt in options
                 if isinstance(opt, dict) and opt.get("optionId") == "allow"),
                None,
            )
            if opt_id:
                return {"outcome": {"outcome": "selected", "optionId": opt_id}}
            return {"outcome": {"outcome": "cancelled"}}
        deny_id = next(
            (opt.get("optionId") for opt in options
             if isinstance(opt, dict) and opt.get("kind") == "reject_once" and opt.get("optionId")),
            None,
        ) or next(
            (opt.get("optionId") for opt in options
             if isinstance(opt, dict) and opt.get("optionId") == "deny"),
            None,
        )
        if deny_id:
            return {"outcome": {"outcome": "selected", "optionId": deny_id}}
        return {"outcome": {"outcome": "cancelled"}}

    async def request(self, method, params):
        self.request_id += 1
        await self.send({"id": self.request_id, "method": method, "params": params})
        while line := await self.process.stdout.readline():
            message = json.loads(line)
            incoming = message.get("method")
            if incoming == "session/update" and message["params"].get("sessionId") == self.session_id:
                update = message["params"]["update"]
                event = update.get("sessionUpdate")
                if event == "agent_message_chunk" and (update.get("content") or {}).get("type") == "text":
                    self.text.append(update["content"]["text"])
                elif event in ("tool_call", "tool_call_update"):
                    title = update.get("title") or update.get("toolName") or update.get("name") or event
                    if not self.tool_events or title != self.tool_events[-1]:
                        self.tool_events.append(str(title)[:120])
            elif incoming and "id" in message:
                if incoming == "session/request_permission":
                    req_params = message.get("params")
                    allowed = self._permission_allowed(req_params)
                    if not allowed:
                        tc = (req_params or {}).get("toolCall") or {}
                        self.permission_denials.append(str(tc.get("title") or tc.get("name") or "denied")[:120])
                    await self.send({"id": message["id"], "result": self._permission_reply(req_params, allowed)})
                else:
                    await self.send({"id": message["id"], "error": {"code": -32601, "message": "Unsupported callback"}})
            elif message.get("id") == self.request_id:
                if "error" in message:
                    err = message["error"]
                    raise RuntimeError(f"Antigravity rejected {method}: {err.get('message', err)}")
                return message["result"]
        raise RuntimeError(f"Antigravity exited during {method}.")


def _choose_model(config_options, tier):
    by_id = {opt.get("id"): opt for opt in (config_options or []) if isinstance(opt, dict)}
    models = {
        opt.get("value"): opt.get("name") or opt.get("value")
        for opt in (by_id.get("model") or {}).get("options", [])
        if isinstance(opt, dict) and opt.get("value")
    }
    thoughts = {
        opt.get("value")
        for opt in (by_id.get("thought_level") or {}).get("options", [])
        if isinstance(opt, dict) and opt.get("value")
    }
    if tier == "fast":
        model_id = "gemini-4-hydrogen" if (not models or "gemini-4-hydrogen" in models) else next(iter(models))
        thought = "low" if (not thoughts or "low" in thoughts) else next(iter(thoughts))
        label = models.get(model_id, "Gemini 4 Hydrogen")
        return model_id, thought, f"{label} ({thought.title()})"
    for model_id, thought, label in ESCALATION_PREFERENCE:
        if (not models or model_id in models) and (not thoughts or thought in thoughts):
            return model_id, thought, models.get(model_id, label) + f" ({thought.title()})"
    fallback_model = next(iter(models), "gemini-4-hydrogen")
    fallback_thought = "high" if (not thoughts or "high" in thoughts) else next(iter(thoughts))
    return fallback_model, fallback_thought, f"{models.get(fallback_model, fallback_model)} ({fallback_thought.title()})"


def parse_agent_response(raw):
    text = (raw or "").strip()
    if not text:
        raise ValueError("Agent returned an empty response.")
    fenced = re.fullmatch(r"```(?:json)?\s*(\{.*\})\s*```", text, re.DOTALL | re.IGNORECASE)
    candidate = fenced[1] if fenced else text
    parsed = None
    try:
        parsed = json.loads(candidate)
    except ValueError:
        match = re.search(r"(\{[^{}]*\"status\"\s*:[^{}]*(?:\{[^{}]*\}[^{}]*)*\})\s*$", text, re.DOTALL)
        if match:
            try:
                parsed = json.loads(match.group(1))
            except ValueError:
                parsed = None
    if not isinstance(parsed, dict):
        return dict(
            status="completed",
            compatible=False,
            summary=text[:800],
            question=None,
            escalation_reason=None,
            actions_taken=[],
            n100_todos=[],
        )
    status = str(parsed.get("status") or "completed").strip().lower()
    if status not in ("completed", "needs_input", "escalate", "failed"):
        status = "completed"
    return dict(
        status=status,
        compatible=bool(parsed.get("compatible", False)),
        summary=str(parsed.get("summary") or parsed.get("message") or "Check finished.").strip(),
        question=str(parsed["question"]).strip() if parsed.get("question") else None,
        escalation_reason=str(parsed["escalation_reason"]).strip() if parsed.get("escalation_reason") else None,
        actions_taken=[str(item) for item in (parsed.get("actions_taken") or []) if str(item).strip()],
        n100_todos=[str(item) for item in (parsed.get("n100_todos") or []) if str(item).strip()],
    )


def build_agent_prompt(job, bundle):
    tier_note = (
        "You are running on the fast initial tier. If you hit ambiguous geometry, complex frame mismatches, "
        "or uncertain compatibility fixes, return status='escalate' with a clear escalation_reason so a stronger model takes over."
        if job["model_tier"] == "fast"
        else "You are running on the escalated higher-reasoning model tier. Resolve the check thoroughly."
    )
    history_lines = []
    for msg in job.get("messages") or []:
        history_lines.append(f"[{msg.get('role', 'system').upper()}] {msg.get('text', '')}")
    history = "\n".join(history_lines) if history_lines else "(Initial check)"
    claimed = [f for c in (bundle.get("active_work_claims") or []) for f in (c.get("files") or [])]
    program = job.get("asset_kind") == PROGRAM_PHASE
    scan = job.get("asset_kind") == "object_scan"
    workspace_note = "" if scan else "- Working directory is an isolated Git worktree of `multi_arm_manipulation_UWA`.\n"
    if program:
        context_label = "PROGRAM PHASE"
        task_rules = (
            "- Review the selected program phase using the catalog scope and verified evidence in the context. "
            "Explain partial or outdated results and suggest the offline steps needed to qualify replacement evidence.\n"
            "- This check is read-only. Report proposed changes in the result. Do not edit files, "
            "run commands, rewrite model/checker signatures, register new trajectories, or claim a motion approval.\n"
        )
    elif scan:
        context_label = "OBJECT SCAN"
        task_rules = (
            "- This check is read-only. Use the current scan session and the published manifest when present. "
            "Explain any relevant differences between them and report suggested changes in the result.\n"
        )
    else:
        context_label = "ASSET"
        task_rules = (
            "- You MAY update asset manifests/files under `uwa_cell_description/assets/<asset_id>/` "
            "or offline tests under `uwa_cell_tasks/test/` to reconcile compatibility with the active cell revision.\n"
        )

    return (
        "You are the UWA Cell Registry compatibility & update agent.\n"
        f"{tier_note}\n\n"
        "WORKSPACE RULES (STRICT):\n"
        f"{workspace_note}"
        f"{task_rules}"
        "- When tactile probing is relevant, treat the assessment as read-only advice. Use registered "
        "properties, scan evidence and the conversation to assess the target and actual contacting probe "
        "independently. A held tool or soft balloon is the probe when its surface touches the target. "
        "Consider the contact patch, material, support or hold, compliance and uncertainty on both sides.\n"
        "- Preserve the provenance and conditions of tactile evidence. Distinguish an image estimate, "
        "operator input, a measured result and a qualified limit. Keep the force trigger, observed peak "
        "force and any operator-defined ceiling separate. Use relevant prior examples only in their "
        "documented setup. For each quantity use the lower of the two bounds when both bodies have known, "
        "comparable limits for these contact conditions. Report a missing bound as unknown for the pair. "
        "Include the documented program cap where applicable and keep its scope separate from the asset "
        "limits. Leave numeric limits, qualification and motion settings untouched.\n"
        "- If uncertainty about either contact role changes the advice, use `needs_input` and the existing "
        "`question` field to ask the operator for the missing fact, including any known allowable peak "
        "force, trigger force or approach speed where relevant. Use their reply as evidence and keep "
        "compatibility advice separate from authorization to move.\n"
        "- You MUST NEVER touch N100 protection/driver/safety files (`setup/n100/*`, `*minimal_protection*`, `*protection_bridge*`, `*hardware_model*`, `scripts/ur_power_gui.py`) or execute any robot motion.\n"
        f"- NEVER modify files claimed by parallel agents: {json.dumps(claimed)}\n"
        "- If an N100 minimal protection change or improvement would be helpful, do NOT edit N100 files — put concrete concise bullet suggestions into `n100_todos`.\n"
        "- If you need clarification, physical measurements, or an operator decision, return `status: \"needs_input\"` and a clear `question`.\n\n"
        f"CONVERSATION HISTORY:\n{history}\n\n"
        f"CELL & {context_label} CONTEXT PACKAGE (JSON):\n{json.dumps(bundle, ensure_ascii=False, indent=2)}\n\n"
        "Respond ONLY with a JSON object matching:\n"
        "{\n"
        '  "status": "completed" | "needs_input" | "escalate",\n'
        '  "compatible": true | false,\n'
        '  "summary": "Concise English summary for UWA Robot Power UI",\n'
        '  "question": "Clear question for the operator if status == needs_input, else null",\n'
        '  "escalation_reason": "Why a stronger model is needed if status == escalate, else null",\n'
        '  "actions_taken": ["List of files checked/updated or tests run"],\n'
        '  "n100_todos": ["Optional N100 protection suggestions, or empty list"]\n'
        "}\n"
    )


async def _run_agy_acp_async(prompt, worktree_path, workspace, tier, log_path, active_claims, *, read_only=False):
    binary = Path(workspace) / "setup/agent_tools/antigravity/agy"
    if not binary.is_file():
        raise RuntimeError(f"Antigravity CLI not found at {binary}")
    cwd = str(worktree_path or workspace)
    log_path = Path(log_path)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    trace_path = log_path.with_name("acp-trace.json")
    with log_path.open("wb") as stderr:
        process = await asyncio.create_subprocess_exec(
            str(binary), "acp", "--include-default-customizations=false", "--disable-telemetry",
            cwd=cwd, stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, stderr=stderr,
        )
        client = _ACPClient(process, worktree_path=worktree_path, active_claims=active_claims, read_only=read_only)
        model_id = None
        thought = None
        result = {}
        try:
            async with asyncio.timeout(20):
                await client.request("initialize", dict(
                    protocolVersion=1, clientCapabilities={},
                    clientInfo=dict(name="uwa-cell-registry", version="1"),
                ))
                session = await client.request("session/new", dict(cwd=cwd, mcpServers=[]))
                client.session_id = session["sessionId"]
                params = dict(sessionId=client.session_id)
                model_id, thought, model_label = _choose_model(session.get("configOptions"), tier)
                await client.request("session/set_config_option", dict(params, configId="model", value=model_id))
                await client.request("session/set_config_option", dict(params, configId="thought_level", value=thought))
            async with asyncio.timeout(180):
                result = await client.request("session/prompt", dict(params, prompt=[dict(type="text", text=prompt)]))
            raw = "".join(client.text).strip()
            stop_reason = (result or {}).get("stopReason")
            write_json(trace_path, dict(
                at=utc_now(),
                model_id=model_id,
                thought_level=thought,
                stop_reason=stop_reason,
                text_len=len(raw),
                tool_events=client.tool_events,
                permission_denials=client.permission_denials,
            ))
            if not raw:
                raise ValueError(
                    f"Agent returned an empty response (stopReason={stop_reason}, "
                    f"tools={len(client.tool_events)}, denied={len(client.permission_denials)}). "
                    f"See {trace_path.name}."
                )
            parsed = parse_agent_response(raw)
            parsed["model_id"] = model_id
            parsed["model_label"] = model_label
            parsed["stop_reason"] = stop_reason
            parsed["tool_events"] = client.tool_events
            return parsed
        finally:
            if process.stdin:
                process.stdin.close()
            try:
                await asyncio.wait_for(process.communicate(), timeout=3)
            except TimeoutError:
                if process.returncode is None:
                    process.kill()
                await process.communicate()


def run_agy_turn(job, bundle, workspace, worktree_path, log_path):
    prompt = build_agent_prompt(job, bundle)
    return asyncio.run(_run_agy_acp_async(
        prompt, worktree_path, workspace, job["model_tier"], log_path,
        bundle.get("active_work_claims") or [],
        read_only=job.get("asset_kind") in (PROGRAM_PHASE, "object_scan"),
    ))


class CellRegistryAgentManager:
    """Coordinate background compatibility/update jobs, escalation, chat, and Git rollback."""

    def __init__(self, registry, *, runner=None):
        self.registry = registry
        self.runner = runner or self._default_runner
        self.jobs_dir = registry.storage_dir / "jobs"
        self.worktrees_dir = registry.storage_dir / "worktrees"
        self.jobs_dir.mkdir(parents=True, exist_ok=True)
        self.worktrees_dir.mkdir(parents=True, exist_ok=True)
        self._lock = Lock()
        self._target_locks = {}
        self._active_jobs = set()

    def _default_runner(self, job, bundle, worktree_path, log_path):
        return run_agy_turn(job, bundle, self.registry.workspace, worktree_path, log_path)

    def _target_lock(self, asset_id, program=False):
        with self._lock:
            return self._target_locks.setdefault((program, asset_id), Lock())

    def _job_bundle(self, job):
        return read_json(self._job_dir(job["id"]) / "context-bundle.json") or self.registry.build_context_bundle(
            job["asset_id"], program=job.get("asset_kind") == PROGRAM_PHASE,
        )

    def _job_dir(self, job_id):
        if not JOB_ID_RE.fullmatch(str(job_id)):
            raise FileNotFoundError("Agent job not found.")
        return self.jobs_dir / job_id

    def _job_path(self, job_id):
        path = self._job_dir(job_id) / "job.json"
        if not path.is_file():
            raise FileNotFoundError("Agent job not found.")
        return path

    def _save_job(self, job):
        job["updated_at"] = utc_now()
        write_json(self._job_dir(job["id"]) / "job.json", job)
        return job

    def _recover_if_stale(self, job):
        if job.get("status") != "running":
            return job
        with self._lock:
            if job["id"] in self._active_jobs:
                return job
            # The reader may have loaded "running" just before the worker finished.
            latest = read_json(self._job_path(job["id"]))
            if latest.get("status") == "running":
                latest["status"] = "failed"
                latest["error"] = "The agent job was interrupted by a server restart. Start a new check."
                self._save_job(latest)
            return latest

    def get_job(self, job_id):
        job = read_json(self._job_path(job_id))
        return self._recover_if_stale(job)

    def list_jobs(self):
        jobs = []
        for path in self.jobs_dir.glob("*/job.json"):
            if JOB_ID_RE.fullmatch(path.parent.name):
                data = read_json(path)
                if data:
                    jobs.append(self._recover_if_stale(data))
        jobs.sort(key=lambda item: item.get("updated_at") or "", reverse=True)
        return jobs

    def start_check(self, asset_id, *, program=False, instructions="", start_escalated=False):
        lock = self._target_lock(asset_id, program)
        if not lock.acquire(blocking=False):
            raise RuntimeError(f"An agent job is already running for '{asset_id}'.")
        try:
            for existing in self.list_jobs():
                same_kind = (existing.get("asset_kind") == PROGRAM_PHASE) == program
                if same_kind and existing["asset_id"] == asset_id and existing["status"] == "running":
                    raise RuntimeError(f"An agent job is already running for '{asset_id}'.")
            bundle = self.registry.build_context_bundle(asset_id, program=program)
            target = bundle["program" if program else "asset"]
            job_id = uuid4().hex
            job_dir = self._job_dir(job_id)
            job_dir.mkdir(parents=True, exist_ok=True)
            write_json(job_dir / "context-bundle.json", bundle)

            wt_info = None
            if target["kind"] in ("repo_asset", PROGRAM_PHASE) and (self.registry.repo / ".git").exists():
                wt_info = GitWorktreeWorkflow.create_worktree(
                    self.registry.repo, self.worktrees_dir, job_id, asset_id,
                )

            tier = "escalated" if start_escalated else "fast"
            initial_text = (
                f"Automated compatibility check started for {target['name']} "
                f"(cell revision {bundle['cell_revision']['revision_id']})."
            )
            if instructions:
                initial_text += f"\nOperator note: {instructions.strip()}"

            job = dict(
                id=job_id,
                asset_id=asset_id,
                asset_name=target["name"],
                asset_kind=target["kind"],
                cell_revision_id=bundle["cell_revision"]["revision_id"],
                model_signature=bundle["cell_revision"].get("model_signature"),
                status="running",
                compatible=None,
                model_tier=tier,
                model_id="gemini-4-hydrogen",
                model_label=TIER_LABELS[tier],
                escalated=bool(start_escalated),
                escalation_history=[],
                needs_input_prompt=None,
                summary="Preparing context package and starting compatibility agent…",
                error=None,
                messages=[dict(role="system", text=initial_text, at=utc_now())],
                n100_todos=[],
                git=wt_info or {},
                context_preview=dict(
                    cell_revision_id=bundle["cell_revision"]["revision_id"],
                    active_profile_id=bundle["cell_revision"].get("active_profile_id"),
                    model_signature_short=bundle["cell_revision"].get("model_signature_short"),
                    findings=target.get("findings") or [],
                    excluded_active_files=[
                        f for c in (bundle.get("active_work_claims") or []) for f in (c.get("files") or [])
                    ],
                ),
                created_at=utc_now(),
                updated_at=utc_now(),
            )
            self._spawn_turn(job, bundle, lock)
            return job
        except Exception:
            lock.release()
            raise

    def send_message(self, job_id, text):
        msg = str(text or "").strip()
        if not msg:
            raise ValueError("Enter a reply message for the agent.")
        job = self.get_job(job_id)
        if job["status"] == "reverted":
            raise RuntimeError("This job's commit has already been reverted. Start a new check.")
        lock = self._target_lock(job["asset_id"], job.get("asset_kind") == PROGRAM_PHASE)
        if not lock.acquire(blocking=False):
            raise RuntimeError("This agent is currently busy processing a turn.")
        try:
            job = self.get_job(job_id)
            bundle = self._job_bundle(job)
            job["messages"].append(dict(role="user", text=msg, at=utc_now()))
            job["needs_input_prompt"] = None
            job["status"] = "running"
            job["error"] = None
            self._spawn_turn(job, bundle, lock)
            return job
        except Exception:
            lock.release()
            raise

    def escalate_job(self, job_id, reason=""):
        job = self.get_job(job_id)
        if job["status"] == "reverted":
            raise RuntimeError("Cannot escalate a reverted job.")
        lock = self._target_lock(job["asset_id"], job.get("asset_kind") == PROGRAM_PHASE)
        if not lock.acquire(blocking=False):
            raise RuntimeError("This agent is currently busy processing a turn.")
        try:
            job = self.get_job(job_id)
            bundle = self._job_bundle(job)
            why = str(reason or "").strip() or "Operator requested escalation to a stronger reasoning model."
            self._apply_escalation(job, why, triggered_by="operator")
            job["needs_input_prompt"] = None
            job["status"] = "running"
            job["error"] = None
            self._spawn_turn(job, bundle, lock)
            return job
        except Exception:
            lock.release()
            raise

    def revert_job(self, job_id):
        job = self.get_job(job_id)
        if job.get("asset_kind") == PROGRAM_PHASE:
            raise ValueError("This program check has no applied Git changes to revert.")
        lock = self._target_lock(job["asset_id"])
        if not lock.acquire(blocking=False):
            raise RuntimeError("Wait until the active agent turn finishes before reverting.")
        try:
            job = self.get_job(job_id)
            git_info = job.get("git") or {}
            apply_sha = git_info.get("apply_commit_sha")
            if not apply_sha or not git_info.get("applied_to_main"):
                raise ValueError("This job has no applied Git commit on the main checkout to revert.")
            if job["status"] == "reverted":
                raise ValueError("This job's commit has already been reverted.")
            revert_sha = GitWorktreeWorkflow.revert_commit(
                self.registry.repo, apply_sha, git_info.get("changed_files") or [],
            )
            git_info["reverted"] = True
            git_info["revert_commit_sha"] = revert_sha
            job["git"] = git_info
            job["status"] = "reverted"
            job["compatible"] = False
            job["summary"] = f"Reverted applied commit {apply_sha[:7]} via {revert_sha[:7]}."
            job["messages"].append(dict(role="system", text=job["summary"], at=utc_now()))
            verification = self.registry.read_verification(job["asset_id"])
            if verification and verification.get("job_id") == job_id:
                self.registry.delete_verification(job["asset_id"])
            self._save_job(job)
            return job
        finally:
            lock.release()

    @staticmethod
    def _apply_escalation(job, reason, *, triggered_by):
        from_label = job.get("model_label") or TIER_LABELS.get(job.get("model_tier", "fast"))
        job["model_tier"] = "escalated"
        job["model_label"] = TIER_LABELS["escalated"]
        job["escalated"] = True
        event = dict(
            at=utc_now(),
            triggered_by=triggered_by,
            from_model=from_label,
            to_model=job["model_label"],
            reason=reason,
        )
        job.setdefault("escalation_history", []).append(event)
        job["messages"].append(dict(
            role="system",
            text=f"Escalated ({triggered_by}) from {from_label} → {job['model_label']}: {reason}",
            at=utc_now(),
        ))

    def _spawn_turn(self, job, bundle, lock):
        job_id = job["id"]
        with self._lock:
            self._active_jobs.add(job_id)

        def worker():
            try:
                self._execute_turn(job_id, bundle)
            finally:
                with self._lock:
                    self._active_jobs.discard(job_id)
                lock.release()

        try:
            self._save_job(job)
            Thread(target=worker, daemon=True).start()
        except Exception:
            with self._lock:
                self._active_jobs.discard(job_id)
            raise

    def _fail_job(self, job, wt_path, summary, error):
        job["status"] = "failed"
        job["error"] = error
        job["summary"] = summary
        if wt_path and Path(wt_path).is_dir():
            GitWorktreeWorkflow.cleanup_worktree(self.registry.repo, wt_path)
        self._save_job(job)

    def _execute_turn(self, job_id, bundle):
        job = read_json(self._job_path(job_id))
        program = job.get("asset_kind") == PROGRAM_PHASE
        wt_path = (job.get("git") or {}).get("worktree_path")
        log_path = self._job_dir(job_id) / "agent-stderr.log"

        try:
            if program and wt_path and not Path(wt_path).is_dir():
                # A completed review releases its checkout. Follow-up turns reuse its branch.
                _run_git(self.registry.repo, ["worktree", "add", wt_path, job["git"]["branch"]])
            response = self.runner(job, bundle, wt_path, log_path)
        except Exception as first_error:
            if job["model_tier"] == "fast" and "not found" not in str(first_error).lower():
                self._apply_escalation(
                    job,
                    f"Automatic fallback after Tier-1 error: {first_error}",
                    triggered_by="auto_retry",
                )
                self._save_job(job)
                try:
                    response = self.runner(job, bundle, wt_path, log_path)
                except Exception as second_error:
                    self._fail_job(
                        job, wt_path,
                        f"Agent failed after escalation: {second_error}",
                        str(second_error),
                    )
                    return
            else:
                self._fail_job(job, wt_path, f"Agent failed: {first_error}", str(first_error))
                return

        if response.get("status") == "escalate" and job["model_tier"] == "fast":
            reason = response.get("escalation_reason") or response.get("summary") or "Agent requested stronger model."
            if response.get("summary"):
                job["messages"].append(dict(
                    role="assistant",
                    model=response.get("model_label") or job["model_label"],
                    text=response["summary"],
                    at=utc_now(),
                ))
            self._apply_escalation(job, reason, triggered_by="agent")
            self._save_job(job)
            try:
                response = self.runner(job, bundle, wt_path, log_path)
            except Exception as esc_error:
                self._fail_job(job, wt_path, f"Escalated agent failed: {esc_error}", str(esc_error))
                return

        if response.get("model_id"):
            job["model_id"] = response["model_id"]
        if response.get("model_label"):
            job["model_label"] = response["model_label"]
        job["summary"] = response.get("summary") or job["summary"]
        job["compatible"] = bool(response.get("compatible", False))
        if program:
            evidence = bundle["evidence"]
            job["compatible"] = (job["compatible"] and bundle["program"]["compatibility"] == "compatible"
                                 and len(evidence) == bundle["program"]["total_entries"]
                                 and all(item["matches_active_scope"] for item in evidence))
        job["messages"].append(dict(
            role="assistant",
            model=job["model_label"],
            text=job["summary"],
            actions_taken=response.get("actions_taken") or [],
            at=utc_now(),
        ))

        if not program:
            todos = append_n100_todos(
                self.registry.repo, job["asset_id"], job["id"], response.get("n100_todos") or [],
            )
            if todos:
                job.setdefault("n100_todos", []).extend(todos)

        if response.get("status") == "needs_input":
            question = response.get("question") or response.get("summary") or "Additional operator input requested."
            job["status"] = "needs_input"
            job["needs_input_prompt"] = question
            if question != job["summary"]:
                job["messages"].append(dict(
                    role="assistant",
                    model=job["model_label"],
                    text=f"Question for operator: {question}",
                    kind="question",
                    at=utc_now(),
                ))
            self._save_job(job)
            return

        if response.get("status") == "failed":
            self._fail_job(job, wt_path, job["summary"], job["summary"])
            return

        # Finalize any worktree edits cleanly on completion.
        if program:
            GitWorktreeWorkflow.cleanup_worktree(self.registry.repo, wt_path)
        elif wt_path and Path(wt_path).is_dir():
            git_result = GitWorktreeWorkflow.finalize_changes(
                self.registry.repo,
                wt_path,
                job["git"]["branch"],
                job["asset_id"],
                job["summary"],
                active_claims=bundle.get("active_work_claims") or [],
            )
            job["git"].update(git_result)
            if git_result.get("blocked_files"):
                blocked_names = ", ".join(item["path"] for item in git_result["blocked_files"])
                job["messages"].append(dict(
                    role="system",
                    text=f"Blocked protected/claimed file edits: {blocked_names}",
                    at=utc_now(),
                ))
            if git_result.get("changed_files") and not git_result.get("applied_to_main"):
                job["status"] = "branch_ready"
                job["needs_input_prompt"] = None
                GitWorktreeWorkflow.cleanup_worktree(self.registry.repo, wt_path)
                self._save_job(job)
                return
            GitWorktreeWorkflow.cleanup_worktree(self.registry.repo, wt_path)

        job["status"] = "completed"
        job["needs_input_prompt"] = None
        if not program and job["compatible"]:
            self.registry.save_verification(job["asset_id"], dict(
                asset_id=job["asset_id"],
                cell_revision_id=job["cell_revision_id"],
                model_signature=job.get("model_signature"),
                compatible=True,
                summary=job["summary"],
                job_id=job["id"],
                verified_at=utc_now(),
            ))
        self._save_job(job)
