"""Resolve one RPL entry and own the real inference service lifecycle.

The RPL entry owns all model/execution semantics. Machine bindings only select
installed resources, interpreters, ports and process environment. No simulator,
asset preparation, scoring or Record implementation is contained here.
"""

from __future__ import annotations

import copy
import math
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import yaml

from .artifacts import atomic_bytes, read_json, sha256, write_json


_BINDINGS = {
    "repository_root", "checkpoint_directory", "model_python", "sdk_python", "urdf",
    "ik_config_directory", "binding_profile", "ports", "startup_timeout_s", "shutdown_timeout_s",
    "environment", "model_environment", "sdk_environment", "inference_timeout_s",
    "joint_target_bindings",
    "camera_mount_bindings",
}


def _camera_mount_bindings(value, aliases):
    if value is None:
        return None
    if not isinstance(value, dict) or not value or set(value) - set(aliases):
        raise ValueError("camera_mount_bindings must name existing sensor aliases")
    result = {}
    for alias, binding in value.items():
        if not isinstance(binding, dict) or set(binding) != {"mount", "pose"}:
            raise ValueError("camera_mount_bindings permits only mount and pose; sensor use/parameters remain unchanged")
        mount, pose = binding["mount"], binding["pose"]
        if not isinstance(mount, str) or not mount or ".links." not in mount:
            raise ValueError("camera mount must name a source component link")
        if not isinstance(pose, dict) or set(pose) != {"xyz_m", "quat_xyzw"}:
            raise ValueError("camera mount pose requires xyz_m and quat_xyzw")
        for name, size in (("xyz_m", 3), ("quat_xyzw", 4)):
            values = pose[name]
            if (not isinstance(values, (list, tuple)) or len(values) != size
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in values)):
                raise ValueError("camera mount pose must contain finite numeric coordinates")
        if abs(sum(v*v for v in pose["quat_xyzw"])-1.) > 1e-6:
            raise ValueError("camera mount quaternion must be unit length")
        result[alias] = copy.deepcopy(binding)
    return result


def validate_camera_mount_bindings(source, project, cfg, *, source_path):
    values = cfg.get("rpl_runtime", {}).get("camera_mount_bindings")
    if values is None:
        return None
    template = yaml.safe_load((Path(__file__).parent / "rpl_profiles/g2-official.yaml").read_text())
    bindings = _camera_mount_bindings(values, template["sensor_definitions"])
    from fastsim.config import load_project
    from .artifacts import plain

    context = load_project(source_path, project_file=project)
    receipts = {}
    for alias, binding in bindings.items():
        entity, link = binding["mount"].rsplit(".links.", 1)
        if "." not in entity:
            raise ValueError("Camera mount must name a source-declared component entity")
        group, name = entity.split(".", 1)
        definition = source.get("scenario", {}).get("scene", {}).get(group, {}).get(name)
        if not isinstance(definition, dict) or not definition.get("use"):
            raise ValueError("Camera mount entity is not declared in source YAML: " + entity)
        selected = context.registry.resolve(definition["use"], source.get("backend", "isaaclab"))
        if link not in plain(selected.manifest.semantics).get("links", ()):
            raise ValueError("Camera mount link is not declared by the source component: " + binding["mount"])
        receipts[alias] = dict(binding, component=selected.manifest.identity,
            version=str(selected.manifest.version), manifest_sha256=selected.manifest.digest)
    return dict(schema="fastsim-rpl-source-camera-mount-bindings/1", sensors=receipts)


def _joint_target_bindings(value):
    if value is None:
        return None
    if not isinstance(value, dict) or set(value) != {"left", "right"}:
        raise ValueError("joint_target_bindings must declare left and right arm/gripper groups")
    result = {}
    for side, parts in value.items():
        if (not isinstance(parts, dict) or set(parts) != {"arm", "gripper"}
                or any(not isinstance(name, str) or not name.strip() for name in parts.values())):
            raise ValueError("joint_target_bindings requires nonempty arm and gripper group names")
        result[side] = dict(parts)
    if len({name for parts in result.values() for name in parts.values()}) != 4:
        raise ValueError("joint_target_bindings groups must be disjoint named resources")
    return result


def validate_joint_target_bindings(source, project, cfg, *, source_path):
    """Check the selected Core manifest, without creating or renaming resources."""
    groups = _joint_target_bindings(cfg.get("rpl_runtime", {}).get("joint_target_bindings"))
    if groups is None:
        return None
    from fastsim.config import load_project
    from .artifacts import plain
    from .model_backends.rpl_hybrid import G2_TARGET_JOINTS

    alias = cfg["model_plugin"]["bindings"]["robot"]
    definition = source.get("scenario", {}).get("scene", {}).get("robots", {}).get(alias)
    if not definition or not definition.get("use"):
        raise ValueError("RPL joint targets require the source's explicitly bound robot: " + str(alias))
    selected = load_project(source_path, project_file=project).registry.resolve(
        definition["use"], source.get("backend", "isaaclab"))
    semantics = plain(selected.manifest.semantics)
    resolved = {}
    for side, parts in groups.items():
        resolved[side] = {}
        for part, group in parts.items():
            expected = G2_TARGET_JOINTS[side][:-1] if part == "arm" else G2_TARGET_JOINTS[side][-1:]
            axes = tuple(semantics.get("groups", {}).get(group, ()))
            units = tuple(semantics.get("joint_units", {}).get(name) for name in axes)
            if axes != expected or units != (("rad",) * 7 if part == "arm" else ("m",)):
                raise ValueError("RPL source target group axis order/units do not match: " + group)
            resolved[side][part] = dict(resource_group=group, joint_names=list(axes), units=list(units))
    return dict(schema="fastsim-rpl-source-joint-target-bindings/1", entity_id="robots." + alias,
                component=selected.manifest.identity, version=str(selected.manifest.version),
                manifest_sha256=selected.manifest.digest, targets=resolved)


def _path(value, base):
    path = Path(value).expanduser()
    return (Path(base) / path).resolve() if not path.is_absolute() else path.resolve()


def _interpreter_path(value, base):
    """Keep a venv's bin/python entry point instead of following its symlink.

    Python discovers pyvenv.cfg from the invoked executable's directory. Resolving
    that link selects the base interpreter and silently drops the venv packages.
    """
    path = Path(value).expanduser()
    return Path(os.path.abspath(path if path.is_absolute() else Path(base) / path))


def _positive(value, name):
    if type(value) not in (int, float) or not 0 < value < float("inf"):
        raise ValueError(name + " must be finite and positive")
    return float(value)


def _port(value, name):
    if type(value) is not int or not 0 < value < 65536:
        raise ValueError(name + " must be a TCP port from 1 to 65535")
    return value


def prepare_rpl_runtime(cfg, *, base):
    """Generate an auditable deployment without starting a process (also analyze)."""
    reference = cfg.get("rpl_inference")
    if reference is None:
        if "rpl_runtime" in cfg:
            raise ValueError("rpl_runtime requires rpl_inference")
        return
    conflicting = {"model_deployment", "model_plugin", "model_provenance", "sensor_definitions",
                   "runtime_overrides", "cameras"} & set(cfg)
    if conflicting:
        raise ValueError("rpl_inference cannot be combined with manual deployment fields: "
                         + ", ".join(sorted(conflicting)))
    options = copy.deepcopy(cfg.get("rpl_runtime", {}))
    if not isinstance(options, dict):
        raise ValueError("rpl_runtime must be a machine-binding mapping")
    if set(options) - _BINDINGS:
        raise ValueError("Unknown rpl_runtime machine bindings: " + str(set(options) - _BINDINGS))
    if not options.get("repository_root"):
        raise ValueError("rpl_runtime.repository_root must name the installed robot-policy-lab checkout")
    repository = _path(options["repository_root"], base)
    if not repository.is_dir():
        raise FileNotFoundError(repository)
    profile = options.get("binding_profile", "g2-official@1")
    if profile != "g2-official@1":
        raise ValueError("Unsupported RPL robot binding profile: " + str(profile))
    joint_groups = _joint_target_bindings(options.get("joint_target_bindings"))
    profile_path = Path(__file__).parent / "rpl_profiles/g2-official.yaml"
    template = yaml.safe_load(profile_path.read_text())
    camera_mounts = _camera_mount_bindings(options.get("camera_mount_bindings"), template["sensor_definitions"])
    generated = Path(cfg["output_directory"]) / "generated-rpl"
    generated.mkdir(parents=True, exist_ok=True)
    selection = reference if isinstance(reference, dict) else {"uri": reference}
    if set(selection) - {"uri", "local", "sha256", "instruction", "checkpoint_uri"}:
        raise ValueError("rpl_inference accepts uri/local/sha256/instruction/checkpoint_uri; unsupported selection is not ignored")
    checkpoint = options.get("checkpoint_directory")
    if isinstance(checkpoint, str):
        checkpoint = {"local": str(_path(checkpoint, base))}
    elif checkpoint is not None:
        checkpoint = dict(checkpoint)
        checkpoint["local"] = str(_path(checkpoint["local"], base))
    from .rpl_entry import resolve_rpl_entry

    connection = dict(cfg.get("oss", {}))
    if connection.get("credentials_file"):
        connection["credentials_file"] = str(_path(connection["credentials_file"], base))
    if cfg.get("s3_endpoint"):
        connection.setdefault("endpoint_url", cfg["s3_endpoint"])
    contract = resolve_rpl_entry(
        {key: value for key, value in selection.items() if key not in ("instruction", "checkpoint_uri")},
        repository_root=repository, cache_directory=generated / "cache",
        s3_config=connection, checkpoint_directory=checkpoint,
        instruction=selection.get("instruction"),
        checkpoint_uri=selection.get("checkpoint_uri"),
    )
    if contract.get("schema") != "fastsim-rpl-inference-contract/1":
        raise ValueError("Unsupported resolved RPL inference contract")
    resources = contract.setdefault("resources", {})
    for key in ("urdf", "ik_config_directory"):
        supplied = options.get(key)
        existing = resources.get(key)
        value = supplied or (existing.get("path") if isinstance(existing, dict) else existing)
        if not value:
            raise ValueError("Provide machine resource rpl_runtime." + key)
        path = _path(value, base)
        present = path.is_file() if key == "urdf" else path.is_dir()
        if not present:
            raise FileNotFoundError(path)
        if (key == "urdf" and isinstance(existing, dict) and existing.get("sha256") is not None
                and sha256(path) != existing["sha256"]):
            raise ValueError("Machine URDF bytes do not match the RPL robot resource contract")
        resources[key] = dict(existing if isinstance(existing, dict) else {}, path=str(path),
                              **({"sha256": sha256(path)} if key == "urdf" else {}))
        if supplied:
            resources[key]["binding_source"] = "explicit_machine_resource"
    contract["machine_binding"] = dict(repository_root=str(repository), binding_profile=profile,
                                       binding_profile_sha256=sha256(profile_path))
    if joint_groups is not None:
        contract["machine_binding"]["joint_target_bindings"] = joint_groups
    if camera_mounts is not None:
        contract["machine_binding"]["camera_mount_bindings"] = camera_mounts
    contract_path = generated / "contract.json"
    if contract_path.exists():
        if read_json(contract_path) != contract:
            raise ValueError("Resolved RPL contract differs from the existing output; choose a new output directory")
    else:
        write_json(contract_path, contract)
    runtime = contract.get("runtime", {})
    model = contract["model"]
    model_python = options.get("model_python") or runtime.get("model_python")
    if isinstance(model_python, dict):
        model_python = model_python.get(model)
    if not model_python:
        raise ValueError("Provide rpl_runtime.model_python or an RPL runtime model_python profile")
    model_python = _interpreter_path(model_python, base)
    sdk_python = _interpreter_path(options.get("sdk_python") or runtime.get("sim_python") or sys.executable, base)
    for path in (model_python, sdk_python):
        if not path.is_file():
            raise FileNotFoundError(path)
    ports = dict(options.get("ports", {}))
    if set(ports) - {"native", "sdk"}:
        raise ValueError("rpl_runtime.ports only accepts native and sdk")
    native_port = _port(ports.get("native", runtime.get("ports", {}).get(model, 50051)), "native port")
    sdk_port = _port(ports.get("sdk", 8000), "sdk port")
    if native_port == sdk_port:
        raise ValueError("RPL native and SDK service ports must differ")
    deployment = {key: copy.deepcopy(template[key]) for key in ("model_plugin", "sensor_definitions", "cameras")}
    deployment["schema"] = "fastsim-model-evaluation-deployment/1"
    for alias, mount in (camera_mounts or {}).items():
        deployment["sensor_definitions"][alias].update(copy.deepcopy(mount))
    plugin = deployment["model_plugin"]["config"]
    from .sdk_adapter import ADAPTER_ID, ADAPTER_VERSION

    # The binding profile owns robot channels and targets. The adapter selector
    # must name this distribution's factory rather than a historical profile pin.
    plugin["policy"]["use"] = f"{ADAPTER_ID}@{ADAPTER_VERSION}"
    plugin["policy"]["config"]["instruction"] = contract["instruction"]
    split_targets = None
    if joint_groups is not None:
        targets = plugin["policy"]["config"]["targets"]
        split_targets, generated_targets = {}, {}
        for side, parts in joint_groups.items():
            split_targets[side] = {}
            for part, group in parts.items():
                name = side + "_" + part
                split_targets[side][part] = name
                generated_targets[name] = dict(targets[side], resource_group=group)
        plugin["policy"]["config"]["targets"] = generated_targets
    timeout = _positive(options.get("inference_timeout_s", 120), "inference_timeout_s")
    plugin["transport"]["config"].update(endpoint=f"http://127.0.0.1:{sdk_port}", timeout_s=timeout+30)
    ticks = contract["timing"]["ticks_per_row"]
    plugin["scheduling"].update(horizon_frames=ticks, trigger_after_applied_frames=ticks,
                                inference_timeout_s=timeout)
    channels = plugin["policy"]["config"]["required_channels"]
    physics_hz, source_hz = contract["timing"]["physics_hz"], contract["timing"]["source_hz"]
    if "physics_hz" in cfg and cfg["physics_hz"] != physics_hz:
        raise ValueError("Batch physics_hz conflicts with the RPL execution contract")
    deployment["runtime_overrides"] = dict(launch_profile="headless", physics_hz=physics_hz, control_hz=physics_hz,
        sensor_hz={channel: source_hz if channel.startswith("sensors.") else physics_hz for channel in channels})
    deployment["model_provenance"] = dict(rpl_contract=str(contract_path), rpl_contract_sha256=sha256(contract_path),
                                        checkpoint=contract["checkpoint"], rpl_sources=contract.get("provenance", {}))
    service = dict(schema="fastsim-evaluation-model-service/1",
        backend="fastsim_plugin_mission.evaluation.model_backends.rpl_hybrid:create_backend", config=dict(
            repository_root=str(repository), rpl_contract=str(contract_path), rpl_contract_sha256=sha256(contract_path),
            model_endpoint=f"127.0.0.1:{native_port}", output_directory=str(generated / "sdk-audit"),
            urdf=resources["urdf"]["path"], urdf_sha256=resources["urdf"]["sha256"],
            ik_config_directory=resources["ik_config_directory"]["path"],
            camera_channels=list(deployment["cameras"].values()), targets=dict(left="left", right="right")))
    if split_targets is not None:
        service["config"]["split_targets"] = split_targets
    for name, value in (("service", service), ("deployment", deployment)):
        atomic_bytes(generated / (name+".yaml"), yaml.safe_dump(value, sort_keys=False, allow_unicode=True).encode())
    cfg["model_deployment"] = dict(uri=str(generated / "deployment.yaml"), sha256=sha256(generated / "deployment.yaml"))
    cfg["physics_hz"] = physics_hz
    cfg["rpl_runtime_resolved"] = dict(
        directory=str(generated), contract=str(contract_path), contract_sha256=sha256(contract_path),
        repository_root=str(repository), native_port=native_port, sdk_port=sdk_port,
        model_python=str(model_python), sdk_python=str(sdk_python),
        startup_timeout_s=_positive(options.get("startup_timeout_s", 600), "startup_timeout_s"),
        shutdown_timeout_s=_positive(options.get("shutdown_timeout_s", 20), "shutdown_timeout_s"),
        environment=options.get("environment", {}), model_environment=options.get("model_environment", {}),
        sdk_environment=options.get("sdk_environment", {}), model=model,
    )


def _port_open(port):
    with socket.socket() as client:
        client.settimeout(.2)
        return client.connect_ex(("127.0.0.1", port)) == 0


def _group_owns_listener(group, port):
    """Linux listener inode ownership, including only this new process group."""
    try:
        rows = []
        for name in ("tcp", "tcp6"):
            table = Path("/proc/net") / name
            if table.exists():
                rows.extend(table.read_text().splitlines()[1:])
        sockets = {row.split()[9] for row in rows
                   if row.split()[3] == "0A" and int(row.split()[1].split(":")[1], 16) == port}
    except (FileNotFoundError, PermissionError) as error:
        raise RuntimeError("Cannot verify inference listener ownership through Linux /proc") from error
    if not sockets:
        return False
    for directory in Path("/proc").iterdir():
        if not directory.name.isdigit():
            continue
        try:
            fields = (directory / "stat").read_text().rsplit(")", 1)[1].split()
            if int(fields[2]) != group:
                continue
            for descriptor in (directory / "fd").iterdir():
                try:
                    link = descriptor.readlink().as_posix()
                except (FileNotFoundError, PermissionError):
                    continue
                if link.startswith("socket:[") and link[8:-1] in sockets:
                    return True
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
    return False


def _terminate(signum, _frame):
    raise SystemExit(128+signum)


class ManagedRPLRuntime:
    """Own only subprocess groups created here, including partial startup failures."""
    def __init__(self, cfg):
        self.settings = cfg.get("rpl_runtime_resolved")
        self.processes = []
        self.previous_sigterm = None
        self.audit = dict(schema="fastsim-rpl-runtime-processes/1", status="prepared", processes=[])

    def _record(self):
        if self.settings:
            write_json(Path(self.settings["directory"]) / "processes.json", self.audit)

    def _environment(self, kind):
        env = dict(os.environ)
        # The simulator's import paths can include binary extensions built for
        # another Python ABI. Model-specific paths must be declared explicitly.
        if kind == "model":
            env.pop("PYTHONPATH", None)
            env.pop("PYTHONHOME", None)
        for values in (self.settings.get("environment", {}), self.settings.get(kind+"_environment", {})):
            if not isinstance(values, dict) or not all(isinstance(k, str) and isinstance(v, str) for k, v in values.items()):
                raise ValueError("RPL environment machine bindings must contain string values")
            env.update(values)
        root = self.settings["repository_root"]
        paths = [str(Path(root) / "src")]
        if kind == "model":
            paths.insert(0, str(Path(root) / "repos/OpenTau/src"))
        env["PYTHONPATH"] = os.pathsep.join(paths) + os.pathsep + env.get("PYTHONPATH", "")
        return env

    def _spawn(self, kind, command, port, env):
        if _port_open(port):
            raise RuntimeError(f"Refusing to replace existing process on port {port}")
        path = Path(self.settings["directory"]) / (kind+".log")
        with path.open("ab") as log:
            process = subprocess.Popen(command, env=env, cwd=self.settings["repository_root"],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        record = dict(kind=kind, pid=process.pid, process_group=process.pid, port=port, command=command, log=str(path),
                      started_wall_s=time.time(), status="starting")
        self.processes.append((process, record))
        self.audit["processes"].append(record)
        self._record()
        deadline = time.monotonic()+self.settings["startup_timeout_s"]
        while not (_port_open(port) and _group_owns_listener(process.pid, port)):
            if process.poll() is not None:
                raise RuntimeError(f"Owned {kind} process exited before readiness; see {path}")
            if time.monotonic() >= deadline:
                raise TimeoutError(f"Owned {kind} service readiness timed out; see {path}")
            time.sleep(.1)
        if process.poll() is not None:
            raise RuntimeError(f"Owned {kind} process exited during readiness; see {path}")
        record.update(status="ready", ready_wall_s=time.time())
        self._record()

    def start(self):
        if not self.settings:
            return
        try:
            if threading.current_thread() is threading.main_thread():
                self.previous_sigterm = signal.getsignal(signal.SIGTERM)
                signal.signal(signal.SIGTERM, _terminate)
            contract = read_json(self.settings["contract"])
            if sha256(self.settings["contract"]) != self.settings["contract_sha256"]:
                raise ValueError("Resolved RPL contract changed before service startup")
            root = Path(self.settings["repository_root"])
            server = root / "integrations/fastsim_opentau/server.py"
            if not server.is_file():
                raise FileNotFoundError(server)
            from .rpl_checkpoint import prepare_serving_checkpoint

            checkpoint = prepare_serving_checkpoint(contract, Path(self.settings["directory"]) / "serving-checkpoint")
            command = [self.settings["model_python"], str(server), "--checkpoint", str(checkpoint),
                       "--host", "127.0.0.1", "--port", str(self.settings["native_port"])]
            if contract.get("normalization_dataset_repo_id"):
                command += ["--dataset-repo-id", contract["normalization_dataset_repo_id"]]
            self.audit.update(status="starting", contract_sha256=self.settings["contract_sha256"])
            self._spawn("native", command, self.settings["native_port"], self._environment("model"))
            env = self._environment("sdk")
            env["FASTSIM_EVALUATION_MODEL_CONFIG"] = str(Path(self.settings["directory"]) / "service.yaml")
            command = [self.settings["sdk_python"], "-m", "fastsim_model", "serve",
                "fastsim_plugin_mission.evaluation.model_service:infer", "--reset",
                "fastsim_plugin_mission.evaluation.model_service:reset", "--host", "127.0.0.1", "--port",
                str(self.settings["sdk_port"]), "--name", "mission-rpl", "--model-version",
                self.settings["contract_sha256"][:12], "--request-timeout", "180", "--session-timeout", "3600"]
            self._spawn("sdk", command, self.settings["sdk_port"], env)
            self.audit.update(status="ready")
            self._record()
        except BaseException as error:
            self.audit.update(status="startup_failed", error=repr(error))
            self._record()
            self.close()
            raise

    def close(self):
        if not self.settings:
            return
        for process, record in reversed(self.processes):
            if record.get("status") == "stopped":
                continue
            try:
                # Each child started a new session whose group is its PID.
                # An exited parent may still have owned Torch/SDK descendants.
                os.killpg(process.pid, signal.SIGTERM)
                if process.poll() is None:
                    process.wait(timeout=self.settings["shutdown_timeout_s"])
                deadline = time.monotonic()+self.settings["shutdown_timeout_s"]
                while time.monotonic() < deadline:
                    try:
                        os.killpg(process.pid, 0)
                    except ProcessLookupError:
                        break
                    time.sleep(.05)
                else:
                    os.killpg(process.pid, signal.SIGKILL)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                if process.poll() is None:
                    process.wait(timeout=self.settings["shutdown_timeout_s"])
            except ProcessLookupError:
                if process.poll() is None:
                    process.wait()
            record.update(status="stopped", return_code=process.poll(), stopped_wall_s=time.time())
        self.audit.update(status="startup_failed_cleaned" if self.audit["status"].startswith("startup_failed") else "stopped",
                          stopped_wall_s=time.time())
        self._record()
        if self.previous_sigterm is not None:
            signal.signal(signal.SIGTERM, self.previous_sigterm)
            self.previous_sigterm = None
