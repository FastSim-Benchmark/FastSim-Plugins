"""Fail before simulation when the selected model contract is not installed."""
from importlib import metadata, util

from packaging.version import Version


def check_model_runtime(configuration):
    for binding in configuration.get("plugins", {}).values():
        component = str(binding.get("use", "")).split("@")[0]
        if component not in {"plugin://fastsim/model", "plugin://fastsim/model-paused"}:
            continue
        config = binding.get("config", {})
        if component == "plugin://fastsim/model-paused":
            if config.get("scheduling", {}).get("mode", "sequential") != "sequential":
                raise ValueError("model-paused requires sequential scheduling")
            if util.find_spec("fastsim.api.physics_pause") is None:
                raise ValueError("model-paused requires the public Core physics.pause@1 capability")
            # The selected manifest/factory and its service requirement are
            # checked by Core compilation. Never replace this selection with
            # the ordinary unpaused Model component on older installations.
            continue
        policy = config.get("policy", {})
        identity = policy.get("identity", str(policy.get("use", "")).split("@")[0])
        frozen = config.get("scheduling", {}).get("pause_simulation_during_inference", False)
        if identity != "model-adapter://fastsim/configured-sdk" and not frozen:
            continue
        try:
            installed = metadata.version("fastsim-plugin-model")
        except metadata.PackageNotFoundError:
            raise ValueError("The selected model deployment requires fastsim-plugin-model") from None
        if Version(installed) < Version("0.2.11"):
            raise ValueError(
                "Selected deployment requires Model Host >=0.2.11 for configured observation channels/frozen inference; "
                f"installed {installed}. Stock 0.2.9 cannot run this deployment. "
                "Install a compatible validated host or supply a compatible model deployment; evaluation does not "
                "modify the Model package or silently disable inference freeze."
            )
        if frozen:
            raise ValueError("Legacy physics.hold inference is not selected by this CLI workflow; "
                             "select plugin://fastsim/model-paused with public physics.pause@1 instead")
