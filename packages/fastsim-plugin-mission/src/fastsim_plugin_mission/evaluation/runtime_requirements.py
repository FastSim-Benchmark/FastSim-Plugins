"""Fail before simulation when the selected model contract is not installed."""
from importlib import metadata, util

from packaging.version import Version


def check_model_runtime(configuration):
    for binding in configuration.get("plugins", {}).values():
        if str(binding.get("use", "")).split("@")[0] != "plugin://fastsim/model":
            continue
        config = binding.get("config", {})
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
        if frozen and util.find_spec("fastsim.api.physics_hold") is None:
            raise ValueError("Frozen inference requires a Core build providing physics.hold@1; "
                             "the package version alone does not establish this capability")
