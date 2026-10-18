"""Generate machine-local registry paths from installed packages and an asset volume."""
from importlib import resources
from pathlib import Path

import yaml


def create_project(output, asset_root, asset_indexes, *, component_modules=()):
    output = Path(output).resolve()
    root = Path(asset_root).resolve()
    registries = []
    trusted = {str(root)}
    for i, value in enumerate(asset_indexes):
        path = Path(value).resolve()
        if not path.is_file() or not path.is_relative_to(root):
            raise ValueError("Asset indexes must exist under the configured asset volume")
        registries.append(dict(name="assets-" + str(i), path=str(path)))
    modules = ("fastsim_plugin_mission", "fastsim_plugin_model", "fastsim_plugin_record",
               "fastsim_plugin_visualizer", "fastsim_plugin_replay", "fastsim_model_bridge", *component_modules)
    for module in dict.fromkeys(modules):
        try:
            package = resources.files(module)
        except ModuleNotFoundError:
            if module == "fastsim_plugin_mission" or module in component_modules:
                raise
            continue
        path = Path(str(package)) / "catalog/index.yaml"
        if not path.is_file():
            raise ValueError("Installed component index is missing: " + module)
        registries.append(dict(name=module.replace("_", "-"), path=str(path)))
        trusted.add(str(path.parent.parent))
    # Explicit provider packages avoid loading unrelated or shadowed catalogs
    # from a worker's inherited Python environment.
    document = dict(schema="fastsim-project/1", installed_packages=False, offline=True,
                    cache_dir=str(output.parent / "compiled-cache"), registries=registries,
                    trusted_roots=sorted(trusted))
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(yaml.safe_dump(document, sort_keys=False))
    return output
