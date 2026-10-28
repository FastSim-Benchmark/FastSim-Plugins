"""Read-only observer naming under Core's public lifecycle ordering."""

# Core prepares data consumers in instance-name order. Record must subscribe
# and start its capture worker before the observer reads large scene geometry.
OBSERVER_INSTANCE = "recorded_mission_evaluation"
OBSERVER_INSTANCES = (OBSERVER_INSTANCE, "mission_evaluation")


def action_evaluation_settings(document):
    plugins = document.get("plugins", {})
    for name in OBSERVER_INSTANCES:
        if name in plugins:
            return plugins[name].get("config", {}).get("action_evaluation", {})
    return {}
