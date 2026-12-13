VALID_ACTIONS = {"PICK", "IGNORE"}


def decide(qr_id: str, registry: dict, robot_ready: bool) -> str:
    if not qr_id or not robot_ready:
        return "NO_ACTION"

    item = registry.get(qr_id)
    if item is None:
        return "NO_ACTION"

    action = item.get("allowed_action", "NO_ACTION")
    if action not in VALID_ACTIONS:
        return "NO_ACTION"

    return action
