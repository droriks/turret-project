"""Read the course positions file in MicroPython for the field display."""
import json
import math

MAX_BYTES = 16384

def _number(row, key, where):
    value = row.get(key)
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("%s.%s must be a finite number" % (where, key))
    return value

def _point(row, where, elevated):
    if not isinstance(row, dict):
        raise ValueError("%s must be an object" % where)
    radius = _number(row, "r", where)
    if radius < 0:
        raise ValueError("%s.r must be nonnegative" % where)
    point = {"r": radius, "theta": _number(row, "theta", where)}
    if elevated:
        point["z"] = _number(row, "z", where)
    return point

def validate(doc):
    if not isinstance(doc, dict):
        raise ValueError("Expected a JSON object")
    teams = doc.get("turrets")
    globes = doc.get("globes")
    if not isinstance(teams, dict) or not teams or not isinstance(globes, list):
        raise ValueError("Expected a nonempty turrets object and a globes array")
    clean = {}
    for name, row in teams.items():
        if not isinstance(name, str) or not name.strip():
            raise ValueError("A team name is empty")
        clean[name] = _point(row, name, False)
    return {"turrets": clean, "globes": [
        _point(row, "globes[%d]" % i, True) for i, row in enumerate(globes)]}

def read_file(path):
    with open(path, "rb") as stream:
        raw = stream.read(MAX_BYTES + 1)
    if len(raw) > MAX_BYTES:
        raise ValueError("Field file exceeds 16 KiB")
    return validate(json.loads(raw.decode("utf-8")))

def read_board_field():
    try:
        return "positions.json", read_file("positions.json")
    except OSError as exc:
        if not exc.args or exc.args[0] != 2:  # ENOENT
            raise
    return "positions_example.json", read_file("positions_example.json")
