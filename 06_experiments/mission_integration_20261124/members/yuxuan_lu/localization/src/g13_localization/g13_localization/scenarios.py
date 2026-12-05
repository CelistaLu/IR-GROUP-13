"""Validated scene selection; runtime never reads target ground-truth JSON."""
import hashlib
import math
from pathlib import Path
import yaml


def load_scenario(config, name, simulation_dir):
    data = yaml.safe_load(Path(config).read_text())
    if name not in data:
        raise ValueError(f'Unknown scenario {name!r}; choose from {sorted(data)}')
    selected = data[name]
    if set(selected) != {'world_file', 'spawn', 'targets'}:
        raise ValueError('scenario accepts only world_file, spawn and targets')
    root = Path(simulation_dir).expanduser().resolve()
    world = (root / selected['world_file']).resolve()
    if not world.is_relative_to(root) or not world.is_file():
        raise ValueError(f'Missing or external A world: {world}')
    spawn = selected['spawn']
    if len(spawn) != 4 or not all(math.isfinite(float(x)) for x in spawn):
        raise ValueError('spawn must contain finite x, y, z, yaw')
    targets = selected['targets']
    if not isinstance(targets, dict) or not targets or not all(
            isinstance(k, str) and k and v in ('ELECTRIC', 'VALVE', 'EXIT')
            for k, v in targets.items()):
        raise ValueError('target inventory must map nonempty string IDs to classes')
    return {'name': name, 'world': world, 'spawn': list(map(float, spawn)),
            'required_ids': list(targets), 'required_classes': list(targets.values())}


def file_digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()
