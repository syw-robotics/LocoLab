"""Scene settings shared by the live viewer and offline renderer."""

import re

_RANGES = {
    "gridRadius": (1, 50),
    "gridSize": (0.1, 5),
    "exposure": (0.25, 2),
    "key": (0, 2),
    "fill": (0, 2),
    "rim": (0, 2),
    "environment": (0, 2),
    "roughness": (0, 1),
    "metalness": (0, 1),
    "floorRoughness": (0, 1),
}


def _color(value):
    return isinstance(value, str) and re.fullmatch(r"#[0-9a-fA-F]{6}", value)


def _layer_settings(values):
    if not isinstance(values, dict):
        raise ValueError("Expected a layer object")
    for key, value in values.items():
        if key in ("visible", "point_cloud", "origin", "frustum") and isinstance(value, bool):
            continue
        if key == "opacity" and type(value) in (int, float) and 0 <= value <= 1:
            continue
        if key == "color" and (value is None or _color(value)):
            continue
        if key == "colors" and isinstance(value, dict) and all(_color(c) for c in value.values()):
            continue
        raise ValueError(f"Invalid layer setting: {key}")
    return values


def _appearance(settings):
    if not isinstance(settings, dict):
        raise ValueError("Expected an appearance object")
    # Older scene files had two additional ground material controls.
    settings = {k: v for k, v in settings.items() if k not in ("floorMetalness", "floorReflectivity")}
    for key, value in settings.items():
        if key in _RANGES:
            low, high = _RANGES[key]
            if type(value) in (int, float) and low <= value <= high:
                continue
        elif key in ("grid", "shadows") and isinstance(value, bool):
            continue
        elif key == "gridStyle" and value in ("square", "cross"):
            continue
        elif key == "terrainColor" and _color(value):
            continue
        elif key == "theme" and value in ("Pearl", "Onyx", "Sky", "Sand"):
            continue
        elif key == "tone" and value in ("Neutral", "ACES", "Linear"):
            continue
        elif key == "layers" and isinstance(value, dict):
            for layer in value.values():
                _layer_settings(layer)
            continue
        raise ValueError(f"Invalid Studio setting: {key}")
    return settings
