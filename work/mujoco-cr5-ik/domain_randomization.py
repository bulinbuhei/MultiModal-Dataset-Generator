"""Seeded visual domain randomization for MuJoCo grasp scenes."""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np


@dataclass(frozen=True)
class DomainRandomization:
    seed: int | None
    sky_top_rgb: tuple[float, float, float]
    sky_bottom_rgb: tuple[float, float, float]
    floor_rgb_a: tuple[float, float, float]
    floor_rgb_b: tuple[float, float, float]
    table_rgba: tuple[float, float, float, float]
    key_position_m: tuple[float, float, float]
    key_diffuse_rgb: tuple[float, float, float]
    fill_position_m: tuple[float, float, float]
    fill_diffuse_rgb: tuple[float, float, float]
    headlight_ambient_rgb: tuple[float, float, float]
    headlight_diffuse_rgb: tuple[float, float, float]
    object_materials: tuple[tuple[str, tuple[float, float, float, float], float, float], ...]

    def as_dict(self) -> dict:
        return {
            "seed": self.seed,
            "background": {
                "sky_top_rgb": list(self.sky_top_rgb),
                "sky_bottom_rgb": list(self.sky_bottom_rgb),
                "floor_checker_rgb": [list(self.floor_rgb_a), list(self.floor_rgb_b)],
            },
            "lighting": {
                "key": {
                    "position_m": list(self.key_position_m),
                    "diffuse_rgb": list(self.key_diffuse_rgb),
                },
                "fill": {
                    "position_m": list(self.fill_position_m),
                    "diffuse_rgb": list(self.fill_diffuse_rgb),
                },
                "headlight": {
                    "ambient_rgb": list(self.headlight_ambient_rgb),
                    "diffuse_rgb": list(self.headlight_diffuse_rgb),
                },
            },
            "materials": {
                "table_rgba": list(self.table_rgba),
                "objects": [
                    {
                        "name": name,
                        "rgba": list(rgba),
                        "specular": specular,
                        "shininess": shininess,
                    }
                    for name, rgba, specular, shininess in self.object_materials
                ],
            },
        }


def _rounded(values: np.ndarray, digits: int = 5) -> tuple[float, ...]:
    return tuple(float(value) for value in np.round(values, digits))


def _texture_view(model: mujoco.MjModel, name: str) -> np.ndarray:
    texture_id = model.texture(name).id
    address = int(model.tex_adr[texture_id])
    width = int(model.tex_width[texture_id])
    height = int(model.tex_height[texture_id])
    channels = int(model.tex_nchannel[texture_id])
    size = width * height * channels
    return model.tex_data[address:address + size].reshape(height, width, channels)


def _set_sky_gradient(
    model: mujoco.MjModel,
    top: np.ndarray,
    bottom: np.ndarray,
) -> None:
    texture = _texture_view(model, "sky")
    face_height = texture.shape[1] if texture.shape[0] % texture.shape[1] == 0 else texture.shape[0]
    amount = (np.arange(texture.shape[0]) % face_height) / max(1, face_height - 1)
    rows = bottom[None, :] * (1.0 - amount[:, None]) + top[None, :] * amount[:, None]
    texture[..., :3] = np.rint(rows[:, None, :] * 255.0).astype(np.uint8)


def _set_floor_checker(model: mujoco.MjModel, first: np.ndarray, second: np.ndarray) -> None:
    texture = _texture_view(model, "floor_tex")
    y, x = np.indices(texture.shape[:2])
    tile = max(8, texture.shape[1] // 8)
    mask = ((x // tile) + (y // tile)) % 2 == 0
    pixels = np.where(mask[..., None], first, second)
    texture[..., :3] = np.rint(pixels * 255.0).astype(np.uint8)


def _aim_light(model: mujoco.MjModel, name: str, position: np.ndarray) -> None:
    light_id = model.light(name).id
    target = np.array([0.48, -0.02, 0.28])
    direction = target - position
    direction /= np.linalg.norm(direction)
    model.light_pos[light_id] = position
    model.light_dir[light_id] = direction


def apply_domain_randomization(
    model: mujoco.MjModel,
    *,
    seed: int | None,
) -> DomainRandomization:
    """Randomize visual appearance without changing contact or dynamics."""
    random = np.random.default_rng(seed)

    sky_bottom = random.uniform([0.10, 0.13, 0.16], [0.48, 0.54, 0.60])
    sky_top = np.clip(sky_bottom + random.uniform(0.12, 0.30, 3), 0.0, 0.92)
    floor_a = random.uniform(0.16, 0.56, 3)
    floor_delta = random.uniform(0.06, 0.16, 3) * random.choice([-1.0, 1.0], 3)
    floor_b = np.clip(floor_a + floor_delta, 0.06, 0.72)
    table_rgb = random.uniform(0.20, 0.62, 3)

    key_position = random.uniform([-1.35, -1.20, 1.45], [-0.45, 0.15, 2.35])
    fill_position = random.uniform([0.55, -0.20, 0.85], [1.45, 1.00, 1.70])
    key_strength = float(random.uniform(0.60, 1.02))
    fill_strength = float(random.uniform(0.18, 0.52))
    key_diffuse = np.clip(key_strength * random.uniform([0.92, 0.88, 0.82], [1.0, 1.0, 1.0]), 0, 1)
    fill_diffuse = np.clip(fill_strength * random.uniform([0.75, 0.86, 0.92], [1.0, 1.0, 1.0]), 0, 1)
    headlight_ambient = random.uniform(0.12, 0.38, 3)
    headlight_diffuse = random.uniform(0.38, 0.76, 3)

    _set_sky_gradient(model, sky_top, sky_bottom)
    _set_floor_checker(model, floor_a, floor_b)

    table_rgba = np.append(table_rgb, 1.0)
    model.geom_rgba[model.geom("grasp_table").id] = table_rgba

    _aim_light(model, "key", key_position)
    _aim_light(model, "fill", fill_position)
    key_id = model.light("key").id
    fill_id = model.light("fill").id
    model.light_diffuse[key_id] = key_diffuse
    model.light_diffuse[fill_id] = fill_diffuse
    model.light_specular[key_id] = np.clip(key_diffuse * 0.35, 0, 1)
    model.light_specular[fill_id] = np.clip(fill_diffuse * 0.20, 0, 1)
    model.vis.headlight.ambient[:] = headlight_ambient
    model.vis.headlight.diffuse[:] = headlight_diffuse
    model.vis.headlight.specular[:] = np.clip(headlight_diffuse * 0.25, 0, 1)

    object_materials = []
    for material_id in range(model.nmat):
        name = model.material(material_id).name
        if not name.startswith("object_"):
            continue
        color_scale = random.uniform(0.78, 1.22, 3)
        rgba = model.mat_rgba[material_id].copy()
        rgba[:3] = np.clip(rgba[:3] * color_scale, 0.015, 1.0)
        specular = float(random.uniform(0.08, 0.58))
        shininess = float(random.uniform(0.12, 0.78))
        model.mat_rgba[material_id] = rgba
        model.mat_specular[material_id] = specular
        model.mat_shininess[material_id] = shininess
        object_materials.append(
            (name, _rounded(rgba), round(specular, 5), round(shininess, 5))
        )

    return DomainRandomization(
        seed=seed,
        sky_top_rgb=_rounded(sky_top),
        sky_bottom_rgb=_rounded(sky_bottom),
        floor_rgb_a=_rounded(floor_a),
        floor_rgb_b=_rounded(floor_b),
        table_rgba=_rounded(table_rgba),
        key_position_m=_rounded(key_position),
        key_diffuse_rgb=_rounded(key_diffuse),
        fill_position_m=_rounded(fill_position),
        fill_diffuse_rgb=_rounded(fill_diffuse),
        headlight_ambient_rgb=_rounded(headlight_ambient),
        headlight_diffuse_rgb=_rounded(headlight_diffuse),
        object_materials=tuple(object_materials),
    )
