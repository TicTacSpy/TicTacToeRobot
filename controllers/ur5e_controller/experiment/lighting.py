"""Scene lighting control for Experiment 2 (SPEC W6).

The world is lit by two things, both found by DEF name with the Supervisor:
    DEF LIGHT      DirectionalLight    -> field `intensity`
    DEF BACKGROUND TexturedBackground  -> field `luminosity` (image-based light)

`set_level(k)` scales the light intensity relative to its value in the
world file: k = 1 is the normal scene, 0.5 half the light, 2 twice the light,
0 leaves only the (dim, fixed) background light.

WARNING: do not change the background luminosity while drawing. Changing it
from the Supervisor regenerates the TexturedBackground PROTO, which wipes all
Pen ink, and the board takes no new ink until File > Reload World (Reset
Simulation is not enough). Found in Webots R2025a, DEVLOG Step 16. Set it in
the world file instead. `scale_background=True` scales it as well, for
experiments that do not draw after the change.

`set_light(direction=..., color=..., castShadows=..., on=...)` changes the
other DirectionalLight fields (all are fields of a base node, so they do not
regenerate anything); `reset()` puts every value back to the world file.

Only one robot should change the lighting (e.g. the one running the
experiment); the change is seen by every camera in the world.

    from lighting import Lighting
    light = Lighting(robot)        # robot is a controller.Supervisor
    light.set_level(0.5)
    light.set_light(color=[1.0, 0.6, 0.3], castShadows=True)
    light.reset()
"""

import math

# DirectionalLight fields set_light() may change, with their Webots field type.
LIGHT_FIELDS = {"direction": "SFVec3f", "color": "SFColor", "castShadows": "SFBool", "on": "SFBool"}

def _tilted(degrees):
    """Light direction tilted `degrees` from straight down, toward world +x."""
    a = math.radians(degrees)
    return [round(math.sin(a), 4), 0.0, round(-math.cos(a), 4)]


LIGHT_CONDITIONS = {
    # Brightness (SPEC 6, Experiment 2, H1-H4), a log scale around 1.
    # level_0.00 turns the light off: only the background light is left.
    "level_0.00": (0.0, {}),
    "level_0.10": (0.10, {}),
    "level_0.25": (0.25, {}),
    "level_0.50": (0.50, {}),
    "level_1.00": (None, {}),
    "level_1.50": (1.50, {}),
    "level_2.00": (2.00, {}),
    "level_4.00": (4.00, {}),
    "level_6.00": (6.00, {}),
    "level_8.00": (8.00, {}),
    # Light colour (H5-H7).
    "warm": (None, {"color": [1.0, 0.6, 0.3]}),
    "cool": (None, {"color": [0.4, 0.6, 1.0]}),
    "red": (None, {"color": [1.0, 0.0, 0.0]}),
    "green": (None, {"color": [0.0, 1.0, 0.0]}),
    "blue": (None, {"color": [0.0, 0.0, 1.0]}),
    # Direction and shadows (H8, H9): angle from straight down.
    "shadows": (None, {"castShadows": True}),
    "oblique": (None, {"direction": [0.8, 0.0, -0.6]}),      # ~37 deg (W6)
    "angle_30": (None, {"direction": _tilted(30)}),
    "angle_60": (None, {"direction": _tilted(60)}),
    "angle_75": (None, {"direction": _tilted(75)}),
    "angle_60_shadows": (None, {"direction": _tilted(60), "castShadows": True}),
}


class Lighting:
    def __init__(self, supervisor, light_def="LIGHT", background_def="BACKGROUND",
                 scale_background=False):
        # True: set_level() also scales the background luminosity (wipes the ink, see above).
        self.scale_background = scale_background
        light = supervisor.getFromDef(light_def)
        background = supervisor.getFromDef(background_def)
        missing = [name for name, node in ((light_def, light), (background_def, background))
                   if node is None]
        if missing:
            raise LookupError(f"no node with DEF {', '.join(missing)} in the world")

        self._light = light
        self._initial = {name: getattr(light.getField(name), f"get{kind}")()
                         for name, kind in LIGHT_FIELDS.items()}
        self._intensity = light.getField("intensity")
        self._luminosity = background.getField("luminosity")
        self.base_intensity = self._intensity.getSFFloat()      # world-file values = level 1
        self.base_luminosity = self._luminosity.getSFFloat()
        self._level = 1.0

    def set_level(self, level):
        """Scale the light intensity (and, if scale_background, the background
        luminosity) by `level` (>= 0), relative to the world-file values."""
        level = float(level)
        if level < 0:
            raise ValueError(f"light level must be >= 0, got {level}")
        self.set(intensity=level * self.base_intensity,
                 luminosity=level * self.base_luminosity if self.scale_background else None)
        self._level = level

    def level(self):
        """Last level set with set_level() (1.0 at start)."""
        return self._level

    def set_condition(self, condition):
        """Apply one named lighting condition, relative to the world-file values."""
        if condition not in LIGHT_CONDITIONS:
            raise ValueError(f"unknown light condition {condition!r}; "
                             f"choose one of {sorted(LIGHT_CONDITIONS)}")
        level, settings = LIGHT_CONDITIONS[condition]
        self.reset()
        if level is not None:
            self.set_level(level)
        if settings:
            self.set_light(**settings)

    def set(self, intensity=None, luminosity=None):
        """Set absolute values; None leaves a value unchanged."""
        for value, field in ((intensity, self._intensity), (luminosity, self._luminosity)):
            if value is None:
                continue
            if value < 0:
                raise ValueError(f"lighting values must be >= 0, got {value}")
            field.setSFFloat(float(value))
            self._level = None      # no longer a single scale of the world values

    def set_light(self, **values):
        """Set DirectionalLight fields by name, e.g. direction=[1, 0, -1],
        color=[1, 0.6, 0.3], castShadows=True, on=False."""
        for name, value in values.items():
            if name not in LIGHT_FIELDS:
                raise ValueError(f"unknown light field {name!r}; use set_level() for intensity, "
                                 f"or one of {sorted(LIGHT_FIELDS)}")
            kind = LIGHT_FIELDS[name]
            if kind in ("SFVec3f", "SFColor"):
                value = [float(v) for v in value]
                if len(value) != 3:
                    raise ValueError(f"{name} needs 3 numbers, got {value}")
                if kind == "SFColor" and not all(0 <= v <= 1 for v in value):
                    raise ValueError(f"color values must be in [0, 1], got {value}")
            else:
                value = bool(value)
            getattr(self._light.getField(name), f"set{kind}")(value)

    def reset(self):
        """Put the light back to the world-file values (level 1). The
        background is only written if it was changed (writing it wipes the ink)."""
        self.set_light(**self._initial)
        self._intensity.setSFFloat(self.base_intensity)
        if self._luminosity.getSFFloat() != self.base_luminosity:
            self._luminosity.setSFFloat(self.base_luminosity)
        self._level = 1.0

    def get(self):
        """Current values, e.g. for writing next to each CSV row."""
        values = {"level": self._level,
                  "intensity": self._intensity.getSFFloat(),
                  "luminosity": self._luminosity.getSFFloat()}
        for name, kind in LIGHT_FIELDS.items():
            values[name] = getattr(self._light.getField(name), f"get{kind}")()
        return values
