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

Only one robot should change the lighting (e.g. the one running the
experiment); the change is seen by every camera in the world.

    from lighting import Lighting
    light = Lighting(robot)        # robot is a controller.Supervisor
    light.set_level(0.5)
"""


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

    def set(self, intensity=None, luminosity=None):
        """Set absolute values; None leaves a value unchanged."""
        for value, field in ((intensity, self._intensity), (luminosity, self._luminosity)):
            if value is None:
                continue
            if value < 0:
                raise ValueError(f"lighting values must be >= 0, got {value}")
            field.setSFFloat(float(value))
            self._level = None      # no longer a single scale of the world values

    def get(self):
        """Current values, e.g. for writing next to each CSV row."""
        return {"level": self._level,
                "intensity": self._intensity.getSFFloat(),
                "luminosity": self._luminosity.getSFFloat()}
