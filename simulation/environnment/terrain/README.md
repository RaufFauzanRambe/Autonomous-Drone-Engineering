# Terrain

Height-field model for the simulation worlds.

* `terrain_model.py` - `TerrainModel`: `height(x, y)`, `gradient(x, y)`,
  bounds checks and grid sampling.
* `terrain_config.yaml` - default parameters (flat / plane / hills).
* `terrain_schema.json` - validation schema of the terrain section.

The terrain NED z is down, so `height()` returns the negative elevation:
a hill 4 m high at (x, y) yields `height = -4.0`. Use `-height` for
altitude above the origin plane.
