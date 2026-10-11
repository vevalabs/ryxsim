# Changelog

## 0.2.0

### Driving

- `drive --vehicle audi-q7`, `mini-countryman` and `fiat-ducato`: glTF vehicles from OpenX Assets (VSG only); the
  wheels spin and steer. All drive on calibrated vehicle models from vehicle-models: the Q7 3.0 TDI quattro, the
  Countryman Cooper SD ALL4 and the Ducato 30 L1H1 130 MultiJet van. `tools/openx_chrono.py` converts more
  OpenX Assets models.
- `drive --vehicle json`: any Chrono wheeled vehicle given by its vehicle, engine, transmission and tire JSON
  files (`--vehicle-file`, `--engine-file`, `--transmission-file`, `--tire-file`).
- `drive` no longer offers Chrono's built-in vehicles (`sedan`, `citybus`, `hmmwv`); `--vehicle` defaults to
  `audi-q7`.
- `drive --vis` defaults to `vsg` (was `irr`); without PyChrono's VSG module it falls back to Irrlicht.

### Roads

- Each road has one type over its whole length: a main road whose mean terrain slope is below
  `roads.<class>.dual_max_slope` (main 8 %, unset for secondary and access) has two lanes each way end to end,
  otherwise one lane each way with climbing lanes. Junctions take 2-2 roads: a connecting road has as many lanes
  as the wider end, a lane missing at one end opening from or closing to nothing. On 2-2 roads the centre line is
  solid, the Chrono driving path keeps to the outer lane, and the report gives `dual_km` per class.
- No 1-1, 1-2 or 2-1 stretch of a road with climbing lanes is shorter than 300 m: climbing lanes keep 300 m off
  the road ends, and a shorter stretch takes the layout of the neighbour with fewer extra lanes (or the longer
  one), so climbing lanes on opposite sides switch directly and scraps of climbing lane are left out.
- Junction approach legs: a winding route is now cut where it leaves the circle the radial stub reaches (straight
  distance), not at the stub's length along the route, so roads no longer double back right after a junction
  (4 m hairpins on coarse-routed main roads).
- Superelevation changes no faster than a 0.6 % lane-edge gradient: where a spiral is too short, the roll ramps
  into the neighbouring geometry and short curves get less than full roll, instead of the crossfall flipping
  within a metre on tight and reverse curves.
- Passing zones (broken or one-sided centre line) need the marking sight distance instead of the design passing
  sight distance: `roads.main.psd` 250 m (was 400) and `roads.secondary.psd` 180 m (was 300); the sightline past
  a road end is checked up to the end, so roads shorter than about twice `psd` get passing zones too.

### Bridges and tunnels

- Tunnels run on past the deep cut for as long as the road stays under the ground: a tunnel still starts where the
  cut passes `design.tunnel_cut_depth` (22 m), and now ends where it gets shallower than the new
  `design.tunnel_portal_depth` (10 m), instead of leaving deep open cuts at both portals.
- `design.structure_budget` (5 %): bridges and tunnels may take at most this share of the road length, except
  bridges over water and roads. The least needed (lowest fill, shallowest cut) become fills and cuts, and a
  longer bridge around a water crossing is cut back to the crossing. Rugged scenes had up to a third of their
  length on structures.
- Chrono scenes show tunnels as a concrete lining (walls, vault, walkways; `tunnel.obj`, also in the solid
  ground) with a headwall and a lid at each portal. The hill stays closed over the tunnel and is raised where
  it would cover the vault by less than 1 m; before, the terrain was cut open along the whole tunnel.
- Chrono scenes give roads more than 1 m above the terrain a concrete deck (`bridge.obj`, also in the solid ground)
  and, more than 3 m above, piers every 30 m, except where a pier would stand on another road.

### Command line

- `terraform` logs its steps to stderr like `generate` (`[  0.90s] terrain`, `[cached] terrain`), and both print
  info lines stamped with the time since the start: the terrain being built, its elevation range and land cover,
  and the realism summary.

Scenes change for the same seed and settings: road hashes and the stage caches no longer match 0.1.0.

## 0.1.0

First release.
