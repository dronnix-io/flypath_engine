# Shared planning engine contract

This contract defines the boundary used by the FlyPath website and QGIS plugin.
It describes values and behavior independently of Python, JavaScript,
QGIS, map rendering, persistence, or KMZ serialization.

Engine release `v0.4.0` implements contract version 1 through
`plan_2d(request)`. Both consumers adapt this result. See
[integration status](integration-status.md) for verification and remaining
public limits.

## Versioning

Every request contains `contract_version`. Every result contains
`contract_version`, `engine_version`, and `profile_version`.

- Additive optional fields may keep the contract version.
- Changed meaning, units, defaults, ordering, or required fields increments it.
- Mission sync rejects unsupported versions and asks the user to update.
- Updating software never regenerates a saved route. Regeneration is explicit.

## Coordinates and numbers

### Contract 2 (engine 2.0.0)

New consumers send `contract_version: 2` for 2D, Orbit and Oblique planning.
The field schema stays the same; the numeric calculation rules are versioned:

- Projected geometry uses a 0.001 metre grid before scan lines and route
  decisions. Geographic outputs of native projection/geodesic calculations
  use nine decimal places in degrees (approximately 0.11 mm at the equator).
- Native geodesic distances use four decimal places in metres, areas three
  decimal places in square metres, and bearings six decimal places in degrees.
  These values feed photo counts, travel times and flight splitting.
- Computed slant distance and oblique offset use six decimal places in metres.
- Result floats use six decimal places, except latitude/longitude, which use
  nine. Counts, indices, flags, nulls, action order and structural fields are
  never rounded. Decimal ties follow Python's round-to-even rule.
- Consumers compare the complete saved result and waypoint list exactly;
  they must not round incoming results or apply a matching tolerance.

Contract 1 keeps its original calculations for saved-route replay. Regeneration
is required to move a mission to contract 2. Updating a consumer must never
silently rewrite an existing mission. Contract 2 cannot replay as an older
engine release. Consumers without contract-2 support must reject it.

The cross-platform fixture contains exact result fingerprints for synthetic
2D, Orbit and Oblique requests, full/semi-auto capture, automatic direction,
multi-ring orbits and waypoint/split boundaries. CI checks the same fingerprints
on Windows, Linux and macOS. This is a regression gate, not a mathematical
proof for every possible native-library input or future library release.

### Contract 1

- Positions use objects: `{ "latitude_deg": 51, "longitude_deg": -114 }`.
- Latitude is -90 through 90; longitude is -180 through 180.
- Arrays never rely on ambiguous `[x, y]` coordinate ordering.
- Distance uses metres, time seconds, angles degrees, and area square metres.
- Direction uses the plugin's established convention: counterclockwise from
  local grid North, normalized to `[0, 180)` for bidirectional survey lines.
  Zero is north-south; 90 is east-west. Requests and results name this
  convention explicitly; geographic strip bearings remain separate outputs.
- Inputs and outputs are finite JSON numbers. NaN and infinity are rejected.
- Identical versioned inputs produce deterministically ordered outputs.

## First-phase request

The target `plan_2d` request contains:

- contract and drone-profile versions
- survey exterior ring and optional interior rings
- altitude, speed, side overlap, and margin
- manual direction with an explicit convention, or automatic direction mode
- semi-auto interval or full-auto capture behavior
- turn style and finish action
- split enablement, requested flight count, and waypoint limit

Contract version 1 uses `drone_profile_id`, `profile_version: 1`, and direction
convention `plugin_grid_ccw_from_north`. Capture mode is `semi_auto` or
`full_auto`; full-auto also requires `front_overlap_ratio`. The profile owns
the capture interval. A legacy `capture.interval_s` is accepted only when it
exactly matches the profile value.

`drone_profile_id` is a drone's `website_code`, or the `code` of one entry in
a multi-sensor drone's `sensors` list (for example `matrice4t-ir`). A sensor
code plans with that sensor's camera, and its `max_speed_ms` caps the
aircraft speed. The profile's `camera` is always its first sensor, so a client
that reads only `camera` plans with the default sensor.

Optional `locations` contains either `shared: {launch, home}` or a
`per_flight` array whose length equals `split.requested_flights`. If automatic
splitting would change a route with per-flight locations, export is blocked
until those associations are reviewed.

`cross_hatch` and `reverse_route` preserve current 2D workflows. Terrain and
corridor planning fail explicitly as unsupported. Unknown fields fail so
misspelled planning input cannot be ignored.

Compatibility limits are 500 metres altitude, 1,000 metres margin, 200
waypoints per flight (2,000 for an enterprise profile, from engine 2.4.0), and
7,961 generated route waypoints. Requests above
engine capacity fail with `capacity_exceeded`; values are never clamped.

Corridor planning and terrain following are outside the first phase.

## First-phase result

The target result contains:

- resolved direction and ordered survey strips
- ordered route waypoints with explicit roles
- flights referencing contiguous route portions
- photo actions attached to route positions
- route, recovery, and total estimated flight distance
- survey area, flight time, photo count, strip count, waypoint count, and
  battery count
- calculation assumptions
- warnings with stable codes and readable messages

Each flight references inclusive route waypoint indices. Adjacent flights
share their seam index. Actions are ordered per flight. Semi-auto contains a
first-waypoint camera rotation but no hover or photo commands. Full-auto
contains camera rotation, the first 3-second hover, and photo actions. A seam
therefore has a photo in both adjacent flights. Missing launch or required
home travel sets complete totals to `null` while retaining named known totals.

## Orbit request

Engine release `v1.2.0` adds `plan_orbit(request)` for one ring around a centre
point, for oblique capture of a 3D model. It is an additive operation under
contract version 1. The request contains:

- `operation: "plan_orbit"` and `mapping_style: "orbit"`
- contract and drone-profile versions, and `drone_profile_id`
- `centre` position, `radius_m` (5 to 2,000), and `altitude_m`
- `gimbal_pitch_deg` (-90 to 0) and `direction` (`clockwise` or
  `counterclockwise`); optional `start_bearing_deg`, default 0 (north)
- `speed_m_s` within the profile range, and `finish_action`
- `capture.mode` `semi_auto` or `full_auto`; full-auto also requires
  `side_overlap_ratio` between neighbouring photos
- `split` with `enabled: false` and a waypoint limit (`v1.3.0` adds
  splitting, see below)

Terrain following fails as `unsupported_feature`. Unknown fields
fail as with `plan_2d`.

## Orbit result

The result uses the `plan_2d` shape (route, flights, statistics, capture,
validation, assumptions, warnings) with these differences:

- `operation`, `mapping_style: "orbit"`, `turn_style: "curved"`, and an `orbit`
  block echoing the centre, radius, altitude, pitch, direction, start bearing,
  slant distance, and angular step
- every route waypoint carries `heading_deg` in (-180, 180], facing the centre
- one strip and one flight; statistics report the circle area as
  `survey_area_m2`

Full-auto spaces waypoints by the side overlap of the image width at the slant
distance, with at least 12 waypoints and a photo action at each one, plus the
first camera rotation and 3-second hover. Semi-auto places a waypoint about
every 15 metres of the ring (12 to 72) and contains only the camera rotation.
The ring stops short of the start by at most one photo spacing, so the first
and last waypoints are separate. A ring above the waypoint limit or the usable
battery time returns `validation.export_allowed: false`.

## Multi-ring orbits

Engine release `v1.3.0` adds an optional `rings` list to the `plan_orbit`
request, still under contract version 1. It replaces the single `radius_m`,
`altitude_m`, and `gimbal_pitch_deg` fields (sending both fails as
`invalid_rings`) and holds 1 to 3 rings, each with its own `radius_m`,
`altitude_m`, and `gimbal_pitch_deg`. All rings share the centre, direction,
start bearing, speed, capture settings, finish action, and waypoint limit.

The rings are flown in order, as one flight unless the request enables
splitting. Each ring starts at the start bearing; the route goes straight from the last waypoint of a ring to the first
waypoint of the next, and that transition counts its climb or descent in the
distance and time. The result differs from the single-ring shape as follows:

- the `orbit` block holds the centre, direction, start bearing, and a `rings`
  list with each ring's radius, altitude, pitch, slant distance, angular step,
  waypoint range, waypoint count, shot spacing, and side overlap
- every route waypoint also carries its `altitude_m` and `ring_index`; ring
  boundaries carry the `ring_start` and `ring_end` roles
- one strip per ring, and `survey_area_m2` uses the largest ring
- each ring's first waypoint has its own camera rotation; full-auto adds the
  3-second hover there and a photo at every waypoint
- `capture.side_overlap_ratio` reports the lowest ring overlap and full-auto
  `capture.shot_spacing_m` the shortest ring spacing; semi-auto interval photos
  are estimated over the whole flight, transitions included
- the waypoint and battery limits apply to each flight

A request without `rings` and without splitting keeps the `v1.2.0` result
exactly, so saved single-ring orbits still verify.

### Splitting orbits

`v1.3.0` also accepts `split.enabled: true` for `plan_orbit`, with the
optional `split.requested_flights` (default 1) as in `plan_2d`. A split request
uses the multi-ring result shape, even for one ring. Flights are chosen as
follows:

- whole rings are grouped into the fewest flights, at least
  `requested_flights`, that fit the waypoint limit and the usable battery
  time; among those, the grouping with the shortest longest flight wins
- a flight of whole rings starts at a ring's first waypoint, so it shares no
  waypoint with the flight before it
- when a ring does not fit one flight, or more flights are requested than
  there are rings, every ring flies on its own and is cut into the fewest
  balanced parts that fit; parts of one ring share their seam waypoint, as
  `plan_2d` flights do
- every flight turns the camera to its ring's pitch at its first waypoint;
  full-auto adds the 3-second hover there and a photo at every waypoint, so a
  shared seam has a photo in both flights

Without splitting, a multi-ring route that exceeds the waypoint limit or one
battery returns `splitting_required_waypoint_limit` or
`splitting_required_battery_limit`. A split that cannot fit returns
`flight_cannot_fit`, and more requested flights than route edges fail as
`too_many_requested_flights`.

## Oblique request

Engine release `v1.4.0` adds `plan_oblique(request)` for oblique photography
of an area, for 3D models. It is an additive operation under contract version
1. The request is the `plan_2d` request with these differences:

- `operation: "plan_oblique"` and `mapping_style: "oblique"`
- `gimbal_pitch_deg` (-85 to -20), the camera pitch of the oblique passes
- optional `include_nadir`, default `true`, to fly a nadir pass first
- optional `pattern`, `full` (default) or `fast`
- optional `reverse_route`, default `false`, to fly every pass from its other
  end; the pass order stays the same
- no `cross_hatch`; per-flight `locations` and terrain
  following fail as `unsupported_feature`

## Oblique result

Engine release `v1.4.1` fixes empty grids on narrow valid areas and makes the
Fast pattern's directional sweep continuous. These geometry corrections retain
contract version 1. New planning uses v1.4.1; verifying a saved v1.4.0 oblique
result may call `plan_oblique(request, engine_version="1.4.0")` to reproduce the
v1.4.0 Fast sweep and result provenance. Other requested engine versions fail.

The result uses the `plan_2d` shape with these differences:

- `operation`, `mapping_style: "oblique"`, and an `oblique` block with the
  pitch, `include_nadir`, the slant distance to the photo centre
  (`altitude / sin(|pitch|)`), the pass offset (`altitude / tan(|pitch|)`),
  and a `passes` list
- the passes are flown in order: the nadir pass (`kind` `nadir`) when
  included, then the oblique passes of the pattern. Each records its kind,
  look bearing (grid, clockwise from grid north, or `null`), true
  `heading_deg` (or `null`), pitch, grid direction, waypoint range, line
  spacing, and shot spacing
- `full` flies four oblique passes whose camera faces along the flight lines,
  to their right, back along them, and to their left (`kind` `forward`,
  `right`, `back`, `left`). Each is the grid of the survey area moved against
  its look bearing by the pass offset, with lines along the look bearing; the
  drone holds the pass heading
- `fast` flies two crossing grids (`kind` `grid`, `cross_grid`) with the
  drone facing along its lines, so neighbouring lines photograph opposite
  sides. Each is the grid of the survey area swept by the pass offset both
  ways along its lines
- the nadir pass is the `plan_2d` grid; oblique passes space lines and photos
  from the slant distance instead of the altitude
- every route waypoint carries `pass_index` and `heading_deg`: the held pass
  heading of a `full` pass, or `null` (face along the path) on the nadir and
  `fast` passes; pass boundaries carry the `pass_start` and `pass_end` roles,
  and strips carry `pass_index`
- by default a flight never spans two passes: every pass is cut into its own
  flights. From engine 2.4.0 the optional `split.combine_passes: true`
  (default false) lets a flight carry whole passes instead: as many passes in
  a row as one battery and the waypoint limit allow. A pass too long for one
  flight is then cut into its own flights as before (with splitting; without
  it, it stays one flight and returns the splitting errors). When that gives
  fewer flights than `requested_flights`, the passes are split one by one.
  A pass's first flight starts at its `pass_start` waypoint
- every flight turns the camera to its pass pitch at its first waypoint, and
  again at the `pass_start` waypoint of each later pass it reaches;
  full-auto adds a 3-second hover at each of those turns and a photo at
  every waypoint
- `capture.shot_spacing_m` reports the shortest pass spacing, and
  `survey_area_m2` the drawn area

Without splitting, a pass above the waypoint limit or one battery returns
`splitting_required_waypoint_limit` or `splitting_required_battery_limit`.

## Engine v2.2.0

Engine release `v2.2.0` adds the DJI Mavic 3 Pro drone profile
(`drone_profile_id: "mavic3pro"`). Planning, the contract and
`profile_version` are unchanged; contract 2 results from v2.0.0 and v2.1.0
replay as before.

## Corridor request (engine 2.3.0, contract 2)

`plan_corridor(request)` is an additive operation under contract 2 only. The
request uses `operation: "plan_corridor"`, `mapping_style: "corridor"`, and an
open, simple `centre_line` of 2 to 500 position objects in flight order.
`width_m` is the full corridor width (positive, at most 5,000 m). Other fields
are `drone_profile_id`, `profile_version`, `altitude_m`, `speed_m_s`,
`side_overlap_ratio`, `capture`, `turn_style`, `finish_action`, and `split` with
the same names and values as 2D planning. Optional `reverse_route` reverses
the entire generated route before splitting. Optional ascending, unique
`break_indices` name interior centre-line vertices where a new hard flight
group begins. Split flights never cross a hard group boundary. `locations`
supports shared launch/home only; per-flight locations fail explicitly.

Passes are offsets from the centre line, ordered from right to left relative
to its input direction. The outermost pass centre is at most half a photo
footprint inside each corridor edge; passes between them are equally spaced
and no farther apart than the requested side-overlap spacing. Adjacent passes
snake, starting in the input direction. At bends, the edge inset can shrink
to respect the camera's along-track footprint. Offsets follow the complete
centre line before hard groups are cut; ambiguous offset cuts fail. Straight
connectors between passes belong to the route. A disconnected or
self-intersecting offset fails rather
than silently losing coverage. Full-auto places a photo at every route
waypoint, including bends and connectors; semi-auto retains bends and estimates
interval photos by flight. The result uses the 2D route, flights, capture,
statistics, assumptions, warnings, and validation shapes, plus `operation`,
`mapping_style`, and `corridor: {width_m, pass_offsets_m, break_indices}`.
`statistics.survey_area_m2` measures the projected corridor band on WGS84.
At most 40 flights and 2,000 route or terrain lookup sample waypoints are
accepted, matching the common consumer mission limit. Other operations retain
their own capacity limits.

Terrain following uses a two-stage, offline-replayable input. Add
`terrain_follow: {tolerance_m}` (positive, at most 100 m) and call
`corridor_sample_points(request)` to obtain the deterministic ordered position
list for elevation lookup. Then supply
`terrain_follow.elevations_m`, one finite ground elevation for each sample.
`plan_corridor` fails if any elevation is missing. Semi-auto samples all route
legs, including pass connectors, at intervals between 8 and 30 m, retains all
original bends, and adds points when ground elevation differs from the last
retained sample by more than `tolerance_m`. Full-auto samples its existing photo
waypoints without changing them. Terrain waypoints include
`ground_elevation_m`; the complete request can replay without an elevation
service. Consumers derive their relative altitude for export from these
elevations and the selected launch-ground elevation. The engine does no
network or elevation lookup. Capacity limits reject excessive sample and
waypoint counts.

## Panorama request

Engine release `v2.1.0` adds `plan_panorama(request)`: photos all around one or
more points, for stitched panoramas. It is an additive operation under contract
versions 1 and 2. The request has:

- `operation: "plan_panorama"` and `mapping_style: "panorama"`
- `drone_profile_id`, `profile_version`, `altitude_m`, `speed_m_s` and
  `finish_action`, as in `plan_orbit`
- either `points`, a list of 1 to 50 positions flown in that order, or a
  `survey_area` (as in `plan_2d`) with optional `point_spacing_m`
- `capture: {"mode": "full_auto", "overlap_ratio": 0.2 to 0.7}`, the overlap
  between neighbouring photos, in a row and between rows
- optional `include_nadir`, default `true`, to end each panorama with a
  straight-down photo
- optional `split: {"max_waypoints_per_flight": 2 to 200}` (to 2,000 for an
  enterprise profile), default 200
- optional `turn_style`, `curved` (default) or `straight`, echoed in the result
  for the consumer's waypoint path; the route is the same
- terrain following fails as `unsupported_feature`

Points closer than twice the widest lap plus 5 m (15 m with the default rows)
fail as `points_too_close`, because their laps would overlap; so does a
smaller `point_spacing_m`.

With a `survey_area`, the engine places the points on a hexagon grid centred on
the area's centroid in its UTM zone: rows west to east, each half a spacing
along from the last, flown back and forth from south to north. Only points
inside the area are kept; an area too small for a grid point gets one point
inside it. `point_spacing_m` defaults to `altitude_m`. More than 50 points
fail as `too_many_points`. The reported `point_spacing_m` is the requested
projected grid spacing. If projection or coordinate rounding makes a generated
grid fail the lap clearance check, the engine retries with slightly wider grid
spacing, at most twice; grids that already pass keep their original points.
Each attempt scans at most 10,000 grid candidates; an extent that needs more
fails as `capacity_exceeded`.

## Panorama result

DJI Fly missions cannot turn the drone in place, so at each point the drone
flies small laps, facing outward, with one photo per heading:

- camera rows split the 90 degrees from the horizon to straight down into equal
  steps no larger than the photo height (from the profile's sensor height and
  focal length) less the overlap. The first row is at 0 degrees; with
  `include_nadir` the last is one photo at -90 over the point
- each row is one lap, clockwise from north. The first lap has a 3 m radius and
  each later lap is 1 m wider, so no two waypoints share a position. A row's
  photo count keeps the overlap at its top edge, at least 3
- a `panorama` block records the altitude, overlap, `include_nadir`, the
  camera's horizontal and vertical field of view, `min_point_spacing_m`,
  `layout` (`points` or `area`), `point_spacing_m` (`null` for given points),
  and the `points`, each with its centre, waypoint range and `rows` (pitch, photo
  count, lap radius, waypoint range); strips are the rows of every point
- every waypoint carries `heading_deg` facing away from its point and
  `point_index`; roles are `panorama_point` or `nadir`, with `row_start`,
  `row_end`, `point_start` and `point_end`
- each row's first waypoint turns the camera to the row pitch and hovers 2
  seconds, other waypoints hover 1 second, and every waypoint takes a photo
- flights hold whole panoramas: each takes as many points as fit the waypoint
  limit and one battery, and starts at a `point_start` waypoint. A single
  panorama above the waypoint limit returns `waypoint_limit_exceeded`
- `capture.shot_spacing_m` is the photo spacing along the first lap, and
  `survey_area_m2` is the area's, or 0 for given points

## Engine v2.4.0

Engine release `v2.4.0` adds enterprise drone profiles, with selectable
sensors for multi-sensor drones: DJI Matrice 4E, 4T, 4D and 4TD, DJI Mavic 3E,
3T and 3 Multispectral, DJI Matrice 3D and 3TD, and DJI Matrice 30 and 30T. `profile_version` is
unchanged; contract 2 semi-auto results from v2.0.0 through v2.3.0 replay as
before, while full-auto times follow the new stop rule (see Full-auto flight
time below). The Matrice 4E and 4D camera values are calibrated to DJI
Pilot 2's own routes (GSD 2.69 cm/px at 100 m).

### Enterprise System area routes (`plan_enterprise_area`)

Enterprise rules live in their own package, `flypath_engine.enterprise`;
consumer planning never calls it. `plan_enterprise_area` returns the area route
DJI Pilot 2 lays out itself for an enterprise drone in System mode, so the
client can show Pilot 2's distance, time and photo count before export. The
rules were measured from native Pilot 2 mapping routes saved on an RC Plus 2.

Request (contract 2): `operation: "plan_enterprise_area"`, `survey_area` with
one `exterior` ring and no holes or parts, an enterprise `drone_profile_id`
(or sensor code), `profile_version`, `altitude_m`, `speed_m_s`,
`side_overlap_ratio`, optional `margin_m`, `direction` with convention
`dji_clockwise_from_true_north` (`manual` with `value_deg`, or `automatic`),
`capture: {mode: "dji_interval", shoot_type: "time" | "distance",
front_overlap_ratio}`, optional `finish_action`,
`takeoff_reference` and `launch` (positions) and `reverse_route`. A reversed route flies
the same lines from the other end; its `dji_route.takeoff_reference` moves to
the new start, so a Pilot 2 rebuild starts there as well.

Rules:

- The direction is the flight-line bearing, clockwise from true north, in
  whole degrees; this is the value written to the WPML `direction`.
- Geometry is on Pilot 2's sphere (radius 6,371 km): the lines are laid out
  on a local azimuthal equidistant plane of it, and the route distance is the
  sum of haversine legs, stored as a 32-bit float as Pilot 2 stores it.
- Line spacing is the across-track footprint times one minus the side overlap;
  the line count is the polygon width across the lines divided by the spacing,
  rounded down; the lines are centred in the polygon and run edge to edge.
  A camera calibrated to Pilot 2 carries `pilot2_footprint_per_m` (`across`,
  `along`): its footprint per metre of height on the sphere (Matrice 4E and 4D:
  1.417415 and 1.062653). Other cameras use sensor size over focal length.
- The route starts at the line end nearest the takeoff reference point
  (optional `takeoff_reference`; by default the mean of the polygon vertices to
  6 decimals, the WPML `takeOffRefPoint` the plugin writes). The first and last
  waypoints stop; all others are coordinated turns.
- Photo interval is the along-track footprint times one minus the front overlap,
  divided by the speed. Time is route length / speed + 1.5 s start hovers +
  (0.3565 x speed - 2.5448) s per coordinated turn. Photos are time /
  interval rounded up (`shoot_type: time`) or distance / spacing rounded up.
- A profile whose `aircraft` carries `pilot2_timing` (the Matrice 30 and 30T)
  is timed as Pilot 2 times that drone, on area and linear routes: from rest
  to rest, each straight part flown at `acceleration_m_s2`, each coordinated
  turn on its arc (radius = damping / tan(deviation / 2)) at no more than
  sqrt(`turn_lateral_m_s2` x radius), and no waypoint (a straight-through one
  included) faster than the aircraft can reach from the waypoint before or
  brake from for the one after, plus `start_hover_s` (0: Pilot 2 writes no
  start actions for these drones). A `pilot2_timing` without
  `acceleration_m_s2` (Matrice 4D and 4TD: Waypoint values only) leaves these
  routes on the shared laws above.
- DJI Pilot 2 has no cross-hatch (double grid) for a 2D area route, so the
  request has none.
- Batteries (`statistics.batteries_needed`, a close estimate): the route is
  split into what each battery flies, as Pilot 2 resumes after a swap. Each
  battery climbs (5 m/s), flies from the launch point to its start or resume
  point and back home at the route speed, and descends (4 m/s), within the
  profile's usable battery time. The launch point is the optional `launch`
  position, else the takeoff reference. `dji_route.battery_estimate` gives the
  seconds per battery. Flight time stays the route only, as Pilot 2 shows it.
  `battery_estimate.reachable_from_launch` says whether every battery can
  fly from the launch point. When one battery cannot reach part of the route
  and come back, it is false, `battery_seconds` is empty, `batteries_needed`
  is the fewest batteries the route needs (route time over the usable
  battery time, rounded up; clients show it as a minimum) and the warning
  `launch_too_far` asks to take off closer for the later batteries. The route
  stays exportable: Pilot 2 resumes after a swap from wherever the pilot takes
  off. The same applies to linear and Smart Oblique routes.

The result has the plan_2d shape (one flight, `photo_count_kind: "estimate"`)
plus `capture.shoot_interval_s`, `statistics.batteries_needed` and a
`dji_route` block (direction, line spacing and count, distance, duration,
coordinated turns).

A System route holds at most 4,000 waypoints. The line or pass count comes
from the width and the spacing before anything is laid out (two waypoints a
line; at least four a Smart Oblique line that crosses the area; at least one
per centre line point a linear pass), so a route that cannot fit fails with
`capacity_exceeded` without generating it. An automatic direction skips
directions over the capacity.

### Enterprise System linear routes (`plan_enterprise_strip`)

`plan_enterprise_strip` returns the linear (corridor) route DJI Pilot 2 lays
out itself (WPML `mappingStrip`). Measured from native Pilot 2 linear routes,
it reproduces their waypoints to the millimetre.

Request (contract 2): `operation: "plan_enterprise_strip"`, `centre_line` (two
or more positions), `left_extend_m` and `right_extend_m` (the corridor width
each side), an enterprise `drone_profile_id`, `profile_version`, `altitude_m`,
`speed_m_s`, `side_overlap_ratio`, `capture` as for area routes, optional
`finish_action` and `launch`.

Rules:

- Geometry, spacing and distance as for area routes, on Pilot 2's sphere.
- Pass count is (left + right) / spacing rounded down, plus one; the passes are
  centred on the line and the centre line itself is not flown.
- Each pass is the centre line offset sideways. At a bend the inner side takes
  the corner where the two offset lines meet; the outer side cuts the corner
  square (two points, each d tan(deviation / 4) from the offset corner), and
  two cut points closer than 5 m become the later one. Passes end level with
  the line ends.
- The inner joins take d tan(deviation / 2) of the segments either side of a
  bend (d the widest pass on that side). A segment shorter than the joins at
  its two ends would fold the passes back, so the request is refused with
  `invalid_geometry` naming the bend (a near-reversal always is).
- The route starts on the rightmost pass at the first vertex and flies the
  passes back and forth from right to left. First and last waypoints stop.
- Coordinated-turn damping is a third of the shorter neighbouring leg, up to
  10 m. Time is route length / speed + 1.5 s + per turn
  0.311 (v - min(v, sqrt(2.95 r))) - (2 d - r dev) / v, with damping d,
  deviation dev and r = d / tan(dev / 2).

The result has the area-route shape with `mapping_style: "corridor"` and a
`dji_route` block (pass spacing, count and offsets, extends, distance,
duration, battery estimate).

### Enterprise System Smart Oblique routes (`plan_enterprise_oblique`)

`plan_enterprise_oblique` returns the Smart Oblique area route DJI Pilot 2 lays
out itself (WPML `mapping2d` with `smartObliqueEnable` 1): one grid while the
gimbal cycles through up to five views, nadir and four obliques (forward and
backward, 45 degrees to each side). Measured from 32 native Pilot 2 Smart
Oblique routes.

Request: the `plan_enterprise_area` request with `operation:
"plan_enterprise_oblique"` and `gimbal_pitch_deg` (the oblique pitch, -80 to
-45; Pilot 2 shows it as 10 to 45 degrees from vertical). `capture.shoot_type` is ignored: the views shoot on their own cycle.

Rules:

- Geometry, spacing and distance as for area routes, on Pilot 2's sphere.
- Views: nadir (-90, 0); forward (pitch, -45 and +45); backward
  (max(-125, -180 - pitch), -45 and +45), as Pilot 2 writes them. A view is on
  while its ground point, 0.70711 x height / tan|pitch| + 1.6 m forward or
  back and as far to the side, lies inside the polygon grown by 2 m.
- Lines are centred on the polygon across the direction at the nadir spacing;
  their count covers the width plus, each side, 0.698 x height / tan|pitch|
  less 0.184 x the line spacing.
  Each line covers the union of its views, split where a view switches on or
  off (pieces under 3 m join the one before), with 30 m lead-in and lead-out.
- Each piece flies at min(route speed, photo spacing / (0.6 s x views)); each
  view holds 0.6 s, and when the route speed caps the pace the last view
  takes the rest of the cycle.
- Start, reverse and takeoff reference as for area routes. Time is each leg
  at its speed + 1.5 s + the linear-route turn term + -0.0688 x (speed change)^2
  / faster speed at each speed change. Photos: for each piece, views x
  length / photo spacing rounded up, summed (as Pilot 2 counts them).
- Two values are fitted: the 1.6 m extra oblique offset (0.1 to 6 m on native
  routes, so lines can sit a few metres off Pilot 2's), and the line count
  (a borderline area can get one line more than Pilot 2, never fewer on the
  measured routes).

Each waypoint row adds `speed_m_s` and `oblique_views` (the views from it to
the next waypoint: `view`, `pitch_deg`, `yaw_deg`, `stay_s`, or null). The
`dji_route` block adds `gimbal_pitch_deg`.

### Full-auto flight time (all drones)

Full auto stops at every photo waypoint. From engine 2.4.0 every full-auto
plan (`plan_2d`, `plan_oblique`, `plan_corridor`, `plan_orbit`,
`plan_panorama`) and `statistics.mission_statistics` time it per leg instead
of adding 2.5 s (or the camera interval) per photo waypoint: a leg of length d
at speed v takes d / v + v / 3.8 s, or 2 x sqrt(d / 3.8) s when it is too short
to reach v, plus 1.7 s for the stop, and never less than the camera's shot
interval, nor than 5.85 s together with the point's hover (orbit ring starts,
panorama points, oblique pass starts). `capture_allowance_seconds` is what that
adds to d / v; hovers count as before, and splitting uses the same time.
`mission_statistics` takes the legs as equal (route distance / (photos - 1)).
From engine 2.5.1 a profile whose `aircraft` carries `pilot2_timing` uses its
own `acceleration_m_s2` (or `waypoint_acceleration_m_s2`, which applies to
Waypoint missions only), `waypoint_stop_s` and `waypoint_min_point_s`
instead of 3.8, 1.7 and 5.85: Matrice 30 and 30T 2.0 m/s2, 1.31 s and
7.98 s; Matrice 4D and 4TD 2.56 m/s2, 1.59 s and 6.98 s. `mission_statistics`
takes them as its optional `motion` (acceleration, stop, minimum per point;
a pair keeps the 5.85 s minimum). A `pilot2_timing` without
`acceleration_m_s2` (Matrice 4D and 4TD) leaves area and linear routes on the
shared laws. Replays of results saved by earlier engines keep 3.8 and 1.7.

The rule was measured on DJI Pilot 2's own estimates for Matrice 4E waypoint
missions (5 to 21 m/s, within 2 %); the 5.85 s minimum on orbits and a
panorama with 2 to 19 m legs (within 1.5 %). DJI Fly stores no estimate, so consumer
drones use the same rule until timed flights confirm it. It replaces the
former allowance, which ignored speeding up and braking and ran up to 44 %
short. Semi-auto results are unchanged; full-auto times, battery counts and
splits change.

Replays: `plan_2d`, `plan_corridor`, `plan_orbit`, `plan_panorama` and
`plan_oblique` take an optional `engine_version` keyword. A saved result from
an engine before 2.4.0 replays with that engine's rules (the flat 2.5 s per
photo waypoint, and oblique flights per pass), so it still matches its saved
result exactly.

An enterprise profile (`category: "enterprise"`) takes up to 2,000 waypoints
per flight in `split.max_waypoints_per_flight` for every operation, as DJI
Pilot 2 flies much longer waypoint missions than DJI Fly's 200.

## Engine v2.4.1

Engine release `v2.4.1` corrects the DJI Matrice 4T Wide camera
(`matrice4t` and `matrice4t-wide`). DJI Pilot 2 maps with 12 MP photos
(4032 x 3024) from its 48 MP sensor, so the Wide GSD is 3.56 cm/px at 100 m,
and its footprint is calibrated to a route Pilot 2 created itself
(`pilot2_footprint_per_m` 1.43388 across and 1.07578 along). Line and photo
spacing change by about 0.1 percent; the IR and Wide + IR sensors are
unchanged. The Wide camera now writes payload sub code 0, as Pilot 2's own
Wide routes do; with sub 2 Pilot 2 rebuilt a Wide route with the thermal
footprint. IR and Wide + IR keep sub 2. `profile_version` and the contract are unchanged. Results saved by
v2.4.0 replay as before, and v2.4.1 plans full auto with the same stop rule as
v2.4.0.

## Engine v2.5.1

Engine release `v2.5.1` brings the DJI Matrice 4D and 4TD profiles in line
with DJI Pilot 2, checked on a DJI RC Plus 2. The Matrice 4TD Wide camera
(`matrice4td` and `matrice4td-wide`) is the Matrice 4T Wide camera: 12 MP
photos (4032 x 3024), GSD 3.56 cm/px at 100 m, the same
`pilot2_footprint_per_m`, and payload sub code 0. With sub 2 Pilot 2 rebuilt
a 4TD Wide route with the thermal footprint, as it did on the Matrice 4T. IR
and Wide + IR keep sub 2. The Matrice 4TD writes drone sub code 1, as Pilot 2
does when it saves a 4TD route; the Matrice 4D keeps 0. Matrice 4D and 4TD
IR area routes match the lines Pilot 2 lays out itself.

The same release brings the Mavic 3E, 3T, 3M and Matrice 3D, 3TD, 30, 30T in
line with Pilot 2 on the RC Plus 2, which opened their System and Waypoint
routes and kept their drone and payload codes. The Mavic 3E, Matrice 3D and
Mavic 3M RGB use the Matrice 4E's calibrated camera (GSD 2.69 cm/px at
100 m). The Mavic 3T and Matrice 3TD Wide cameras map with 12 MP photos
(4000 x 3000) and a 6.4 mm by 4.8 mm sensor behind a 4.55 mm lens, or its
scaled equivalent (GSD 3.52 cm/px). Mavic 3M RGB + Multispectral carries the
footprint of Pilot 2's rebuild (`pilot2_footprint_per_m` 1.193548 by
0.896313; GSD 4.62 cm/px). The Mavic 3M writes drone sub code 2, as Pilot 2
does when it saves the route. The Matrice 30 and 30T Wide camera already
matched. Pilot 2 rebuilt IR routes written with payload sub code 0 on the
Wide layout. The Mavic 3T IR and Wide + IR sensors write payload sub code 2,
as Pilot 2 wrote on a Mavic 3T route it made with IR only and on one switched
to Wide + IR; their thermal optics match Pilot 2's lines, and the photo
spacing along the lines is 0.674727 x altitude. The Matrice 3TD and
Matrice 30T IR and Wide + IR sensors do the same: Pilot 2 wrote payload sub
code 2 on routes it made for each drone with IR only and with Wide + IR, and
their lines (within 2 cm) and photo spacing match the Mavic 3T thermal
camera. The Matrice 4T writes drone sub code 1 instead of 0, as a Waypoint
route Pilot 2 made for the 4T wrote and as Pilot 2 rewrites a 4T route on
save; sub 0 is the Matrice 4E. Pilot 2 opened 4T routes with either code.
Waypoint routes with Wide + IR on the Matrice 4T, 4TD, 3TD and 30T kept both
lenses (route `imageFormat` and every `payloadLensIndex`) when Pilot 2 saved
them.

Pilot 2 times Waypoint missions of the Matrice 4D and 4TD as a slower drone:
on FlyPath 2D missions it saved at 5 to 15 m/s with 15 to 31 m between photo
points, an acceleration of 2.56 m/s2, a 1.59 s stop and at least 6.98 s per
photo point fit within 1 %, where the shared rule was 5 to 16 % short. The
same lens on the same legs gave the same time, so it is the aircraft, not the
camera. The Matrice 30 and 30T keep 2.0 m/s2 and 1.31 s and take at least
7.98 s per photo point, which brings their 20 m legs within 1 % (3.7 % short
before) and leaves the 31 m legs as they were. The values sit in
`aircraft.pilot2_timing`; the Matrice 4D and 4TD carry
`waypoint_acceleration_m_s2`, so their area routes keep the shared laws.
Short legs (15 to 20 m) on the Matrice 4E and 4T and the Mavic 3 and
Matrice 3 families still take 3 to 7 % longer in Pilot 2 than the shared rule
gives; no one set of values fits both those legs and the earlier
measurements, so they are unchanged.

DJI Pilot 2 times the Matrice 30 and 30T as a heavier, slower drone. Its
estimates for one area route and one waypoint mission at 3, 5, 8, 12 and
15 m/s fit an acceleration of 2.0 m/s2, a turn speed of
sqrt(1.95 x radius) and a 1.31 s stop per waypoint, with no start hovers:
within 1.1 s on the area route and 0.3 s on the waypoint mission, where the
shared rules ran up to 34 s and 108 s short. Their profiles carry these
values as the optional `aircraft.pilot2_timing`; the other profiles keep the
shared rules. `profile_version` and the contract are unchanged (the field is
additive and optional), results saved by earlier contract 2 engines replay as
before, and v2.5.1 plans full auto with the same stop rule as v2.4.0 for
every other drone.

## Ownership

The shared Python core owns coordinate normalization, direction, 2D, Corridor,
Oblique, Orbit and Panorama route generation, ordering,
splitting, photo actions, geographic measurements, estimates, and planning
warnings.

The website and plugin own UI state, map drawing, persistence, sync,
authentication, flight preparation, and file delivery. From engine 2.5.0,
the separate [WPML export API](../README.md#dji-mission-export) serializes
a prepared flight to KMZ bytes. The writers consume planning decisions and
do not recalculate routes, splits, photo actions, or estimates.

## Errors

Invalid requests raise `PlanningError`; `as_dict()` contains a stable code,
field path where applicable, and display message. Flyable plans that cannot be
exported because splitting, waypoint, battery, or location-association rules
are unmet return `validation.export_allowed: false` with structured errors.
Invalid geometry, unsupported versions, missing profiles, and invalid values
fail explicitly. A partial flyable route is never returned as success.
