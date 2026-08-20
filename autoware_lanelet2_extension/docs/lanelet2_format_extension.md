# Modifying Lanelet2 format for Autoware

## Overview

About the basics of the default format, please refer to main [Lanelet2 repository](https://github.com/fzi-forschungszentrum-informatik/Lanelet2). (see [here](https://github.com/fzi-forschungszentrum-informatik/Lanelet2/blob/master/lanelet2_core/doc/LaneletPrimitives.md) about primitives)

In addition to default Lanelet2 Format, users should add following mandatory/optional tags to their osm lanelet files as explained in reset of this document.
Users may use `autoware_lanelet2_validation` [node](../README.md#nodes) to check if their maps are valid.

The following is the extra format added for Autoware:

- [extra regulatory elements](extra_regulatory_elements.md)
  - Right Of Way
  - Detection Area
  - Road Marking
  - Speed Bump
  - Crosswalk
  - No Stopping Area
  - No Parking Area
  - Bus Stop Area
- [extra lanelet subtype](extra_lanelet_subtypes.md)
  - Roadside Lane
  - Road Shoulder
  - Pedestrian Lane
  - Bicycle Lane

Note that each `extra_regulatory_elements` and `extra_lanelet_subtypes` should faithfully represent the real world map primitives as-is for realizing appropriate behavior on public roads. Although they are not necessarily mandatory for running minimal Autoware, each ODD requires different set of `extra_regulatory_elements` and `extra_lanelet_subtypes` respectively.

[Autoware Vector Map Requirements](https://autowarefoundation.github.io/autoware-documentation/main/design/autoware-architecture/map/map-requirements/vector-map-requirements-overview/) provides more details and guidelines for how to create the Lanelet2 maps without ambiguity while avoiding unintended behaviors due to invalid Lanelet2 map settings.

## Mandatory Tags

### Meta Info

Users may add the `MetaInfo` element to their OSM file to indicate format version and map version of their OSM file. This information is not meant to influence Autoware vehicle's behavior, but is published as ROS message so that developers could know which map was used from ROSBAG log files. MetaInfo elements exists in the same hierarchy with `node`, `way`, and `relation` elements, otherwise JOSM wouldn't be able to load the file correctly.

Here is an example of MetaInfo in osm file:

```xml
<?xml version='1.0' encoding='UTF-8'?>
<osm version='0.6' generator='JOSM'>
  <MetaInfo format_version='1.0' map_version='1.0'/>
  <node>...</node>
  <way>...</way>
  <relation>...</relation>
</osm>
```

### Elevation Tags

Elevation("ele") information for points(`node`) is optional in default Lanelet2 format.
However, some of Autoware packages(e.g. trafficlight_recognizer) need elevation to be included in HD map. Therefore, users must make sure that all points in their osm maps contain elevation tags.

Here is an example osm syntax for node object.

```xml
<node id='1' visible='true' version='1' lat='49.00501435943' lon='8.41687458512'>
  <tag k='ele' v='3.0'/> <!-- this tag is mandatory for Autoware!! -->
</node>
```

### TrafficLights

Default Lanelet2 format uses LineString(`way`) or Polygon class to represent the shape of a traffic light. For Autoware, traffic light objects must be represented only by LineString to avoid confusion, where start point is at bottom left edge and end point is at bottom right edge. Also, "height" tag must be added in order to represent the size in vertical direction (not the position).

The Following image illustrates how LineString is used to represent shape of Traffic Light in Autoware.
![How LineString is used to represent shape of Traffic Light in Autoware](traffic_light.png)

Here is an example osm syntax for traffic light object.

```xml
<way id='13' visible='true' version='1'>
  <nd ref='6' />
  <nd ref='5' />
  <tag k='type' v='traffic_light' />
  <tag k='subtype' v='red_yellow_green' />
  <tag k='height' v='0.5'/> <!-- this tag is mandatory for Autoware!! -->
</way>
```

### Turn Directions

Users must add "turn_direction" tags to lanelets within intersections to indicate vehicle's turning direction. You do not need this tags for lanelets that are not in intersections. If you do not have this tag, Autoware will not be able to light up turning indicators.
This tags only take following values:

- left
- right
- straight

Following image illustrates how lanelets should be tagged.

![Turn Directions: How lanelets should be tagged](turn_direction.png)

Here is an example of osm syntax for lanelets in intersections.

```xml
<relation id='1' visible='true' version='1'>
  <member type='way' ref='2' role='left' />
  <member type='way' ref='3' role='right' />
  <member type='relation' ref='4' role='regulatory_element' />
  <tag k='location' v='urban' />
  <tag k='one_way' v='yes' />
  <tag k='subtype' v='road' />
  <tag k='type' v='lanelet' />
  <tag k='turn_direction' v='left' /> <!-- this tag is mandatory for lanelets at intersections!! -->
</relation>
```

## Optional Taggings

Following tags are optional tags that you may want to add depending on how you want to use your map in Autoware.

### Bidirectional Driving (`one_way` + `bidirectional_driving`)

Some vehicle platforms (e.g. small sidewalk/indoor robots) need to legitimately
drive a lanelet in both directions along the same centerline, rather than
relying on a pair of separate forward-only lanelets. Two tags work together
to opt a lanelet into this behavior; **both are required**, and they gate two
different layers:

- `one_way` (lanelet2-standard tag, already documented above for
  intersection lanelets): setting `one_way=no` on a lanelet is the tag
  lanelet2's own `TrafficRules`/`RoutingGraph` layer reads to decide whether
  to build a routing-graph edge for the *inverted* view of that lanelet
  (`lanelet::ConstLanelet::invert()`) as well as the forward view. This is
  stock lanelet2 behavior, not an Autoware extension — `one_way=no` on a
  lanelet has always meant "passable in both orientations" to
  `lanelet2_routing`. Until now, no code in `autoware_lanelet2_extension` or
  `autoware_route_handler` actually consumed this to build a reverse route,
  so the tag was effectively inert; this documentation becomes load-bearing
  now that `RouteHandler` is being updated to make use of it. The mechanism
  itself (inverted routing-graph edges + auto-flipping `centerline()`) is
  confirmed working end-to-end by
  `autoware_lanelet2_extension/test/src/test_bidirectional_invert_spike.cpp`,
  which builds a routing graph the same way `RouteHandler::setMap()` does and
  verifies both the inverted traversal and the flipped centerline.
- `bidirectional_driving` (**Autoware-only**, not a lanelet2-standard tag):
  set to `yes` to mark a lanelet as an intentional, reviewed candidate for
  reverse-direction routing by Autoware's planning stack. `one_way=no` alone
  only tells lanelet2 the *graph edge can exist*; it says nothing about
  whether Autoware's planners are safe to use it that way. Requiring this
  second, narrow policy tag keeps reverse-routing strictly opt-in per
  corridor — it does not silently activate on every `one_way=no` lanelet in
  a map (some of which may be tagged `one_way=no` for reasons unrelated to
  this feature, e.g. shared bidirectional-traffic lanes handled by a
  different module). A lanelet is only a reverse-route candidate when it
  carries **both** `one_way=no` and `bidirectional_driving=yes`.

Here is an example of a lanelet tagged for bidirectional driving:

```xml
<relation id='1002' visible='true' version='1'>
  <member type='way' ref='2002' role='left' />
  <member type='way' ref='2003' role='right' />
  <tag k='location' v='urban' />
  <tag k='one_way' v='no' />
  <tag k='bidirectional_driving' v='yes' />
  <tag k='subtype' v='road' />
  <tag k='type' v='lanelet' />
</relation>
```

#### Regulatory element gating is per-module, not a blanket map constraint

A `bidirectional_driving=yes` lanelet is **not** required to be free of all
regulatory elements. `stop_line`, `detection_area`, `walkway`, and
`road_crossing` regulatory elements are permitted on a bidirectional-tagged
lanelet, because their `behavior_velocity_planner` modules are being made
direction-aware as part of this same migration.

However, a bidirectional-tagged lanelet **must not** carry any of the
following regulatory element types, which remain out of scope for
reverse-direction travel (their modules are off for this robot and have not
been audited for correctness when the reference path is reversed):

- `traffic_light`
- `intersection`
- `roundabout`
- `crosswalk`
- `blind_spot`
- `no_stopping_area`
- `virtual_traffic_light`
- `occlusion_spot`
- `speed_bump`

A load-time validation check (in `autoware_lanelet2_extension`'s map
validators, or a `RouteHandler`/`mission_planner` startup sanity check) is
expected to reject or warn when a `bidirectional_driving=yes` lanelet carries
one of these deferred regulatory element types, so violations are caught
before a route is planned rather than mishandled silently at runtime.

### Preferred Lateral Bias (`prefer_lateral_ratio` + `prefer_lateral_ratio_reverse`)

By default, Autoware builds the planning reference path from a lanelet's
dead-center centerline (`RouteHandler::getCenterLinePath`). Some corridors
benefit from intentionally biasing that reference path toward one side of the
lane — e.g. to habitually hug one side, leaving room for a known recurring
obstacle — without touching the lanelet's actual centerline/bound geometry.
The `prefer_lateral_ratio` tag (**Autoware-only**, not a lanelet2-standard
tag) expresses this bias:

- `prefer_lateral_ratio` (optional, per lanelet): a value in `[-1.0, 1.0]`,
  where `-1.0` = full left, `0.0` = centerline (default when the tag is
  absent), `+1.0` = full right. This matches this codebase's existing
  right-positive steering convention. The ratio scales the lateral offset by
  the lane's local half-width at each point along the lanelet, so the same
  ratio produces a proportionally consistent bias regardless of lane width.
  This tag only affects the *planning* reference path, not the raw lanelet
  centerline/bound geometry used elsewhere (drivable area, lane departure
  checking, etc. are unaffected).
- `prefer_lateral_ratio_reverse` (optional, only meaningful on
  `bidirectional_driving` lanelets): `prefer_lateral_ratio` is always
  authored relative to the lanelet's native/authored (forward) direction.
  When that same physical lane is traversed backward, lanelet2's own
  `inverted()` semantics already swap and reverse the left/right bound
  geometry (`ConstLanelet::leftBound()`/`rightBound()`), so the reference-
  path builder's left-to-right vector naturally points the opposite physical
  direction on an inverted lanelet. Because of this, by default the
  effective ratio used in reverse is the **same numeric value** as
  `prefer_lateral_ratio` (no extra negation) — this naturally produces a
  **mirrored physical bias** (the opposite physical side of the lane) in
  reverse, for free, without any manual sign flip. If the desired
  reverse-direction bias is NOT simply this natural mirror of the forward
  bias (e.g. a deliberately asymmetric bias), a map author can set
  `prefer_lateral_ratio_reverse` explicitly to override the default.

Transitions between a tagged lanelet and its untagged (or differently
tagged) neighbors are smoothed — the bias ramps in/out over a blend distance
(default ~4m) at each lanelet boundary rather than snapping abruptly.

Here is an example of a lanelet tagged with a lateral bias:

```xml
<relation id='1003' visible='true' version='1'>
  <member type='way' ref='2004' role='left' />
  <member type='way' ref='2005' role='right' />
  <tag k='location' v='urban' />
  <tag k='subtype' v='road' />
  <tag k='type' v='lanelet' />
  <tag k='prefer_lateral_ratio' v='0.5' />
  <tag k='prefer_lateral_ratio_reverse' v='-0.3' />
</relation>
```

See `prefer_lateral_ratio_plan/tagging-instructions.md` (repository root)
for map-authoring guidance, including a safety caveat about extreme ratio
values.

### Narrow Lane (`narrow_lane`)

Some lanelets are simply too narrow for `static_obstacle_avoidance` to ever
safely shift the ego path in-lane around an obstacle — e.g. corridors barely
wider than the vehicle, or lanes where two objects standing on opposite sides
would require squeezing between them with no real margin left. Rather than
relying solely on `static_obstacle_avoidance`'s per-object road-width margin
checks to happen to reject every case in such a lanelet, `narrow_lane`
(**Autoware-only**, not a lanelet2-standard tag) lets a map author declare the
lanelet itself off-limits to in-lane avoidance shifting:

- `narrow_lane` (optional, per lanelet): set to `yes` to mark the lanelet as
  too narrow for safe in-lane avoidance. When an avoidance-target object's
  position falls inside a lanelet tagged `narrow_lane=yes`,
  `static_obstacle_avoidance_module` unconditionally returns no avoidance
  margin for that object (equivalent to "not avoidable"), instead of running
  its usual road-width-based margin computation. Ego does not shift laterally
  around the object in that lanelet.
- Objects inside a `narrow_lane` lanelet still receive a stopping response:
  `autoware_motion_velocity_obstacle_stop_module` checks the same tag
  independently and applies its own dedicated `narrow_lane_margin` lateral
  margin (see `obstacle_stop.obstacle_filtering.lateral_margin.narrow_lane_margin`)
  instead of the module's normal nominal margin when deciding whether the
  object is close enough to the trajectory to warrant a stop. In other words,
  `narrow_lane=yes` trades "avoid it" for "stop for it, with a margin tuned
  for this narrow lanelet" — it does not turn off obstacle handling
  altogether.

Here is an example of a lanelet tagged as a narrow lane:

```xml
<relation id='1004' visible='true' version='1'>
  <member type='way' ref='2006' role='left' />
  <member type='way' ref='2007' role='right' />
  <tag k='location' v='urban' />
  <tag k='subtype' v='road' />
  <tag k='type' v='lanelet' />
  <tag k='narrow_lane' v='yes' />
</relation>
```

### Local Coordinate Expression

Sometimes users might want to create Lanelet2 maps that are not georeferenced.
In such a case, users may use "local_x", "local_y" taggings to express local positions instead of latitude and longitude.
You will need to `lanelet2_map_projector_type` to `Local`, then [autoware map loader](https://github.com/autowarefoundation/autoware_core/tree/main/map/autoware_map_loader#lanelet2_map_loader) will overwrite x,y positions with these tags when they are present.
For z values, use "ele" tags as default Lanelet2 Format.
You would still need to fill in lat and lon attributes so that parser does not crush, but their values could be anything.

Here is example `node` element in osm with "local_x", "local_y" taggings:

```xml
<!-- lat/lon attributes are required, but their values can be anything -->
<node id='40648' visible='true' version='1' lat='0' lon='0'>
  <tag k='local_x' v=2.54'/>
  <tag k='local_y' v=4.38'/>
  <tag k='ele' v='3.0'/>
</node>
```

### Light Bulbs in Traffic Lights

Default Lanelet format can only express shape (base + height) of traffic lights.
However, region_tlr node in Autoware uses positions of each light bulbs to recognize color of traffic light. If users may wish to use this node, "light_bulbs"(`way`) element must be registered to traffic_light regulatory_element object define position and color of each light bulb in traffic lights. If you are using other trafficlight_recognizer nodes(e.g. tlr_mxnet), which only uses bounding box of traffic light, then you do not need to add this object.

"light_bulbs" object is defined using LineString(`way`), and each node of line string is placed at the center of each light bulb. Also, each node should have "color" and optionally "arrow" tags to describe its type. Also, "traffic_light_id" tag is used to indicate which ID of relevant traffic_light element.

"color" tag is used to express the color of the light bulb. Currently only three values are used:

- red
- yellow
- green

"arrow" tag is used to express the direction of the arrow of light bulb:

- up
- right
- left
- up_right
- up_left

Following image illustrates how "light_bulbs" LineString should be created.

![How "light_bulbs" LineString should be created](light_bulbs.png)

Here is an example of osm syntax for light_bulb object:

```xml
<node id=1 version='1' lat='49.00541994701' lon='8.41565013855'>
  <tag k='ele' v='5'/>
  <tag k='color' v='red'/>
</node>
<node id=2 version='1' lat='49.00542091657' lon='8.4156469497'>
  <tag k='ele' v='5'/>
  <tag k='color' v='yellow'/>
</node>
<node id=3 version='1' lat='49.00542180052' lon='8.41564400223'>
  <tag k='ele' v='5'/>
  <tag k='color' v='green'/>
</node>
<node id=3 version='1' lat='49.00542180052' lon='8.41564400223'>
  <tag k='ele' v='4.6'/>
  <tag k='color' v='green'/>
  <tag k=arrow v='right'/>
</node>
<way id=11 version='1'>
  <nd ref=1 />
  <nd ref=2 />
  <nd ref=3 />
  <tag k='traffic_light_id' v='10'/> <!-- id of linestring with type="traffic_light" -->
  <tag k='type' v='light_bulbs' />
</way>
```

After creating "light_bulbs" elements, you have to register them to traffic_light regulatory element as role "light_bulbs".
The following illustrates how light_bulbs are registered to traffic_light regulatory elements.

![How light_bulbs are registered to traffic_light regulatory elements](traffic_light_regulatory_element.png)

```xml
<relation id='8' visible='true' version='1'>
  <tag k='type' v='regulatory_element' />
  <tag k='subtype' v='traffic_light' />
  <member type='way' ref='9' role='ref_line' />
  <member type='way' ref='10' role='refers' /> <!-- refers to the traffic light line string -->
  <member type='way' ref='11' role='light_bulbs'/> <!-- refers to the light_bulb line string -->
</relation>
```

### Centerline

Note that the following explanation is not related to the Lanelet2 map format but how the Autoware handles the centerline in the Lanelet2 map.

Centerline is defined in Lanelet2 to guide the vehicle. By explicitly setting the centerline in the Lanelet2 map, the ego's planned path follows the centerline.
However, based on the current Autoware's usage of the centerline, there are several limitations.

- The object's predicted path also follows the centerline.
  - This may adversely affect the decision making of planning modules since the centerline is supposed to be used only by the ego's path planning.
- The coordinate transformation on the lane's frenet frame cannot be calculated correctly.
- For example, when the lateral distance between the actual road's centerline and a parked vehicle is calculated, actually the result will be the lateral distance between the (explicit) centerline and the vehicle.

To solve above limitations, the `overwriteLaneletsCenterlineWithWaypoints` was implemented in addition to `overwriteLaneletsCenterline` where the centerline in all the lanes is calculated.

- `overwriteLaneletsCenterlineWithWaypoints`
  - The (explicit) centerline in the Lanelet2 map is converted to the new `waypoints` tag. This `waypoints` is only applied to the ego's path planning.
  - Therefore, the above limitations can be solved, but the Autoware's usage of the centerline may be hard to understand.
- `overwriteLaneletsCenterline`
  - The (explicit) centerline in the Lanelet2 map is used as it is. Easy to understand the Autoware's usage of the centerline, but we still have above limitations.

### No Obstacle Segmentation Area

If there is a polygon area that has `no_obstacle_segmentation_area` tag, the obstacle points in this area are removed.
If you want to ignore points for a certain module, you have to define another tag and specify it in the parameter of vector_map_inside_area_filter.
Currently, following tags are defined other than `no_obstacle_segmentation_area`.

- `no_obstacle_segmentation_area_for_run_out`
  - remove points for run out module

_An example:_

```xml
  <way id="1658">
    <nd ref="1653"/>
    <nd ref="1654"/>
    <nd ref="1656"/>
    <nd ref="1657"/>
    <tag k="type" v="no_obstacle_segmentation_area"/>
    <tag k="area" v="yes"/>
  </way>
```

### Hatched Road Markings Area

The area with `hatched_road_markings` tag can be used for avoiding obstacles when there is not enough space to avoid.
Note that in some countries, it is forbidden for vehicles to go inside the area.

_An example:_

```xml
  <way id="9933">
    <nd ref="2058"/>
    <nd ref="2059"/>
    <nd ref="1581"/>
    <nd ref="2057"/>
    <nd ref="4925"/>
    <nd ref="4923"/>
    <nd ref="4921"/>
    <nd ref="4920"/>
    <tag k="type" v="hatched_road_markings"/>
    <tag k="area" v="yes"/>
  </way>
```

### No Drivable Lane

A no drivable lane is a lanelet or more that are out of operation design domain (ODD), i.e., the vehicle **must not** drive autonomously in this/these lanelet/s.
A lanelet becomes no drivable by adding an optional tag under the relevant lanelet in the map file `<tag k="no_drivable_lane" v="yes"/>`.

_An example:_

```xml
<relation id="2621">
    <member type="way" role="left" ref="2593"/>
    <member type="way" role="right" ref="2620"/>
    <tag k="type" v="lanelet"/>
    <tag k="subtype" v="road"/>
    <tag k="speed_limit" v="30.00"/>
    <tag k="location" v="urban"/>
    <tag k="one_way" v="yes"/>
    <tag k="participant:vehicle" v="yes"/>
    <tag k="no_drivable_lane" v="yes"/>
  </relation>
```

For more details about the `no_drivable_lane` concept and design, please refer to the [**_no-drivable-lane-design_**](https://github.com/autowarefoundation/autoware.universe/blob/main/planning/behavior_velocity_planner/autoware_behavior_velocity_no_drivable_lane_module/README.md) document.

### Localization Landmarks

Landmarks, such as AR-Tags, can be defined into the lanelet map to aid localization module.

Landmark Specifications:

<!-- cspell:ignore apiltag -->

- **Shape**: Landmarks must be flat and defined as a polygon with exactly four vertices.
- **Vertex Definition**: Vertices must be defined in a counter-clockwise order.
- **Coordinate System** and Vertex Order:
  - The x-axis must be parallel to the vector extending from the first vertex to the second vertex.
  - The y-axis must be parallel to the vector extending from the second vertex to the third vertex.
- **Required Attributes**:
  - Specify pose_marker for type `<tag k="type" v="pose_marker"/>`
  - Specify the type of the landmark for subtype
    - [AR-Tag](https://autowarefoundation.github.io/autoware.universe/main/localization/autoware_landmark_based_localizer/autoware_ar_tag_based_localizer/): `<tag k="subtype" v="apriltag_16h5"/>`
    - [Reflector](https://autowarefoundation.github.io/autoware.universe/main/localization/autoware_landmark_based_localizer/autoware_lidar_marker_localizer/): `<tag k="subtype" v="reflector"/>`
  - Specify the ID of the landmark for marker_id `<tag k="marker_id" v="0"/>`
    - ID can be assigned arbitrarily as a string, but the same ID must be assigned for the same marker type
    - For example, apiltag_16h5 has 30 different IDs from 0 to 29. If multiple tags of the same type are to be placed in one environment, they should be assigned the same ID.

![localization_landmark](./localization_landmark.drawio.svg)

_An example:_

```xml
...

  <node id="1" lat="35.8xxxxx" lon="139.6xxxxx">
    <tag k="mgrs_code" v="99XXX000000"/>
    <tag k="local_x" v="22.2356"/>
    <tag k="local_y" v="87.4506"/>
    <tag k="ele" v="2.1725"/>
  </node>
  <node id="2" lat="35.8xxxxx" lon="139.6xxxxx">
    <tag k="mgrs_code" v="99XXX000000"/>
    <tag k="local_x" v="22.639"/>
    <tag k="local_y" v="87.5886"/>
    <tag k="ele" v="2.5947"/>
  </node>
  <node id="3" lat="35.8xxxxx" lon="139.6xxxxx">
    <tag k="mgrs_code" v="99XXX000000"/>
    <tag k="local_x" v="22.2331"/>
    <tag k="local_y" v="87.4713"/>
    <tag k="ele" v="3.0208"/>
  </node>
  <node id="4" lat="35.8xxxxx" lon="139.6xxxxx">
    <tag k="mgrs_code" v="99XXX000000"/>
    <tag k="local_x" v="21.8298"/>
    <tag k="local_y" v="87.3332"/>
    <tag k="ele" v="2.5985"/>
  </node>

...

  <way id="5">
    <nd ref="1"/>
    <nd ref="2"/>
    <nd ref="3"/>
    <nd ref="4"/>
    <tag k="type" v="pose_marker"/>
    <tag k="subtype" v="apriltag_16h5"/>
    <tag k="area" v="yes"/>
    <tag k="marker_id" v="0"/>
  </way>

...

```
