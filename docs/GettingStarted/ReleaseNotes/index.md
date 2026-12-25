# Release Notes

## v3.2.1

Corrections to the object information and to the pedestrian and cyclist spawning. Only scripts changed; the scene and the Unity package are those of v3.1.2.

| Change | Up to v3.2.0 | v3.2.1 | Details |
|:--|:--|:--|:--|
| Class confidence (`ClassConfidence confidence`) | `101`, outside the range of the spec (0–100) | `100`, the highest value | [Object class](../../DMProtocols/CooL4/ObjectInfo/index.md#object-class) |
| Object ID of a pedestrian or cyclist that is spawned again | The ID of the pedestrian that used the same object before | A new ID for every spawn | [Objects that leave the scene](../../DMProtocols/CooL4/ObjectInfo/index.md#objects-that-leave-the-scene) |
| Followers that no spawner reuses (placed by hand or made by `SpawnerOnWaypoint`) | Deactivated at the end of the path and kept in the scene for ever | Destroyed at the end of the path | |
| `VehicleKiller` trigger | Did not remove an object whose collider is on a child | Removes it, and returns pooled objects to their spawner | |
| Cyclists | Recognised by the object name only | Marked by the spawner that made them; the name is used for objects placed by hand | [Object class](../../DMProtocols/CooL4/ObjectInfo/index.md#object-class) |

## v3.2.0

Changes to the CooL4 DM messages, requested by the users of the object and signal information. Only scripts changed: the scene and the Unity package are those of v3.1.2 (`V2X_E2E_Simulator_3_1_2.unitypackage`, see [Download](../Download/index.md)).

!!! warning "Check your receiver"
    The timestamp and the object class values are different from v3.1.2. A receiver that corrected the 9-hour offset itself, or that reads class `2` as a person, must be updated.

| Change | Up to v3.1.2 | v3.2.0 | Details |
|:--|:--|:--|:--|
| Time of object info and signal info (`TimestampIts time`) | Counted from 2004‑01‑01 00:00 JST, 9 hours too large | Counted from 2004‑01‑01 00:00 UTC, as in the spec | [Timestamp](../../DMProtocols/CooL4/index.md#timestamp-de_timestampits) |
| Object class (`ClassId id`) | Pedestrians and cyclists `2` | Pedestrians `5` (person), cyclists `4` (light vehicle); vehicles stay `1` | [Object class](../../DMProtocols/CooL4/ObjectInfo/index.md#object-class) |
| Object subclass (`SubclassType subclass_type`) | Always `0` | Passenger car `1`, bus `2`, small truck `3`; bicycle `1`; pedestrian `1` | [Object class](../../DMProtocols/CooL4/ObjectInfo/index.md#object-class) |
| Pedestrians and cyclists that reach the end of their path | Could stay in the object info at their last position | Removed from the message when they disappear | [Objects that leave the scene](../../DMProtocols/CooL4/ObjectInfo/index.md#objects-that-leave-the-scene) |

The [web viewer](../../Tools/WebViewer/index.md) reads the new timestamp and shows the class and subclass of an object. Use the viewer of the same version as the simulator: with a v3.1.2 simulator the v3.2.0 viewer shows times 9 hours ahead.

## v3.1.2 and earlier

See the [releases and tags on GitHub](https://github.com/tlab-wide/V2X_E2E_Simulator/tags).
