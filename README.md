# hector_heightmap_pose_prediction

Predicts the pose a ground robot takes on uneven terrain, its support polygon, and how stable that pose is.

The prediction works on heightmaps. The robot's collision geometry, taken from its URDF, is rendered into a robot heightmap for the current orientation. That heightmap is compared with the terrain from a [map_bag](https://github.com/StefanFabian/map_bag) map to find the contact points. The robot is then iteratively lowered onto the terrain and rotated around the least stable edge of its support polygon until it rests in a stable pose or tips over. Stability is measured with the force-angle stability measure.

It implements the `PosePredictor` interface of [hector_pose_prediction_interface](https://github.com/tu-darmstadt-ros-pkg/hector_pose_prediction_interface). The library is header-only.

Supported ROS 2 distributions: Jazzy and Lyrical.

## Dependencies

* [hector_math](https://github.com/tu-darmstadt-ros-pkg/hector_math) (`hector_math`, `hector_math_ros`)
* [hector_pose_prediction_interface](https://github.com/tu-darmstadt-ros-pkg/hector_pose_prediction_interface)
* [hector_stability_metrics](https://github.com/tu-darmstadt-ros-pkg/hector_stability_metrics)
* [map_bag](https://github.com/StefanFabian/map_bag)
* `urdf`, Eigen

## Build

Clone the repository and the dependencies into the `src` folder of a colcon workspace. Use the branch of each dependency that matches your ROS distribution (`lyrical` where available, otherwise `jazzy`). Then run:

```bash
colcon build --packages-up-to hector_heightmap_pose_prediction --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Build in Release mode for usable performance.

## Usage

```cpp
#include <hector_heightmap_pose_prediction/heightmap_pose_predictor.h>
#include <hector_heightmap_pose_prediction/robot_heightmap_providers/urdf_robot_heightmap_provider.h>

using namespace hector_heightmap_pose_prediction;

map_bag::MapBag::ConstSharedPtr map = ...; // Terrain
auto urdf_model = std::make_shared<urdf::Model>();
urdf_model->initString( robot_description );

// The robot heightmap resolution has to match the map resolution.
auto robot = std::make_shared<UrdfRobotHeightmapProvider<float>>(
    static_cast<float>( map->resolution() ), urdf_model );
HeightmapPosePredictor<float> predictor( map, robot );

// Initial guess, e.g., a position with identity orientation. Updated to the predicted pose.
hector_math::Pose<float> pose = hector_math::Pose<float>::Translation( 1.0f, 2.0f, 0.0f );
hector_pose_prediction_interface::SupportPolygon<float> support_polygon;
float stability = predictor.predictPoseAndSupportPolygon( pose, support_polygon );
if ( !( stability > 0 ) ) {
  // No stable pose found (negative or NaN).
}
```

* The returned stability is the force-angle stability measure of the least stable edge. Larger values mean a more stable pose.
* Contact hull points of the support polygon are in the map frame.
* `tipOverAxis` tips the robot over one edge of a support polygon and returns the stability of the resulting pose.
* `estimateSupportPolygon` computes the support polygon for a given pose without moving the robot.
* Contact information (`predictPoseAndContactInformation`, `estimateContactInformation`) is not implemented. Only the pose and the support polygon are computed.

### Settings

`HeightmapPosePredictorSettings` extends the settings of the interface:

| Setting | Default | Description |
|---|---|---|
| `maximum_iterations` | 10 | Iterations before the prediction gives up. |
| `contact_threshold` | 0.03 m | Height difference up to which a cell counts as in contact for the support polygon. |
| `rotation_contact_threshold` | 0.005 m | Smaller contact threshold for the contact points used to estimate rotations. |
| `fix_xy_coordinates` | false | Keep the x/y position fixed instead of updating it with rotation-induced translations. |
| `min_stability_threshold` | 2 | If the stability is below this value, the robot is tipped over each weak edge to check whether the resulting pose is stable. |

`UrdfRobotHeightmapProvider::setHeightmapGenerationSettings` restricts the robot heightmap to a list of links with `link_whitelist`. Only box, cylinder and sphere collision geometries are supported. Meshes are ignored.

The predictor caches robot heightmaps per orientation. With the `DEBUG` template parameter set to true it records debug information for the last prediction. This makes the predictor not thread-safe.

## Test viewer

If `map_bag_ros`, `tf2_ros` and the message packages are available, a viewer node is built that visualizes a test scenario in RViz. It needs `map_bag_rviz_plugin` for the map display.

```bash
ros2 launch hector_heightmap_pose_prediction view_pose_estimation_test.launch.yaml scenario:=lab:mid_ramp
```

Available scenarios: `flat`, `flat_elevated`, `flat_45`, `ramp_10_degree_y_up`, `ramp_10_degree_y_down`, `ramp_40_degree_y_up`, `ramp_40_degree_y_up_robot_40_degree_y_up`, `ramp_10_degree_x_down`, `ramp_10_degree_y_up_90`, `lab:mid_ramp`.

## Tests and benchmarks

```bash
colcon test --packages-select hector_heightmap_pose_prediction
```

Benchmarks are disabled by default. They are compiled with `-march=native` and require [google benchmark](https://github.com/google/benchmark). Enable them with `-DBUILD_BENCHMARKS=ON`.

## License

Copyright (C) 2019-2026 Stefan Fabian

GPL-3.0-or-later, see [LICENSE](LICENSE).
