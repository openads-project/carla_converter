# `carla_converter`

Converter for CARLA specific ROS 2 data to OpenADS interfaces and ETSI ITS messages.

## Nodes

### `carla_converter`

```mermaid
flowchart LR
    NODE("carla_converter")
    S0:::hidden -->|/carla/objects| NODE
    S1:::hidden -->|/carla/actor_list| NODE
    S2:::hidden -->|/carla/traffic_lights/info| NODE
    S3:::hidden -->|/carla/traffic_lights/status| NODE
    S4:::hidden -->|/carla/world_info| NODE
    S5:::hidden -->|'/carla/' + actor_name + '/vehicle_info'| NODE
    S6:::hidden -->|'/carla/' + actor_name + '/object_list'| NODE
    S7:::hidden -->|'/carla/' + actor_name + '/odometry'| NODE
    S8:::hidden -->|'/carla/' + actor_name + '/vehicle_status'| NODE
    S9:::hidden -->|'/carla/' + actor_name + '/imu'| NODE
    S10:::hidden -->|'/carla/' + topic_name| NODE
    S11:::hidden -->|topic.first| NODE
    NODE -->|~/object_list| P0:::hidden
    NODE -->|~/traffic_lights| P1:::hidden
    NODE -->|~/map_info| P2:::hidden
    NODE -->|'~/' + actor_name + '/object_list'| P3:::hidden
    NODE -->|'~/' + actor_name + '/cpm'| P4:::hidden
    NODE -->|'~/' + actor_name + '/ego_data'| P5:::hidden
    NODE -->|'~/' + topic_name| P6:::hidden
    NODE -->|'~/' + cpm_topic_suffix| P7:::hidden
    NODE -->|'~/' + actor_name + '/etsi_cam'| P8:::hidden
    classDef hidden display: none;
```

#### Subscribed Topics

| Topic | Type | Description |
| --- | --- | --- |
| `/carla/objects` | `perception_msgs/msg/ObjectList` | Objects in the CARLA environment, also the source of all CAMs |
| `/carla/actor_list` | `carla_msgs/msg/CarlaActorList` | CARLA actor list, used to resolve the actor ids, and with them the station ids, of configured actors (e.g. infrastructure units without `vehicle_info`) and of topics matching `cpm_topic_pattern`, to find the actors from `cam_actors` and as vehicle population for `cam_penetration_rate` |
| `/carla/traffic_lights/info` | `carla_msgs/msg/CarlaTrafficLightInfoList` | Global traffic light information |
| `/carla/traffic_lights/status` | `carla_msgs/msg/CarlaTrafficLightStatusList` | Global traffic light status |
| `/carla/world_info` | `carla_msgs/msg/CarlaWorldInfo` | CARLA world/map info |
| `"/carla/" + actor_name + "/vehicle_info"` | `carla_msgs/msg/CarlaEgoVehicleInfo` | Vehicle metadata for actors from `ego_data_actors` and `object_list_actors` |
| `"/carla/" + actor_name + "/object_list"` | `perception_msgs/msg/ObjectList` | Own object list of the actor from any source, e.g. a sensor with id `object_list`, for each actor from `object_list_actors`, whose `~/<actor_name>/object_list` it is the source of while published, and from `cpm_actors` |
| `"/carla/" + actor_name + "/odometry"` | `nav_msgs/msg/Odometry` | Odometry for each actor from `ego_data_actors` |
| `"/carla/" + actor_name + "/vehicle_status"` | `carla_msgs/msg/CarlaEgoVehicleStatus` | Vehicle status for each actor from `ego_data_actors` |
| `"/carla/" + actor_name + "/imu"` | `sensor_msgs/msg/Imu` | IMU data for each actor from `ego_data_actors` |
| `"/carla/" + topic_name` | `perception_msgs/msg/ObjectList` | Custom object list topics of the CARLA ROS bridge that are subscribed and converted automatically, e.g. `/carla/<actor_name>/ideal_objects`. Skipped: `/carla/<actor_name>/objects` and `/carla/<actor_name>/object_list` of `object_list_actors`, which is the source of their `~/<actor_name>/object_list` |
| `topic.first` | `perception_msgs/msg/ObjectList` | Any other object list topic matching `cpm_topic_pattern`, except `~/<actor_name>/object_list` of `cpm_actors`, is subscribed and converted to CPM automatically |

#### Published Topics

| Topic | Type | Description |
| --- | --- | --- |
| `~/object_list` | `perception_msgs/msg/ObjectList` | Output topic for converted object list |
| `~/traffic_lights` | `perception_msgs/msg/ObjectList` | Output topic for converted traffic lights |
| `~/map_info` | `std_msgs/msg/String` | Output topic for map info |
| `"~/" + actor_name + "/object_list"` | `perception_msgs/msg/ObjectList` | Objects of the actor's own object list `/carla/<actor_name>/object_list` if published, otherwise all objects of `/carla/objects`, without the actor itself and transformed into the actor frame, for each actor from `object_list_actors` |
| `"~/" + actor_name + "/cpm"` | `etsi_its_cpm_ts_msgs/msg/CollectivePerceptionMessage` | `/carla/<actor_name>/object_list` converted to CPM for each actor from `cpm_actors` (requires simulation time to be current unix time) |
| `"~/" + actor_name + "/ego_data"` | `perception_msgs/msg/EgoData` | Ego state for each actor from `ego_data_actors` |
| `"~/" + topic_name` | `perception_msgs/msg/ObjectList` | Converted output for each custom object list topic |
| `"~/" + cpm_topic_suffix` | `etsi_its_cpm_ts_msgs/msg/CollectivePerceptionMessage` | CPM for each topic discovered via `cpm_topic_pattern` (a trailing `object_list` is replaced by `cpm`, otherwise `/cpm` is appended; requires the source header stamp to be current unix time) |
| `"~/" + actor_name + "/etsi_cam"` | `etsi_its_cam_msgs/msg/CAM` | State from `/carla/objects` converted to CAM for each actor from `cam_actors` and each vehicle selected via `cam_penetration_rate` (requires simulation time to be of valid unix time) |

#### Parameters

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `ego_data_actors` | `string` | `"ego_vehicle"` | Comma-separated role names of the actors to publish ego data for (~/<actor_name>/ego_data) |
| `cam_actors` | `string` | `"ego_vehicle"` | Comma-separated role names of the actors to publish CAMs for (~/<actor_name>/etsi_cam), independent of the other actor lists. Leave empty to publish no CAMs for named actors. |
| `object_list_actors` | `string` | `"ego_vehicle"` | Comma-separated role names of the actors to publish an object list for, transformed into the actor frame (~/<actor_name>/object_list): the actor's own object list /carla/<actor_name>/object_list if published, otherwise all objects of /carla/objects |
| `cpm_actors` | `string` | - | Comma-separated role names of the actors to publish CPMs for (~/<actor_name>/cpm), independent of the other actor lists. Each CPM contains the objects of the actor's own object list /carla/<actor_name>/object_list. |
| `cpm_topic_pattern` | `string` | - | Regex of further ObjectList topics to publish CPMs for (a trailing object_list is replaced by cpm, otherwise /cpm is appended), e.g. relayed object lists. ~/<actor_name>/object_list of cpm_actors is skipped. Leave empty to disable. |
| `pos_variances` | `float` | `0.0` | Position variance [m^2] |
| `vel_variances` | `float` | `0.0` | Velocity variance [m^2/s^2] |
| `acc_variances` | `float` | `0.0` | Acceleration variance [m^2/s^4] |
| `angle_variances` | `float` | `0.0` | Angle variance [rad^2] |
| `angle_rate_variances` | `float` | `0.0` | Angle rate variance [rad^2/s^2] |
| `steering_angle_ack_variance` | `float` | `0.0` | Ackermann steering angle variance [rad^2] |
| `standstill_threshold` | `float` | `0.01` | Velocity threshold to indicate standstill of vehicle [m/s] |
| `enable_traffic_lights` | `bool` | `false` | Enable traffic light subscriptions and publishing |
| `traffic_light_frequency` | `float` | `10.0` | Publishing frequency for traffic lights [Hz] |
| `carla_fixed_frame_id` | `string` | `"carla_map"` | Fixed frame ID used for the CARLA map |
| `cam_penetration_rate` | `float` | `-1.0` | Percentage of all vehicles on the map that send CAM messages. Vehicles from cam_actors count towards it and always send CAMs. Further vehicles are selected up to the nearest number of vehicles. -1 disables it. |

## Launch Files

### [`carla_converter.launch.py`](launch/carla_converter.launch.py)

| Argument | Default | Description |
| --- | --- | --- |
| `object_list_topic` | `"~/object_list"` | Output topic for converted object list |
| `traffic_lights_topic` | `"~/traffic_lights"` | Output topic for converted traffic lights |
| `map_info_topic` | `"~/map_info"` | Output topic for map info |
| `name` | `"carla_converter"` | Node name |
| `namespace` | `""` | Node namespace |
| `params` | `os.path.join(get_package_share_directory("carla_converter"), "config", "params.yml")` | Path to parameter file |
| `log_level` | `"info"` | ROS logging level (debug, info, warn, error, fatal) |
| `use_sim_time` | `"true"` | Use simulation clock |

### [`transforms.launch.py`](launch/transforms.launch.py)
