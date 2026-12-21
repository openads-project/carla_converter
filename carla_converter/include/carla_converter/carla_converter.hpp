// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <GeographicLib/UTMUPS.hpp>
#include <algorithm>
#include <chrono>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <regex>

#include <geometry_msgs/msg/accel.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_perception_msgs/tf2_perception_msgs.hpp>

#include <carla_msgs/msg/carla_actor_list.hpp>
#include <carla_msgs/msg/carla_ego_vehicle_info.hpp>
#include <carla_msgs/msg/carla_ego_vehicle_status.hpp>
#include <carla_msgs/msg/carla_traffic_light_info_list.hpp>
#include <carla_msgs/msg/carla_traffic_light_status_list.hpp>
#include <carla_msgs/msg/carla_world_info.hpp>
#include <etsi_its_cam_msgs/msg/cam.hpp>
#include <etsi_its_cpm_ts_msgs/msg/collective_perception_message.hpp>
#include <openads_etsi_its_conversion/conversion.hpp>
#include <perception_msgs_utils/object_access.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>

#define ROS_LOG_STREAM(level, ...) RCLCPP_##level##_STREAM(this->get_logger(), __VA_ARGS__)

namespace gm = geometry_msgs::msg;
namespace nm = nav_msgs::msg;
namespace pi = perception_msgs::msg;
namespace sm = shape_msgs::msg;
namespace ssm = sensor_msgs::msg;

namespace cm = carla_msgs::msg;
namespace oa = perception_msgs::object_access;
namespace etsi_cam = etsi_its_cam_msgs::msg;
namespace etsi_cpm = etsi_its_cpm_ts_msgs::msg;
namespace stm = std_msgs::msg;

template <typename T>
using Subscriber = typename rclcpp::Subscription<T>::SharedPtr;
template <typename T>
using Publisher = typename rclcpp::Publisher<T>::SharedPtr;

namespace carla_converter {

template <typename C>
struct is_vector : std::false_type {};
template <typename T, typename A>
struct is_vector<std::vector<T, A>> : std::true_type {};
template <typename C>
inline constexpr bool is_vector_v = is_vector<C>::value;

/**
 * @brief CarlaConverter class
 */
class CarlaConverter : public rclcpp::Node {
 public:
  /**
   * @brief Creates the CARLA converter node, loads parameters, and initializes interfaces
   */
  CarlaConverter();

 private:
  /**
   * @brief Declares and loads a ROS parameter
   *
   * @param name name
   * @param param parameter variable to load into
   * @param description description
   * @param add_to_auto_reconfigurable_params enable reconfiguration of parameter
   * @param is_required whether failure to load parameter will stop node
   * @param read_only set parameter to read-only
   * @param from_value parameter range minimum
   * @param to_value parameter range maximum
   * @param step_value parameter range step
   * @param additional_constraints additional constraints description
   */
  template <typename T>
  void declareAndLoadParameter(const std::string& name,
                               T& param,
                               const std::string& description,
                               const bool add_to_auto_reconfigurable_params = true,
                               const bool is_required = false,
                               const bool read_only = false,
                               const std::optional<double>& from_value = std::nullopt,
                               const std::optional<double>& to_value = std::nullopt,
                               const std::optional<double>& step_value = std::nullopt,
                               const std::string& additional_constraints = "");

  /**
   * @brief Handles reconfiguration when a parameter value is changed
   *
   * @param parameters parameters
   * @return parameter change result
   */
  rcl_interfaces::msg::SetParametersResult parametersCallback(const std::vector<rclcpp::Parameter>& parameters);

  /**
   * @brief Sets up subscribers, publishers, timers, and tf2 to configure the node
   */
  void setup();

  /**
   * @brief Periodically scans all active topics and subscribes to
   *        - any new object list topic of the CARLA ROS bridge (under /carla/, outside the converter's namespace),
   *          except /carla/objects, /carla/<actor_name>/objects and /carla/<actor_name>/object_list of
   *          object_list_actors, which is subscribed in setup() as the source of ~/<actor_name>/object_list
   *        - if cpm_topic_pattern is set, any other ObjectList topic matching that pattern, except
   *          ~/<actor_name>/object_list of cpm_actors
   */
  void subscribeCustomTopics();

  /**
   * @brief Subscribes the odometry/vehicle_status/vehicle_info/imu topics of the given actor from
   *        ego_data_actors and sets up its ego_data publisher
   *
   * @param actor_name name of the CARLA actor
   */
  void setupEgoDataActor(const std::string& actor_name);

  /**
   * @brief Stores the CARLA ids of the actors that can be ITS stations and selects the actors that send CAMs
   *        (cam_actors plus further vehicles up to cam_penetration_rate)
   *
   * @param msg incoming CarlaActorList message
   */
  void actorListCallback(const cm::CarlaActorList::ConstSharedPtr msg);

  /**
   * @brief Fills EgoData from the given kinematic state, shared by the EgoData output of ego_data_actors and the CAM
   *        output. The steering angle is left unset.
   *
   * @param header header (frame/stamp) of the source message
   * @param pose pose of the actor, with the position at the bottom of vehicles as in CARLA
   * @param velocity_linear linear velocity of the actor (actor frame)
   * @param yaw_rate yaw rate of the actor
   * @param acceleration_linear linear acceleration of the actor (actor frame)
   * @param vehicle_id CARLA actor id
   * @param shape bounding box of the actor
   * @param classification perception_msgs classification type of the actor
   * @return filled EgoData
   */
  pi::EgoData buildEgoData(const std_msgs::msg::Header& header,
                           const gm::Pose& pose,
                           const gm::Vector3& velocity_linear,
                           double yaw_rate,
                           const gm::Vector3& acceleration_linear,
                           pi::EgoData::_vehicle_id_type vehicle_id,
                           const sm::SolidPrimitive& shape,
                           uint8_t classification) const;

  /**
   * @brief Converts the state of an actor from /carla/objects (the center of its bounding box) to a CAM and
   *        publishes it
   *
   * @param actor_name name to publish the CAM under
   * @param object the actor's entry in /carla/objects
   */
  void publishCam(const std::string& actor_name, const pi::Object& object);

  /**
   * @brief Removes the CAM publishers of actors that no longer send CAMs, e.g. despawned vehicles or vehicles no longer
   *        selected via cam_penetration_rate. Publishers of cam_actors are kept, so that their topics stay across
   *        respawns.
   */
  void removeUnusedCamPublishers();

  /**
   * @brief Stores the latest IMU linear acceleration for the given actor
   *
   * @param msg incoming IMU message
   * @param actor_name name of the CARLA actor
   */
  void imuCallback(const ssm::Imu::ConstSharedPtr msg, std::string actor_name);

  /**
   * @brief Stores the latest steering angle for the given actor
   *
   * @param msg incoming CarlaEgoVehicleStatus message
   * @param actor_name name of the CARLA actor
   */
  void vehicleStatusCallback(const cm::CarlaEgoVehicleStatus::ConstSharedPtr msg, std::string actor_name);

  /**
   * @brief Stores the vehicle id, maximum steering angle, and marks ego info as set
   *
   * @param msg incoming CarlaEgoVehicleInfo message
   * @param actor_name name of the CARLA actor
   */
  void vehicleInfoCallback(const cm::CarlaEgoVehicleInfo::ConstSharedPtr msg, std::string actor_name);

  /**
   * @brief Converts odometry to EgoData and publishes it
   *
   * @param msg incoming Odometry message
   * @param actor_name name of the CARLA actor
   */
  void odometryCallback(const nm::Odometry::ConstSharedPtr msg, std::string actor_name);

  /**
   * @brief Converts the global CARLA object list and publishes it as ~/<actor_name>/object_list of each actor from
   *        object_list_actors without a published own object list, as well as the CAMs of cam_actors and vehicles
   *        selected via cam_penetration_rate
   *
   * @param msg incoming ObjectList message
   */
  void objectsCallback(const pi::ObjectList::ConstSharedPtr msg);

  /**
   * @brief Converts the own object list of an actor from object_list_actors (/carla/<actor_name>/object_list), e.g. of an
   *        object sensor, and publishes it as ~/<actor_name>/object_list instead of the objects of /carla/objects
   *
   * @param msg incoming ObjectList message
   * @param actor_name name of the CARLA actor
   */
  void actorObjectsCallback(const pi::ObjectList::ConstSharedPtr msg, std::string actor_name);

  /**
   * @brief Checks whether the own object list /carla/<actor_name>/object_list of an actor from object_list_actors is
   *        published, and logs when the source of ~/<actor_name>/object_list changes
   *
   * @param actor_name name of the CARLA actor
   * @return true if the own object list is the source of ~/<actor_name>/object_list, false if /carla/objects is
   */
  bool usesOwnObjectList(const std::string& actor_name);

  /**
   * @brief Sets the sensor id of the objects to the CARLA id of the actor, removes the actor itself, transforms the
   *        objects into the actor frame and publishes them as ~/<actor_name>/object_list
   *
   * @param msg_object_list converted ObjectList
   * @param actor_name name of the CARLA actor
   */
  void publishActorObjectList(pi::ObjectList msg_object_list, const std::string& actor_name);

  /**
   * @brief Converts the own object list of an actor from cpm_actors (/carla/<actor_name>/object_list)
   *        to a CPM and publishes it
   *
   * @param msg incoming ObjectList message
   * @param actor_name name of the CARLA actor
   */
  void cpmObjectsCallback(const pi::ObjectList::ConstSharedPtr msg, std::string actor_name);

  /**
   * @brief Converts a custom object list topic of the bridge and publishes the result, optionally transformed
   *
   * @param msg incoming ObjectList message
   * @param topic_name source topic name (without the /carla/ prefix)
   */
  void customObjectsCallback(const pi::ObjectList::ConstSharedPtr msg, std::string topic_name);

  /**
   * @brief Converts a dynamically discovered ObjectList topic (matching cpm_topic_pattern) to
   *        a CPM and publishes it
   *
   * @param msg incoming ObjectList message
   * @param topic_name source topic name
   */
  void dynamicObjectListCpmCallback(const pi::ObjectList::ConstSharedPtr msg, std::string topic_name);

  /**
   * @brief Builds the internal traffic light object list from static CARLA traffic light info
   *
   * @param msg incoming CarlaTrafficLightInfoList message
   */
  void trafficLightInfoCallback(const cm::CarlaTrafficLightInfoList::ConstSharedPtr msg);

  /**
   * @brief Updates traffic light signal states in the internal object list
   *
   * @param msg incoming CarlaTrafficLightStatusList message
   */
  void trafficLightStatusCallback(const cm::CarlaTrafficLightStatusList::ConstSharedPtr msg);

  /**
   * @brief Extracts and publishes the CARLA map name from the world info message
   *
   * @param msg incoming CarlaWorldInfo message
   */
  void worldInfoCallback(const cm::CarlaWorldInfo::ConstSharedPtr msg);

  /**
   * @brief Publishes the current traffic light object list at the configured frequency
   */
  void publishTrafficLights();

  /**
   * @brief Converts an object list of the CARLA ROS bridge: keeps the classified HEXAMOTION objects and sets their
   *        existence probability, sensor id (0) and the configured variances; records the shape and classification
   *        of ego_data_actors
   *
   * @param msg object list of the bridge
   * @return converted ObjectList
   */
  pi::ObjectList convertObjectList(const pi::ObjectList::ConstSharedPtr msg);

  /**
   * @brief Converts an EgoData message to an ETSI CAM message using the UTM transform
   *
   * @param msg EgoData to convert
   * @return converted CAM message
   * @throws std::runtime_error if no UTM frame is found for the EgoData frame
   */
  etsi_cam::CAM convertEgoDataCam(const pi::EgoData msg);

  /**
   * @brief Converts an ObjectList message to an ETSI CPM message using the UTM transform. Roadside units and other
   *        actors that are no vehicles send an originating RSU container, all others a vehicle container
   *
   * @param msg ObjectList to convert
   * @param station_id ETSI station id to report the CPM under
   * @return converted CollectivePerceptionMessage
   */
  etsi_cpm::CollectivePerceptionMessage convertObjectListCpm(const pi::ObjectList& msg, uint32_t station_id);

  /**
   * @brief Resolves the UTM zone/hemisphere to convert the given frame into, shared by both the CAM
   *        and CPM conversion paths. Anchors the frame in WGS84 via its closest "utm_<zone><N|S>"
   *        ancestor in the TF tree and returns the zone natural to the frame's own position, which
   *        is the zone etsi_its_msgs derives from the reference position it stores
   *
   * @param frame_id source TF frame
   * @param stamp source message stamp
   * @param zone output UTM zone number
   * @param is_northp output UTM hemisphere flag
   * @return whether a usable UTM zone was found
   */
  bool resolveUtmZone(const std::string& frame_id, const rclcpp::Time& stamp, int& zone, bool& is_northp);

  /**
   * @brief Resolves the station id for CPMs from a topic matching cpm_topic_pattern
   *
   * Tried in this order:
   * 1. the objects' common sensor_id, which cpm2objectlist sets, so relayed CPMs keep their sender
   * 2. the CARLA id of the actor named in the topic, e.g. ego_vehicle in ~/ego_vehicle/ideal_objects
   * 3. a hash of the topic name
   *
   * @param msg incoming ObjectList
   * @param topic_name source topic name
   * @return station id to report the CPM under
   */
  uint32_t resolveDynamicStationId(const pi::ObjectList& msg, const std::string& topic_name);

  /**
   * @brief Checks whether the given CARLA actor is a walker according to the latest actor list. Walkers cannot be ITS
   *        stations, so they send neither CAMs nor CPMs
   *
   * @param actor_id CARLA actor id
   * @return whether the actor is a walker
   */
  bool isWalker(cm::CarlaActorInfo::_id_type actor_id) const;

  /**
   * @brief Transforms an ObjectList into the target TF frame, falling back to parent frames
   *
   * @param msg_object_list input ObjectList in source frame
   * @param msg_object_list_transformed output ObjectList in target frame
   * @param target_frame desired TF frame name
   */
  bool transformFrame(const pi::ObjectList& msg_object_list,
                      pi::ObjectList& msg_object_list_transformed,
                      std::string target_frame);

  /**
   * @brief Auto-reconfigurable parameters for dynamic reconfiguration
   */
  std::vector<std::tuple<std::string, std::function<void(const rclcpp::Parameter&)>>> auto_reconfigurable_params_;

  /**
   * @brief Callback handle for dynamic parameter reconfiguration
   */
  OnSetParametersCallbackHandle::SharedPtr parameters_callback_;

  // tf and timing variables
  std::unique_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf2_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr timer_traffic_lights_;
  rclcpp::Time last_cam_msg_;
  rclcpp::Time last_cpm_msg_;

  // subscriber and publisher
  Subscriber<pi::ObjectList> sub_objects_;
  Subscriber<cm::CarlaActorList> sub_actor_list_;
  Subscriber<cm::CarlaTrafficLightInfoList> sub_traffic_light_info_;
  Subscriber<cm::CarlaTrafficLightStatusList> sub_traffic_light_status_;
  Subscriber<cm::CarlaWorldInfo> sub_world_info_;

  std::map<std::string, Subscriber<ssm::Imu>> sub_imu_map_;
  std::map<std::string, Subscriber<nm::Odometry>> sub_odometry_map_;
  std::map<std::string, Subscriber<cm::CarlaEgoVehicleStatus>> sub_vehicle_status_map_;
  std::map<std::string, Subscriber<cm::CarlaEgoVehicleInfo>> sub_vehicle_info_map_;
  std::map<std::string, Subscriber<pi::ObjectList>> sub_custom_objects_map_;
  std::map<std::string, Subscriber<pi::ObjectList>> sub_actor_objects_map_;
  std::map<std::string, Subscriber<pi::ObjectList>> sub_cpm_objects_map_;

  // whether the own object list is the source of ~/<actor_name>/object_list, per actor from object_list_actors
  std::map<std::string, bool> actor_uses_own_object_list_;
  std::map<std::string, Subscriber<pi::ObjectList>> sub_dynamic_cpm_map_;

  // last station id per topic matching cpm_topic_pattern
  std::map<std::string, uint32_t> dynamic_station_id_map_;
  // CARLA id per role name of the actors that can be ITS stations, from the latest actor list
  std::map<std::string, cm::CarlaActorInfo::_id_type> station_actor_ids_;
  // CARLA type per id of the actors that can be ITS stations, from the latest actor list
  std::map<cm::CarlaActorInfo::_id_type, std::string> station_actor_types_;

  Publisher<pi::ObjectList> pub_objects_carla_map_;
  Publisher<pi::ObjectList> pub_traffic_lights_carla_map_;
  Publisher<stm::String> pub_map_info_;

  std::map<std::string, Publisher<pi::ObjectList>> pub_objects_map_;
  std::map<std::string, Publisher<pi::EgoData>> pub_ego_data_map_;
  std::map<std::string, Publisher<etsi_cam::CAM>> pub_etsi_cam_map_;
  std::map<std::string, Publisher<pi::ObjectList>> pub_custom_objects_map_;
  std::map<std::string, Publisher<etsi_cpm::CollectivePerceptionMessage>> pub_etsi_cpm_map_;
  std::map<std::string, Publisher<etsi_cpm::CollectivePerceptionMessage>> pub_dynamic_cpm_map_;

  // ros parameters
  std::string carla_fixed_frame_id_ = "carla_map";
  std::string ego_data_actors_string_ = "ego_vehicle";
  std::string cam_actors_string_ = "ego_vehicle";
  std::string object_list_actors_string_ = "ego_vehicle";
  std::string cpm_actors_string_;
  std::vector<std::string> ego_data_actors_;
  std::set<std::string> cam_actors_;
  std::vector<std::string> object_list_actors_;
  std::vector<std::string> cpm_actors_;
  std::string cpm_topic_pattern_;
  std::optional<std::regex> cpm_topic_regex_;  // compiled cpm_topic_pattern, empty if not set
  double pos_variances_ = 0.0;
  double vel_variances_ = 0.0;
  double acc_variances_ = 0.0;
  double angle_variances_ = 0.0;
  double angle_rate_variances_ = 0.0;
  double steering_angle_ack_variance_ = 0.0;
  double standstill_threshold_ = 0.01;
  bool enable_traffic_lights_ = false;
  double traffic_light_frequency_ = 10.0;
  double cam_penetration_rate_ = -1.0;

  // ego information
  std::map<std::string, cm::CarlaEgoVehicleInfo::_id_type> ego_id_map_;
  std::map<std::string, float> ego_steering_angle_map_;
  std::map<std::string, double> ego_steering_angle_max_map_;
  std::map<std::string, gm::Accel> ego_acceleration_map_;
  std::map<std::string, sm::SolidPrimitive> ego_shape_map_;
  std::map<std::string, uint8_t> ego_classification_map_;

  // actors that send CAMs (CARLA id -> name to publish under): cam_actors and vehicles selected via cam_penetration_rate
  std::map<cm::CarlaActorInfo::_id_type, std::string> cam_senders_;
  // vehicles currently selected via cam_penetration_rate
  std::set<std::string> cam_penetration_actors_;

  pi::ObjectList::SharedPtr msg_traffic_lights_;

  // set flags
  std::map<std::string, bool> ego_shape_set_map_;
  std::map<std::string, bool> ego_status_set_map_;
  std::map<std::string, bool> ego_info_set_map_;
};

}  // namespace carla_converter
