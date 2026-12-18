// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <carla_converter/carla_converter.hpp>

namespace carla_converter {

namespace {

const std::string kCarlaObjectsTopic = "/carla/objects";
const std::string kCarlaActorListTopic = "/carla/actor_list";
const std::string kCarlaTrafficLightsInfoTopic = "/carla/traffic_lights/info";
const std::string kCarlaTrafficLightsStatusTopic = "/carla/traffic_lights/status";
const std::string kCarlaWorldInfoTopic = "/carla/world_info";

}  // namespace

CarlaConverter::CarlaConverter() : Node("carla_converter") {
  // declare and load parameters
  this->declareAndLoadParameter("ego_data_actors", ego_data_actors_string_,
                                "Comma-separated role names of the actors to publish ego data for (~/<actor_name>/ego_data)",
                                false, false, true);
  this->declareAndLoadParameter("cam_actors", cam_actors_string_,
                                "Comma-separated role names of the actors to publish CAMs for (~/<actor_name>/etsi_cam), "
                                "independent of the other actor lists. Leave empty to publish no CAMs for named actors.",
                                false, false, true);
  this->declareAndLoadParameter("object_list_actors", object_list_actors_string_,
                                "Comma-separated role names of the actors to publish an object list for, transformed into "
                                "the actor frame (~/<actor_name>/object_list): the actor's own object list "
                                "/carla/<actor_name>/object_list if published, otherwise all objects of /carla/objects",
                                false, false, true);
  this->declareAndLoadParameter("cpm_actors", cpm_actors_string_,
                                "Comma-separated role names of the actors to publish CPMs for (~/<actor_name>/cpm), "
                                "independent of the other actor lists. Each CPM contains the objects of the actor's own "
                                "object list /carla/<actor_name>/object_list.",
                                false, false, true);
  this->declareAndLoadParameter("cpm_topic_pattern", cpm_topic_pattern_,
                                "Regex of further ObjectList topics to publish CPMs for (a trailing object_list is replaced "
                                "by cpm, otherwise /cpm is appended), e.g. relayed object lists. ~/<actor_name>/object_list "
                                "of cpm_actors is skipped. Leave empty to disable.",
                                false, false, true);
  this->declareAndLoadParameter("pos_variances", pos_variances_, "Position variance [m^2]", true, false, false);
  this->declareAndLoadParameter("vel_variances", vel_variances_, "Velocity variance [m^2/s^2]", true, false, false);
  this->declareAndLoadParameter("acc_variances", acc_variances_, "Acceleration variance [m^2/s^4]", true, false, false);
  this->declareAndLoadParameter("angle_variances", angle_variances_, "Angle variance [rad^2]", true, false, false);
  this->declareAndLoadParameter("angle_rate_variances", angle_rate_variances_, "Angle rate variance [rad^2/s^2]", true, false,
                                false);
  this->declareAndLoadParameter("steering_angle_ack_variance", steering_angle_ack_variance_,
                                "Ackermann steering angle variance [rad^2]", true, false, false);
  this->declareAndLoadParameter("standstill_threshold", standstill_threshold_,
                                "Velocity threshold to indicate standstill of vehicle [m/s]", true, false, false);
  this->declareAndLoadParameter("enable_traffic_lights", enable_traffic_lights_,
                                "Enable traffic light subscriptions and publishing", false, false, true);
  this->declareAndLoadParameter("traffic_light_frequency", traffic_light_frequency_,
                                "Publishing frequency for traffic lights [Hz]", false, false, true);
  this->declareAndLoadParameter("carla_fixed_frame_id", carla_fixed_frame_id_, "Fixed frame ID used for the CARLA map");
  this->declareAndLoadParameter("cam_penetration_rate", cam_penetration_rate_,
                                "Percentage of all vehicles on the map that send CAM messages. Vehicles from cam_actors "
                                "count towards it and always send CAMs. Further vehicles are selected up to the nearest "
                                "number of vehicles. -1 disables it.",
                                true, false, false, -1.0, 100.0);

  this->setup();
}

template <typename T>
void CarlaConverter::declareAndLoadParameter(const std::string& name,
                                             T& param,
                                             const std::string& description,
                                             const bool add_to_auto_reconfigurable_params,
                                             const bool is_required,
                                             const bool read_only,
                                             const std::optional<double>& from_value,
                                             const std::optional<double>& to_value,
                                             const std::optional<double>& step_value,
                                             const std::string& additional_constraints) {
  rcl_interfaces::msg::ParameterDescriptor param_desc;
  param_desc.description = description;
  param_desc.additional_constraints = additional_constraints;
  param_desc.read_only = read_only;

  auto type = rclcpp::ParameterValue(param).get_type();

  if (from_value.has_value() && to_value.has_value()) {
    if constexpr (std::is_integral_v<T>) {
      rcl_interfaces::msg::IntegerRange range;
      range.set__from_value(static_cast<T>(from_value.value())).set__to_value(static_cast<T>(to_value.value()));
      if (step_value.has_value()) range.set__step(static_cast<T>(step_value.value()));
      param_desc.integer_range = {range};
    } else if constexpr (std::is_floating_point_v<T>) {
      rcl_interfaces::msg::FloatingPointRange range;
      range.set__from_value(static_cast<T>(from_value.value())).set__to_value(static_cast<T>(to_value.value()));
      if (step_value.has_value()) range.set__step(static_cast<T>(step_value.value()));
      param_desc.floating_point_range = {range};
    } else {
      RCLCPP_WARN(this->get_logger(), "Parameter type of parameter '%s' does not support specifying a range", name.c_str());
    }
  }

  this->declare_parameter(name, type, param_desc);

  try {
    param = this->get_parameter(name).get_value<T>();
    std::stringstream ss;
    ss << "Loaded parameter '" << name << "': ";
    if constexpr (is_vector_v<T>) {
      ss << "[";
      for (const auto& element : param) ss << element << (&element != &param.back() ? ", " : "");
      ss << "]";
    } else {
      ss << param;
    }
    RCLCPP_INFO_STREAM(this->get_logger(), ss.str());
  } catch (rclcpp::exceptions::ParameterUninitializedException&) {
    if (is_required) {
      RCLCPP_FATAL_STREAM(this->get_logger(), "Missing required parameter '" << name << "', exiting");
      exit(EXIT_FAILURE);
    } else {
      std::stringstream ss;
      ss << "Missing parameter '" << name << "', using default value: ";
      if constexpr (is_vector_v<T>) {
        ss << "[";
        for (const auto& element : param) ss << element << (&element != &param.back() ? ", " : "");
        ss << "]";
      } else {
        ss << param;
      }
      RCLCPP_WARN_STREAM(this->get_logger(), ss.str());
      this->set_parameters({rclcpp::Parameter(name, rclcpp::ParameterValue(param))});
    }
  }

  if (add_to_auto_reconfigurable_params) {
    std::function<void(const rclcpp::Parameter&)> setter = [&param](const rclcpp::Parameter& p) { param = p.get_value<T>(); };
    auto_reconfigurable_params_.push_back(std::make_tuple(name, setter));
  }
}

rcl_interfaces::msg::SetParametersResult CarlaConverter::parametersCallback(const std::vector<rclcpp::Parameter>& parameters) {
  for (const auto& param : parameters) {
    for (auto& auto_reconfigurable_param : auto_reconfigurable_params_) {
      if (param.get_name() == std::get<0>(auto_reconfigurable_param)) {
        std::get<1>(auto_reconfigurable_param)(param);
        RCLCPP_INFO(this->get_logger(), "Reconfigured parameter '%s' to: %s", param.get_name().c_str(),
                    param.value_to_string().c_str());
        break;
      }
    }
  }

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  return result;
}

void CarlaConverter::setup() {
  // callback for dynamic parameter configuration
  parameters_callback_ =
      this->add_on_set_parameters_callback(std::bind(&CarlaConverter::parametersCallback, this, std::placeholders::_1));

  // parse comma-separated actor name strings into vectors
  std::string actor_name;
  std::stringstream ego_data_actors_ss(ego_data_actors_string_);
  while (std::getline(ego_data_actors_ss, actor_name, ',')) {
    actor_name.erase(std::remove_if(actor_name.begin(), actor_name.end(), isspace), actor_name.end());
    ego_data_actors_.push_back(actor_name);
  }
  std::stringstream cam_actors_ss(cam_actors_string_);
  while (std::getline(cam_actors_ss, actor_name, ',')) {
    actor_name.erase(std::remove_if(actor_name.begin(), actor_name.end(), isspace), actor_name.end());
    if (!actor_name.empty()) cam_actors_.insert(actor_name);
  }
  std::stringstream object_list_actors_ss(object_list_actors_string_);
  while (std::getline(object_list_actors_ss, actor_name, ',')) {
    actor_name.erase(std::remove_if(actor_name.begin(), actor_name.end(), isspace), actor_name.end());
    object_list_actors_.push_back(actor_name);
  }
  std::stringstream cpm_actors_ss(cpm_actors_string_);
  while (std::getline(cpm_actors_ss, actor_name, ',')) {
    actor_name.erase(std::remove_if(actor_name.begin(), actor_name.end(), isspace), actor_name.end());
    if (actor_name.empty() || std::find(cpm_actors_.begin(), cpm_actors_.end(), actor_name) != cpm_actors_.end()) continue;
    cpm_actors_.push_back(actor_name);
  }

  // compile cpm_topic_pattern once, so that an invalid regex fails at startup
  if (!cpm_topic_pattern_.empty()) {
    try {
      cpm_topic_regex_.emplace(cpm_topic_pattern_);
    } catch (const std::regex_error& e) {
      RCLCPP_FATAL(this->get_logger(), "Invalid cpm_topic_pattern '%s': %s, exiting", cpm_topic_pattern_.c_str(), e.what());
      exit(EXIT_FAILURE);
    }
  }

  // setup callback functions
  auto vehicleInfoArgCallback = [this](const std::string& actor_name) {
    return [this, actor_name](const cm::CarlaEgoVehicleInfo::ConstSharedPtr msg) -> void {
      CarlaConverter::vehicleInfoCallback(msg, actor_name);
    };
  };
  auto actorObjectsArgCallback = [this](const std::string& actor_name) {
    return [this, actor_name](const pi::ObjectList::ConstSharedPtr msg) -> void {
      CarlaConverter::actorObjectsCallback(msg, actor_name);
    };
  };
  auto cpmObjectsArgCallback = [this](const std::string& actor_name) {
    return [this, actor_name](const pi::ObjectList::ConstSharedPtr msg) -> void {
      CarlaConverter::cpmObjectsCallback(msg, actor_name);
    };
  };

  // setup tf2 buffer
  tf2_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf2_buffer_->setUsingDedicatedThread(true);
  tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);

  // setup qos
  rclcpp::QoS qosLatching = rclcpp::QoS(rclcpp::KeepLast(1));
  qosLatching.transient_local();
  qosLatching.reliable();

  // setup subscriber and publisher
  sub_objects_ = this->create_subscription<pi::ObjectList>(
      kCarlaObjectsTopic, 1, std::bind(&CarlaConverter::objectsCallback, this, std::placeholders::_1));
  pub_objects_carla_map_ = this->create_publisher<pi::ObjectList>("~/object_list", 1);
  RCLCPP_INFO(this->get_logger(), "Subscribed to '%s'", sub_objects_->get_topic_name());
  RCLCPP_INFO(this->get_logger(), "Publishing to '%s'", pub_objects_carla_map_->get_topic_name());

  // resolves the CARLA ids of configured actors and determines the actors that send CAMs
  sub_actor_list_ = this->create_subscription<cm::CarlaActorList>(
      kCarlaActorListTopic, 1, std::bind(&CarlaConverter::actorListCallback, this, std::placeholders::_1));
  RCLCPP_INFO(this->get_logger(), "Subscribed to '%s'", sub_actor_list_->get_topic_name());

  if (enable_traffic_lights_) {
    sub_traffic_light_info_ = this->create_subscription<cm::CarlaTrafficLightInfoList>(
        kCarlaTrafficLightsInfoTopic, 1, std::bind(&CarlaConverter::trafficLightInfoCallback, this, std::placeholders::_1));
    sub_traffic_light_status_ = this->create_subscription<cm::CarlaTrafficLightStatusList>(
        kCarlaTrafficLightsStatusTopic, 1, std::bind(&CarlaConverter::trafficLightStatusCallback, this, std::placeholders::_1));
    pub_traffic_lights_carla_map_ = this->create_publisher<pi::ObjectList>("~/traffic_lights", 1);
    timer_traffic_lights_ = create_wall_timer(std::chrono::milliseconds(static_cast<int>(1000 / traffic_light_frequency_)),
                                              std::bind(&CarlaConverter::publishTrafficLights, this));
    RCLCPP_INFO(this->get_logger(), "Subscribed to '%s' and '%s'", sub_traffic_light_info_->get_topic_name(),
                sub_traffic_light_status_->get_topic_name());
    RCLCPP_INFO(this->get_logger(), "Publishing to '%s'", pub_traffic_lights_carla_map_->get_topic_name());
  } else {
    RCLCPP_INFO(this->get_logger(), "Traffic light subscriptions and publishing are disabled.");
  }

  sub_world_info_ = this->create_subscription<cm::CarlaWorldInfo>(
      kCarlaWorldInfoTopic, qosLatching, std::bind(&CarlaConverter::worldInfoCallback, this, std::placeholders::_1));
  pub_map_info_ = this->create_publisher<stm::String>("~/map_info", qosLatching);
  RCLCPP_INFO(this->get_logger(), "Subscribed to '%s'", sub_world_info_->get_topic_name());
  RCLCPP_INFO(this->get_logger(), "Publishing to '%s'", pub_map_info_->get_topic_name());

  // setup subscriber and publisher for the configured ego_data_actors_; CAMs are generated from /carla/objects
  for (const std::string& name : ego_data_actors_) setupEgoDataActor(name);

  // setup object subscriber and publisher for object_list_actors_
  for (std::string& actor_name : object_list_actors_) {
    // setup subscriber depending on actor_name
    Subscriber<cm::CarlaEgoVehicleInfo> sub_vehicle_info = this->create_subscription<cm::CarlaEgoVehicleInfo>(
        "/carla/" + actor_name + "/vehicle_info", qosLatching, vehicleInfoArgCallback(actor_name));

    // save subscriber in map with actor_name as key
    sub_vehicle_info_map_.insert({actor_name, sub_vehicle_info});

    // setup publisher depending on actor_name
    Publisher<pi::ObjectList> pub_objects = this->create_publisher<pi::ObjectList>("~/" + actor_name + "/object_list", 1);

    // save publisher in map with actor_name as key
    pub_objects_map_.insert({actor_name, pub_objects});

    // the actor's own object list replaces the objects of /carla/objects while it is published
    Subscriber<pi::ObjectList> sub_actor_objects = this->create_subscription<pi::ObjectList>(
        "/carla/" + actor_name + "/object_list", 1, actorObjectsArgCallback(actor_name));
    sub_actor_objects_map_.insert({actor_name, sub_actor_objects});

    ROS_LOG_STREAM(INFO, "Publishing '" << pub_objects->get_topic_name() << "' for actor " << actor_name << " from '"
                                        << sub_actor_objects->get_topic_name() << "' if published, otherwise from '"
                                        << kCarlaObjectsTopic << "'");
  }

  // setup CPM subscriber and publisher for cpm_actors_, sourced from the actor's own object list
  // (/carla/<actor_name>/object_list). Topics matching cpm_topic_pattern are the other CPM source.
  for (const std::string& actor_name : cpm_actors_) {
    Publisher<etsi_cpm::CollectivePerceptionMessage> pub_cpm =
        this->create_publisher<etsi_cpm::CollectivePerceptionMessage>("~/" + actor_name + "/cpm", 1);
    pub_etsi_cpm_map_.insert({actor_name, pub_cpm});

    Subscriber<pi::ObjectList> sub_cpm_objects =
        this->create_subscription<pi::ObjectList>("/carla/" + actor_name + "/object_list", 1, cpmObjectsArgCallback(actor_name));
    sub_cpm_objects_map_.insert({actor_name, sub_cpm_objects});

    ROS_LOG_STREAM(INFO, "Publishing CPM for actor " << actor_name << " to '" << pub_cpm->get_topic_name() << "', sourced from '"
                                                     << sub_cpm_objects->get_topic_name() << "'");
  }

  // create 1s timer to subscribe to custom topics
  timer_ = this->create_wall_timer(std::chrono::seconds(1), std::bind(&CarlaConverter::subscribeCustomTopics, this));

  // init etsi msg timestamp
  last_cam_msg_ = this->now();
  last_cpm_msg_ = this->now();

  RCLCPP_INFO(this->get_logger(), "carla_converter running...");
}

void CarlaConverter::setupEgoDataActor(const std::string& actor_name) {
  // skip if already set up (actor listed twice in ego_data_actors)
  if (sub_odometry_map_.find(actor_name) != sub_odometry_map_.end()) return;

  auto odometryArgCallback = [this](const std::string& actor_name) {
    return
        [this, actor_name](const nm::Odometry::ConstSharedPtr msg) -> void { CarlaConverter::odometryCallback(msg, actor_name); };
  };
  auto vehicleStatusArgCallback = [this](const std::string& actor_name) {
    return [this, actor_name](const cm::CarlaEgoVehicleStatus::ConstSharedPtr msg) -> void {
      CarlaConverter::vehicleStatusCallback(msg, actor_name);
    };
  };
  auto vehicleInfoArgCallback = [this](const std::string& actor_name) {
    return [this, actor_name](const cm::CarlaEgoVehicleInfo::ConstSharedPtr msg) -> void {
      CarlaConverter::vehicleInfoCallback(msg, actor_name);
    };
  };
  auto imuArgCallback = [this](const std::string& actor_name) {
    return [this, actor_name](const ssm::Imu::ConstSharedPtr msg) -> void { CarlaConverter::imuCallback(msg, actor_name); };
  };

  rclcpp::QoS qosLatching = rclcpp::QoS(rclcpp::KeepLast(1));
  qosLatching.transient_local();
  qosLatching.reliable();

  Subscriber<nm::Odometry> sub_odometry =
      this->create_subscription<nm::Odometry>("/carla/" + actor_name + "/odometry", 1, odometryArgCallback(actor_name));
  Subscriber<cm::CarlaEgoVehicleStatus> sub_vehicle_status = this->create_subscription<cm::CarlaEgoVehicleStatus>(
      "/carla/" + actor_name + "/vehicle_status", 1, vehicleStatusArgCallback(actor_name));
  Subscriber<cm::CarlaEgoVehicleInfo> sub_vehicle_info = this->create_subscription<cm::CarlaEgoVehicleInfo>(
      "/carla/" + actor_name + "/vehicle_info", qosLatching, vehicleInfoArgCallback(actor_name));
  Subscriber<ssm::Imu> sub_imu =
      this->create_subscription<ssm::Imu>("/carla/" + actor_name + "/imu", 1, imuArgCallback(actor_name));

  // save subscriber in map with actor_name as key
  sub_odometry_map_.insert({actor_name, sub_odometry});
  sub_vehicle_status_map_.insert({actor_name, sub_vehicle_status});
  sub_vehicle_info_map_.insert({actor_name, sub_vehicle_info});
  sub_imu_map_.insert({actor_name, sub_imu});

  // setup ego_data publisher
  Publisher<pi::EgoData> pub_ego_data = this->create_publisher<pi::EgoData>("~/" + actor_name + "/ego_data", 1);
  pub_ego_data_map_.insert({actor_name, pub_ego_data});

  ROS_LOG_STREAM(INFO,
                 "Subscribed /carla state topics for actor " << actor_name << " and publishing ~/" << actor_name << "/ego_data");
}

void CarlaConverter::actorListCallback(const cm::CarlaActorList::ConstSharedPtr msg) {
  const auto is_configured_actor = [this](const std::string& role_name) {
    return std::find(object_list_actors_.begin(), object_list_actors_.end(), role_name) != object_list_actors_.end() ||
           std::find(cpm_actors_.begin(), cpm_actors_.end(), role_name) != cpm_actors_.end() ||
           std::find(ego_data_actors_.begin(), ego_data_actors_.end(), role_name) != ego_data_actors_.end() ||
           cam_actors_.count(role_name) > 0;
  };

  // possible ITS stations: top-level actors except sensors, e.g. vehicles and roadside units
  // (sensor names like "objects" often appear in topic names). Shared role names like "autopilot" are not looked up
  std::map<std::string, cm::CarlaActorInfo::_id_type> station_actor_ids;
  std::map<cm::CarlaActorInfo::_id_type, std::string> station_actor_types;
  std::set<std::string> shared_role_names;
  for (const auto& actor : msg->actors) {
    if (actor.parent_id != 0 || actor.type.rfind("sensor.", 0) == 0) continue;
    station_actor_types[actor.id] = actor.type;
    if (actor.rolename.empty() || actor.rolename == "None") continue;
    if (!station_actor_ids.emplace(actor.rolename, actor.id).second) shared_role_names.insert(actor.rolename);
  }
  for (const std::string& role_name : shared_role_names) station_actor_ids.erase(role_name);
  station_actor_ids_ = std::move(station_actor_ids);
  station_actor_types_ = std::move(station_actor_types);

  // update the ids of configured actors, e.g. roadside units (no vehicle_info) or respawned actors
  for (const auto& [role_name, actor_id] : station_actor_ids_) {
    if (!is_configured_actor(role_name) || ego_id_map_[role_name] == actor_id) continue;
    ego_id_map_[role_name] = actor_id;
    ROS_LOG_STREAM(INFO, "Resolved CARLA id " << actor_id << " for configured actor '" << role_name << "' from the actor list");
  }

  // actors that send CAMs (CARLA id -> name): all cam_actors_, and the vehicles selected via cam_penetration_rate below
  std::map<cm::CarlaActorInfo::_id_type, std::string> cam_senders;
  // vehicles on the map: cam_actors_ count towards cam_penetration_rate, all others are candidates (name, id)
  size_t n_vehicles = 0;
  size_t n_cam_actors = 0;
  std::vector<std::pair<std::string, cm::CarlaActorInfo::_id_type>> candidates;

  for (const auto& actor : msg->actors) {
    const bool is_cam_actor = cam_actors_.count(actor.rolename) > 0;

    // walkers cannot be ITS stations and send no CAMs
    if (is_cam_actor && actor.type.rfind("walker.", 0) == 0) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 60000,
                           "Ignoring cam_actors entry '%s', as it is a walker (%s) and walkers send no CAMs",
                           actor.rolename.c_str(), actor.type.c_str());
      continue;
    }
    if (is_cam_actor) cam_senders[actor.id] = actor.rolename;

    if (actor.type.rfind("vehicle.", 0) != 0) continue;
    n_vehicles++;
    if (is_cam_actor) {
      n_cam_actors++;
    } else {
      // configured actors (e.g. ego_data_actors) keep their name, others get the id appended, as role names of
      // e.g. traffic vehicles are not unique
      candidates.emplace_back(
          is_configured_actor(actor.rolename) ? actor.rolename : actor.rolename + "_" + std::to_string(actor.id), actor.id);
    }
  }

  // -1 disables cam_penetration_rate
  if (cam_penetration_rate_ < 0.0) {
    cam_senders_ = std::move(cam_senders);
    cam_penetration_actors_.clear();
    removeUnusedCamPublishers();
    return;
  }

  // cam_actors always send CAMs, even if they alone exceed the rate
  const auto n_target = static_cast<size_t>(std::lround(cam_penetration_rate_ / 100.0 * static_cast<double>(n_vehicles)));
  if (n_cam_actors > n_target) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 60000,
                         "cam_actors alone exceed cam_penetration_rate (%.1f %%): %zu of %zu vehicles send CAMs instead of %zu",
                         cam_penetration_rate_, n_cam_actors, n_vehicles, n_target);
  }

  // select vehicles up to the nearest number of vehicles matching the rate; vehicles selected before
  // come first, so that they do not switch CAMs on and off when the population changes
  std::stable_partition(candidates.begin(), candidates.end(),
                        [this](const auto& candidate) { return cam_penetration_actors_.count(candidate.first) > 0; });
  std::set<std::string> selected;
  for (const auto& [actor_name, actor_id] : candidates) {
    if (n_cam_actors + selected.size() >= n_target) break;
    cam_senders[actor_id] = actor_name;
    selected.insert(actor_name);
  }
  cam_senders_ = std::move(cam_senders);
  removeUnusedCamPublishers();

  if (selected != cam_penetration_actors_) {
    ROS_LOG_STREAM(INFO, n_cam_actors + selected.size() << " of " << n_vehicles << " vehicles send CAMs (cam_penetration_rate: "
                                                        << cam_penetration_rate_ << " %)");
    cam_penetration_actors_ = std::move(selected);
  }
}

void CarlaConverter::subscribeCustomTopics() {
  auto customObjectsArgCallback = [this](const std::string& topic_name) {
    return [this, topic_name](const pi::ObjectList::ConstSharedPtr msg) -> void {
      CarlaConverter::customObjectsCallback(msg, topic_name);
    };
  };
  auto dynamicCpmArgCallback = [this](const std::string& topic_name) {
    return [this, topic_name](const pi::ObjectList::ConstSharedPtr msg) -> void {
      CarlaConverter::dynamicObjectListCpmCallback(msg, topic_name);
    };
  };
  // the object lists of the CARLA ROS bridge are under /carla/, the converter's own outputs under its namespace
  const std::string own_namespace = std::string(this->get_fully_qualified_name()) + "/";

  // iterate over all topics
  std::map<std::string, std::vector<std::string>> topics = this->get_topic_names_and_types();
  for (const auto& topic : topics) {
    std::string topic_name = topic.first;
    std::string topic_type = topic.second[0];
    const bool is_bridge_topic = topic_name.rfind("/carla/", 0) == 0 && topic_name.rfind(own_namespace, 0) != 0;

    if (topic_type == "perception_msgs/msg/ObjectList" && is_bridge_topic) {
      // skip the global feed and the per-actor object sensors (/carla/<actor>/objects); other object lists
      // such as /carla/<actor>/object_list or /carla/<actor>/ideal_objects are converted to ~/<actor>/...
      static const std::regex pattern_objects("/carla/.*\\/objects");
      if (topic_name == kCarlaObjectsTopic || std::regex_match(topic_name, pattern_objects)) continue;

      // remove "/carla/"
      size_t pos = topic_name.find("/carla/");
      if (pos != std::string::npos) {
        topic_name.erase(pos, 7);
      }

      // skip if topic is already subscribed
      if (sub_custom_objects_map_.find(topic_name) != sub_custom_objects_map_.end()) continue;

      // skip /carla/<actor>/object_list of object_list_actors, which is subscribed in setup() as the source of
      // ~/<actor>/object_list
      const std::string actor_name = topic_name.substr(0, topic_name.rfind('/'));
      if (topic_name == actor_name + "/object_list" &&
          std::find(object_list_actors_.begin(), object_list_actors_.end(), actor_name) != object_list_actors_.end()) {
        continue;
      }

      Subscriber<pi::ObjectList> sub_custom_objects =
          this->create_subscription<pi::ObjectList>("/carla/" + topic_name, 1, customObjectsArgCallback(topic_name));
      sub_custom_objects_map_.insert({topic_name, sub_custom_objects});

      Publisher<pi::ObjectList> pub_custom_objects = this->create_publisher<pi::ObjectList>("~/" + topic_name, 1);
      pub_custom_objects_map_.insert({topic_name, pub_custom_objects});

      ROS_LOG_STREAM(INFO, "Subscribed custom topic /carla/" << topic_name << " and publishing ~/" << topic_name);

    } else if (topic_type == "perception_msgs/msg/ObjectList") {
      // dynamic ObjectList -> CPM discovery is opt-in
      if (!cpm_topic_regex_) continue;

      // skip if topic is already subscribed
      if (sub_dynamic_cpm_map_.find(topic_name) != sub_dynamic_cpm_map_.end()) continue;

      // skip ~/<actor>/object_list of cpm_actors, which already send their CPMs
      const bool is_cpm_actor_topic = std::any_of(cpm_actors_.begin(), cpm_actors_.end(), [&](const std::string& actor_name) {
        return topic_name == own_namespace + actor_name + "/object_list";
      });
      if (is_cpm_actor_topic) continue;

      // match against the configured pattern
      if (!std::regex_match(topic_name, *cpm_topic_regex_)) continue;

      // derive the mirrored output topic name (.../object_list -> .../cpm, else append /cpm)
      std::string cpm_topic_suffix = topic_name;
      if (!cpm_topic_suffix.empty() && cpm_topic_suffix.front() == '/') cpm_topic_suffix.erase(0, 1);
      const std::string object_list_suffix = "object_list";
      if (cpm_topic_suffix.size() >= object_list_suffix.size() &&
          cpm_topic_suffix.compare(cpm_topic_suffix.size() - object_list_suffix.size(), object_list_suffix.size(),
                                   object_list_suffix) == 0) {
        cpm_topic_suffix.replace(cpm_topic_suffix.size() - object_list_suffix.size(), object_list_suffix.size(), "cpm");
      } else {
        cpm_topic_suffix += "/cpm";
      }

      Subscriber<pi::ObjectList> sub_dynamic_cpm =
          this->create_subscription<pi::ObjectList>(topic_name, 1, dynamicCpmArgCallback(topic_name));
      sub_dynamic_cpm_map_.insert({topic_name, sub_dynamic_cpm});

      Publisher<etsi_cpm::CollectivePerceptionMessage> pub_dynamic_cpm =
          this->create_publisher<etsi_cpm::CollectivePerceptionMessage>("~/" + cpm_topic_suffix, 1);
      pub_dynamic_cpm_map_.insert({topic_name, pub_dynamic_cpm});

      ROS_LOG_STREAM(INFO, "Subscribed discovered ObjectList topic '"
                               << topic_name << "' (matches cpm_topic_pattern) and publishing ~/" << cpm_topic_suffix);
    }
  }
}

void CarlaConverter::imuCallback(const ssm::Imu::ConstSharedPtr msg, std::string actor_name) {
  // get imu acceleration from actor_name vehicle
  ego_acceleration_map_[actor_name].linear = msg->linear_acceleration;
}

void CarlaConverter::vehicleStatusCallback(const cm::CarlaEgoVehicleStatus::ConstSharedPtr msg, std::string actor_name) {
  // get steering_angle and acceleration from actor_name vehicle
  ego_steering_angle_map_[actor_name] = msg->control.steer;
  ego_status_set_map_[actor_name] = true;
}

void CarlaConverter::vehicleInfoCallback(const cm::CarlaEgoVehicleInfo::ConstSharedPtr msg, std::string actor_name) {
  // get id from actor_name vehicle
  ego_id_map_[actor_name] = msg->id;
  ego_steering_angle_max_map_[actor_name] = 0.0;
  for (const auto& wheel : msg->wheels) {
    ego_steering_angle_max_map_[actor_name] =
        std::max(ego_steering_angle_max_map_[actor_name], static_cast<double>(wheel.max_steer_angle));
  }
  ego_info_set_map_[actor_name] = true;
}

void CarlaConverter::trafficLightInfoCallback(const cm::CarlaTrafficLightInfoList::ConstSharedPtr msg) {
  try {
    msg_traffic_lights_ = std::make_shared<pi::ObjectList>();

    for (auto& traffic_light : msg->traffic_lights) {
      pi::Object pi_light;
      pi_light.id = traffic_light.id;
      pi_light.existence_probability = 1.0;
      oa::initializeState(pi_light, pi::TRAFFICLIGHT::MODEL_ID);
      oa::setPose(pi_light.state, traffic_light.transform);
      oa::setContinuousStateCovarianceAt(pi_light, pi::TRAFFICLIGHT::X, pi::TRAFFICLIGHT::X, pos_variances_);
      oa::setContinuousStateCovarianceAt(pi_light, pi::TRAFFICLIGHT::Y, pi::TRAFFICLIGHT::Y, pos_variances_);
      oa::setContinuousStateCovarianceAt(pi_light, pi::TRAFFICLIGHT::Z, pi::TRAFFICLIGHT::Z, pos_variances_);
      oa::setTrafficLightType(pi_light.state, pi::TRAFFICLIGHT::TYPE_UNKNOWN);
      oa::setTrafficLightState(pi_light.state, pi::TRAFFICLIGHT::STATE_UNKNOWN);

      msg_traffic_lights_->objects.push_back(pi_light);
    }
  } catch (const std::exception& e) {
    RCLCPP_WARN(this->get_logger(), "Skip TrafficLightInfo processing: %s", e.what());
  }
}

/**
 * @brief Converts a CARLA traffic light status value to a perception traffic light state
 *
 * @param status_carla CARLA traffic light status value
 * @return matching perception traffic light state, or unknown if unsupported
 */
int convert_traffic_status(const int status_carla) {
  switch (status_carla) {
    case carla_msgs::msg::CarlaTrafficLightStatus::RED:
      return pi::TRAFFICLIGHT::STATE_RED;
    case carla_msgs::msg::CarlaTrafficLightStatus::YELLOW:
      return pi::TRAFFICLIGHT::STATE_YELLOW;
    case carla_msgs::msg::CarlaTrafficLightStatus::GREEN:
      return pi::TRAFFICLIGHT::STATE_GREEN;
    case carla_msgs::msg::CarlaTrafficLightStatus::UNKNOWN:
      return pi::TRAFFICLIGHT::STATE_UNKNOWN;
    default:
      return pi::TRAFFICLIGHT::STATE_UNKNOWN;
  }
}

void CarlaConverter::trafficLightStatusCallback(const cm::CarlaTrafficLightStatusList::ConstSharedPtr msg) {
  try {
    if (!msg_traffic_lights_ || msg_traffic_lights_->objects.empty()) {
      RCLCPP_WARN(this->get_logger(), "No traffic lights available to process status.");
      return;
    }

    for (const auto carla_traffic_light : msg->traffic_lights) {
      for (auto& pi_traffic_light : msg_traffic_lights_->objects) {
        if (pi_traffic_light.id == carla_traffic_light.id) {
          oa::setTrafficLightState(pi_traffic_light.state, convert_traffic_status(carla_traffic_light.state));
          break;
        }
      }
    }
  } catch (const std::exception& e) {
    RCLCPP_WARN(this->get_logger(), "Skip TrafficLightStatus processing: %s", e.what());
  }
}

void CarlaConverter::worldInfoCallback(const cm::CarlaWorldInfo::ConstSharedPtr msg) {
  const std::string current_map_name = msg->map_name;
  std::smatch match;
  std::string carla_map_name;

  // check if the string matches the default pattern
  std::regex pattern_default_map(R"(Carla/Maps/([^/]+))");
  if (std::regex_match(current_map_name, match, pattern_default_map)) {
    carla_map_name = match[1];
  }

  // check if the string matches the custom pattern
  std::regex pattern_custom_map(R"((.+)/Maps/([^/]+)/\2)");
  if (std::regex_match(current_map_name, match, pattern_custom_map)) {
    carla_map_name = match[2];
  }

  if (carla_map_name.empty()) {
    RCLCPP_ERROR(this->get_logger(), "Wrong format of CARLA map name: '%s'", current_map_name.c_str());
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Received world info for map '%s'.", carla_map_name.c_str());

  stm::String map_info_msg;
  map_info_msg.data = carla_map_name;
  pub_map_info_->publish(map_info_msg);
}

void CarlaConverter::publishTrafficLights() {
  if (msg_traffic_lights_ == nullptr) {
    RCLCPP_INFO(this->get_logger(), "No traffic lights available to publish.");
  } else {
    msg_traffic_lights_->header.frame_id = carla_fixed_frame_id_;
    msg_traffic_lights_->header.stamp = this->now();
    pub_traffic_lights_carla_map_->publish(*msg_traffic_lights_);
  }
}

void CarlaConverter::odometryCallback(const nm::Odometry::ConstSharedPtr msg, std::string actor_name) {
  if (!ego_shape_set_map_[actor_name] || !ego_status_set_map_[actor_name]) return;

  // twist and imu acceleration are defined in the child frame (no transformation needed)
  pi::EgoData msg_ego_data = buildEgoData(msg->header, msg->pose.pose, msg->twist.twist.linear, msg->twist.twist.angular.z,
                                          ego_acceleration_map_[actor_name].linear, ego_id_map_[actor_name],
                                          ego_shape_map_[actor_name], ego_classification_map_[actor_name]);

  // SteeringAngleMax is given in rad (contrary to the description in the documentation)
  // https://github.com/carla-simulator/ros-bridge/blob/e9063d97ff5a724f76adbb1b852dc71da1dcfeec/carla_ros_bridge/src/carla_ros_bridge/ego_vehicle.py#L145C46-L145C81
  oa::setSteeringAngleAck(msg_ego_data.state, -ego_steering_angle_map_[actor_name] * ego_steering_angle_max_map_[actor_name]);
  oa::setContinuousStateCovarianceAt(msg_ego_data.state, pi::EGO::STEERING_ANGLE_ACK, pi::EGO::STEERING_ANGLE_ACK,
                                     steering_angle_ack_variance_);

  // publish ego_data in carla_map frame
  pub_ego_data_map_[actor_name]->publish(msg_ego_data);
}

pi::EgoData CarlaConverter::buildEgoData(const std_msgs::msg::Header& header,
                                         const gm::Pose& pose,
                                         const gm::Vector3& velocity_linear,
                                         double yaw_rate,
                                         const gm::Vector3& acceleration_linear,
                                         pi::EgoData::_vehicle_id_type vehicle_id,
                                         const sm::SolidPrimitive& shape,
                                         uint8_t classification) const {
  // map ego data from CARLA to the perception_msgs EgoData format
  pi::EgoData msg_ego_data;
  msg_ego_data.header = header;

  // fill state
  oa::initializeState(msg_ego_data, pi::EGO::MODEL_ID);
  msg_ego_data.state.header = msg_ego_data.header;
  oa::setPose(msg_ego_data.state, pose);
  // set z for vehicles to center, as for the object list
  if (classification != pi::ObjectClassification::PEDESTRIAN) {
    oa::setZ(msg_ego_data, pose.position.z + shape.dimensions[2] / 2.0);
  }

  oa::setYawRate(msg_ego_data.state, yaw_rate);
  oa::setVelocity(msg_ego_data.state, velocity_linear);
  oa::setAcceleration(msg_ego_data.state, acceleration_linear);
  oa::setStandstill(msg_ego_data.state, std::sqrt(pow(velocity_linear.x, 2) + pow(velocity_linear.y, 2) +
                                                  pow(velocity_linear.z, 2)) <= standstill_threshold_);

  // reference point for object position
  msg_ego_data.state.reference_point.value = pi::ObjectReferencePoint::GEOMETRIC_CENTER;

  // classification, which also gives the CAM its station type and, for vehicles, its reference position at the front
  // of the vehicle
  pi::ObjectClassification msg_classification;
  msg_classification.type = classification;
  msg_classification.probability = 1.0;  // always 1.0 as source is CARLA
  msg_ego_data.state.classifications = {msg_classification};

  // fill variances
  oa::setContinuousStateCovarianceAt(msg_ego_data.state, pi::EGO::X, pi::EGO::X, pos_variances_);
  oa::setContinuousStateCovarianceAt(msg_ego_data.state, pi::EGO::Y, pi::EGO::Y, pos_variances_);
  oa::setContinuousStateCovarianceAt(msg_ego_data.state, pi::EGO::Z, pi::EGO::Z, pos_variances_);
  oa::setContinuousStateCovarianceAt(msg_ego_data.state, pi::EGO::VEL_LON, pi::EGO::VEL_LON, vel_variances_);
  oa::setContinuousStateCovarianceAt(msg_ego_data.state, pi::EGO::VEL_LAT, pi::EGO::VEL_LAT, vel_variances_);
  oa::setContinuousStateCovarianceAt(msg_ego_data.state, pi::EGO::ACC_LON, pi::EGO::ACC_LON, acc_variances_);
  oa::setContinuousStateCovarianceAt(msg_ego_data.state, pi::EGO::ACC_LAT, pi::EGO::ACC_LAT, acc_variances_);
  oa::setContinuousStateCovarianceAt(msg_ego_data.state, pi::EGO::ROLL, pi::EGO::ROLL, angle_variances_);
  oa::setContinuousStateCovarianceAt(msg_ego_data.state, pi::EGO::PITCH, pi::EGO::PITCH, angle_variances_);
  oa::setContinuousStateCovarianceAt(msg_ego_data.state, pi::EGO::YAW, pi::EGO::YAW, angle_variances_);
  oa::setContinuousStateCovarianceAt(msg_ego_data.state, pi::EGO::YAW_RATE, pi::EGO::YAW_RATE, angle_rate_variances_);

  // set vehicle id and dimensions
  msg_ego_data.vehicle_id = vehicle_id;
  msg_ego_data.length = shape.dimensions[0];
  msg_ego_data.width = shape.dimensions[1];
  msg_ego_data.height = shape.dimensions[2];

  return msg_ego_data;
}

void CarlaConverter::publishCam(const std::string& actor_name, const pi::Object& object) {
  sm::SolidPrimitive shape;
  shape.type = sm::SolidPrimitive::BOX;
  shape.dimensions = {oa::getLength(object), oa::getWidth(object), oa::getHeight(object)};
  const uint8_t classification = oa::getClassWithHighestProbability(object).type;

  // the object is the center of its bounding box, but buildEgoData takes the pose of a vehicle on the ground, as
  // odometry gives it
  gm::Pose pose = oa::getPose(object);
  if (classification != pi::ObjectClassification::PEDESTRIAN) pose.position.z -= shape.dimensions[2] / 2.0;

  // velocity and acceleration are longitudinal and lateral already, as EgoData takes them
  gm::Vector3 velocity;
  velocity.x = oa::getVelLon(object);
  velocity.y = oa::getVelLat(object);
  gm::Vector3 acceleration;
  acceleration.x = oa::getAccLon(object);
  acceleration.y = oa::getAccLat(object);

  const pi::EgoData msg_ego_data = buildEgoData(object.state.header, pose, velocity, oa::getYawRate(object), acceleration,
                                                static_cast<pi::EgoData::_vehicle_id_type>(object.id), shape, classification);

  Publisher<etsi_cam::CAM>& pub_etsi_cam = pub_etsi_cam_map_[actor_name];
  if (!pub_etsi_cam) pub_etsi_cam = this->create_publisher<etsi_cam::CAM>("~/" + actor_name + "/etsi_cam", 1);

  // try to convert ego_data to CAM
  try {
    etsi_cam::CAM msg_cam = convertEgoDataCam(msg_ego_data);
    pub_etsi_cam->publish(msg_cam);
  } catch (const std::exception& e) {
    if (this->now() - last_cam_msg_ > rclcpp::Duration(1, 0)) {
      RCLCPP_WARN(this->get_logger(),
                  "Skip EgoData to CAM conversion: %s (Make sure that utm frame exist and unix time is used!)", e.what());
      last_cam_msg_ = this->now();
    }
  }
}

void CarlaConverter::removeUnusedCamPublishers() {
  std::set<std::string> cam_sender_names;
  for (const auto& cam_sender : cam_senders_) cam_sender_names.insert(cam_sender.second);

  for (auto it = pub_etsi_cam_map_.begin(); it != pub_etsi_cam_map_.end();) {
    if (cam_sender_names.count(it->first) > 0 || cam_actors_.count(it->first) > 0) {
      ++it;
      continue;
    }
    ROS_LOG_STREAM(DEBUG, "Removing CAM publisher of actor '" << it->first << "', as it no longer sends CAMs");
    it = pub_etsi_cam_map_.erase(it);
  }
}

void CarlaConverter::objectsCallback(const pi::ObjectList::ConstSharedPtr msg) {
  pi::ObjectList msg_object_list_ = CarlaConverter::convertObjectList(msg);

  // publish object_list in carla_map frame
  pub_objects_carla_map_->publish(msg_object_list_);

  // publish the CAMs of cam_actors and vehicles selected via cam_penetration_rate
  for (const pi::Object& object : msg_object_list_.objects) {
    const auto cam_sender = cam_senders_.find(static_cast<cm::CarlaActorInfo::_id_type>(object.id));
    if (cam_sender != cam_senders_.end()) publishCam(cam_sender->second, object);
  }

  // publish all objects for the actors whose own object list is not published
  for (const std::string& actor_name : object_list_actors_) {
    if (usesOwnObjectList(actor_name)) continue;
    publishActorObjectList(msg_object_list_, actor_name);
  }
}

void CarlaConverter::actorObjectsCallback(const pi::ObjectList::ConstSharedPtr msg, std::string actor_name) {
  if (!usesOwnObjectList(actor_name)) return;
  publishActorObjectList(CarlaConverter::convertObjectList(msg), actor_name);
}

bool CarlaConverter::usesOwnObjectList(const std::string& actor_name) {
  const auto sub_actor_objects = sub_actor_objects_map_.find(actor_name);
  const bool uses_own_object_list =
      sub_actor_objects != sub_actor_objects_map_.end() && sub_actor_objects->second->get_publisher_count() > 0;

  // log when the source changes, starting from /carla/objects
  bool& used_own_object_list = actor_uses_own_object_list_[actor_name];
  if (uses_own_object_list != used_own_object_list) {
    used_own_object_list = uses_own_object_list;
    RCLCPP_INFO(this->get_logger(), "Publishing '%s' from '%s'", pub_objects_map_[actor_name]->get_topic_name(),
                uses_own_object_list ? sub_actor_objects->second->get_topic_name() : kCarlaObjectsTopic.c_str());
  }
  return uses_own_object_list;
}

void CarlaConverter::publishActorObjectList(pi::ObjectList msg_object_list, const std::string& actor_name) {
  // Set increasing sensor ID per role name. As `ego_data_actors_` doesnt change, this assigns a fixed sensor ID to each role.
  for (auto& object : msg_object_list.objects) {
    object.state.sensor_id[0] = ego_id_map_[actor_name];
  }

  // remove element with the actor_name id
  msg_object_list.objects.erase(
      std::remove_if(msg_object_list.objects.begin(), msg_object_list.objects.end(),
                     [this, actor_name](const pi::Object& obj) { return obj.id == ego_id_map_[actor_name]; }),
      msg_object_list.objects.end());

  // transform the object_list from its source frame to actor_name frame
  pi::ObjectList msg_object_list_transformed;
  if (CarlaConverter::transformFrame(msg_object_list, msg_object_list_transformed, actor_name)) {
    pub_objects_map_[actor_name]->publish(msg_object_list_transformed);
  }
}

void CarlaConverter::cpmObjectsCallback(const pi::ObjectList::ConstSharedPtr msg, std::string actor_name) {
  // skip until the CARLA id of the actor, which is its station id, is known from vehicle_info or the actor list
  const auto ego_id = ego_id_map_.find(actor_name);
  if (ego_id == ego_id_map_.end() || ego_id->second == 0) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
                         "Skip CPM for actor '%s': CARLA id not known yet (from '/carla/%s/vehicle_info' or '%s')",
                         actor_name.c_str(), actor_name.c_str(), kCarlaActorListTopic.c_str());
    return;
  }
  const cm::CarlaEgoVehicleInfo::_id_type station_id = ego_id->second;

  // walkers cannot be ITS stations and send no CPMs
  if (isWalker(station_id)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 60000,
                         "Skip CPM for actor '%s', as it is a walker and walkers send no CPMs", actor_name.c_str());
    return;
  }

  pi::ObjectList msg_object_list = CarlaConverter::convertObjectList(msg);

  // Set fixed sensor ID and remove the actor's own entry, same as for the ground-truth object_list_actors_ path
  for (auto& object : msg_object_list.objects) {
    object.state.sensor_id[0] = station_id;
  }
  msg_object_list.objects.erase(std::remove_if(msg_object_list.objects.begin(), msg_object_list.objects.end(),
                                               [station_id](const pi::Object& obj) { return obj.id == station_id; }),
                                msg_object_list.objects.end());

  // transform the object_list from its source frame to the actor_name frame
  pi::ObjectList msg_object_list_transformed;
  if (!CarlaConverter::transformFrame(msg_object_list, msg_object_list_transformed, actor_name)) return;

  auto pub_cpm = pub_etsi_cpm_map_.find(actor_name);
  if (pub_cpm == pub_etsi_cpm_map_.end()) return;

  try {
    etsi_cpm::CollectivePerceptionMessage msg_cpm = convertObjectListCpm(msg_object_list_transformed, station_id);
    pub_cpm->second->publish(msg_cpm);
  } catch (const std::exception& e) {
    if (this->now() - last_cpm_msg_ > rclcpp::Duration(1, 0)) {
      RCLCPP_WARN(this->get_logger(),
                  "Skip ObjectList to CPM conversion for actor '%s': %s "
                  "(Make sure that utm frame exist and unix time is used!)",
                  actor_name.c_str(), e.what());
      last_cpm_msg_ = this->now();
    }
  }
}

void CarlaConverter::customObjectsCallback(const pi::ObjectList::ConstSharedPtr msg, std::string topic_name) {
  pi::ObjectList msg_object_list_ = CarlaConverter::convertObjectList(msg);
  pi::ObjectList msg_object_list_transformed;

  // transform the object_list from carla_map to topic frame if possible
  if (CarlaConverter::transformFrame(msg_object_list_, msg_object_list_transformed, topic_name)) {
    pub_custom_objects_map_[topic_name]->publish(msg_object_list_transformed);
  } else {
    pub_custom_objects_map_[topic_name]->publish(msg_object_list_);
  }
}

uint32_t CarlaConverter::resolveDynamicStationId(const pi::ObjectList& msg, const std::string& topic_name) {
  // empty lists have no sensor id, so keep the topic's last station id
  const auto last_station_id = dynamic_station_id_map_.find(topic_name);
  if (msg.objects.empty() && last_station_id != dynamic_station_id_map_.end()) return last_station_id->second;

  std::optional<uint32_t> station_id;
  std::string source;

  // 1. common sensor_id of the objects, set by cpm2objectlist, so relayed CPMs keep their sender
  uint64_t sensor_id = 0;
  for (const pi::Object& object : msg.objects) {
    if (object.state.sensor_id.empty() || object.state.sensor_id[0] == 0 ||
        object.state.sensor_id[0] > std::numeric_limits<uint32_t>::max() ||
        (sensor_id != 0 && object.state.sensor_id[0] != sensor_id)) {
      sensor_id = 0;
      break;
    }
    sensor_id = object.state.sensor_id[0];
  }
  if (sensor_id != 0) {
    station_id = static_cast<uint32_t>(sensor_id);
    source = "taken from the objects' sensor id";
  }

  // 2. CARLA id of the only actor named in the topic, e.g. ego_vehicle in ~/ego_vehicle/ideal_objects
  if (!station_id.has_value()) {
    std::optional<cm::CarlaActorInfo::_id_type> actor_id;
    std::string role_name;
    bool is_unique = true;
    std::stringstream topic_name_ss(topic_name);
    std::string segment;
    while (std::getline(topic_name_ss, segment, '/')) {
      const auto station_actor_id = station_actor_ids_.find(segment);
      if (station_actor_id == station_actor_ids_.end()) continue;
      if (actor_id.has_value() && *actor_id != station_actor_id->second) is_unique = false;
      actor_id = station_actor_id->second;
      role_name = segment;
    }
    if (actor_id.has_value() && is_unique) {
      station_id = *actor_id;
      source = "CARLA id of the actor '" + role_name + "' in the topic name";
    }
  }

  // 3. hash of the topic name
  if (!station_id.has_value()) {
    station_id = static_cast<uint32_t>(std::hash<std::string>{}(topic_name)) | 0x80000000U;
    source = "derived from the topic name, as neither the objects' sensor id nor the topic name identify a station";
  }

  // resolved per message to follow the actor list (e.g. respawns), but only changes are logged
  if (last_station_id == dynamic_station_id_map_.end() || last_station_id->second != *station_id) {
    dynamic_station_id_map_[topic_name] = *station_id;
    ROS_LOG_STREAM(INFO, "Using station id " << *station_id << " for CPMs from '" << topic_name << "' (" << source << ")");
  }
  return *station_id;
}

bool CarlaConverter::isWalker(const cm::CarlaActorInfo::_id_type actor_id) const {
  const auto station_actor_type = station_actor_types_.find(actor_id);
  return station_actor_type != station_actor_types_.end() && station_actor_type->second.rfind("walker.", 0) == 0;
}

void CarlaConverter::dynamicObjectListCpmCallback(const pi::ObjectList::ConstSharedPtr msg, std::string topic_name) {
  const uint32_t station_id = resolveDynamicStationId(*msg, topic_name);

  // walkers cannot be ITS stations and send no CPMs
  if (isWalker(station_id)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 60000,
                         "Skip CPM for topic '%s', as its station id %u belongs to a walker and walkers send no CPMs",
                         topic_name.c_str(), station_id);
    return;
  }

  try {
    etsi_cpm::CollectivePerceptionMessage msg_cpm = convertObjectListCpm(*msg, station_id);
    pub_dynamic_cpm_map_[topic_name]->publish(msg_cpm);
  } catch (const std::exception& e) {
    if (this->now() - last_cpm_msg_ > rclcpp::Duration(1, 0)) {
      RCLCPP_WARN(this->get_logger(),
                  "Skip ObjectList to CPM conversion for topic '%s': %s "
                  "(Make sure that utm frame exist and unix time is used!)",
                  topic_name.c_str(), e.what());
      last_cpm_msg_ = this->now();
    }
  }
}

pi::ObjectList CarlaConverter::convertObjectList(const pi::ObjectList::ConstSharedPtr msg) {
  // the bridge publishes HEXAMOTION states of the bounding box centers with their classification; add the existence
  // probability, the sensor id and the configured variances
  pi::ObjectList msg_object_list_;
  msg_object_list_.header = msg->header;

  for (const pi::Object& object : msg->objects) {
    // only add classified objects of the supported state model
    if (object.state.classifications.empty() || object.state.model_id != pi::HEXAMOTION::MODEL_ID) continue;
    const uint8_t classification = oa::getClassWithHighestProbability(object).type;

    for (const auto& actor_name : ego_data_actors_) {
      // only continue if ego_info_set_
      if (!ego_info_set_map_[actor_name]) continue;

      // get shape and classification from actor_name vehicle
      if (static_cast<uint64_t>(ego_id_map_[actor_name]) == object.id) {
        sm::SolidPrimitive shape;
        shape.type = sm::SolidPrimitive::BOX;
        shape.dimensions = {oa::getLength(object), oa::getWidth(object), oa::getHeight(object)};
        ego_shape_map_[actor_name] = shape;
        ego_classification_map_[actor_name] = classification;
        ego_shape_set_map_[actor_name] = true;
      }
    }

    pi::Object objectTemp = object;
    objectTemp.existence_probability = 1.0;  // always 1.0 as source is CARLA

    // fill variances
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::X, pi::HEXAMOTION::X, pos_variances_);
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::Y, pi::HEXAMOTION::Y, pos_variances_);
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::Z, pi::HEXAMOTION::Z, pos_variances_);
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::VEL_LON, pi::HEXAMOTION::VEL_LON, vel_variances_);
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::VEL_LAT, pi::HEXAMOTION::VEL_LAT, vel_variances_);
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::ACC_LON, pi::HEXAMOTION::ACC_LON, acc_variances_);
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::ACC_LAT, pi::HEXAMOTION::ACC_LAT, acc_variances_);
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::ROLL, pi::HEXAMOTION::ROLL, angle_variances_);
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::PITCH, pi::HEXAMOTION::PITCH, angle_variances_);
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::YAW, pi::HEXAMOTION::YAW, angle_variances_);
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::ROLL_RATE, pi::HEXAMOTION::ROLL_RATE, angle_rate_variances_);
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::PITCH_RATE, pi::HEXAMOTION::PITCH_RATE, angle_rate_variances_);
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::YAW_RATE, pi::HEXAMOTION::YAW_RATE, angle_rate_variances_);
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::LENGTH, pi::HEXAMOTION::LENGTH, pos_variances_);
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::WIDTH, pi::HEXAMOTION::WIDTH, pos_variances_);
    oa::setContinuousStateCovarianceAt(objectTemp, pi::HEXAMOTION::HEIGHT, pi::HEXAMOTION::HEIGHT, pos_variances_);

    // global object list: Sensor ID 0
    objectTemp.state.sensor_id = {0};

    msg_object_list_.objects.push_back(objectTemp);
  }
  return msg_object_list_;
}

bool CarlaConverter::resolveUtmZone(const std::string& frame_id, const rclcpp::Time& stamp, int& zone, bool& is_northp) {
  // walk up the TF tree to the closest "utm_<zone><N|S>" ancestor (e.g. utm_31N -> carla_map), which
  // anchors the source frame in WGS84
  std::regex pattern_utm_frame(R"(utm_([0-9]+)([NS]))");
  std::smatch match;
  std::string frame = frame_id;
  std::string parent;

  while (!std::regex_match(frame, match, pattern_utm_frame)) {
    if (!tf2_buffer_->_getParent(frame, tf2::TimePointZero, parent)) return false;
    frame = parent;
  }

  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = tf2_buffer_->lookupTransform(frame, frame_id, stamp);
  } catch (const tf2::TransformException&) {
    return false;
  }

  // etsi_its_msgs re-derives the zone from the reference position stored in the message and rejects
  // every perceived object whose zone differs, so the conversion has to run in the zone natural to
  // the source frame itself, not in the anchor's zone - for a CARLA map georeferenced to lat/lon 0/0
  // the two differ for anything west of or south of the map origin. The reference position is stored
  // in units of 1e-7 deg, so round to that before deriving the zone
  double lat = 0.0;
  double lon = 0.0;
  double gamma = 0.0;
  double k = 0.0;
  double easting = 0.0;
  double northing = 0.0;
  GeographicLib::UTMUPS::Reverse(std::stoi(match[1]), match[2] == "N", tf.transform.translation.x, tf.transform.translation.y,
                                 lat, lon, gamma, k);
  GeographicLib::UTMUPS::Forward(std::round(lat * 1e7) * 1e-7, std::round(lon * 1e7) * 1e-7, zone, is_northp, easting, northing);

  return tf2_buffer_->canTransform("utm_" + std::to_string(zone) + (is_northp ? "N" : "S"), frame_id, stamp);
}

etsi_cam::CAM CarlaConverter::convertEgoDataCam(const pi::EgoData msg) {
  etsi_cam::CAM msg_cam;
  int zone = 0;
  bool is_northp = true;
  if (!resolveUtmZone(msg.header.frame_id, msg.header.stamp, zone, is_northp)) {
    throw std::runtime_error("Transformation to global utm frame not found.");
  }
  openads_etsi_its_conversion::egodata2cam(msg, msg_cam, *tf2_buffer_, zone, is_northp);

  return msg_cam;
}

etsi_cpm::CollectivePerceptionMessage CarlaConverter::convertObjectListCpm(const pi::ObjectList& msg, uint32_t station_id) {
  etsi_cpm::CollectivePerceptionMessage msg_cpm;
  int zone = 0;
  bool is_northp = true;
  if (!resolveUtmZone(msg.header.frame_id, msg.header.stamp, zone, is_northp)) {
    throw std::runtime_error("Transformation to global utm frame not found.");
  }

  // vehicle container for vehicles and stations missing from the actor list, RSU container for other actors, e.g.
  // roadside units spawned as static.prop.* (walkers send no CPMs and are skipped before)
  const auto station_actor_type = station_actor_types_.find(station_id);
  const bool is_vehicle =
      station_actor_type == station_actor_types_.end() || station_actor_type->second.rfind("vehicle.", 0) == 0;
  const uint8_t station_type = is_vehicle ? etsi_cpm::WrappedCpmContainer::CHOICE_CONTAINER_DATA_ORIGINATING_VEHICLE_CONTAINER
                                          : etsi_cpm::WrappedCpmContainer::CHOICE_CONTAINER_DATA_ORIGINATING_RSU_CONTAINER;

  // an empty reference_pose_frame_id reports the origin of the ObjectList frame as the CPM reference position
  openads_etsi_its_conversion::objectlist2cpm(msg, msg_cpm, *tf2_buffer_, station_type, station_id, "", zone, is_northp);

  return msg_cpm;
}

bool CarlaConverter::transformFrame(const pi::ObjectList& msg_object_list,
                                    pi::ObjectList& msg_object_list_transformed,
                                    std::string target_frame) {
  if (msg_object_list.objects.empty()) return false;

  try {
    while (true) {
      if (tf2_buffer_->_frameExists(target_frame)) {
        msg_object_list_transformed = tf2_buffer_->transform(msg_object_list, target_frame, tf2::durationFromSec(0.1));
        return true;
      }

      // if target_frame frame does not exist, try to transform to sub_frame
      size_t pos = target_frame.rfind("/");
      if (pos != std::string::npos) {
        target_frame = target_frame.substr(0, pos);
      } else {
        return false;
      }
    }
  } catch (tf2::TransformException& e) {
    ROS_LOG_STREAM(WARN, "Transformation from '" << target_frame << "' or its subframes is not available");
    ROS_LOG_STREAM(WARN, e.what());
    return false;
  }
}

}  // namespace carla_converter

/**
 * @brief Starts the carla_converter ROS node
 *
 * @param argc command-line argument count
 * @param argv command-line argument values
 * @return process exit code
 */
int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<carla_converter::CarlaConverter>();
  rclcpp::executors::SingleThreadedExecutor executor;
  RCLCPP_INFO(node->get_logger(), "Spinning node '%s' with %s", node->get_fully_qualified_name(), "SingleThreadedExecutor");
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();

  return 0;
}
