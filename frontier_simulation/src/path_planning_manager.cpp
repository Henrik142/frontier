#include "path_planning_manager.hpp"

PathPlanningManager::PathPlanningManager(
        const std::shared_ptr<PlanningMaps> & planning_maps,
        const std::shared_ptr<std::atomic_bool> & map_ready)
        : Node("path_planning_manager") {
    // Initialize the map
    planning_maps_ = planning_maps;
    most_recent_map_ = planning_maps_->acquire(true, true);
    map_ready_ = map_ready;

    double resolution = most_recent_map_->getResolution();
    Eigen::Vector2d origin(most_recent_map_->getOriginX(), most_recent_map_->getOriginY());

    // Initialize parameters
    initParams();

    // TODO: find the actual values of these parameters for the cost function
    BaseNode::vm_ = vm_;        // maximum velocity
    BaseNode::yd_ = yd_;        // maximum yaw rate

    BaseNode::map_ = most_recent_map_;
    BaseNode::map_resolution_ = resolution;
    BaseNode::map_origin_ = origin;
    BaseNode::astar_params_ = path_astar_params_;
    BaseNode::w_y_ = w_y_;          // yaw change weight
    BaseNode::w_dir_ = w_dir_;     // motion consistency weight

    // Initialize utils
    vis_utils_.reset(new VisualizationUtils());
    vis_utils_->initVisUtils(fov_params_);

    frontier_finder_ = std::make_shared<FrontierFinder>();
    frontier_finder_->initFrontierFinder(most_recent_map_, fov_params_, frontier_params_);

    // Parameter file for LKH
    namespace fs = std::filesystem;
    fs::path dir = fs::temp_directory_path() / ("lkh_" + vehicle_name_);
    fs::create_directories(dir);
    data_dir_ = dir.string();
    {
        std::ofstream par_file(data_dir_ + "/single.par");
        par_file << "PROBLEM_FILE = " << data_dir_ << "/single.tsp\n"
                << "MOVE_TYPE = 5\n"
                << "PATCHING_C = 3\n"
                << "PATCHING_A = 2\n"
                << "RUNS = 1\n"
                << "OUTPUT_TOUR_FILE = " << data_dir_ << "/single.txt\n";
    }

    // TF buffer + listener: subscribes to /tf and /tf_static in the background
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Initialize three mutually exclusive callback groups that enable concurrent callbacks
    cb_group_path_planning_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cb_group_odometry_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cb_group_publish_rviz_and_info_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    // Create the service client
    query_client_ = this->create_client<scalar_field_interfaces::srv::QueryScalarFieldBelief>("query_scalar_field_belief");

    // Initialize publishers and subscribers
    publisher_global_path_ = this->create_publisher<visualization_msgs::msg::Marker>("frontier/global_path", 10);
    publisher_global_viewpoints_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("frontier/global_viewpoints", 10);
    publisher_local_path_ = this->create_publisher<visualization_msgs::msg::Marker>("frontier/local_path", 10);
    publisher_refined_viewpoints_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("frontier/refined_viewpoints", 10);
    publisher_next_viewpoint_ = this->create_publisher<visualization_msgs::msg::Marker>("frontier/next_viewpoint", 10);
    publisher_frontiers_ = this->create_publisher<visualization_msgs::msg::Marker>("frontier/cells", 10);
    publisher_viewpoints_ = this->create_publisher<visualization_msgs::msg::Marker>("frontier/viewpoints", 10);
    publisher_cluster_centroids_ = this->create_publisher<visualization_msgs::msg::Marker>("frontier/cluster_centroids", 10);
    publisher_fov_ = this->create_publisher<visualization_msgs::msg::Marker>("frontier/viewpoints_fov", 10);
    publisher_velocity_ = this->create_publisher<visualization_msgs::msg::Marker>("velocity", 10);
    publisher_string_ = this->create_publisher<std_msgs::msg::String>("frontier/status", 10);
    publisher_high_var_poses_ = this->create_publisher<visualization_msgs::msg::Marker>("frontier/high_var_poses", 10);
    publisher_grouped_positions_ = this->create_publisher<visualization_msgs::msg::Marker>("frontier/grouped_positions", 10);

    publisher_pos_target_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("frontier/next_pos", 10);
    publisher_yaw_target_ = this->create_publisher<std_msgs::msg::Float64>("frontier/next_yaw", 10);

    publisher_path_planning_time_ = this->create_publisher<std_msgs::msg::Float64>("frontier/times/path_planning", 10);
    publisher_data_acquire_time_ = this->create_publisher<std_msgs::msg::Float64>("frontier/times/data_acquire", 10);
    publisher_frontier_update_time_ = this->create_publisher<std_msgs::msg::Float64>("frontier/times/frontier_update", 10);
    publisher_cost_matrix_time_ = this->create_publisher<std_msgs::msg::Float64>("frontier/times/cost_matrix", 10);
    publisher_global_tour_time_ = this->create_publisher<std_msgs::msg::Float64>("frontier/times/global_tour", 10);
    publisher_ATSP_time_ = this->create_publisher<std_msgs::msg::Float64>("frontier/times/ATSP", 10);
    publisher_refinement_time_ = this->create_publisher<std_msgs::msg::Float64>("frontier/times/refinement", 10);

    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = cb_group_odometry_;

    subscription_odometry_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "odometry",
        rclcpp::SensorDataQoS(),   // sensor data QoS: best-effort, suited for high-rate streams
        std::bind(&PathPlanningManager::odometryCallback, this, std::placeholders::_1),
        sub_options);

    // Create timer for the path planning initialization
    path_planning_init_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(update_rate_ms_),
        std::bind(&PathPlanningManager::pathPlanningInit, this));
    
    // Create timer that plans a tour over the frontier clusters at a fixed frequency
    path_planning_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(update_rate_ms_),
        std::bind(&PathPlanningManager::pathPlanningCallback, this),
        cb_group_path_planning_);

    // Create timer for publishing RViz and info
    publish_rviz_and_info_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(0.5 * update_rate_ms_)),
        std::bind(&PathPlanningManager::publishRvizAndInfo, this),
        cb_group_publish_rviz_and_info_);

    // Create timer for querying the scalar field
    if (consider_field_) {
        query_scalar_field_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(group_update_rate_ms_),
            std::bind(&PathPlanningManager::QueryScalarField, this),
            cb_group_path_planning_);
    }

    RCLCPP_INFO(this->get_logger(), "Node started");
}

PathPlanningManager::~PathPlanningManager() {
}

void PathPlanningManager::initParams() {
    vehicle_name_ = declare_parameter<std::string>("vehicle_name", "");

    // FOV parameters
    declare_parameter<double>("fov.offset_x", 0.2);
    declare_parameter<double>("fov.offset_y", 0.0);
    declare_parameter<double>("fov.left_angle", -45.0);
    declare_parameter<double>("fov.right_angle", 45.0);
    declare_parameter<double>("fov.max_dist", 0.6);

    fov_params_.offset_x = get_parameter("fov.offset_x").as_double();
    RCLCPP_INFO(get_logger(), "fov.offset_x=%f", fov_params_.offset_x);
    fov_params_.offset_y = get_parameter("fov.offset_y").as_double();
    RCLCPP_INFO(get_logger(), "fov.offset_y=%f", fov_params_.offset_y);
    fov_params_.left_angle = get_parameter("fov.left_angle").as_double();
    RCLCPP_INFO(get_logger(), "fov.left_angle=%f", fov_params_.left_angle);
    fov_params_.right_angle = get_parameter("fov.right_angle").as_double();
    RCLCPP_INFO(get_logger(), "fov.right_angle=%f", fov_params_.right_angle);
    fov_params_.max_dist = get_parameter("fov.max_dist").as_double();
    RCLCPP_INFO(get_logger(), "fov.max_dist=%f", fov_params_.max_dist);

    fov_params_.left_angle = fov_params_.left_angle * M_PI / 180.0;
    fov_params_.right_angle = fov_params_.right_angle * M_PI / 180.0;

    // Frontier parameters
    declare_parameter<double>("frontier.update_inflation_size", 0.2);
    declare_parameter<double>("frontier.cluster_max_radius", 0.5);
    declare_parameter<int>("frontier.candidate_rnum", 8);
    declare_parameter<double>("frontier.candidate_rmin", 0.1);
    declare_parameter<double>("frontier.candidate_rmax", 0.4);
    declare_parameter<double>("frontier.candidate_dphi", 22.5);
    declare_parameter<double>("frontier.candidate_theta", 180.0);
    declare_parameter<int>("frontier.candidate_theta_num", 7);
    declare_parameter<double>("frontier.min_candidate_dist", 0.1);
    declare_parameter<double>("frontier.min_candidate_yaw_diff", 5.0);
    declare_parameter<int>("frontier.min_visib_num", 2);

    frontier_params_.update_inflation_size = get_parameter("frontier.update_inflation_size").as_double();
    RCLCPP_INFO(get_logger(), "frontier.update_inflation_size=%f", frontier_params_.update_inflation_size);
    frontier_params_.cluster_max_radius = get_parameter("frontier.cluster_max_radius").as_double();
    RCLCPP_INFO(get_logger(), "frontier.cluster_max_radius=%f", frontier_params_.cluster_max_radius);
    frontier_params_.candidate_rnum = get_parameter("frontier.candidate_rnum").as_int();
    RCLCPP_INFO(get_logger(), "frontier.candidate_rnum=%d", frontier_params_.candidate_rnum);
    frontier_params_.candidate_rmin = get_parameter("frontier.candidate_rmin").as_double();
    RCLCPP_INFO(get_logger(), "frontier.candidate_rmin=%f", frontier_params_.candidate_rmin);
    frontier_params_.candidate_rmax = get_parameter("frontier.candidate_rmax").as_double();
    RCLCPP_INFO(get_logger(), "frontier.candidate_rmax=%f", frontier_params_.candidate_rmax);
    frontier_params_.candidate_dphi = get_parameter("frontier.candidate_dphi").as_double();
    RCLCPP_INFO(get_logger(), "frontier.candidate_dphi=%f", frontier_params_.candidate_dphi);
    frontier_params_.candidate_theta = get_parameter("frontier.candidate_theta").as_double();
    RCLCPP_INFO(get_logger(), "frontier.candidate_theta=%f", frontier_params_.candidate_theta);
    frontier_params_.candidate_theta_num = get_parameter("frontier.candidate_theta_num").as_int();
    RCLCPP_INFO(get_logger(), "frontier.candidate_theta_num=%d", frontier_params_.candidate_theta_num);
    frontier_params_.min_candidate_dist = get_parameter("frontier.min_candidate_dist").as_double();
    RCLCPP_INFO(get_logger(), "frontier.min_candidate_dist=%f", frontier_params_.min_candidate_dist);
    frontier_params_.min_candidate_yaw_diff = get_parameter("frontier.min_candidate_yaw_diff").as_double();
    RCLCPP_INFO(get_logger(), "frontier.min_candidate_yaw_diff=%f", frontier_params_.min_candidate_yaw_diff);
    frontier_params_.min_visib_num = get_parameter("frontier.min_visib_num").as_int();
    RCLCPP_INFO(get_logger(), "frontier.min_visib_num=%d", frontier_params_.min_visib_num);

    // Convert degrees to radians
    frontier_params_.candidate_dphi = frontier_params_.candidate_dphi * M_PI / 180.0;
    frontier_params_.candidate_theta = frontier_params_.candidate_theta * M_PI / 180.0;
    frontier_params_.min_candidate_yaw_diff = frontier_params_.min_candidate_yaw_diff * M_PI / 180.0;

    // Path planning parameters
    declare_parameter<int>("path_planning.update_rate_ms", 200);
    declare_parameter<bool>("path_planning.global_tour_greedy", true);
    declare_parameter<bool>("path_planning.refine_local", true);
    declare_parameter<bool>("path_planning.consider_field", true);
    declare_parameter<int>("path_planning.refine_num_targets", 2);
    declare_parameter<double>("path_planning.refine_radius", 1.0);
    declare_parameter<int>("path_planning.refine_num_points", 20);
    declare_parameter<int>("path_planning.refine_num_points_first", 30);
    declare_parameter<double>("path_planning.refine_max_decay", 0.5);
    declare_parameter<int>("path_planning.group_update_rate_ms", 2000);
    declare_parameter<double>("path_planning.field_query_res", 0.2);
    declare_parameter<double>("path_planning.field_query_box_size", 4.0);
    declare_parameter<double>("path_planning.variance_thresh", 3.0);
    declare_parameter<int>("path_planning.min_group_size", 3);
    declare_parameter<double>("path_planning.field_group_radius", 2.0);
    declare_parameter<double>("path_planning.vm", 1.0);
    declare_parameter<double>("path_planning.yd", 0.7);
    declare_parameter<double>("path_planning.w_y", 1.0);
    declare_parameter<double>("path_planning.w_dir", 1.0);
    declare_parameter<double>("path_planning.astar.resolution", 0.3);
    declare_parameter<double>("path_planning.astar.lambda_heu", 10.0);
    declare_parameter<double>("path_planning.astar.max_search_time_global", 0.001);
    declare_parameter<double>("path_planning.astar.max_search_time_local", 0.01);
    declare_parameter<int>("path_planning.astar.allocate_num", 100000);

    update_rate_ms_ = get_parameter("path_planning.update_rate_ms").as_int();
    RCLCPP_INFO(get_logger(), "path_planning.update_rate_ms=%d", update_rate_ms_);
    global_tour_greedy_ = get_parameter("path_planning.global_tour_greedy").as_bool();
    RCLCPP_INFO(get_logger(), "path_planning.global_tour_greedy=%s", global_tour_greedy_ ? "true" : "false");
    refine_local_ = get_parameter("path_planning.refine_local").as_bool();
    RCLCPP_INFO(get_logger(), "path_planning.refine_local=%s", refine_local_ ? "true" : "false");
    consider_field_ = get_parameter("path_planning.consider_field").as_bool();
    RCLCPP_INFO(get_logger(), "path_planning.consider_field=%s", consider_field_ ? "true" : "false");
    refine_num_targets_ = get_parameter("path_planning.refine_num_targets").as_int();
    RCLCPP_INFO(get_logger(), "path_planning.refine_num_targets=%d", refine_num_targets_);
    refine_radius_ = get_parameter("path_planning.refine_radius").as_double();
    RCLCPP_INFO(get_logger(), "path_planning.refine_radius=%f", refine_radius_);
    refine_num_points_ = get_parameter("path_planning.refine_num_points").as_int();
    RCLCPP_INFO(get_logger(), "path_planning.refine_num_points=%d", refine_num_points_);
    refine_num_points_first_ = get_parameter("path_planning.refine_num_points_first").as_int();
    RCLCPP_INFO(get_logger(), "path_planning.refine_num_points_first=%d", refine_num_points_first_);
    refine_max_decay_ = get_parameter("path_planning.refine_max_decay").as_double();
    RCLCPP_INFO(get_logger(), "path_planning.refine_max_decay=%f", refine_max_decay_);
    group_update_rate_ms_ = get_parameter("path_planning.group_update_rate_ms").as_int();
    RCLCPP_INFO(get_logger(), "path_planning.group_update_rate_ms=%d", group_update_rate_ms_);
    field_query_res_ = get_parameter("path_planning.field_query_res").as_double();
    RCLCPP_INFO(get_logger(), "path_planning.field_query_res=%f", field_query_res_);
    field_query_box_size_ = get_parameter("path_planning.field_query_box_size").as_double();
    RCLCPP_INFO(get_logger(), "path_planning.field_query_box_size=%f", field_query_box_size_);
    variance_thresh_ = get_parameter("path_planning.variance_thresh").as_double();
    RCLCPP_INFO(get_logger(), "path_planning.variance_thresh=%f", variance_thresh_);
    min_group_size_ = get_parameter("path_planning.min_group_size").as_int();
    RCLCPP_INFO(get_logger(), "path_planning.min_group_size=%d", min_group_size_);
    field_group_radius_ = get_parameter("path_planning.field_group_radius").as_double();
    RCLCPP_INFO(get_logger(), "path_planning.field_group_radius=%f", field_group_radius_);
    vm_ = get_parameter("path_planning.vm").as_double();
    RCLCPP_INFO(get_logger(), "path_planning.vm=%f", vm_);
    yd_ = get_parameter("path_planning.yd").as_double();
    RCLCPP_INFO(get_logger(), "path_planning.yd=%f", yd_);
    w_y_ = get_parameter("path_planning.w_y").as_double();
    RCLCPP_INFO(get_logger(), "path_planning.w_y=%f", w_y_);
    w_dir_ = get_parameter("path_planning.w_dir").as_double();
    RCLCPP_INFO(get_logger(), "path_planning.w_dir=%f", w_dir_);
    path_astar_params_.resolution = get_parameter("path_planning.astar.resolution").as_double();
    RCLCPP_INFO(get_logger(), "path_planning.astar.resolution=%f", path_astar_params_.resolution);
    path_astar_params_.lambda_heu = get_parameter("path_planning.astar.lambda_heu").as_double();
    RCLCPP_INFO(get_logger(), "path_planning.astar.lambda_heu=%f", path_astar_params_.lambda_heu);

    max_search_time_global_ = get_parameter("path_planning.astar.max_search_time_global").as_double();
    RCLCPP_INFO(get_logger(), "path_planning.astar.max_search_time_global=%f", max_search_time_global_);
    max_search_time_local_ = get_parameter("path_planning.astar.max_search_time_local").as_double();
    RCLCPP_INFO(get_logger(), "path_planning.astar.max_search_time_local=%f", max_search_time_local_);

    path_astar_params_.max_search_time = max_search_time_global_;

    path_astar_params_.allocate_num = get_parameter("path_planning.astar.allocate_num").as_int();
    RCLCPP_INFO(get_logger(), "path_planning.astar.allocate_num=%d", path_astar_params_.allocate_num);
}

void PathPlanningManager::pathPlanningInit() {
    if (!path_planning_initialized_) {
        publishFrontierStatusEmpty();
        publishGroupStatusEmpty();
        publishPathplanningStatusEmpty();
    }

    // Wait for the first odometry message and the map initialization
    if (!odometry_received_ || !map_ready_->load(std::memory_order_acquire))
        return;

    Eigen::Vector2d hippo_position;
    Eigen::Vector2d hippo_velocity;
    double hippo_yaw;
    {
        std::lock_guard<std::mutex> lock(hippo_state_mutex_);
        hippo_position = hippo_position_;
        hippo_velocity = hippo_velocity_;
        hippo_yaw = hippo_yaw_;
    }

    // Complete one 360-degree rotation before starting the main path planning loop
    if (!init_rotation_started_) {
        hippo_yaw_start_ = hippo_yaw;
        RCLCPP_INFO(this->get_logger(), "Starting initial rotation.");
        init_rotation_started_ = true;
    } else if (!init_rotation_finished_) {
        double wrapped_yaw = wrapYaw(hippo_yaw - hippo_yaw_start_);
        double target_yaw;
        if (wrapped_yaw < 3* M_PI / 2 && wrapped_yaw >= - M_PI / 4) {
            target_yaw = hippo_yaw + M_PI / 4;
            if (wrapped_yaw >= M_PI) {
                init_rotation_halfway_ = true;
            }
        }

        if (init_rotation_halfway_ && wrapped_yaw < M_PI / 4) {
            target_yaw = hippo_yaw_start_;
        }

        if (init_rotation_halfway_ && fabs(wrapped_yaw) < 1e-3) {
            init_rotation_finished_ = true;
            path_planning_initialized_ = true;
            RCLCPP_INFO(this->get_logger(), "Finished initial rotation.");
            path_planning_init_timer_->cancel();
            path_planning_init_timer_.reset();
            return;
        }

        geometry_msgs::msg::Vector3Stamped target_pos_msg;
        target_pos_msg.header.stamp = this->now();
        target_pos_msg.header.frame_id = "map";
        target_pos_msg.vector.x = hippo_position.x();
        target_pos_msg.vector.y = hippo_position.y();
        target_pos_msg.vector.z = 0.0;
        publisher_pos_target_->publish(target_pos_msg);

        std_msgs::msg::Float64 target_yaw_msg;
        target_yaw_msg.data = target_yaw;
        publisher_yaw_target_->publish(target_yaw_msg);
    }
}

int PathPlanningManager::pathPlanningCallback() {
    // only execute if path planning has been initialized
    if (!path_planning_initialized_)
        return WAITING_FOR_INIT;

    RCLCPP_INFO(this->get_logger(), "Starting pathplanning...");

    double t1 = this->now().seconds();

    // --------------------------------------------------------------------------------

    RCLCPP_INFO(this->get_logger(), "Acquiring most recent data.");

    double t1_data_acquire = this->now().seconds();

    // Acquire the most recent map and set it for all consumers
    bool reset_updated_box = true;
    bool reset_chunks = true;
    most_recent_map_ = planning_maps_->acquire(reset_updated_box, reset_chunks);
    frontier_finder_->setMap(most_recent_map_);
    BaseNode::map_ = most_recent_map_;

    path_astar_params_.max_search_time = max_search_time_global_;
    BaseNode::astar_params_ = path_astar_params_;

    Eigen::Vector2d hippo_position;
    Eigen::Vector2d hippo_velocity;
    double hippo_yaw;
    {
        std::lock_guard<std::mutex> lock(hippo_state_mutex_);
        hippo_position = hippo_position_;
        hippo_velocity = hippo_velocity_;
        hippo_yaw = hippo_yaw_;
    }

    double t2_data_acquire = this->now().seconds();

    // --------------------------------------------------------------------------------

    RCLCPP_INFO(this->get_logger(), "Updating frontiers.");

    double t1_frontier_update = this->now().seconds();

    // find frontiers, sample viewpoints
    frontier_finder_->findFrontiers();
    frontier_finder_->computeClustersToVisit();
    
    if (frontier_finder_->getFrontierClusters().empty()) {
        publishFrontierStatusEmpty();
        if (groups_.empty()) {
            RCLCPP_INFO(this->get_logger(), "No frontier clusters or high variance groups available.");
            publishGroupStatusEmpty();
            publishPathplanningStatusEmpty();
            return NO_TARGET;
        }
    }

    double t2_frontier_update = this->now().seconds();

    // --------------------------------------------------------------------------------

    RCLCPP_INFO(this->get_logger(), "Computing cost matrix for global planning.");

    double t1_cost_matrix = this->now().seconds();

    std::vector<int> removed_cluster_ids = frontier_finder_->getRemovedIds();

    /*
    std::string removed_info = "Removed cluster IDs: ";
    for (int removed_id : removed_cluster_ids) {
        std::ostringstream oss;
        oss << removed_id;
        if (removed_id != removed_cluster_ids.back()) oss << ",";
        removed_info += oss.str();
    }
    RCLCPP_INFO(this->get_logger(), "%s", removed_info.c_str());

    std::list<FrontierCluster> frontier_clusters_tmp = frontier_finder_->getFrontierClusters();
    RCLCPP_INFO(this->get_logger(), "Number of frontier clusters (total, old, new): %zu, %d, %d",
        frontier_clusters_tmp.size(), frontier_finder_->getNumOldClusters(), frontier_finder_->getNumNewClusters());

    if (consider_field_) {
        removed_info = "Removed group IDs before clearing paths and costs: ";
        for (int removed_id : removed_groups_) {
            std::ostringstream oss;
            oss << removed_id;
            if (removed_id != removed_groups_.back()) oss << ",";
            removed_info += oss.str();
        }
        RCLCPP_INFO(this->get_logger(), "%s", removed_info.c_str());
    
        RCLCPP_INFO(this->get_logger(), "Number of groups (total, old, new): %zu, %ld, %ld", groups_.size(),
            std::distance(groups_.begin(), first_new_group_), std::distance(first_new_group_, groups_.end()));
        RCLCPP_INFO(this->get_logger(), "The first cluster has %zu paths to groups before path recomputation.",
            frontier_clusters_tmp.front().paths_to_groups_.size());
    }
    */

    // Clear costs and paths to previously removed targets from the remaining clusters/groups
    frontier_finder_->clearPathsFromClusters(removed_groups_);
    if (consider_field_) clearPathsFromGroups(removed_cluster_ids);

    // Compute the global paths and costs to/from the clusters, groups,
    // and the robot's current position
    std::vector<double> costs_robot_oldCl;
    std::vector<std::vector<Eigen::Vector2d>> paths_robot_oldCl;
    std::vector<double> costs_robot_newCl;
    std::vector<std::vector<Eigen::Vector2d>> paths_robot_newCl;
    std::vector<double> costs_robot_oldGr;
    std::vector<std::vector<Eigen::Vector2d>> paths_robot_oldGr;
    std::vector<double> costs_robot_newGr;
    std::vector<std::vector<Eigen::Vector2d>> paths_robot_newGr;

    computeGlobalPathsAndCosts(hippo_position,
                               hippo_velocity,
                               hippo_yaw,
                               costs_robot_oldCl, paths_robot_oldCl,
                               costs_robot_newCl, paths_robot_newCl,
                               costs_robot_oldGr, paths_robot_oldGr,
                               costs_robot_newGr, paths_robot_newGr);

    /*
    RCLCPP_INFO(this->get_logger(), "Computed global paths and costs.");
    if (consider_field_) {
        frontier_clusters_tmp = frontier_finder_->getFrontierClusters();
        RCLCPP_INFO(this->get_logger(), "The first cluster has %zu paths to groups after path recomputation.",
            frontier_clusters_tmp.front().paths_to_groups_.size());
    }
    */

    // Get the full cost matrix
    Eigen::MatrixXd cost_mat;
    getFullCostMatrix(cost_mat,
                      costs_robot_oldCl,
                      costs_robot_newCl,
                      costs_robot_oldGr,
                      costs_robot_newGr);

    // Cleanup
    first_new_group_ = groups_.end();

    double t2_cost_matrix = this->now().seconds();

    // --------------------------------------------------------------------------------

    // Pre-processing for further steps

    // Store the current state of frontier clusters and high variance groups for later use
    std::list<FrontierCluster> frontier_clusters = frontier_finder_->getFrontierClusters();
    std::list<HighVarGroup> groups = groups_;

    // Make a cluster_indexer and group_indexer to access the lists easier at later stages
    std::vector<std::list<FrontierCluster>::iterator> cluster_indexer;
    for (auto it = frontier_clusters.begin(); it != frontier_clusters.end(); ++it)
        cluster_indexer.push_back(it);

    std::vector<std::list<HighVarGroup>::iterator> group_indexer;
    for (auto it = groups.begin(); it != groups.end(); ++it)
        group_indexer.push_back(it);

    int num_clusters = frontier_clusters.size();
    int num_groups = groups.size();

    // --------------------------------------------------------------------------------

    RCLCPP_INFO(this->get_logger(), "Computing global tour.");

    double t1_global_tour = this->now().seconds();
    
    // Compute the global tour (i.e. the order in which to visit the clusters and groups)
    // The index starts from 0 and covers both clusters and groups.
    // Wether a specific index corresponds to a cluster or a group can be determined
    // by comparing the index with the number of clusters.
    // Indices less than num_clusters correspond to clusters,
    // while indices greater or equal to num_clusters correspond to groups.
    std::vector<int> tour;
    findGlobalTour(tour, cost_mat);

    if (tour.size() < 1)
        return NO_TOUR;

    double t2_global_tour = this->now().seconds();

    // --------------------------------------------------------------------------------

    RCLCPP_INFO(this->get_logger(), "Finding target viewpoint.");

    double t1_local_refine = this->now().seconds();

    // Find the target viewpoint (position and yaw) for trajectory planning
    Eigen::Vector2d next_pos;
    double next_yaw;

    path_astar_params_.max_search_time = max_search_time_local_;
    // ViewNode::astar_params_ = path_astar_params_;
    BaseNode::astar_params_ = path_astar_params_;

    // Refine the local tour if the flag is enabled
    std::vector<Eigen::Vector2d> refined_points;
    std::vector<double> refined_yaws;
    bool refinement_completed = false;
    if (refine_local_) {
        // Vector that holds the global tour IDs of the clusters/groups that are considered for refinement
        std::vector<int> refined_ids;

        // Vectors that hold the IDs of the clusters and groups, which are needed to reference the clusters_
        // and groups_ lists.
        std::vector<int> refined_cluster_ids;
        std::vector<int> refined_group_ids;

        // Number of clusters/groups to consider in the refinement, capped at refine_num_targets_
        int k_num = std::min(refine_num_targets_, static_cast<int>(tour.size()));

        // Store the IDs of the first k clusters/groups in the tour.
        // Additionally, check the distance from the current hippo position and stop
        // adding clusters/groups if the cluster/group center is too far away.
        for (int i = 0; i < k_num; ++i) {
            if (tour[i] < num_clusters) {
                if ((cluster_indexer[tour[i]]->average_pos_ - hippo_position).norm() > refine_radius_) {
                    break;
                } else {
                    refined_cluster_ids.push_back(tour[i]);
                }
            } else {
                if ((group_indexer[tour[i] - num_clusters]->center_ - hippo_position).norm() > refine_radius_) {
                    break;
                } else {
                    refined_group_ids.push_back(tour[i] - num_clusters);
                }
            }
            refined_ids.push_back(tour[i]);
        }

        // Check if there are enough clusters/groups for refinement to proceed
        if (!refined_ids.empty()) {
            // Get the points of the clusters and groups in the refinement.
            std::vector<std::vector<Eigen::Vector2d>> n_points;
            std::vector<std::vector<double>> n_yaws;
            getRefinementPoints(hippo_position,
                                hippo_yaw,
                                refined_ids,
                                refined_cluster_ids,
                                refined_group_ids,
                                num_clusters,
                                n_points,
                                n_yaws);

            
            // Calculate the refined positions and yaws
            refineLocalTour(hippo_position,
                            hippo_velocity,
                            hippo_yaw,
                            n_points,
                            n_yaws,
                            refined_points,
                            refined_yaws);
            
            next_pos = refined_points.front();
            next_yaw = refined_yaws.front();
            refinement_completed = true;
        }
    }

    if (!refine_local_ || (refine_local_ && !refinement_completed)) {
        // If the refinement is disabled or no clusters/groups are available for refinement,
        // fall back to the top viewpoint of the first cluster or the center of the first group in the tour
        if (tour.front() < num_clusters) {
            // Simply pick the top viewpoint of the first cluster in the tour
            next_pos = cluster_indexer[tour.front()]->viewpoints_.front().robot_pos_;
            next_yaw = cluster_indexer[tour.front()]->viewpoints_.front().yaw_;
        } else {
            next_pos = group_indexer[tour.front() - num_clusters]->center_;
            if (tour.size() > 1) {
                Eigen::Vector2d dir;
                if (tour[1] < num_clusters) {
                    dir = cluster_indexer[tour[1]]->viewpoints_.front().robot_pos_ - next_pos;
                } else {
                    dir = group_indexer[tour[1] - num_clusters]->center_ - next_pos;
                }
                next_yaw = std::atan2(dir.y(), dir.x());
            } else {
                next_yaw = 0.0;
            }
        }
    }

    double t2_local_refine = this->now().seconds();

    // --------------------------------------------------------------------------------

    // Publish targets for trajectory generation
    RCLCPP_INFO(this->get_logger(), "Publishing targets.");

    // Publish the target position of the next viewpoint
    geometry_msgs::msg::Vector3Stamped target_pos_msg;
    target_pos_msg.header.stamp = this->now();
    target_pos_msg.header.frame_id = "map";
    target_pos_msg.vector.x = next_pos.x();
    target_pos_msg.vector.y = next_pos.y();
    target_pos_msg.vector.z = 0.0;
    publisher_pos_target_->publish(target_pos_msg);

    // Publish the target yaw of the next viewpoint
    std_msgs::msg::Float64 target_yaw_msg;
    target_yaw_msg.data = next_yaw;
    publisher_yaw_target_->publish(target_yaw_msg);

    // --------------------------------------------------------------------------------

    // Store data for visualization
    {
        std::lock_guard<std::mutex> lock(viz_mutex_);
        frontier_clusters_info_ = frontier_clusters;
        removed_cluster_ids_info_ = removed_cluster_ids;
        groups_info_ = groups;
        cost_mat_info_ = cost_mat;
        tour_info_ = tour;
        refined_points_info_ = refined_points;
        refined_yaws_info_ = refined_yaws;

        paths_robot_info_.clear();
        paths_robot_info_.reserve(num_clusters + num_groups);
        paths_robot_info_.insert(paths_robot_info_.end(), paths_robot_oldCl.begin(), paths_robot_oldCl.end());
        paths_robot_info_.insert(paths_robot_info_.end(), paths_robot_newCl.begin(), paths_robot_newCl.end());
        paths_robot_info_.insert(paths_robot_info_.end(), paths_robot_oldGr.begin(), paths_robot_oldGr.end());
        paths_robot_info_.insert(paths_robot_info_.end(), paths_robot_newGr.begin(), paths_robot_newGr.end());

        t_data_acquire_ = t2_data_acquire - t1_data_acquire;
        t_frontier_update_ = t2_frontier_update - t1_frontier_update;
        t_cost_matrix_ = t2_cost_matrix - t1_cost_matrix;
        t_global_tour_ = t2_global_tour - t1_global_tour;
        t_local_refine_ = t2_local_refine - t1_local_refine;
    }

    // --------------------------------------------------------------------------------

    double t2 = this->now().seconds();

    std_msgs::msg::Float64 path_planning_time_msg;
    path_planning_time_msg.data = t2 - t1;
    publisher_path_planning_time_->publish(path_planning_time_msg);
    if (t2 - t1 > pathplanning_max_time_) {
        pathplanning_max_time_ = t2 - t1;
    }
    RCLCPP_INFO(this->get_logger(), "Path planning completed in %f seconds (max time: %f seconds)",
        t2 - t1, pathplanning_max_time_);

    path_planning_step_completed_ = true;

    return SUCCEED;
}

void PathPlanningManager::findGlobalTour(std::vector<int> & tour,
                                    const Eigen::MatrixXd & cost_mat) {
    tour.clear();
    const int dimension = cost_mat.rows();
    
    if (dimension <= 2) {
        // Only one target available, no need to compute a tour
        tour.push_back(0);
        
    } else if (global_tour_greedy_) {
        // Find "greedy" global tour that passes all targets
        // by first going to the target with the lowest cost, then going to the
        // next target that has the lowest cost from the first one, and so on.
        tour.push_back(0);

        for (int i = 0; i < dimension-1; ++i) {
            int current_id = tour.back();
            int next_id = -1;
            double next_cost = -1.0;
            for (int j = 0; j < dimension; ++j) {
                if (std::find(tour.begin(), tour.end(), j) == tour.end()) {
                    if (next_cost < 0 || cost_mat(current_id, j) < next_cost) {
                        next_cost = cost_mat(current_id, j);
                        next_id = j;
                    }
                }
            }
            tour.push_back(next_id);
        }

        // remove the first entry from the tour, as it just refers to the robot's own position
        tour.erase(tour.begin());

        // Decrement each entry by 1 to account for the removed first entry
        for (int& x : tour) {
            x -= 1;
        }
    } else {
        // Solve Asymmetric Traveling Salesman Problem
        // Problem file in TSPLIB format
        {
            std::ofstream prob_file(data_dir_ + "/single.tsp");
            prob_file << "NAME : single\nTYPE : ATSP\nDIMENSION : " << dimension
                    << "\nEDGE_WEIGHT_TYPE : EXPLICIT\nEDGE_WEIGHT_FORMAT : FULL_MATRIX\n"
                        "EDGE_WEIGHT_SECTION\n";

            // LKH needs integer costs
            const int scale = 100;
            for (int i = 0; i < dimension; ++i) {
                for (int j = 0; j < dimension; ++j) {
                    int int_cost = static_cast<int>(cost_mat(i, j) * scale);
                    prob_file << int_cost << " ";
                }
                prob_file << "\n";
            }
            prob_file << "EOF";
        }

        RCLCPP_INFO(this->get_logger(), "Starting ATSP solution with LKH...");
        double t1 = this->now().seconds();

        solveTSPLKH((data_dir_ + "/single.par").c_str());

        double t2 = this->now().seconds();
        std_msgs::msg::Float64 atsp_time_msg;
        atsp_time_msg.data = t2 - t1;
        publisher_ATSP_time_->publish(atsp_time_msg);
        if (t2-t1 > tsp_max_time_) tsp_max_time_ = t2-t1;
        RCLCPP_INFO(this->get_logger(), "ATSP solution completed in %f seconds (max time: %f seconds)",
                    t2 - t1, tsp_max_time_);

        std::ifstream res_file(data_dir_ + "/single.txt");
        if (!res_file) {
            std::cerr << "Could not open result file " << data_dir_ << "/single.txt" << std::endl;
            return;
        }

        std::string res;
        while (std::getline(res_file, res)) {
            if (res.compare("TOUR_SECTION") == 0) break;
        }

        while (std::getline(res_file, res)) {
            int id = std::stoi(res);
            if (id == 1)  // Ignore the current state
            continue;
            if (id == -1) break;
            tour.push_back(id - 2);  // Idx of solver-2 == Idx of frontier
        }
    }
}

void PathPlanningManager::getRefinementPoints(const Eigen::Vector2d& hippo_position,
                                              const double& hippo_yaw,
                                              const std::vector<int>& refined_ids,
                                              const std::vector<int>& refined_cluster_ids,
                                              const std::vector<int>& refined_group_ids,
                                              const int& num_clusters,
                                              std::vector<std::vector<Eigen::Vector2d>>& n_points,
                                              std::vector<std::vector<double>>& n_yaws) {
    // Define vectors that specify the maximum number of points for each cluster/group
    // in the refinement. The first target can have a higher number of points than the rest.
    std::vector<int> refine_num_points_clusters(refined_cluster_ids.size(), refine_num_points_);
    std::vector<int> refine_num_points_groups(refined_group_ids.size(), refine_num_points_);
    if (refined_ids[0] < num_clusters) {
        refine_num_points_clusters[0] = refine_num_points_first_;
    } else {
        refine_num_points_groups[0] = refine_num_points_first_;
    }

    // Get top viewpoints of clusters in the refinement.
    std::vector<std::vector<Eigen::Vector2d>> n_points_clusters;
    std::vector<std::vector<double>> n_yaws_clusters;
    frontier_finder_->getViewpointsInfo(hippo_position,
                                        hippo_yaw,
                                        refined_cluster_ids,
                                        refine_num_points_clusters,
                                        refine_max_decay_,
                                        n_points_clusters,
                                        n_yaws_clusters);

    // Get high variance points of groups in the refinement.
    std::vector<std::vector<Eigen::Vector2d>> n_points_groups;
    int idx = 0;
    for (const int& group_id : refined_group_ids) {
        // Scan all groups to find one with the same id
        for (const HighVarGroup& group : groups_) {
            if (group.id_ == group_id) {
                // Select the points that should be added to the graph search
                std::vector<Eigen::Vector2d> current_points;
                
                for (const Eigen::Vector2d& pt : group.points_) {
                    // Check if the maximum number of viewpoints has already been reached.
                    if (current_points.size() >= refine_num_points_groups[idx]) {
                        break;
                    }

                    // If a point is very close to the current position,
                    // it is considered reached by the robot and skipped
                    if ((pt - hippo_position).norm() < frontier_params_.min_candidate_dist) continue;

                    current_points.push_back(pt);
                }

                if (current_points.empty()) {
                    for (const Eigen::Vector2d& pt : group.points_) {
                        if (current_points.size() >= refine_num_points_groups[idx]) {
                            break;
                        }
                        current_points.push_back(pt);
                    }
                }

                n_points_groups.push_back(current_points);
                ++idx;
                continue;
            }
        }
    }

    // Merge the points vectors into a single vector and extend the yaws vector so that it
    // has the same length.
    n_points.clear();
    n_yaws.clear();
    int cluster_idx = 0;
    int group_idx = 0;
    for (const int& tour_id : refined_ids) {
        if (tour_id < num_clusters) {
            n_points.push_back(n_points_clusters[cluster_idx]);
            n_yaws.push_back(n_yaws_clusters[cluster_idx]);
            ++cluster_idx;
        } else {
            n_points.push_back(n_points_groups[group_idx]);
            n_yaws.emplace_back();
            ++group_idx;
        }
    }
}

void PathPlanningManager::refineLocalTour(const Eigen::Vector2d& cur_pos,
                                          const Eigen::Vector2d& cur_vel,
                                          const double& cur_yaw,
                                          const std::vector<std::vector<Eigen::Vector2d>>& n_points,
                                          const std::vector<std::vector<double>>& n_yaws,
                                          std::vector<Eigen::Vector2d>& refined_pts,
                                          std::vector<double>& refined_yaws) {
    // Create graph for viewpoints selection
    GraphSearch<BaseNode> g_search;
    std::vector<BaseNode::Ptr> last_node_group, cur_node_group;

    // Add the current robot state as the root node
    BaseNode::Ptr first(new ViewNode(cur_pos, cur_yaw));
    // first->vel_ = cur_vel;
    g_search.addNode(first);
    last_node_group.push_back(first);

    // Add provided points of each cluster/group to the graph.
    // Each point in the first cluster/group is a child of the current robot node.
    // Each point in the second cluster/group is a child of all points in the
    // first cluster/group, and so on.
    for (int i = 0; i < n_points.size(); ++i) {
        // Create nodes for points of one cluster/group
        if (n_yaws[i].empty()) {
            // Case: high variance group
            for (int j = 0; j < n_points[i].size(); ++j) {
                BaseNode::Ptr node(new BaseNode(n_points[i][j]));
                g_search.addNode(node);
                // Connect a node to all nodes in the last group
                for (auto nd : last_node_group)
                    g_search.addEdge(nd->id_, node->id_);
                cur_node_group.push_back(node);
            }
        } else {
            // Case: frontier cluster
            for (int j = 0; j < n_points[i].size(); ++j) {
                ViewNode::Ptr node(new ViewNode(n_points[i][j], n_yaws[i][j]));
                g_search.addNode(node);
                // Connect a node to all nodes in the last group
                for (auto nd : last_node_group)
                    g_search.addEdge(nd->id_, node->id_);
                cur_node_group.push_back(node);
            }
        }
            
        // Store nodes for this group for connecting edges
        last_node_group = cur_node_group;
        cur_node_group.clear();
    }

    // Search optimal sequence in the graph
    // The optimal sequence is the one that reaches a leaf node (node in the last
    // cluster/group) and has the lowest cost.
    std::vector<BaseNode::Ptr> path;
    double t1 = this->now().seconds();
    g_search.FullDijkstraSearch(first->id_, path);
    double t2 = this->now().seconds();
    if (t2-t1 > dijkstra_max_time_) dijkstra_max_time_ = t2-t1;
    RCLCPP_INFO(this->get_logger(), "Dijkstra search completed in %f seconds (max time: %f seconds)",
                t2 - t1, dijkstra_max_time_);

    // Return searched sequence
    for (int i = 1; i < path.size(); ++i) {
        refined_pts.push_back(path[i]->pos_);
        if (const auto view_node = std::dynamic_pointer_cast<ViewNode>(path[i])) {
            refined_yaws.push_back(view_node->yaw_);
        } else {
            // Calculate yaw values for points in high variance groups
            // so that they are consistent with the next point in the path
            if (i < path.size() - 1) {
                Eigen::Vector2d dir = path[i+1]->pos_ - path[i]->pos_;
                refined_yaws.push_back(std::atan2(dir.y(), dir.x()));
            } else {
                refined_yaws.push_back(0.0);
            }
        }
    }
}

void PathPlanningManager::clearPathsFromGroups(const std::vector<int>& removed_cluster_ids) {
    if (removed_cluster_ids.empty() && removed_groups_.empty()) {
        return;
    }
    
    // Delete paths to removed clusters and groups, and corresponding costs
    for (auto it = groups_.begin(); it != first_new_group_; ++it) {
        auto cluster_cost_iter = it->costs_to_clusters_.begin();
        auto cluster_path_iter = it->paths_to_clusters_.begin();
        int iter_idx = 0;
        for (int i = 0; i < removed_cluster_ids.size(); ++i) {
            // Step iterator to the item to be removed
            while (iter_idx < removed_cluster_ids[i]) {
                ++cluster_cost_iter;
                ++cluster_path_iter;
                ++iter_idx;
            }
            cluster_cost_iter = it->costs_to_clusters_.erase(cluster_cost_iter);
            cluster_path_iter = it->paths_to_clusters_.erase(cluster_path_iter);
            ++iter_idx;
        }

        auto group_cost_iter = it->costs_to_groups_.begin();
        auto group_path_iter = it->paths_to_groups_.begin();
        int group_iter_idx = 0;
        for (int i = 0; i < removed_groups_.size(); ++i) {
            while (group_iter_idx < removed_groups_[i]) {
                ++group_cost_iter;
                ++group_path_iter;
                ++group_iter_idx;
            }
            group_cost_iter = it->costs_to_groups_.erase(group_cost_iter);
            group_path_iter = it->paths_to_groups_.erase(group_path_iter);
            ++group_iter_idx;
        }
    }

    removed_groups_.clear();
}

void PathPlanningManager::computeGlobalPathsAndCosts(const Eigen::Vector2d& cur_pos,
                                                     const Eigen::Vector2d& cur_vel,
                                                     const double& cur_yaw,
                                                     std::vector<double>& costs_robot_oldCl,
                                                     std::vector<std::vector<Eigen::Vector2d>>& paths_robot_oldCl,
                                                     std::vector<double>& costs_robot_newCl,
                                                     std::vector<std::vector<Eigen::Vector2d>>& paths_robot_newCl,
                                                     std::vector<double>& costs_robot_oldGr,
                                                     std::vector<std::vector<Eigen::Vector2d>>& paths_robot_oldGr,
                                                     std::vector<double>& costs_robot_newGr,
                                                     std::vector<std::vector<Eigen::Vector2d>>& paths_robot_newGr
                                                     ) {
    // Parallel implementation

    // 1) Build the job list
    std::vector<CostJob> jobs;

    // Get the positions of old and new clusters
    std::vector<Eigen::Vector2d> old_clusters_pos;
    std::vector<Eigen::Vector2d> new_clusters_pos;
    frontier_finder_->getClusterJobs(old_clusters_pos, new_clusters_pos);
    int num_old_clusters = static_cast<int>(old_clusters_pos.size());
    int num_new_clusters = static_cast<int>(new_clusters_pos.size());

    // Get the positions of old and new groups
    std::vector<Eigen::Vector2d> old_groups_pos;
    std::vector<Eigen::Vector2d> new_groups_pos;
    for (auto it = groups_.begin(); it != first_new_group_; ++it) {
        old_groups_pos.push_back(it->center_);
    }
    for (auto it = first_new_group_; it != groups_.end(); ++it) {
        new_groups_pos.push_back(it->center_);
    }
    int num_old_groups = static_cast<int>(old_groups_pos.size());
    int num_new_groups = static_cast<int>(new_groups_pos.size());

    // 1.1 Old clusters <-> new clusters
    for (int i = 0; i < num_old_clusters; ++i) {
        for (int j = 0; j < num_new_clusters; ++j) {
            CostJob job;
            job.pos_1 = old_clusters_pos[i];
            job.pos_2 = new_clusters_pos[j];
            job.vel_1 = Eigen::Vector2d(0, 0);
            job.is_self = false;
            jobs.push_back(job);
        }
    }

    // 1.2 New clusters <-> new clusters (including the self entry)
    for (int i = 0; i < num_new_clusters; ++i) {
        for (int j = i; j < num_new_clusters; ++j) {
            CostJob job;
            job.pos_1 = new_clusters_pos[i];
            job.pos_2 = new_clusters_pos[j];
            job.vel_1 = Eigen::Vector2d(0, 0);
            job.is_self = (i == j);
            jobs.push_back(job);
        }
    }

    // 1.3 Old clusters <-> new groups
    for (int i = 0; i < num_old_clusters; ++i) {
        for (int j = 0; j < num_new_groups; ++j) {
            CostJob job;
            job.pos_1 = old_clusters_pos[i];
            job.pos_2 = new_groups_pos[j];
            job.vel_1 = Eigen::Vector2d(0, 0);
            job.is_self = false;
            jobs.push_back(job);
        }
    }

    // 1.4 New clusters <-> old groups
    for (int i = 0; i < num_new_clusters; ++i) {
        for (int j = 0; j < num_old_groups; ++j) {
            CostJob job;
            job.pos_1 = new_clusters_pos[i];
            job.pos_2 = old_groups_pos[j];
            job.vel_1 = Eigen::Vector2d(0, 0);
            job.is_self = false;
            jobs.push_back(job);
        }
    }

    // 1.5 New clusters <-> new groups
    for (int i = 0; i < num_new_clusters; ++i) {
        for (int j = 0; j < num_new_groups; ++j) {
            CostJob job;
            job.pos_1 = new_clusters_pos[i];
            job.pos_2 = new_groups_pos[j];
            job.vel_1 = Eigen::Vector2d(0, 0);
            job.is_self = false;
            jobs.push_back(job);
        }
    }

    // 1.6 Old groups <-> new groups
    for (int i = 0; i < num_old_groups; ++i) {
        for (int j = 0; j < num_new_groups; ++j) {
            CostJob job;
            job.pos_1 = old_groups_pos[i];
            job.pos_2 = new_groups_pos[j];
            job.vel_1 = Eigen::Vector2d(0, 0);
            job.is_self = false;
            jobs.push_back(job);
        }
    }

    // 1.7 New groups <-> new groups (including the self entry)
    for (int i = 0; i < num_new_groups; ++i) {
        for (int j = i; j < num_new_groups; ++j) {
            CostJob job;
            job.pos_1 = new_groups_pos[i];
            job.pos_2 = new_groups_pos[j];
            job.vel_1 = Eigen::Vector2d(0, 0);
            job.is_self = (i == j);
            jobs.push_back(job);
        }
    }

    // 1.8 Robot <-> old clusters
    for (int i = 0; i < num_old_clusters; ++i) {
        CostJob job;
        job.pos_1 = cur_pos;
        job.pos_2 = old_clusters_pos[i];
        job.vel_1 = cur_vel;
        job.is_self = false;
        jobs.push_back(job);
    }

    // 1.9 Robot <-> new clusters
    for (int i = 0; i < num_new_clusters; ++i) {
        CostJob job;
        job.pos_1 = cur_pos;
        job.pos_2 = new_clusters_pos[i];
        job.vel_1 = cur_vel;
        job.is_self = false;
        jobs.push_back(job);
    }

    // 1.10 Robot <-> old groups
    for (int i = 0; i < num_old_groups; ++i) {
        CostJob job;
        job.pos_1 = cur_pos;
        job.pos_2 = old_groups_pos[i];
        job.vel_1 = cur_vel;
        job.is_self = false;
        jobs.push_back(job);
    }

    // 1.11 Robot <-> new groups
    for (int i = 0; i < num_new_groups; ++i) {
        CostJob job;
        job.pos_1 = cur_pos;
        job.pos_2 = new_groups_pos[i];
        job.vel_1 = cur_vel;
        job.is_self = false;
        jobs.push_back(job);
    }


    // 2) Compute costs and paths in parallel. Each iteration only reads the
    //    job's data and writes its own results[i].
    std::vector<CostResult> results(jobs.size());
    processJobsParallel(jobs, results);


    // 3) Extract the paths and costs from the results
    std::vector<double> costs_oldCl_newCl;
    std::vector<std::vector<Eigen::Vector2d>> paths_oldCl_newCl;
    std::vector<double> costs_newCl_newCl;
    std::vector<std::vector<Eigen::Vector2d>> paths_newCl_newCl;
    std::vector<double> costs_oldCl_newGr;
    std::vector<std::vector<Eigen::Vector2d>> paths_oldCl_newGr;
    std::vector<double> costs_newCl_oldGr;
    std::vector<std::vector<Eigen::Vector2d>> paths_newCl_oldGr;
    std::vector<double> costs_newCl_newGr;
    std::vector<std::vector<Eigen::Vector2d>> paths_newCl_newGr;
    std::vector<double> costs_oldGr_newGr;
    std::vector<std::vector<Eigen::Vector2d>> paths_oldGr_newGr;
    std::vector<double> costs_newGr_newGr;
    std::vector<std::vector<Eigen::Vector2d>> paths_newGr_newGr;

    int result_idx = 0;

    // 3.1 Old clusters <-> new clusters
    for (int i = 0; i < num_old_clusters; ++i) {
        for (int j = 0; j < num_new_clusters; ++j) {
            costs_oldCl_newCl.push_back(results[result_idx].cost);
            paths_oldCl_newCl.push_back(results[result_idx].path);
            ++result_idx;
        }
    }

    // 3.2 New clusters <-> new clusters (including the self entry)
    for (int i = 0; i < num_new_clusters; ++i) {
        for (int j = i; j < num_new_clusters; ++j) {
            if (jobs[result_idx].is_self) {
                costs_newCl_newCl.push_back(0.0);
                paths_newCl_newCl.push_back({});
            } else {
                costs_newCl_newCl.push_back(results[result_idx].cost);
                paths_newCl_newCl.push_back(results[result_idx].path);
            }
            ++result_idx;
        }
    }

    // 3.3 Old clusters <-> new groups
    for (int i = 0; i < num_old_clusters; ++i) {
        for (int j = 0; j < num_new_groups; ++j) {
            costs_oldCl_newGr.push_back(results[result_idx].cost);
            paths_oldCl_newGr.push_back(results[result_idx].path);
            ++result_idx;
        }
    }

    // 3.4 New clusters <-> old groups
    for (int i = 0; i < num_new_clusters; ++i) {
        for (int j = 0; j < num_old_groups; ++j) {
            costs_newCl_oldGr.push_back(results[result_idx].cost);
            paths_newCl_oldGr.push_back(results[result_idx].path);
            ++result_idx;
        }
    }

    // 3.5 New clusters <-> new groups
    for (int i = 0; i < num_new_clusters; ++i) {
        for (int j = 0; j < num_new_groups; ++j) {
            costs_newCl_newGr.push_back(results[result_idx].cost);
            paths_newCl_newGr.push_back(results[result_idx].path);
            ++result_idx;
        }
    }
    
    // 3.6 Old groups <-> new groups
    for (int i = 0; i < num_old_groups; ++i) {
        for (int j = 0; j < num_new_groups; ++j) {
            costs_oldGr_newGr.push_back(results[result_idx].cost);
            paths_oldGr_newGr.push_back(results[result_idx].path);
            ++result_idx;
        }
    }

    // 3.7 New groups <-> new groups (including the self entry)
    for (int i = 0; i < num_new_groups; ++i) {
        for (int j = i; j < num_new_groups; ++j) {
            if (jobs[result_idx].is_self) {
                costs_newGr_newGr.push_back(0.0);
                paths_newGr_newGr.push_back({});
            } else {
                costs_newGr_newGr.push_back(results[result_idx].cost);
                paths_newGr_newGr.push_back(results[result_idx].path);
            }
            ++result_idx;
        }
    }

    // 3.8 Robot <-> old clusters
    for (int i = 0; i < num_old_clusters; ++i) {
        costs_robot_oldCl.push_back(results[result_idx].cost);
        paths_robot_oldCl.push_back(results[result_idx].path);
        ++result_idx;
    }
    
    // 3.9 Robot <-> new clusters
    for (int i = 0; i < num_new_clusters; ++i) {
        costs_robot_newCl.push_back(results[result_idx].cost);
        paths_robot_newCl.push_back(results[result_idx].path);
        ++result_idx;
    }

    // 1.10 Robot <-> old groups
    for (int i = 0; i < num_old_groups; ++i) {
        costs_robot_oldGr.push_back(results[result_idx].cost);
        paths_robot_oldGr.push_back(results[result_idx].path);
        ++result_idx;
    }
    
    // 1.11 Robot <-> new groups
    for (int i = 0; i < num_new_groups; ++i) {
        costs_robot_newGr.push_back(results[result_idx].cost);
        paths_robot_newGr.push_back(results[result_idx].path);
        ++result_idx;
    }


    // 4) Apply the results to the clusters and groups

    // 4.1, 4.2, 4.3.1, 4.4.1, 4.5.1
    frontier_finder_->applyCostsAndPaths(num_old_groups, num_new_groups,
                                         costs_oldCl_newCl, paths_oldCl_newCl,
                                         costs_newCl_newCl, paths_newCl_newCl,
                                         costs_oldCl_newGr, paths_oldCl_newGr,
                                         costs_newCl_oldGr, paths_newCl_oldGr,
                                         costs_newCl_newGr, paths_newCl_newGr);

    // 4.3.2 New groups -> old clusters
    int i = 0;
    for (int j = 0; j < num_old_clusters; ++j) {
        for (auto it1 = first_new_group_; it1 != groups_.end(); ++it1) {
            it1->costs_to_clusters_.push_back(costs_oldCl_newGr[i]);
            std::vector<Eigen::Vector2d> path = paths_oldCl_newGr[i];
            std::reverse(path.begin(), path.end());
            it1->paths_to_clusters_.push_back(path);
            ++i;
        }
    }

    // 4.4.2 Old groups -> new clusters
    i = 0;
    for (int j = 0; j < num_new_clusters; ++j) {
        for (auto it1 = groups_.begin(); it1 != first_new_group_; ++it1) {
            it1->costs_to_clusters_.push_back(costs_newCl_oldGr[i]);
            std::vector<Eigen::Vector2d> path = paths_newCl_oldGr[i];
            std::reverse(path.begin(), path.end());
            it1->paths_to_clusters_.push_back(path);
            ++i;
        }
    }
    
    // 4.5.2 New groups -> new clusters
    i = 0;
    for (int j = 0; j < num_new_clusters; ++j) {
        for (auto it1 = first_new_group_; it1 != groups_.end(); ++it1) {
            it1->costs_to_clusters_.push_back(costs_newCl_newGr[i]);
            std::vector<Eigen::Vector2d> path = paths_newCl_newGr[i];
            std::reverse(path.begin(), path.end());
            it1->paths_to_clusters_.push_back(path);
            ++i;
        }
    }

    // 4.6 Old groups <-> new groups
    i = 0;
    for (auto it1 = groups_.begin(); it1 != first_new_group_; ++it1) {
        for (auto it2 = first_new_group_; it2 != groups_.end(); ++it2) {
            it1->costs_to_groups_.push_back(costs_oldGr_newGr[i]);
            it2->costs_to_groups_.push_back(costs_oldGr_newGr[i]);

            std::vector<Eigen::Vector2d> path = paths_oldGr_newGr[i];
            it1->paths_to_groups_.push_back(path);
            std::reverse(path.begin(), path.end());
            it2->paths_to_groups_.push_back(path);

            ++i;
        }
    }

    // 4.7 New groups <-> new groups
    i = 0;
    for (auto it1 = first_new_group_; it1 != groups_.end(); ++it1) {
        for (auto it2 = it1; it2 != groups_.end(); ++it2) {
            it1->costs_to_groups_.push_back(costs_newGr_newGr[i]);
            std::vector<Eigen::Vector2d> path = paths_newGr_newGr[i];
            it1->paths_to_groups_.push_back(path);
            if (it1 != it2) {
                it2->costs_to_groups_.push_back(costs_newGr_newGr[i]);
                std::reverse(path.begin(), path.end());
                it2->paths_to_groups_.push_back(path);
            }
            ++i;
        }
    }

    // 4.8 - 4.11 are processed outside this function
}

void PathPlanningManager::processJobsParallel(const std::vector<CostJob>& jobs, 
                                              std::vector<CostResult>& results) {
    // Each thread owns its Astar/RayCaster, destroyed at the end of the region so that
    // no thread keeps a reference to the map slot afterwards.
    #pragma omp parallel
    {
        Astar astar;
        astar.init(BaseNode::astar_params_, BaseNode::map_);
        RayCaster caster;
        caster.setParams(BaseNode::map_resolution_, BaseNode::map_origin_);

        #pragma omp for schedule(dynamic)
        for (int i = 0; i < static_cast<int>(jobs.size()); ++i) {
            if (jobs[i].is_self) continue;
            results[i].cost = BaseNode::computeCostBaseBase(
                jobs[i].pos_1, jobs[i].pos_2, jobs[i].vel_1, results[i].path, astar, caster);
        }
    }
}

void PathPlanningManager::getFullCostMatrix(Eigen::MatrixXd& cost_mat,
                                             const std::vector<double>& costs_robot_oldCl,
                                             const std::vector<double>& costs_robot_newCl,
                                             const std::vector<double>& costs_robot_oldGr,
                                             const std::vector<double>& costs_robot_newGr) {
    int num_old_clusters = costs_robot_oldCl.size();
    int num_new_clusters = costs_robot_newCl.size();
    int num_old_groups = costs_robot_oldGr.size();
    int num_new_groups = costs_robot_newGr.size();

    int dim = 1 + num_old_clusters + num_new_clusters + num_old_groups + num_new_groups;
    cost_mat.resize(dim, dim);
    int group_start_idx = frontier_finder_->getClusterCostSubmatrix(cost_mat);

    // Fill the group-to-group submatrix
    int i = group_start_idx, j = group_start_idx;
    for (const HighVarGroup& grp : groups_) {
      for (const double cs : grp.costs_to_groups_) {
        cost_mat(i, j++) = cs;
      }
      ++i;
      j = group_start_idx;
    }

    // Fill the group-to-cluster submatrix
    i = group_start_idx;
    j = 1;
    for (const HighVarGroup& grp : groups_) {
      for (const double cs : grp.costs_to_clusters_) {
        cost_mat(i, j++) = cs;
      }
      ++i;
      j = 1;
    }

    // Fill first column (clusters/groups-to-robot, all zero)
    cost_mat.leftCols<1>().setZero();

    // Fill first row (robot-to-clusters/groups)
    i = 0;
    j = 1;
    for (const double cs : costs_robot_oldCl) {
        cost_mat(i, j++) = cs;
    }
    for (const double cs : costs_robot_newCl) {
        cost_mat(i, j++) = cs;
    }
    for (const double cs : costs_robot_oldGr) {
        cost_mat(i, j++) = cs;
    }
    for (const double cs : costs_robot_newGr) {
        cost_mat(i, j++) = cs;
    }
}

void PathPlanningManager::odometryCallback(const nav_msgs::msg::Odometry::SharedPtr odometry_msg) {
    // Get position and yaw
    Eigen::Vector2d hippo_position;
    double hippo_yaw;
    hippo_position << odometry_msg->pose.pose.position.x, odometry_msg->pose.pose.position.y;
    hippo_yaw = tf2::getYaw(odometry_msg->pose.pose.orientation);

    // Get velocity in the child frame and transform it to the map frame
    geometry_msgs::msg::Vector3Stamped velocity_child;
    velocity_child.header.stamp = odometry_msg->header.stamp;
    velocity_child.header.frame_id = odometry_msg->child_frame_id;
    velocity_child.vector = odometry_msg->twist.twist.linear;

    geometry_msgs::msg::TransformStamped transform;
    
    // get the transform from camera frame to map frame
    try
    {
      transform = tf_buffer_->lookupTransform(
        "map",                                       // target frame
        odometry_msg->child_frame_id,                // source frame
        odometry_msg->header.stamp,                  // time stamp for the transform
        rclcpp::Duration::from_seconds(0.2));        // timeout for the transform
    }
    catch (const tf2::TransformException & ex)
    {
      RCLCPP_WARN(this->get_logger(), "Could not transform velocity from '%s' to '%s': %s",
                  odometry_msg->child_frame_id.c_str(), "map", ex.what());
      return;
    }
    
    geometry_msgs::msg::Vector3Stamped velocity_map;
    tf2::doTransform(velocity_child, velocity_map, transform);

    Eigen::Vector2d hippo_velocity;
    hippo_velocity << velocity_map.vector.x, velocity_map.vector.y;

    {
        std::lock_guard<std::mutex> lock(hippo_state_mutex_);
        hippo_position_ = hippo_position;
        hippo_velocity_ = hippo_velocity;
        hippo_yaw_ = hippo_yaw;
    }

    if (!odometry_received_) {
        RCLCPP_INFO(this->get_logger(), "Odometry received by path planner for the first time.");
        odometry_received_ = true;
    }

    visualization_msgs::msg::Marker marker_velocity;
    marker_velocity.header.frame_id = "map";
    marker_velocity.header.stamp = this->now();
    vis_utils_->drawVelocity(marker_velocity, hippo_position, hippo_velocity);
    publisher_velocity_->publish(marker_velocity);
}

void PathPlanningManager::QueryScalarField() {
    // Get the most recent published map
    most_recent_map_ = planning_maps_->acquire();

    // Get the current robot position
    Eigen::Vector2d hippo_position;
    {
        std::lock_guard<std::mutex> lock(hippo_state_mutex_);
        hippo_position = hippo_position_;
    }

    // Define a request box around the current robot position
    request_box_min_ = hippo_position - Eigen::Vector2d::Constant(field_query_box_size_ / 2.0);
    request_box_max_ = hippo_position + Eigen::Vector2d::Constant(field_query_box_size_ / 2.0);
    most_recent_map_->fitToMap(request_box_min_, request_box_max_);

    // Create the request
    auto request = std::make_shared<scalar_field_interfaces::srv::QueryScalarFieldBelief::Request>();

    queried_positions_.clear();

    // Fill the request with query poses on a grid within the request box,
    // but only if the position is free on the inflated OGM
    rclcpp::Time now = this->now();
    for (double x = request_box_min_.x(); x <= request_box_max_.x(); x += field_query_res_) {
        for (double y = request_box_min_.y(); y <= request_box_max_.y(); y += field_query_res_) {
            Eigen::Vector2d pos(x, y);
            if (most_recent_map_->getInflatedOccupancy(pos) == Map::FREE) {
                geometry_msgs::msg::PoseStamped pose;
                pose.header.frame_id = "map";
                pose.header.stamp = now;
                pose.pose.position.x = x;
                pose.pose.position.y = y;
                pose.pose.position.z = 0.0;
                request->queries.push_back(pose);
                queried_positions_.push_back(pos);
            }
        }
    }
    
    // Send synchronous request to ensure it executes in the callback group
    if (!request->queries.empty()) {
        if (!query_client_->wait_for_service(std::chrono::seconds(1))) {
            RCLCPP_ERROR(this->get_logger(), "Service not available");
            return;
        }
        
        auto future_and_request_id = query_client_->async_send_request(request);
        auto status = future_and_request_id.future.wait_for(std::chrono::seconds(5));
        
        if (status == std::future_status::ready) {
            HandleQueryResponse(future_and_request_id.future.share());
        } else {
            RCLCPP_ERROR(this->get_logger(), "Service call timed out");
        }
    }
}

void PathPlanningManager::HandleQueryResponse(
    rclcpp::Client<scalar_field_interfaces::srv::QueryScalarFieldBelief>::SharedFuture future) {
    auto response = future.get();
    
    if (!response->success) {
        RCLCPP_ERROR(this->get_logger(),
                    "Service failed: %s", response->status_message.c_str());
        return;
    }

    removed_groups_.clear();
    // Remove the groups which overlap with the current request box
    for (auto it = groups_.begin(); it != groups_.end(); ) {
        if (haveOverlap(request_box_min_, request_box_max_, it->box_min_, it->box_max_)) {
            removed_groups_.push_back(it->id_);
            it = groups_.erase(it);
        } else {
            ++it;
        }
    }

    /*
    std::string removed_info = "Removed group IDs after removing groups: ";
    for (int removed_id : removed_groups_) {
        std::ostringstream oss;
        oss << removed_id;
        if (removed_id != removed_groups_.back()) oss << ",";
        removed_info += oss.str();
    }
    RCLCPP_INFO(this->get_logger(), "%s", removed_info.c_str());
    */

    int num_removed_groups = static_cast<int>(removed_groups_.size());
    int num_old_groups = static_cast<int>(groups_.size());
    
    // Process results of the request
    std::vector<double> variances;
    for (size_t i = 0; i < response->variance.size(); ++i) {
        // RCLCPP_INFO(this->get_logger(),
        //             "Query %zu - Mean: %.4f, Variance: %.12f",
        //             i, response->mean[i], response->variance[i]);
        variances.push_back(response->variance[i]);
    }

    // Filter the queried positions based on variance
    auto min_it = std::min_element(variances.begin(), variances.end());
    double cutoff = variance_thresh_ * (*min_it);

    std::vector<Eigen::Vector2d> filtered_positions;
    for (size_t i = 0; i < queried_positions_.size(); ++i) {
        if (variances[i] > cutoff) {
            filtered_positions.push_back(queried_positions_[i]);
        }
    }

    // Group the positions
    // TODO: Maybe improve the grouping algorithm, similarly to the frontier clustering
    // TODO: Maybe restrict to groups within the request box instead of considering all groups

    first_new_group_ = groups_.end();
    for (size_t i = 0; i < filtered_positions.size(); ++i) {
        bool added = false;
        for (auto& group : groups_) {
            if ((group.center_ - filtered_positions[i]).norm() < field_group_radius_) {
                group.points_.push_back(filtered_positions[i]);
                for (int j = 0; j < 2; j++) {
                    group.box_min_[j] = std::min(group.box_min_[j], filtered_positions[i][j]);
                    group.box_max_[j] = std::max(group.box_max_[j], filtered_positions[i][j]);
                }
                added = true;
                break;
            }
        }

        if (!added) {
            HighVarGroup new_group;
            new_group.center_ = filtered_positions[i];
            new_group.points_.push_back(filtered_positions[i]);
            new_group.box_min_ = filtered_positions[i];
            new_group.box_max_ = filtered_positions[i];
            if (first_new_group_ == groups_.end()) {
                first_new_group_ = groups_.insert(groups_.end(), new_group);
            } else {
                groups_.insert(groups_.end(), new_group);
            }
        }
    }

    // Remove newly added groups that do not meet the minimum group size requirement
    if (first_new_group_ != groups_.end()) {
        auto it = first_new_group_;
        while (it != groups_.end()) {
            if (it->points_.size() < static_cast<size_t>(min_group_size_)) {
                const bool erasing_first = (it == first_new_group_);
                it = groups_.erase(it);
                if (erasing_first) {
                    first_new_group_ = it;
                }
            } else {
                ++it;
            }
        }
    }

    // Reset indices of groups
    int idx = 0;
    for (auto& group : groups_) {
        group.id_ = idx++;
    }

    /*
    std::string id_info = "Group IDs after group processing: ";
    for (const auto& group : groups_) {
        std::ostringstream oss;
        oss << group.id_;
        if (group.id_ != groups_.back().id_) oss << ",";
        id_info += oss.str();
    }
    RCLCPP_INFO(this->get_logger(), "%s", id_info.c_str());

    int num_new_groups = static_cast<int>(groups_.size()) - num_old_groups;

    RCLCPP_INFO(this->get_logger(), "Group processing completed with %d removed groups, %d old groups, %d new groups",
        num_removed_groups, num_old_groups, num_new_groups);
    */
}

void PathPlanningManager::publishRvizAndInfo() {
    if (!path_planning_step_completed_) {
        return;
    }

    path_planning_step_completed_ = false;

    // Get the data to be published
    std::list<FrontierCluster> frontier_clusters;
    std::vector<int> removed_cluster_ids;
    std::list<HighVarGroup> groups;
    Eigen::MatrixXd cost_mat;
    std::vector<int> tour;
    std::vector<Eigen::Vector2d> refined_points;
    std::vector<double> refined_yaws;
    std::vector<std::vector<Eigen::Vector2d>> paths_robot;
    
    double t_data_acquire;
    double t_frontier_update;
    double t_cost_matrix;
    double t_global_tour;
    double t_local_refine;
    {
        std::lock_guard<std::mutex> lock(viz_mutex_);
        frontier_clusters = frontier_clusters_info_;
        removed_cluster_ids = removed_cluster_ids_info_;
        groups = groups_info_;
        cost_mat = cost_mat_info_;
        tour = tour_info_;
        refined_points = refined_points_info_;
        refined_yaws = refined_yaws_info_;
        paths_robot = paths_robot_info_;

        t_data_acquire = t_data_acquire_;
        t_frontier_update = t_frontier_update_;
        t_cost_matrix = t_cost_matrix_;
        t_global_tour = t_global_tour_;
        t_local_refine = t_local_refine_;
    }


    // Publish visualization for rviz

    // Frontier clusters
    publishFrontierStatus(frontier_clusters);

    // Global path and global tour viewpoints

    // Get the path connecting the viewpoints in the tour
    std::vector<std::list<FrontierCluster>::iterator> cluster_indexer;
    for (auto it = frontier_clusters.begin(); it != frontier_clusters.end(); ++it)
        cluster_indexer.push_back(it);

    std::vector<std::list<HighVarGroup>::iterator> group_indexer;
    for (auto it = groups.begin(); it != groups.end(); ++it)
        group_indexer.push_back(it);

    int num_clusters = frontier_clusters.size();
    int num_groups = groups.size();

    std::vector<Eigen::Vector2d> path;
    std::vector<Eigen::Vector2d> global_viewpoints_pos;
    std::vector<double> global_viewpoints_yaws;

    path = paths_robot[tour.front()];
    
    for (int i = 0; i < tour.size() - 1; ++i) {
        // Move to path to next cluster or group
        int cur_idx = tour[i];
        int next_idx = tour[i + 1];
        std::list<std::vector<Eigen::Vector2d>>::iterator path_iter;

        if (cur_idx < num_clusters) {
            if (next_idx < num_clusters) {
                path_iter = cluster_indexer[cur_idx]->paths_to_clusters_.begin();
            } else {
                path_iter = cluster_indexer[cur_idx]->paths_to_groups_.begin();
                next_idx -= num_clusters;
            }
            global_viewpoints_pos.push_back(cluster_indexer[cur_idx]->viewpoints_[0].robot_pos_);
            global_viewpoints_yaws.push_back(cluster_indexer[cur_idx]->viewpoints_[0].yaw_);
        } else {
            cur_idx -= num_clusters;
            if (next_idx < num_clusters) {
                path_iter = group_indexer[cur_idx]->paths_to_clusters_.begin();
            } else {
                path_iter = group_indexer[cur_idx]->paths_to_groups_.begin();
                next_idx -= num_clusters;
            }
        }

        for (int j = 0; j < next_idx; ++j) {
            ++path_iter;
        }

        path.insert(path.end(), path_iter->begin(), path_iter->end());
    }
    if (tour.back() < num_clusters) {
        global_viewpoints_pos.push_back(cluster_indexer[tour.back()]->viewpoints_[0].robot_pos_);
        global_viewpoints_yaws.push_back(cluster_indexer[tour.back()]->viewpoints_[0].yaw_);
    }

    // Local path
    std::vector<Eigen::Vector2d> local_path;
    local_path.push_back(hippo_position_);
    local_path.insert(local_path.end(), refined_points.begin(), refined_points.end());

    publishPathplanningStatus(path,
                              global_viewpoints_pos,
                              global_viewpoints_yaws,
                              local_path,
                              refined_points,
                              refined_yaws);

    // High variance groups
    std::vector<Eigen::Vector2d> filtered_positions;
    std::vector<Eigen::Vector2d> group_centers;
    for (const auto& group : groups_) {
        filtered_positions.insert(filtered_positions.end(), group.points_.begin(), group.points_.end());
        group_centers.push_back(group.center_);
    }

    publishGroupStatus(filtered_positions, group_centers);

    // Publish info

    // Update times

    std_msgs::msg::Float64 data_acquire_time_msg;
    data_acquire_time_msg.data = t_data_acquire;
    publisher_data_acquire_time_->publish(data_acquire_time_msg);

    std_msgs::msg::Float64 frontier_update_time_msg;
    frontier_update_time_msg.data = t_frontier_update;
    publisher_frontier_update_time_->publish(frontier_update_time_msg);

    std_msgs::msg::Float64 cost_matrix_time_msg;
    cost_matrix_time_msg.data = t_cost_matrix;
    publisher_cost_matrix_time_->publish(cost_matrix_time_msg);

    std_msgs::msg::Float64 global_tour_time_msg;
    global_tour_time_msg.data = t_global_tour;
    publisher_global_tour_time_->publish(global_tour_time_msg);

    std_msgs::msg::Float64 refinement_time_msg;
    refinement_time_msg.data = t_local_refine;
    publisher_refinement_time_->publish(refinement_time_msg);

    // RCLCPP_INFO(this->get_logger(), "Publishing latest frontier and path planning info.");

    // Frontier info

    /*
    std::string removed_info = "Removed cluster IDs: ";
    for (int removed_id : removed_cluster_ids) {
        std::ostringstream oss;
        oss << removed_id;
        if (removed_id != removed_cluster_ids.back()) oss << ",";
        removed_info += oss.str();
    }
    RCLCPP_INFO(this->get_logger(), "%s", removed_info.c_str());
    */

    // Cost matrix

    // RCLCPP_INFO(this->get_logger(), "Cost matrix is of dimension: [%zux%zu]",
    //             cost_mat.rows(), cost_mat.cols());

    /*
    for (int i = 0; i < cost_mat.rows(); ++i) {
        std::ostringstream oss;
        for (int j = 0; j < cost_mat.cols(); ++j) {
            if (j > 0) oss << ",";
            oss << cost_mat(i, j);
        } 
        std::string result = oss.str();
        RCLCPP_INFO(this->get_logger(), "Row %d: [%s]", i, result.c_str());
    }
    */

    // Global tour
    /*
    std::ostringstream tour_oss;
    for (size_t i = 0; i < tour.size(); ++i) {
        if (i > 0) tour_oss << ",";
        tour_oss << tour[i];
    }
    std::string tour_result = tour_oss.str();
    RCLCPP_INFO(this->get_logger(), "Global tour: [%s]", tour_result.c_str());
    */

}

void PathPlanningManager::publishFrontierStatus(const std::list<FrontierCluster> & frontier_clusters,
                                                bool empty) {
    // Draw frontiers and viewpoints in RViz
    visualization_msgs::msg::Marker marker_cells;
    visualization_msgs::msg::Marker marker_viewpoints;
    visualization_msgs::msg::Marker marker_cluster_centroids;
    visualization_msgs::msg::Marker marker_fov;
    std::list<std::string> frontier_status;

    marker_cells.header.frame_id = "map";
    marker_cells.header.stamp = this->now();
    marker_viewpoints.header = marker_cells.header;
    marker_cluster_centroids.header = marker_cells.header;
    marker_fov.header = marker_cells.header;

    if (empty) {
        marker_cells.action = visualization_msgs::msg::Marker::DELETEALL;
        marker_viewpoints.action = visualization_msgs::msg::Marker::DELETEALL;
        marker_cluster_centroids.action = visualization_msgs::msg::Marker::DELETEALL;
        marker_fov.action = visualization_msgs::msg::Marker::DELETEALL;
    } else {
        // Populate the markers
        vis_utils_->drawFrontiers(marker_cells,
                              marker_viewpoints,
                              marker_cluster_centroids,
                              marker_fov, 
                              frontier_status,
                              frontier_colors_,
                              frontier_clusters,
                              *most_recent_map_);

        // Publish info about the frontiers
        /*
        for (const auto & status : frontier_status) {
            auto message = std_msgs::msg::String();
            message.data = status;
            RCLCPP_INFO(this->get_logger(), "Publishing: '%s'", message.data.c_str());
            publisher_string_->publish(message);
        }
        */
    }

    publisher_frontiers_->publish(marker_cells);
    publisher_viewpoints_->publish(marker_viewpoints);
    publisher_cluster_centroids_->publish(marker_cluster_centroids);
    publisher_fov_->publish(marker_fov);
}

void PathPlanningManager::publishGroupStatus(const std::vector<Eigen::Vector2d>& filtered_positions,
                                             const std::vector<Eigen::Vector2d>& group_centers,
                                             bool empty) {
    visualization_msgs::msg::Marker marker_high_var_poses;
    visualization_msgs::msg::Marker marker_grouped_positions;

    marker_high_var_poses.ns = "high_var_poses";
    marker_grouped_positions.ns = "grouped_positions";

    marker_high_var_poses.header.frame_id = "map";
    marker_high_var_poses.header.stamp = this->now();
    marker_grouped_positions.header = marker_high_var_poses.header;

    if (empty) {
        marker_high_var_poses.action = visualization_msgs::msg::Marker::DELETEALL;
        marker_grouped_positions.action = visualization_msgs::msg::Marker::DELETEALL;
    } else {
        vis_utils_->drawPositions(marker_high_var_poses, filtered_positions, 0.05, {0.0, 1.0, 0.0});
        vis_utils_->drawPositions(marker_grouped_positions, group_centers, 0.1, {1.0, 0.0, 0.0});
    }
    
    publisher_high_var_poses_->publish(marker_high_var_poses);
    publisher_grouped_positions_->publish(marker_grouped_positions);
}

void PathPlanningManager::publishPathplanningStatus(const std::vector<Eigen::Vector2d>& global_path,
                                                    const std::vector<Eigen::Vector2d>& global_viewpoints_pos,
                                                    const std::vector<double>& global_viewpoints_yaws,
                                                    const std::vector<Eigen::Vector2d>& refined_path,
                                                    const std::vector<Eigen::Vector2d>& refined_viewpoints_pos,
                                                    const std::vector<double>& refined_viewpoints_yaws) {
    // Draw the global path, the robot at the next viewpoint, and the local path in RViz
    visualization_msgs::msg::Marker marker_global_path;
    visualization_msgs::msg::MarkerArray marker_global_viewpoints;
    visualization_msgs::msg::Marker marker_local_path;
    visualization_msgs::msg::MarkerArray marker_refined_viewpoints;

    marker_global_path.header.frame_id = "map";
    marker_global_path.header.stamp = this->now();
    marker_local_path.header = marker_global_path.header;

    std::vector<double> global_viewpoints_color = {0.0, 0.0, 1.0};
    std::vector<double> refined_viewpoints_color = {0.0, 1.0, 0.0};

    // Clear previous markers
    marker_global_path.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_local_path.action = visualization_msgs::msg::Marker::DELETEALL;

    visualization_msgs::msg::Marker delete_marker;
    delete_marker.ns = "global_viewpoints";
    delete_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    delete_marker.header.frame_id = "map";
    delete_marker.header.stamp = this->now();
    marker_global_viewpoints.markers.push_back(delete_marker);

    visualization_msgs::msg::Marker delete_marker_refined;
    delete_marker_refined.ns = "refined_viewpoints";
    delete_marker_refined.action = visualization_msgs::msg::Marker::DELETEALL;
    delete_marker_refined.header.frame_id = "map";
    delete_marker_refined.header.stamp = this->now();
    marker_refined_viewpoints.markers.push_back(delete_marker_refined);

    publisher_global_path_->publish(marker_global_path);
    publisher_global_viewpoints_->publish(marker_global_viewpoints);
    publisher_local_path_->publish(marker_local_path);
    publisher_refined_viewpoints_->publish(marker_refined_viewpoints);

    // Draw new markers
    vis_utils_->drawPath(marker_global_path, global_path);
    vis_utils_->drawViewpoints(marker_global_viewpoints,
                                global_viewpoints_pos,
                                global_viewpoints_yaws,
                                global_viewpoints_color);
    for (auto& marker : marker_global_viewpoints.markers) {
        marker.header.frame_id = "map";
        marker.header.stamp = this->now();
    }
    vis_utils_->drawPath(marker_local_path, refined_path);
    vis_utils_->drawViewpoints(marker_refined_viewpoints,
                                refined_viewpoints_pos,
                                refined_viewpoints_yaws,
                                refined_viewpoints_color,
                                "refined_viewpoints");
    for (auto& marker : marker_refined_viewpoints.markers) {
        marker.header.frame_id = "map";
        marker.header.stamp = this->now();
    }

    publisher_global_path_->publish(marker_global_path);
    publisher_global_viewpoints_->publish(marker_global_viewpoints);
    publisher_local_path_->publish(marker_local_path);
    publisher_refined_viewpoints_->publish(marker_refined_viewpoints);
}

void PathPlanningManager::publishFrontierStatusEmpty() {
    std::list<FrontierCluster> frontier_clusters;
    bool empty = true;
    publishFrontierStatus(frontier_clusters, empty);
}

void PathPlanningManager::publishGroupStatusEmpty() {
    std::vector<Eigen::Vector2d> filtered_positions;
    std::vector<Eigen::Vector2d> group_centers;
    bool empty = true;
    publishGroupStatus(filtered_positions, group_centers, empty);
}

void PathPlanningManager::publishPathplanningStatusEmpty() {
    std::vector<Eigen::Vector2d> global_path;
    std::vector<Eigen::Vector2d> global_viewpoints_pos;
    std::vector<double> global_viewpoints_yaws;
    std::vector<Eigen::Vector2d> refined_path;
    std::vector<Eigen::Vector2d> refined_viewpoints_pos;
    std::vector<double> refined_viewpoints_yaws;
    publishPathplanningStatus(global_path,
                              global_viewpoints_pos,
                              global_viewpoints_yaws,
                              refined_path,
                              refined_viewpoints_pos,
                              refined_viewpoints_yaws);
}

bool PathPlanningManager::haveOverlap(const Eigen::Vector2d& bmin1, const Eigen::Vector2d& bmax1,
                                      const Eigen::Vector2d& bmin2, const Eigen::Vector2d& bmax2) {
    // Check if two boxes overlap each other
    for (int i = 0; i < 2; ++i) {
        if (bmax1[i] < bmin2[i] || bmin1[i] > bmax2[i]) return false;
    }
    return true;
}

double PathPlanningManager::wrapYaw(double yaw) {
    while (yaw > 3*M_PI/2) yaw -= 2 * M_PI;
    while (yaw < -M_PI/2) yaw += 2 * M_PI;
    return yaw;
}
