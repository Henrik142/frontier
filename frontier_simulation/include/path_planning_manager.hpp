#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <sstream>
#include <string>
#include <memory>
#include <atomic>
#include <cstdlib>
#include <fstream>
#include <filesystem>
#include <unistd.h>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include <Eigen/Eigen>

#include "scalar_field_interfaces/srv/query_scalar_field_belief.hpp"

#include "map.hpp"
#include "planning_maps.hpp"
#include "raycast.hpp"
#include "frontiers.hpp"
#include "visualization_utils.hpp"
#include "perception_utils.hpp"
#include "astar.hpp"
#include "target_graph.hpp"
#include "dijkstra_search.hpp"
#include "lkh_tsp_solver/lkh_interface.h"

enum EXPL_RESULT { WAITING_FOR_INIT, NO_TARGET, NO_TOUR, FAIL, SUCCEED };

// Group of points with high variance in the field belief.
// These groups serve as additional targets in the path planning, next to the frontier clusters.
struct HighVarGroup {
    // Center of the high variance group
    Eigen::Vector2d center_;
    
    // Points belonging to this group
    std::vector<Eigen::Vector2d> points_;

    // Bounding box of the points in this group (min and max coordinates)
    Eigen::Vector2d box_min_, box_max_;

    // Index of the group, used for identification (starting at 0)
    int id_;

    // Path and cost from this group to other clusters
    std::list<std::vector<Eigen::Vector2d>> paths_to_clusters_;
    std::list<double> costs_to_clusters_;

    // Path and cost from this group to other groups
    std::list<std::vector<Eigen::Vector2d>> paths_to_groups_;
    std::list<double> costs_to_groups_;
};

// Structs for parallel computing of paths and costs
struct CostJob {
    Eigen::Vector2d pos_1, pos_2, vel_1;
    bool is_self;  // pos_1 == pos_2: cost 0 and empty path, no search needed
};
struct CostResult {
    double cost = 0.0;
    std::vector<Eigen::Vector2d> path;
};

// Plans a global tour across the frontier clusters found by FrontierUpdater.
class PathPlanningManager : public rclcpp::Node
{
public:
    // Takes the map owned by MapUpdater so both nodes operate on the same instance.
    PathPlanningManager(const std::shared_ptr<PlanningMaps> & planning_maps,
                        const std::shared_ptr<std::atomic_bool> & map_ready);
    ~PathPlanningManager();

private:
    void initParams();

    // Path planning related functions
    void pathPlanningInit();
    int pathPlanningCallback();
    void findGlobalTour(std::vector<int> & tour, const Eigen::MatrixXd & cost_mat);
    void getRefinementPoints(const Eigen::Vector2d& hippo_position,
                             const double& hippo_yaw,
                             const std::vector<int>& refined_ids,
                             const std::vector<int>& refined_cluster_ids,
                             const std::vector<int>& refined_group_ids,
                             const int& num_clusters,
                             std::vector<std::vector<Eigen::Vector2d>>& n_points,
                             std::vector<std::vector<double>>& n_yaws);
    void refineLocalTour(const Eigen::Vector2d& cur_pos,
                         const Eigen::Vector2d& cur_vel,
                         const double& cur_yaw,
                         const std::vector<std::vector<Eigen::Vector2d>>& n_points,
                         const std::vector<std::vector<double>>& n_yaws,
                         std::vector<Eigen::Vector2d>& refined_pts,
                         std::vector<double>& refined_yaws);
    void clearPathsFromGroups(const std::vector<int>& removed_cluster_ids);
    void computeGlobalPathsAndCosts(const Eigen::Vector2d& cur_pos,
                                    const Eigen::Vector2d& cur_vel,
                                    const double& cur_yaw,
                                    std::vector<double>& costs_robot_oldCl,
                                    std::vector<std::vector<Eigen::Vector2d>>& paths_robot_oldCl,
                                    std::vector<double>& costs_robot_newCl,
                                    std::vector<std::vector<Eigen::Vector2d>>& paths_robot_newCl,
                                    std::vector<double>& costs_robot_oldGr,
                                    std::vector<std::vector<Eigen::Vector2d>>& paths_robot_oldGr,
                                    std::vector<double>& costs_robot_newGr,
                                    std::vector<std::vector<Eigen::Vector2d>>& paths_robot_newGr);
    void processJobsParallel(const std::vector<CostJob>& jobs,
                             std::vector<CostResult>& results);
    void getFullCostMatrix(Eigen::MatrixXd& cost_mat,
                           const std::vector<double>& costs_robot_oldCl,
                           const std::vector<double>& costs_robot_newCl,
                           const std::vector<double>& costs_robot_oldGr,
                           const std::vector<double>& costs_robot_newGr);

    // Odometry callback function
    void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr odometry_msg);

    // Scalar field query functions
    void QueryScalarField();
    void HandleQueryResponse(
        rclcpp::Client<scalar_field_interfaces::srv::QueryScalarFieldBelief>::SharedFuture future
    );

    // Visualization and info publishing functions
    void publishRvizAndInfo();
    void publishFrontierStatus(const std::list<FrontierCluster> & frontier_clusters,
                               bool empty = false);
    void publishGroupStatus(const std::vector<Eigen::Vector2d>& filtered_positions,
                            const std::vector<Eigen::Vector2d>& group_centers,
                            bool empty = false);
    void publishPathplanningStatus(const std::vector<Eigen::Vector2d>& global_path,
                                   const std::vector<Eigen::Vector2d>& global_viewpoints_pos,
                                   const std::vector<double>& global_viewpoints_yaws,
                                   const std::vector<Eigen::Vector2d>& refined_path,
                                   const std::vector<Eigen::Vector2d>& refined_viewpoints_pos,
                                   const std::vector<double>& refined_viewpoints_yaws);
    void publishFrontierStatusEmpty();
    void publishGroupStatusEmpty();
    void publishPathplanningStatusEmpty();

    bool haveOverlap(const Eigen::Vector2d& bmin1, const Eigen::Vector2d& bmax1,
                     const Eigen::Vector2d& bmin2, const Eigen::Vector2d& bmax2);
    double wrapYaw(double yaw);
    
    // Separate callback groups for path planning and odometry callbacks
    rclcpp::CallbackGroup::SharedPtr cb_group_path_planning_;
    rclcpp::CallbackGroup::SharedPtr cb_group_odometry_;
    rclcpp::CallbackGroup::SharedPtr cb_group_publish_rviz_and_info_;

    // Timers for path planning
    rclcpp::TimerBase::SharedPtr path_planning_init_timer_;
    rclcpp::TimerBase::SharedPtr path_planning_timer_;
    rclcpp::TimerBase::SharedPtr publish_rviz_and_info_timer_;
    rclcpp::TimerBase::SharedPtr query_scalar_field_timer_;

    // Service client
    rclcpp::Client<scalar_field_interfaces::srv::QueryScalarFieldBelief>::SharedPtr query_client_;

    // Subscribers and publishers

    // Odometry subscription
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_odometry_;

    // Target trajectory and yaw publishers for trajectory generation
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr publisher_pos_target_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr publisher_yaw_target_;

    // Publishers for log output and rviz visualization
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher_global_path_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher_global_viewpoints_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher_local_path_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher_refined_viewpoints_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher_next_viewpoint_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher_frontiers_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher_viewpoints_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher_cluster_centroids_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher_fov_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher_velocity_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_string_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher_high_var_poses_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher_grouped_positions_;
    
    // Publishers for processing times
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr publisher_path_planning_time_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr publisher_data_acquire_time_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr publisher_frontier_update_time_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr publisher_cost_matrix_time_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr publisher_global_tour_time_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr publisher_ATSP_time_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr publisher_refinement_time_;

    // Params
    std::string vehicle_name_;
    PerceptionUtils::InitFOVParams fov_params_;
    Astar::InitAstarParams path_astar_params_;
    FrontierFinder::InitFrontierParams frontier_params_;

    // Maximum search times for global and local A* searches (in seconds, for each path)
    double max_search_time_global_;
    double max_search_time_local_;

    // Flag to decide if the global tour should be computed greedily (true) or by
    // solving the ATSP (false)
    bool global_tour_greedy_;

    // Flag to enable local tour refinement
    bool refine_local_;

    // Max. number and max. distance from robot of clusters/groups to consider in refinement
    int refine_num_targets_;
    double refine_radius_;
    // Number of viewpoints/high variance points to consider for each cluster 
    int refine_num_points_, refine_num_points_first_;
    // maximum decay factor for refinement of cluster viewpoints
    // i.e. the minimum fraction of visible frontier cells for a viewpoint to be considered
    double refine_max_decay_;

    // Flag to decide if the scalar field should be considered in path planning
    bool consider_field_;

    // Update rate of the group update loop (in milliseconds)
    int group_update_rate_ms_;
    // Resolution for querying the scalar field
    double field_query_res_;
    // Size of the request box for querying the scalar field
    double field_query_box_size_;
    // Variance threshold for filtering queried positions
    double variance_thresh_;
    // Minimum number of positions required to form a group
    int min_group_size_;
    // Radius for grouping positions based on the scalar field
    double field_group_radius_;

    // Maximum velocity, maximum yaw rate, weight for yaw change,
    // weight for motion consistency cost
    double vm_, yd_, w_y_, w_dir_;

    // Update rate for the path planning loop (in milliseconds)
    int update_rate_ms_;

    // Parameter file for LKH
    std::string data_dir_;

    // Utils
    std::shared_ptr<VisualizationUtils> vis_utils_;
    std::vector<std::array<double, 3>> frontier_colors_;
    std::shared_ptr<FrontierFinder> frontier_finder_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Data
    std::shared_ptr<PlanningMaps> planning_maps_;
    std::shared_ptr<const Map> most_recent_map_;
    std::shared_ptr<std::atomic_bool> map_ready_;
    
    // Robot state
    Eigen::Vector2d hippo_position_;
    Eigen::Vector2d hippo_velocity_;
    double hippo_yaw_;

    // Initial yaw of the robot at the start of the initialization rotation
    double hippo_yaw_start_;

    // List of currently active high variance groups
    std::list<HighVarGroup> groups_;

    // List of IDs of removed high variance groups
    std::vector<int> removed_groups_;

    // Stores an iterator to the first newly added group in the list of active groups.
    // Every group before this iterator is considered an old group,
    // and every group from this iterator onwards is considered a new group.
    std::list<HighVarGroup>::iterator first_new_group_ = groups_.end();

    // Last positions that were queried for the scalar field
    std::vector<Eigen::Vector2d> queried_positions_;

    // Request box for querying the scalar field
    Eigen::Vector2d request_box_min_ = Eigen::Vector2d::Zero();
    Eigen::Vector2d request_box_max_ = Eigen::Vector2d::Zero();    

    // Data for info and visualization
    std::list<FrontierCluster> frontier_clusters_info_;
    std::vector<int> removed_cluster_ids_info_;
    std::list<HighVarGroup> groups_info_;
    Eigen::MatrixXd cost_mat_info_;
    std::vector<int> tour_info_;
    std::vector<Eigen::Vector2d> refined_points_info_;
    std::vector<double> refined_yaws_info_;
    std::vector<std::vector<Eigen::Vector2d>> paths_robot_info_;
    double t_data_acquire_,
           t_frontier_update_,
           t_cost_matrix_,
           t_global_tour_,
           t_local_refine_;

    // Time values
    double frontier_max_time_ = 0.0;
    double dijkstra_max_time_ = 0.0;
    double tsp_max_time_ = 0.0;
    double pathplanning_max_time_ = 0.0;

    // Mutex
    std::mutex hippo_state_mutex_;
    std::mutex viz_mutex_;

    // flags for odometry and initialization rotation
    bool odometry_received_ = false;
    bool init_rotation_started_ = false;
    bool init_rotation_halfway_ = false;
    bool init_rotation_finished_ = false;
    bool path_planning_initialized_ = false;
    bool path_planning_step_completed_ = false;
};
