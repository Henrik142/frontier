#pragma once

#include <Eigen/Eigen>
#include <queue>
#include "map.hpp"
#include "perception_utils.hpp"
#include "raycast.hpp"
#include "viewpoint_graph.hpp"

// Viewpoint to cover a frontier cluster
struct Viewpoint {
    // Sensor position
    Eigen::Vector2d pos_;
    // Heading of the sensor
    double yaw_;
    // Number of visible frontier cells
    int visib_num_;
    // Associated robot position
    Eigen::Vector2d robot_pos_;
};

struct FrontierCluster {
    // Voxels belonging to the cluster
    std::vector<Eigen::Vector2i> cells_;

    // bounding box of the cluster in voxel indices
    Eigen::Vector2i box_min_, box_max_;

    // the average position/centroid of the cluster in the map
    Eigen::Vector2d average_pos_;

    // Viewpoints that can cover the cluster
    std::vector<Viewpoint> viewpoints_;

    // Index of the cluster, used for identification (starting at 0)
    int id_;

    // Path and cost from this cluster to other clusters
    std::list<std::vector<Eigen::Vector2d>> paths_to_clusters_;
    std::list<double> costs_to_clusters_;

    // Path and cost from this cluster to other groups
    std::list<std::vector<Eigen::Vector2d>> paths_to_groups_;
    std::list<double> costs_to_groups_;
};

class FrontierFinder {
public:
    FrontierFinder();
    ~FrontierFinder();

    struct InitFrontierParams {
        double update_inflation_size;
        double cluster_max_radius;
        int candidate_rnum;
        double candidate_rmin;
        double candidate_rmax;
        double candidate_dphi;
        double candidate_theta;
        int candidate_theta_num;
        double min_candidate_dist;
        double min_candidate_yaw_diff;
        int min_visib_num;
    };

    void initFrontierFinder(const std::shared_ptr<const Map>& map,
        const PerceptionUtils::InitFOVParams& fov_params,
        const InitFrontierParams& frontier_params);

    void setMap(const std::shared_ptr<const Map>& map);

    void findFrontiers();
    void computeClustersToVisit();
    
    void getViewpointsInfo(const Eigen::Vector2d& cur_pos,
                           const double& cur_yaw,
                           const std::vector<int>& ids,
                           const std::vector<int>& view_num,
                           const double& max_decay,
                           std::vector<std::vector<Eigen::Vector2d>>& points,
                           std::vector<std::vector<double>>& yaws);
    
    void clearPathsFromClusters(const std::vector<int>& removed_groups);
    void getClusterJobs(std::vector<Eigen::Vector2d>& old_clusters_pos,
                        std::vector<Eigen::Vector2d>& new_clusters_pos);
    void applyCostsAndPaths(const int& num_old_groups,
                            const int& num_new_groups,
                            const std::vector<double>& costs_oldCl_newCl,
                            const std::vector<std::vector<Eigen::Vector2d>>& paths_oldCl_newCl,
                            const std::vector<double>& costs_newCl_newCl,
                            const std::vector<std::vector<Eigen::Vector2d>>& paths_newCl_newCl,
                            const std::vector<double>& costs_oldCl_newGr,
                            const std::vector<std::vector<Eigen::Vector2d>>& paths_oldCl_newGr,
                            const std::vector<double>& costs_newCl_oldGr,
                            const std::vector<std::vector<Eigen::Vector2d>>& paths_newCl_oldGr,
                            const std::vector<double>& costs_newCl_newGr,
                            const std::vector<std::vector<Eigen::Vector2d>>& paths_newCl_newGr);
    int getClusterCostSubmatrix(Eigen::MatrixXd& mat);
    
    std::list<FrontierCluster> getFrontierClusters();
    std::vector<int> getRemovedIds();
    int getNumOldClusters();
    int getNumNewClusters();

private:
    void expandFrontier(const Eigen::Vector2i& seed_cell);
    void splitLargeClusters(std::list<FrontierCluster>& clusters);
    bool splitCluster(const FrontierCluster& cluster, std::list<FrontierCluster>& splits);
    void sampleViewpoints(FrontierCluster& cluster);
    int countVisibleCells(const Eigen::Vector2d& pos, const double& yaw, const std::vector<Eigen::Vector2i>& cells);

    std::vector<Eigen::Vector2i> fourNeighbors(const Eigen::Vector2i& cell);
    std::vector<Eigen::Vector2i> eightNeighbors(const Eigen::Vector2i& cell);
    void addNeighbor(std::vector<Eigen::Vector2i>& neighbors, const Eigen::Vector2i& cell, const Eigen::Vector2i& offset);
    bool isNeighborUnknown(const Eigen::Vector2i& cell);
    bool isKnownAndFree(const Eigen::Vector2i& cell);
    void computeClusterInfo(FrontierCluster& ftr);
    bool haveOverlap(const Eigen::Vector2i& bmin1, const Eigen::Vector2i& bmax1,
                     const Eigen::Vector2i& bmin2, const Eigen::Vector2i& bmax2);
    bool isClusterOutdated(const FrontierCluster& cluster);
    void findClosestPosToCentroid(const FrontierCluster& cluster, Eigen::Vector2d& closest_pos);
    void wrapYaw(double& yaw);

    // Wrapper of Map class
    double getResolution() const;
    int getVoxelNum() const;
    void getOrigin(Eigen::Vector2d& origin) const;
    int toAddress(const Eigen::Vector2i& id) const;
    void indexToPos(const Eigen::Vector2i& idx, Eigen::Vector2d& pos) const;
    void posToIndex(const Eigen::Vector2d& pos, Eigen::Vector2i& idx) const;
    bool isInMap(const Eigen::Vector2i& idx) const;
    int getOccupancy(const Eigen::Vector2i& id) const;
    int getOccupancy(const Eigen::Vector2d& pos) const;
    int getInflatedOccupancy(const Eigen::Vector2d& pos) const;
    void getUpdatedBox(Eigen::Vector2i& bmin, Eigen::Vector2i& bmax) const;
    bool getChunkBoxes(std::vector<Eigen::Vector2i>& bmin, 
                       std::vector<Eigen::Vector2i>& bmax) const;
    bool getChunksFreeAdrs(std::vector<int>& adrs) const;
    void inflateBox(Eigen::Vector2i& bmin, Eigen::Vector2i& bmax, const Eigen::Vector2d& inflation_size) const;
    void fitToMap(Eigen::Vector2i& bmin, Eigen::Vector2i& bmax) const;

    // void getUpdatedBox(Eigen::Vector2i& bmin, Eigen::Vector2i& bmax, bool reset = false);
    
    // Data
    // List of currently active frontier clusters.
    // They have valid viewpoints associated with them and are thus considered for exploration.
    std::list<FrontierCluster> clusters_;

    // List of frontier clusters that are currently dormant.
    // They have no valid viewpoints associated with them and are thus not considered for exploration.
    std::list<FrontierCluster> dormant_clusters_;

    // Temporary list of frontier clusters used during processing.
    // They are either added to the list of active or dormant clusters.
    std::list<FrontierCluster> tmp_clusters_;
    
    // Flag indicating whether each cell is part of a frontier cluster.
    // 0: not a frontier, 1: frontier
    std::vector<char> frontier_flag_;

    // Stores an iterator to the first newly added frontier cluster in the list of active clusters.
    // Every cluster before this iterator is considered an old cluster,
    // and every cluster from this iterator onwards is considered a new cluster.
    std::list<FrontierCluster>::iterator first_new_cluster_;
    
    // List of IDs of removed frontier clusters.
    std::vector<int> removed_ids_;

    // Params
    // Map resolution
    double resolution_;

    // Sensor update box is inflated by this value in x and y directions when searching for new frontiers
    double update_inflation_size_;

    // Maximum allowed radius of a frontier cluster.
    // If any cell is further away from the centroid than this radius, the cluster is split up.
    double cluster_max_radius_;
    
    // Angular increment between sampled viewpoints around the cluster centroid
    double candidate_dphi_;
    // Number of sampled viewpoints at each angle (sampled radially)
    int candidate_rnum_;

    // Total angular range for sampling viewpoints around the cluster centroid
    double candidate_theta_;
    // Number of angular samples within the total angular range
    int candidate_theta_num_;

    // Maximum number of sampled viewpoints corresponds to:
    // candidate_rnum_ * (2 * M_PI / candidate_dphi_) * candidate_theta_num_

    // Minimum and maximum radius/distance of sampled viewpoints from cluster centroid
    double candidate_rmax_, candidate_rmin_;
    
    // Radial increment between sampled viewpoints from the cluster centroid
    double candidate_dr_;

    // Minimum distance and yaw difference for candidate viewpoints
    double min_candidate_dist_, min_candidate_yaw_diff_;
    
    // Minimum number of visible frontier cells required for a viewpoint to be considered valid
    int min_visib_num_;
    
    // Utils
    std::shared_ptr<const Map> map_;
    std::shared_ptr<PerceptionUtils> percep_utils_;
    std::unique_ptr<RayCaster> raycaster_;

};