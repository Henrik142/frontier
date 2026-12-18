#include "frontiers.hpp"

FrontierFinder::FrontierFinder() {    
}

FrontierFinder::~FrontierFinder() {
}

void FrontierFinder::initFrontierFinder(const std::shared_ptr<const Map>& map,
        const PerceptionUtils::InitFOVParams& fov_params, 
        const InitFrontierParams& frontier_params) {
    // Initialize map pointer
    map_ = map;

    // Get map params
    resolution_ = getResolution();
    Eigen::Vector2d origin;
    getOrigin(origin);

    // initialize frontier_flag_ vector to the size of the map, all set to 0 (not a frontier)
    int cell_num = getVoxelNum();
    frontier_flag_ = std::vector<char>(cell_num, 0);

    // initialize raycaster
    raycaster_.reset(new RayCaster);
    raycaster_->setParams(resolution_, origin);

    // Initialize perception utils
    percep_utils_.reset(new PerceptionUtils());
    percep_utils_->initPercepUtils(fov_params);

    // Initialize frontier parameters
    update_inflation_size_ = frontier_params.update_inflation_size;
    cluster_max_radius_ = frontier_params.cluster_max_radius;
    candidate_rnum_ = frontier_params.candidate_rnum;
    candidate_rmin_ = frontier_params.candidate_rmin;
    candidate_rmax_ = frontier_params.candidate_rmax;
    candidate_dphi_ = frontier_params.candidate_dphi;
    candidate_theta_ = frontier_params.candidate_theta;
    candidate_theta_num_ = frontier_params.candidate_theta_num;
    min_candidate_dist_ = frontier_params.min_candidate_dist;
    min_candidate_yaw_diff_ = frontier_params.min_candidate_yaw_diff;
    min_visib_num_ = frontier_params.min_visib_num;
    
    if (candidate_rnum_ > 1) {
        candidate_dr_ = (candidate_rmax_ - candidate_rmin_) / (candidate_rnum_ - 1);
    }
    else {
        candidate_dr_ = 1000;
    }
}

void FrontierFinder::setMap(const std::shared_ptr<const Map>& map) {
    map_ = map;
}

void FrontierFinder::findFrontiers() {
    // Clear the temporary list of frontier clusters before finding new frontiers
    tmp_clusters_.clear();

    // Bounding box of updated region
    Eigen::Vector2i update_min, update_max;
    getUpdatedBox(update_min, update_max);
    std::vector<Eigen::Vector2i> chunk_bmin, chunk_bmax;
    bool new_chunks = getChunkBoxes(chunk_bmin, chunk_bmax);

    // Define lambda function for removing outdated clusters
    // resets the frontier_flag_ entry of all cells to 0 and removes the cluster from the list of all clusters
    auto resetFlag = [&](std::list<FrontierCluster>::iterator& iter, std::list<FrontierCluster>& frontiers) {
        for (const Eigen::Vector2i& cell : iter->cells_) {
            frontier_flag_[toAddress(cell)] = 0;
        }
        iter = frontiers.erase(iter);
    };

    // Remove outdated clusters
    // cluster is outdated if it overlaps with the updated region and any of its cells is no longer a frontier cell
    removed_ids_.clear();
    for (auto iter = clusters_.begin(); iter != clusters_.end();) {
        bool removed = false;

        if (new_chunks) {
            for (int i=0; i<chunk_bmin.size(); ++i) {
                if (haveOverlap(iter->box_min_, iter->box_max_, chunk_bmin[i] - Eigen::Vector2i(1,1),
                    chunk_bmax[i] + Eigen::Vector2i(1,1)) && isClusterOutdated(*iter)) {
                    removed_ids_.push_back(iter->id_);
                    removed = true;
                    resetFlag(iter, clusters_);
                    break;
                }
            }
        }

        if (removed) continue;

        if (haveOverlap(iter->box_min_, iter->box_max_, update_min - Eigen::Vector2i(1,1),
                        update_max + Eigen::Vector2i(1,1)) && isClusterOutdated(*iter)) {
            removed_ids_.push_back(iter->id_);
            resetFlag(iter, clusters_);
        } else {
            ++iter;
        }
    }

    // Search new frontiers in box inflated from updated box
    Eigen::Vector2i search_min = update_min;
    Eigen::Vector2i search_max = update_max;
    inflateBox(search_min, search_max, Eigen::Vector2d(update_inflation_size_, update_inflation_size_));
    
    // restrict search box to map bounds
    fitToMap(search_min, search_max);

    // Iterate over the search box and find frontier seed cells
    for (int i = search_min(0); i <= search_max(0); ++i) {
        for (int j = search_min(1); j <= search_max(1); ++j) {
            Eigen::Vector2i cell(i, j);
            if (frontier_flag_[toAddress(cell)] == 0 && isKnownAndFree(cell) && isNeighborUnknown(cell)) {
                // Expand from the seed cell to find a complete frontier cluster
                expandFrontier(cell);
            }
        }
    }
    // Iterate over cells in chunks and find frontier seed cells
    std::vector<int> frontiers_adrs;
    if (getChunksFreeAdrs(frontiers_adrs)) {
        for (int adr : frontiers_adrs) {
            Eigen::Vector2i cell;
            map_->adrToIndex(adr, cell);
            if (frontier_flag_[adr] == 0 && isKnownAndFree(cell) && isNeighborUnknown(cell)) {
                expandFrontier(cell);
            }
        }
    }

    splitLargeClusters(tmp_clusters_);
}

void FrontierFinder::expandFrontier(const Eigen::Vector2i& seed_cell) {
    // Data for clustering
    std::queue<Eigen::Vector2i> cell_queue;
    std::vector<Eigen::Vector2i> expanded;

    expanded.push_back(seed_cell);
    cell_queue.push(seed_cell);
    frontier_flag_[toAddress(seed_cell)] = 1;

    // Search frontier cluster based on region growing
    while (!cell_queue.empty()) {
        const Eigen::Vector2i& cur = cell_queue.front();
        cell_queue.pop();
        const std::vector<Eigen::Vector2i>& nbrs = eightNeighbors(cur);
        for (const Eigen::Vector2i& nbr : nbrs) {
            // Cell has to qualify as a frontier cell and not already be in the cluster
            int adr = toAddress(nbr);
            if (frontier_flag_[adr] == 1 || !(isKnownAndFree(nbr) && isNeighborUnknown(nbr))) {
                continue;
            }
            expanded.push_back(nbr);
            cell_queue.push(nbr);
            frontier_flag_[adr] = 1;
        }
    }

    // TODO: Maybe add check if cluster is bigger than some minimum size/number of cells
    // Add the cluster to the temporary list of new clusters
    FrontierCluster cluster;
    cluster.cells_ = expanded;
    computeClusterInfo(cluster);
    tmp_clusters_.push_back(cluster);
}

void FrontierFinder::splitLargeClusters(std::list<FrontierCluster>& clusters) {
    std::list<FrontierCluster> splits, tmps;
    for (auto iter = clusters.begin(); iter != clusters.end(); ++iter) {
        // Check if each cluster needs to be split
        if (splitCluster(*iter, splits)) {
            tmps.insert(tmps.end(), splits.begin(), splits.end());
            splits.clear();
        } else
        tmps.push_back(*iter);
    }
    clusters = tmps;
}

bool FrontierFinder::splitCluster(const FrontierCluster& cluster, std::list<FrontierCluster>& splits) {
    // Split a cluster into smaller pieces if it is too large
    bool need_split = false;
    for (const Eigen::Vector2i& cell : cluster.cells_) {
        Eigen::Vector2d cell_pos;
        indexToPos(cell, cell_pos);
        if ((cell_pos - cluster.average_pos_).norm() > cluster_max_radius_) {
            need_split = true;
            break;
        }
    }
    if (!need_split) return false;

    // Compute principal components
    // Covariance matrix of cells
    Eigen::Matrix2d cov;
    cov.setZero();
    for (const Eigen::Vector2i& cell : cluster.cells_) {
        Eigen::Vector2d cell_pos;
        indexToPos(cell, cell_pos);
        Eigen::Vector2d diff = cell_pos - cluster.average_pos_;
        cov += diff * diff.transpose();
    }
    cov /= double(cluster.cells_.size());

    // Find eigenvector that corresponds to maximal eigenvalue
    Eigen::EigenSolver<Eigen::Matrix2d> es(cov);
    Eigen::Vector2d values = es.eigenvalues().real();
    Eigen::Matrix2d vectors = es.eigenvectors().real();
    int max_idx = 0;
    double max_eigenvalue = -1000000;
    for (int i = 0; i < values.rows(); ++i) {
        if (values[i] > max_eigenvalue) {
        max_idx = i;
        max_eigenvalue = values[i];
        }
    }
    Eigen::Vector2d first_pc = vectors.col(max_idx);

    // Split the cluster into two groups along the first PC
    FrontierCluster ftr1, ftr2;
    for (const Eigen::Vector2i& cell : cluster.cells_) {
        Eigen::Vector2d cell_pos;
        indexToPos(cell, cell_pos);
        if ((cell_pos - cluster.average_pos_).dot(first_pc) >= 0)
            ftr1.cells_.push_back(cell);
        else
            ftr2.cells_.push_back(cell);
    }
    computeClusterInfo(ftr1);
    computeClusterInfo(ftr2);

    // Recursive call to split frontier that is still too large
    std::list<FrontierCluster> splits2;
    if (splitCluster(ftr1, splits2)) {
        splits.insert(splits.end(), splits2.begin(), splits2.end());
        splits2.clear();
    } else
        splits.push_back(ftr1);

    if (splitCluster(ftr2, splits2))
        splits.insert(splits.end(), splits2.begin(), splits2.end());
    else
        splits.push_back(ftr2);

    return true;
}

void FrontierFinder::computeClustersToVisit() {
    first_new_cluster_ = clusters_.end();
    int new_num = 0;
    int new_dormant_num = 0;

    // Try to find viewpoints for each cluster and categorize them according to viewpoint number
    for (auto& tmp_cl : tmp_clusters_) {
        // Search viewpoints around cluster
        sampleViewpoints(tmp_cl);
        if (!tmp_cl.viewpoints_.empty()) {
            ++new_num;
            std::list<FrontierCluster>::iterator inserted = clusters_.insert(clusters_.end(), tmp_cl);
            // Sort the viewpoints by coverage of the frontier cells, best view in front
            sort(inserted->viewpoints_.begin(), inserted->viewpoints_.end(),
                [](const Viewpoint& v1, const Viewpoint& v2) { return v1.visib_num_ > v2.visib_num_; });
            // Keep track of the first newly added cluster for later use
            if (first_new_cluster_ == clusters_.end()) first_new_cluster_ = inserted;
        } else {
            // If no valid viewpoint is found, move cluster to dormant list
            // TODO: implement what to do with dormant clusters
            dormant_clusters_.push_back(tmp_cl);
            ++new_dormant_num;
        }
    }

    // Reset indices of frontiers
    int idx = 0;
    for (auto& cl : clusters_) {
        cl.id_ = idx++;
    }
}

// Sample viewpoints around cluster's average position, check coverage to the frontier cells
void FrontierFinder::sampleViewpoints(FrontierCluster& cluster) {
    // Evaluate sample viewpoints on circles, find ones that cover most cells
    double dr = candidate_dr_;
    for (double rc = candidate_rmin_; rc <= candidate_rmax_ + 1e-3; rc += dr) {
        for (double phi = -M_PI; phi < M_PI; phi += candidate_dphi_) {
            const Eigen::Vector2d sample_pos = cluster.average_pos_ + rc * Eigen::Vector2d(cos(phi), sin(phi));
            
            // Discard candidates in occupied or unknown cells
            if (!(getOccupancy(sample_pos) == Map::FREE)) continue;

            // Compute average yaw by considering the direction from the sample position to each frontier cell
            const std::vector<Eigen::Vector2i>& cells = cluster.cells_;
            double avg_yaw = 0.0;
            Eigen::Vector2d mean_dir = Eigen::Vector2d::Zero();
            for (const Eigen::Vector2i& cell : cells) {
                Eigen::Vector2d cell_pos;
                indexToPos(cell, cell_pos);

                Eigen::Vector2d direction = cell_pos - sample_pos;
                double len = direction.norm();
                if (len > 1e-9) {
                    // could think about skipping the normalization here, then closer cells would be weighted higher
                    mean_dir += direction / len;
                }
            }
            if (mean_dir.norm() > 1e-9) {
                avg_yaw = std::atan2(mean_dir.y(), mean_dir.x());
            } else {
                continue;
            }

            // For each candidate point, generate multiple viewpoints with yaw angles
            // within the specified range around the average yaw angle to all cells of the cluster
            for (int i = 0; i < candidate_theta_num_; ++i) {
                double theta_i = -candidate_theta_ / 2 + i * (candidate_theta_ /
                                                            (candidate_theta_num_  - 1));
                double yaw_i = avg_yaw + theta_i;

                // Compute associated robot position
                percep_utils_->setPose(sample_pos, yaw_i);
                Eigen::Vector2d robot_pos;
                percep_utils_->getRobotPos(robot_pos);

                // Check if robot position is:
                // - in bounding box
                // - at a safe distance from occupied cells
                // - at a safe distance from unknown cells
                if (!(getInflatedOccupancy(robot_pos) == Map::FREE)) continue;

                // Compute the fraction of covered and visible cells
                int visib_num = countVisibleCells(sample_pos, yaw_i, cells);
                if (visib_num >= min_visib_num_) {
                    Viewpoint vp = { sample_pos, yaw_i, visib_num, robot_pos };
                    cluster.viewpoints_.push_back(vp);
                }
            }
        }
    }
}

int FrontierFinder::countVisibleCells(const Eigen::Vector2d& pos, const double& yaw,
                                        const std::vector<Eigen::Vector2i>& cells) {
    int visib_num = 0;
    Eigen::Vector2i idx;
    percep_utils_->setPose(pos, yaw);

    for (const Eigen::Vector2i& cell : cells) {
        Eigen::Vector2d cell_pos;
        indexToPos(cell, cell_pos);

        // Check if frontier cell is inside FOV
        if (!percep_utils_->isInsideFOV(cell_pos)) continue;

        // Check if the cell is actually visible (not occluded) by using raycasting
        raycaster_->input(cell_pos, pos);
        bool visib = true;
        // Go through all cells on the ray from the sample position to the frontier cell
        while (raycaster_->nextId(idx)) {
            if (!isKnownAndFree(idx)) {
                // interrupt the loop if there is an occupied or unkown cell
                visib = false;
                break;
            }
        }
        if (visib) visib_num += 1;
    }
    return visib_num;
}

void FrontierFinder::clearPathsFromClusters(const std::vector<int>& removed_groups) {
    if (removed_ids_.empty() && removed_groups.empty()) {
        return;
    }
    
    // Delete paths to removed clusters and groups, and corresponding costs
    for (auto it = clusters_.begin(); it != first_new_cluster_; ++it) {
        auto cluster_cost_iter = it->costs_to_clusters_.begin();
        auto cluster_path_iter = it->paths_to_clusters_.begin();
        int iter_idx = 0;
        for (int i = 0; i < removed_ids_.size(); ++i) {
            // Step iterator to the item to be removed
            while (iter_idx < removed_ids_[i]) {
                ++cluster_cost_iter;
                ++cluster_path_iter;
                ++iter_idx;
            }
            cluster_cost_iter = it->costs_to_clusters_.erase(cluster_cost_iter);
            cluster_path_iter = it->paths_to_clusters_.erase(cluster_path_iter);
            // erase() consumed the element at iter_idx, so bump it to stay aligned
            // with the original (pre-erase) indices used by removed_ids_
            ++iter_idx;
        }

        auto group_cost_iter = it->costs_to_groups_.begin();
        auto group_path_iter = it->paths_to_groups_.begin();
        int group_iter_idx = 0;
        for (int i = 0; i < removed_groups.size(); ++i) {
            while (group_iter_idx < removed_groups[i]) {
                ++group_cost_iter;
                ++group_path_iter;
                ++group_iter_idx;
            }
            group_cost_iter = it->costs_to_groups_.erase(group_cost_iter);
            group_path_iter = it->paths_to_groups_.erase(group_path_iter);
            ++group_iter_idx;
        }
    }
    removed_ids_.clear();
}

void FrontierFinder::getClusterJobs(std::vector<Eigen::Vector2d>& old_clusters_pos,
                                    std::vector<Eigen::Vector2d>& new_clusters_pos) {
    // Old clusters
    for (auto it = clusters_.begin(); it != first_new_cluster_; ++it) {
        old_clusters_pos.push_back(it->viewpoints_.front().robot_pos_);
    }

    // New clusters
    for (auto it = first_new_cluster_; it != clusters_.end(); ++it) {
        new_clusters_pos.push_back(it->viewpoints_.front().robot_pos_);
    }
}

void FrontierFinder::applyCostsAndPaths(const int& num_old_groups,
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
                                        const std::vector<std::vector<Eigen::Vector2d>>& paths_newCl_newGr) {
    // Store new cluster costs and paths

    // Old clusters <-> new clusters
    int i = 0;
    for (auto it1 = clusters_.begin(); it1 != first_new_cluster_; ++it1) {
        for (auto it2 = first_new_cluster_; it2 != clusters_.end(); ++it2) {
            it1->costs_to_clusters_.push_back(costs_oldCl_newCl[i]);
            it2->costs_to_clusters_.push_back(costs_oldCl_newCl[i]);

            std::vector<Eigen::Vector2d> path = paths_oldCl_newCl[i];
            it1->paths_to_clusters_.push_back(path);
            std::reverse(path.begin(), path.end());
            it2->paths_to_clusters_.push_back(path);

            ++i;
        }
    }

    // New clusters <-> new clusters
    i = 0;
    for (auto it1 = first_new_cluster_; it1 != clusters_.end(); ++it1) {
        for (auto it2 = it1; it2 != clusters_.end(); ++it2) {
            it1->costs_to_clusters_.push_back(costs_newCl_newCl[i]);
            std::vector<Eigen::Vector2d> path = paths_newCl_newCl[i];
            it1->paths_to_clusters_.push_back(path);
            if (it1 != it2) {
                it2->costs_to_clusters_.push_back(costs_newCl_newCl[i]);
                std::reverse(path.begin(), path.end());
                it2->paths_to_clusters_.push_back(path);
            }
            ++i;
        }
    }

    // Old clusters -> new groups
    i = 0;
    for (auto it1 = clusters_.begin(); it1 != first_new_cluster_; ++it1) {
        for (int j = 0; j < num_new_groups; ++j) {
            it1->costs_to_groups_.push_back(costs_oldCl_newGr[i]);
            it1->paths_to_groups_.push_back(paths_oldCl_newGr[i]);
            ++i;
        }
    }

    // New clusters -> old groups
    i = 0;
    for (auto it1 = first_new_cluster_; it1 != clusters_.end(); ++it1) {
        for (int j = 0; j < num_old_groups; ++j) {
            it1->costs_to_groups_.push_back(costs_newCl_oldGr[i]);
            it1->paths_to_groups_.push_back(paths_newCl_oldGr[i]);
            ++i;
        }
    }

    // New clusters -> new groups
    i = 0;
    for (auto it1 = first_new_cluster_; it1 != clusters_.end(); ++it1) {
        for (int j = 0; j < num_new_groups; ++j) {
            it1->costs_to_groups_.push_back(costs_newCl_newGr[i]);
            it1->paths_to_groups_.push_back(paths_newCl_newGr[i]);
            ++i;
        }
    }
}

int FrontierFinder::getClusterCostSubmatrix(Eigen::MatrixXd& mat) {    
    // Fill the cluster-to-cluster submatrix
    int i = 1, j = 1;
    for (const FrontierCluster& ftr : clusters_) {
      for (const double cs : ftr.costs_to_clusters_) {
        mat(i, j++) = cs;
      }
      ++i;
      j = 1;
    }

    // Fill the cluster-to-group submatrix
    int group_start_idx = i;
    i = 1;
    j = group_start_idx;
    for (const FrontierCluster& ftr : clusters_) {
      for (const double cs : ftr.costs_to_groups_) {
        mat(i, j++) = cs;
      }
      ++i;
      j = group_start_idx;
    }

    return group_start_idx;
}

void FrontierFinder::getViewpointsInfo(const Eigen::Vector2d& cur_pos,
                                       const double& cur_yaw,
                                       const std::vector<int>& ids,
                                       const std::vector<int>& view_num,
                                       const double& max_decay,
                                       std::vector<std::vector<Eigen::Vector2d>>& points,
                                       std::vector<std::vector<double>>& yaws) {
    points.clear();
    yaws.clear();
    int idx = 0;
    for (const int& id : ids) {
        // Scan all frontiers to find one with the same id
        for (const FrontierCluster& cluster : clusters_) {
            if (cluster.id_ == id) {
                // Select the viewpoints that should be added to the graph search
                std::vector<Viewpoint> current_viewpoints;

                // Only viewpoints with more visible cells than a certain fraction of the
                // top viewpoint are considered
                int visib_thresh = cluster.viewpoints_.front().visib_num_ * max_decay;

                // bool first_cluster_overflow = false;

                for (const Viewpoint& view : cluster.viewpoints_) {
                    // Check if the maximum number of viewpoints has already been reached.
                    if (current_viewpoints.size() >= view_num[idx]) {
                        break;
                    }
                    // but not for the first cluster. For the first one, all viewpoints
                    // are considered for now and there's a separate check below.
                    /*
                    if (idx > 0 && current_viewpoints.size() >= view_num[idx]) {
                        break;
                    } else if (idx == 0 && current_viewpoints.size() > view_num[idx]) {
                        first_cluster_overflow = true;
                        break;
                    }
                    */

                    // Check if the viewpoint is below the visibility threshold.
                    // In that case, we can stop adding more viewpoints as the viewpoints are
                    // sorted in descending order of visibility.
                    if (view.visib_num_ < visib_thresh) break;

                    // If a viewpoint is very close to the current position and has a similar yaw,
                    // it is considered reached by the robot and skipped
                    double yaw_diff = std::remainder(view.yaw_ - cur_yaw, 2.0 * M_PI);
                    if ((view.robot_pos_ - cur_pos).norm() < min_candidate_dist_ &&
                        std::abs(yaw_diff) < min_candidate_yaw_diff_) continue;

                    current_viewpoints.push_back(view);
                }

                /*
                // Separate maximum number of viewpoints check for the first cluster
                // If the first cluster has too many viewpoints, we clear the current viewpoints and
                // select the closest ones (which are still above the visibility threshold) instead.
                if (first_cluster_overflow) {
                    current_viewpoints.clear();
                    std::vector<Viewpoint> sorted_viewpoints = cluster.viewpoints_;
                    // Sort the viewpoints by distance from the current position, closest first
                    sort(sorted_viewpoints.begin(), sorted_viewpoints.end(),
                        [&cur_pos](const Viewpoint& v1, const Viewpoint& v2) { 
                            return (v1.robot_pos_ - cur_pos).norm() < (v2.robot_pos_ - cur_pos).norm(); });

                    for (const Viewpoint& view : sorted_viewpoints) {
                        // Check if the maximum number of viewpoints has already been reached.
                        if (current_viewpoints.size() >= view_num[idx]) break;

                        // Skip if the viewpoint is below the visibility threshold.
                        if (view.visib_num_ <= visib_thresh) continue;

                        // If a viewpoint is very close to the current position and has a similar yaw,
                        // it is considered reached by the robot and skipped
                        double yaw_diff = std::remainder(view.yaw_ - cur_yaw, 2.0 * M_PI);
                        if ((view.robot_pos_ - cur_pos).norm() < min_candidate_dist_ &&
                            std::abs(yaw_diff) < min_candidate_yaw_diff_) continue;

                        current_viewpoints.push_back(view);
                    }
                }
                */

                if (current_viewpoints.empty()) {
                    // All viewpoints are very close, ignore the distance limit
                    for (const Viewpoint& view : cluster.viewpoints_) {
                        if (current_viewpoints.size() >= view_num[idx] || view.visib_num_ < visib_thresh) break;
                        current_viewpoints.push_back(view);
                    }
                }

                // Get the positions and yaws of the selected viewpoints.
                std::vector<Eigen::Vector2d> pts;
                std::vector<double> ys;
                
                for (const Viewpoint& view : current_viewpoints) {
                    pts.push_back(view.robot_pos_);
                    ys.push_back(view.yaw_);
                }                

                points.push_back(pts);
                yaws.push_back(ys);

                ++idx;

                continue;
            }
        }
    }
}
    
std::list<FrontierCluster> FrontierFinder::getFrontierClusters() {
    return clusters_;
}

std::vector<int> FrontierFinder::getRemovedIds() {
    return removed_ids_;
}

int FrontierFinder::getNumOldClusters() {
    return std::distance(clusters_.begin(), first_new_cluster_);
}

int FrontierFinder::getNumNewClusters() {
    return std::distance(first_new_cluster_, clusters_.end());
}

// returns only the four direct neighbors (up, down, left, right) of a cell
std::vector<Eigen::Vector2i> FrontierFinder::fourNeighbors(const Eigen::Vector2i& cell) {
    std::vector<Eigen::Vector2i> neighbors;

    std::vector<Eigen::Vector2i> offsets = {
        Eigen::Vector2i(-1, 0), Eigen::Vector2i(1, 0),
        Eigen::Vector2i(0, -1), Eigen::Vector2i(0, 1)
    };

    for (const Eigen::Vector2i& offset : offsets) {
        addNeighbor(neighbors, cell, offset);
    }

    return neighbors;
}

// return the direct and also the diagonally adjacent neighbors of a cell
std::vector<Eigen::Vector2i> FrontierFinder::eightNeighbors(const Eigen::Vector2i& cell) {
    std::vector<Eigen::Vector2i> neighbors;

    neighbors = fourNeighbors(cell); // add the four direct neighbors first

    // add the four diagonal neighbors
    std::vector<Eigen::Vector2i> offsets = {
        Eigen::Vector2i(-1, -1), Eigen::Vector2i(-1, 1),
        Eigen::Vector2i(1, -1), Eigen::Vector2i(1, 1)
    };

    for (const Eigen::Vector2i& offset : offsets) {
        addNeighbor(neighbors, cell, offset);
    }

    return neighbors;
}

void FrontierFinder::addNeighbor(std::vector<Eigen::Vector2i>& neighbors, 
        const Eigen::Vector2i& cell, const Eigen::Vector2i& offset) {
    Eigen::Vector2i neighbor = cell + offset;
    if (isInMap(neighbor)) {
        neighbors.push_back(neighbor);
    }
}

bool FrontierFinder::isNeighborUnknown(const Eigen::Vector2i& cell) {
    std::vector<Eigen::Vector2i> neighbors = fourNeighbors(cell);
    for (const Eigen::Vector2i& neighbor : neighbors) {
        if (getOccupancy(neighbor) == Map::UNKNOWN) return true;
    }
    return false;
}

bool FrontierFinder::isKnownAndFree(const Eigen::Vector2i& cell) {
    return getOccupancy(cell) == Map::FREE;
}

void FrontierFinder::computeClusterInfo(FrontierCluster& cluster) {
    // Compute average position and bounding box of cluster
    cluster.average_pos_.setZero();
    cluster.box_max_ = cluster.cells_.front();
    cluster.box_min_ = cluster.cells_.front();
    for (const Eigen::Vector2i& cell : cluster.cells_) {
        Eigen::Vector2d cell_pos;
        indexToPos(cell, cell_pos);
        cluster.average_pos_ += cell_pos;
        for (int i = 0; i < 2; ++i) {
            cluster.box_min_[i] = std::min(cluster.box_min_[i], cell[i]);
            cluster.box_max_[i] = std::max(cluster.box_max_[i], cell[i]);
        }
    }
    cluster.average_pos_ /= double(cluster.cells_.size());
}

bool FrontierFinder::haveOverlap(const Eigen::Vector2i& bmin1, const Eigen::Vector2i& bmax1,
                                 const Eigen::Vector2i& bmin2, const Eigen::Vector2i& bmax2) {
    // Check if two boxes overlap each other
    for (int i = 0; i < 2; ++i) {
        if (bmax1[i] < bmin2[i] || bmin1[i] > bmax2[i]) return false;
    }
    return true;
}

bool FrontierFinder::isClusterOutdated(const FrontierCluster& cluster) {
    // Checks if any cell in the cluster is no longer a frontier cell
    for (const Eigen::Vector2i& cell : cluster.cells_) {
        if (!isKnownAndFree(cell) || !isNeighborUnknown(cell)) {
            return true;
        }
    }
    return false;
}

void FrontierFinder::findClosestPosToCentroid(const FrontierCluster& cluster, Eigen::Vector2d& closest_pos) {
    // Find the position of the cell in the cluster which is closest to its centroid
    double min_dist = std::numeric_limits<double>::max();
    for (const Eigen::Vector2i& cell : cluster.cells_) {
        Eigen::Vector2d cell_pos;
        indexToPos(cell, cell_pos);
        double dist = (cell_pos - cluster.average_pos_).squaredNorm();
        if (dist < min_dist) {
            min_dist = dist;
            closest_pos = cell_pos;
        }
    }
}

void FrontierFinder::wrapYaw(double& yaw) {
    while (yaw > M_PI) yaw -= 2.0 * M_PI;
    while (yaw < -M_PI) yaw += 2.0 * M_PI;
}


/* Wrappers of Map class */
double FrontierFinder::getResolution() const {
    return map_->getResolution();
}

int FrontierFinder::getVoxelNum() const {
    return map_->getVoxelNum();
}

void FrontierFinder::getOrigin(Eigen::Vector2d& origin) const {
    origin[0] = map_->getOriginX();
    origin[1] = map_->getOriginY();
}

int FrontierFinder::toAddress(const Eigen::Vector2i& id) const {
    return map_->toAddress(id);
}

void FrontierFinder::indexToPos(const Eigen::Vector2i& idx, Eigen::Vector2d& pos) const {
    map_->indexToPos(idx, pos);
}

void FrontierFinder::posToIndex(const Eigen::Vector2d& pos, Eigen::Vector2i& idx) const {
    map_->posToIndex(pos, idx);
}

bool FrontierFinder::isInMap(const Eigen::Vector2i& idx) const {
    return map_->isInMap(idx);
}

int FrontierFinder::getOccupancy(const Eigen::Vector2i& id) const {
    return map_->getOccupancy(id);
}

int FrontierFinder::getOccupancy(const Eigen::Vector2d& pos) const {
    return map_->getOccupancy(pos);
}

int FrontierFinder::getInflatedOccupancy(const Eigen::Vector2d& pos) const {
    return map_->getInflatedOccupancy(pos);
}

void FrontierFinder::getUpdatedBox(Eigen::Vector2i& bmin, Eigen::Vector2i& bmax) const {
    map_->getUpdatedBox(bmin, bmax);
}

bool FrontierFinder::getChunkBoxes(std::vector<Eigen::Vector2i>& bmin, 
                                   std::vector<Eigen::Vector2i>& bmax) const {
    return map_->getChunkBoxes(bmin, bmax);
}

bool FrontierFinder::getChunksFreeAdrs(std::vector<int>& adrs) const {
    return map_->getChunksFreeAdrs(adrs);
}

void FrontierFinder::inflateBox(Eigen::Vector2i& bmin, Eigen::Vector2i& bmax, const Eigen::Vector2d& inflation_size) const {
    map_->inflateBox(bmin, bmax, inflation_size);
}

void FrontierFinder::fitToMap(Eigen::Vector2i& bmin, Eigen::Vector2i& bmax) const {
    map_->fitToMap(bmin, bmax);
}