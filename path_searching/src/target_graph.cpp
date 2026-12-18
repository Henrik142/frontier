#include "target_graph.hpp"

// Static data
std::shared_ptr<const Map> BaseNode::map_;
double BaseNode::map_resolution_;
Eigen::Vector2d BaseNode::map_origin_;
Astar::InitAstarParams BaseNode::astar_params_;
double BaseNode::vm_;
double BaseNode::yd_;
double BaseNode::w_y_;
double BaseNode::w_dir_;

double BaseNode::costToNeighbor(const BaseNode::Ptr& node, Astar& astar, RayCaster& caster) {
    std::vector<Eigen::Vector2d> path;
    if (const auto view_node = std::dynamic_pointer_cast<ViewNode>(node)) {
        return BaseNode::computeCostBaseView(
            pos_, view_node->pos_, vel_, view_node->yaw_, path, astar, caster);
    }

    return BaseNode::computeCostBaseBase(pos_, node->pos_, vel_, path, astar, caster);
}

double ViewNode::costToNeighbor(const BaseNode::Ptr& node, Astar& astar, RayCaster& caster) {
    std::vector<Eigen::Vector2d> path;
    if (const auto view_node = std::dynamic_pointer_cast<ViewNode>(node)) {
        return BaseNode::computeCostViewView(
            pos_, view_node->pos_, vel_, yaw_, view_node->yaw_, path, astar, caster);
    }

    return BaseNode::computeCostViewBase(pos_, node->pos_, vel_, yaw_, path, astar, caster);
}

double BaseNode::computeCostBaseBase(const Eigen::Vector2d& pos1, const Eigen::Vector2d& pos2,
    const Eigen::Vector2d& vel1, std::vector<Eigen::Vector2d>& path, Astar& astar, RayCaster& caster) {
    // Path cost
    double path_cost = BaseNode::pathCost(pos1, pos2, path, astar, caster);
    // If no path is found, return "infinite" cost
    if (path_cost >= 999.0) return 1000.0;

    // Motion consistency cost
    double motion_consist_cost = BaseNode::motionConsistCost(pos1, pos2, vel1);
    
    // Total cost is the sum of path cost and motion consistency cost
    return path_cost + motion_consist_cost;
}

double BaseNode::computeCostViewView(const Eigen::Vector2d& pos1, const Eigen::Vector2d& pos2,
    const Eigen::Vector2d& vel1, const double& yaw1, const double& yaw2, std::vector<Eigen::Vector2d>& path,
    Astar& astar, RayCaster& caster) {
    // Path cost
    double path_cost = BaseNode::pathCost(pos1, pos2, path, astar, caster);
    // If no path is found, return "infinite" cost
    if (path_cost >= 999.0) return 1000.0;

    // Motion consistency cost
    double motion_consist_cost = BaseNode::motionConsistCost(pos1, pos2, vel1);

    // Cost of yaw change
    // Calculate cost of yaw change at the start and end of the path
    double yaw_cost_start = BaseNode::yawCostStart(yaw1, path);
    double yaw_cost_end = BaseNode::yawCostEnd(yaw2, path);

    // Total cost is the sum of path cost, motion consistency cost, and yaw cost
    return path_cost + motion_consist_cost + yaw_cost_start + yaw_cost_end;
}

double BaseNode::computeCostViewBase(const Eigen::Vector2d& pos1, const Eigen::Vector2d& pos2,
    const Eigen::Vector2d& vel1, const double& yaw1, std::vector<Eigen::Vector2d>& path,
    Astar& astar, RayCaster& caster) {
    // Path cost
    double path_cost = BaseNode::pathCost(pos1, pos2, path, astar, caster);
    // If no path is found, return "infinite" cost
    if (path_cost >= 999.0) return 1000.0;

    // Motion consistency cost
    double motion_consist_cost = BaseNode::motionConsistCost(pos1, pos2, vel1);

    // Cost of yaw change
    // Calculate cost of yaw change at the start of the path
    double yaw_cost_start = BaseNode::yawCostStart(yaw1, path);

    // Total cost is the sum of path cost, motion consistency cost, and yaw cost
    return path_cost + motion_consist_cost + yaw_cost_start;
}

double BaseNode::computeCostBaseView(const Eigen::Vector2d& pos1, const Eigen::Vector2d& pos2,
    const Eigen::Vector2d& vel1, const double& yaw2, std::vector<Eigen::Vector2d>& path,
    Astar& astar, RayCaster& caster) {
    // Path cost
    double path_cost = BaseNode::pathCost(pos1, pos2, path, astar, caster);
    // If no path is found, return "infinite" cost
    if (path_cost >= 999.0) return 1000.0;

    // Motion consistency cost
    double motion_consist_cost = BaseNode::motionConsistCost(pos1, pos2, vel1);

    // Cost of yaw change
    // Calculate cost of yaw change at the end of the path
    double yaw_cost_end = BaseNode::yawCostEnd(yaw2, path);

    // Total cost is the sum of path cost, motion consistency cost, and yaw cost
    return path_cost + motion_consist_cost + yaw_cost_end;
}

double BaseNode::pathCost(const Eigen::Vector2d& pos1, const Eigen::Vector2d& pos2,
    std::vector<Eigen::Vector2d>& path, Astar& astar, RayCaster& caster) {
    // Path cost = Path length / maximum velocity

    // Find path length
    path.clear();
    double path_length;

    // Try to connect the two points with a straight line first
    bool safe = true;
    Eigen::Vector2i idx;

    caster.input(pos1, pos2);
    while (caster.nextId(idx)) {
        if (!(map_->getInflatedOccupancy(idx) == Map::FREE) || !map_->isInMap(idx)) {
            safe = false;
            break;
        }
    }

    if (safe) {
        path = { pos1, pos2 };
        path_length = (pos1 - pos2).norm();
    } else {
        // Search path with A* if the straight line connection is not safe
        // Search a path using decreasing resolution
        // the smallest resolution determines the smallest gap that
        // can be navigated by the path search
        std::vector<double> res = {0.3, 0.2, 0.1};
        for (int k = 0; k < res.size(); ++k) {
            astar.reset();
            astar.setResolution(res[k]);
            if (astar.search(pos1, pos2) == Astar::REACH_END) {
                path = astar.getPath();
                path_length = astar.pathLength(path);
            }
        }
    }

    // Return the path cost if a path was found
    // Return "infinite" cost if path cannot be found
    if (!path.empty()) {
        return path_length / vm_;
    } else {
        path = { pos1, pos2 };
        return 1000.0;
    }
}

double BaseNode::motionConsistCost(const Eigen::Vector2d& pos1, const Eigen::Vector2d& pos2,
    const Eigen::Vector2d& vel1) {
    /* Motion consistency cost
    This is only added for the connection cost between the robot's own state
    and any target, since when calculating the cost between a pair of targets,
    the velocity is zero.
    It penalizes large changes in motion direction to prevent back-and-forth
    maneuvers in successive planning steps.
    */
    Eigen::Vector2d delta = pos2 - pos1;
    if (vel1.norm() > 1e-3 && delta.norm() > 1e-9) {
        Eigen::Vector2d vdir = vel1.normalized();
        Eigen::Vector2d dir = delta.normalized();

        double cosine = std::clamp(vdir.dot(dir), -1.0, 1.0);
        double angle = std::acos(cosine);

        return w_dir_ * angle;
    }
    return 0.0;
}

double BaseNode::yawCostStart(const double& yaw1, const std::vector<Eigen::Vector2d>& path) {
    // Calculate cost of yaw change at the start of the path
    double yaw_cost_start = 0.0;
    Eigen::Vector2d dir_start = Eigen::Vector2d::Zero();

    int num_points = path.size();
    if (num_points > 1) {
        dir_start = path[1] - path[0];
        dir_start.normalize();
    }

    if (dir_start.norm() > 1e-9) {
        double cosine_start = std::clamp(std::cos(yaw1) * dir_start.x() + std::sin(yaw1) * dir_start.y(), -1.0, 1.0);
        double angle_start = std::acos(cosine_start);
        yaw_cost_start += w_y_ * angle_start;
    }

    return yaw_cost_start;
}

double BaseNode::yawCostEnd(const double& yaw2, const std::vector<Eigen::Vector2d>& path) {
    // Calculate cost of yaw change at the end of the path
    double yaw_cost_end = 0.0;
    Eigen::Vector2d dir_end = Eigen::Vector2d::Zero();

    int num_points = path.size();
    if (num_points > 1) {
        dir_end = path[num_points - 1] - path[num_points - 2];
        dir_end.normalize();
    }

    if (dir_end.norm() > 1e-9) {
        double cosine_end = std::clamp(std::cos(yaw2) * dir_end.x() + std::sin(yaw2) * dir_end.y(), -1.0, 1.0);
        double angle_end = std::acos(cosine_end);
        yaw_cost_end += w_y_ * angle_end;
    }

    return yaw_cost_end;
}