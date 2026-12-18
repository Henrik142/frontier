#pragma once

#include <Eigen/Eigen>

#include "map.hpp"
#include "raycast.hpp"
#include "astar.hpp"

class BaseNode {
// Basic noded type containing only general attributes required by graph search
// It does not include orientation information, which is specific to viewnodes.
// BaseNodes are used both in the global planning and in the local refinement graph search.
// Global Planning: BaseNodes are used to represent the robot, viewpoints, and field points of interest.
// Local Refinement: BaseNodes are used only to represent field points of interest.
public:
    typedef std::shared_ptr<BaseNode> Ptr;
    BaseNode(const Eigen::Vector2d& pos) {
        closed_ = false;
        g_value_ = 1000000;
        parent_ = nullptr;
        pos_ = pos;
        vel_.setZero();
    }
    virtual ~BaseNode() = default;

    // called during local refinement to compute cost to neighboring node in the graph
    virtual double costToNeighbor(const BaseNode::Ptr& node, Astar& astar, RayCaster& caster);

    // called by costToNeighbor, which selects the appropriate cost computation based on the type
    // of parent and child node
    static double computeCostBaseBase(const Eigen::Vector2d& pos1, const Eigen::Vector2d& pos2,
        const Eigen::Vector2d& vel1, std::vector<Eigen::Vector2d>& path, Astar& astar, RayCaster& caster);
    static double computeCostViewView(const Eigen::Vector2d& pos1, const Eigen::Vector2d& pos2,
        const Eigen::Vector2d& vel1, const double& yaw1, const double& yaw2, std::vector<Eigen::Vector2d>& path,
        Astar& astar, RayCaster& caster);
    static double computeCostViewBase(const Eigen::Vector2d& pos1, const Eigen::Vector2d& pos2,
        const Eigen::Vector2d& vel1, const double& yaw1, std::vector<Eigen::Vector2d>& path,
        Astar& astar, RayCaster& caster);
    static double computeCostBaseView(const Eigen::Vector2d& pos1, const Eigen::Vector2d& pos2,
        const Eigen::Vector2d& vel1, const double& yaw2, std::vector<Eigen::Vector2d>& path,
        Astar& astar, RayCaster& caster);

    // Individual cost component calculation functions
    static double pathCost(const Eigen::Vector2d& pos1, const Eigen::Vector2d& pos2,
        std::vector<Eigen::Vector2d>& path, Astar& astar, RayCaster& caster);
    static double motionConsistCost(const Eigen::Vector2d& pos1, const Eigen::Vector2d& pos2,
        const Eigen::Vector2d& vel1);
    static double yawCostStart(const double& yaw1, const std::vector<Eigen::Vector2d>& path);
    static double yawCostEnd(const double& yaw2, const std::vector<Eigen::Vector2d>& path);

    // Parameters shared among all nodes
    static std::shared_ptr<const Map> map_;
    static double map_resolution_;
    static Eigen::Vector2d map_origin_;
    static Astar::InitAstarParams astar_params_;
    static double vm_, yd_, w_y_, w_dir_;
    

    // Data
    int id_;
    bool closed_;
    double g_value_;

    std::vector<BaseNode::Ptr> neighbors_;
    // Precomputed edge costs, same order as neighbors_
    std::vector<double> costs_to_neighbors_;
    BaseNode::Ptr parent_;
    Eigen::Vector2d pos_, vel_;
};

class ViewNode : public BaseNode {
// A viewnode is a cluster viewpoint, or the robot itself.
// It has an orientation represented by yaw_ in addition to the base node attributes.
// Viewnodes are only used in the local refinement graph search, where they are used to
// represent the robot and viewpoints with orientation information.
public:
    using Ptr = std::shared_ptr<ViewNode>;
    ViewNode(const Eigen::Vector2d& pos, const double& yaw)
        : BaseNode(pos)
    {
        yaw_ = yaw;
    }
    ~ViewNode() {
    }

    // called during local refinement to compute cost to neighboring node in the graph
    double costToNeighbor(const BaseNode::Ptr& node, Astar& astar, RayCaster& caster) override;

    double yaw_;
};