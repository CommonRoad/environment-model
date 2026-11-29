#pragma once

#include "commonroad_cpp/auxiliaryDefs/types_and_definitions.h"
#include <memory>
#include <set>

class RoadNetwork;
class Obstacle;
class World;

namespace utils_predicate_test {
/** time step at which no obstacle of the situations below has a state */
constexpr size_t noStateTimeStep{7};

/** vehicle with states at time steps 0 and 1, moving along the x-axis with 10 m/s */
std::shared_ptr<Obstacle> create_obstacle(size_t id, double x, double y);

/**
 * Situations in which predicates that rules use behind a guard are evaluated outside of this guard: k or p has no
 * reference lane, or no state at the time step.
 */
struct UnguardedSituation {
    std::shared_ptr<Obstacle> ego;     //**< on the road */
    std::shared_ptr<Obstacle> ahead;   //**< on the road, in front of ego */
    std::shared_ptr<Obstacle> offRoad; //**< outside of the road network: no reference lane */
    std::shared_ptr<World> world;

    template <typename F> void forEach(F &&check) const {
        check(0, ego, offRoad);
        check(0, offRoad, ego);
        check(noStateTimeStep, ego, ahead);
    }
};
UnguardedSituation create_unguarded_situation();

/** Set-based scenario with a vehicle whose occupancy at time step 30 is outside the projection domain of the ego. */
struct SetBasedFarObstacleSituation {
    std::shared_ptr<World> world;
    std::shared_ptr<Obstacle> ego;
    std::shared_ptr<Obstacle> farObstacle;
};
SetBasedFarObstacleSituation create_set_based_far_obstacle_situation();

std::shared_ptr<RoadNetwork>
create_road_network(const std::set<LaneletType> &laneletTypeLaneletOne = {LaneletType::interstate},
                    const std::set<LaneletType> &laneletTypeLaneletTwo = {LaneletType::interstate});
std::shared_ptr<RoadNetwork> create_road_network_2();
std::shared_ptr<RoadNetwork> create_road_network_3();
std::shared_ptr<RoadNetwork> create_road_network_4();
std::shared_ptr<RoadNetwork> create_road_network_with_2_successors(
    const std::set<LaneletType> &laneletTypeRight = {LaneletType::intersection},
    const std::set<LaneletType> &laneletTypeLeft = {LaneletType::intersection},
    const std::set<LaneletType> &laneletTypeSuccessorRight = {LaneletType::intersection},
    const std::set<LaneletType> &laneletTypeSuccessorLeft = {LaneletType::intersection});
std::shared_ptr<RoadNetwork>
create_road_network_with_circle(const std::set<LaneletType> &laneletTypeBottom = {LaneletType::urban},
                                const std::set<LaneletType> &laneletTypeLeft = {LaneletType::urban},
                                const std::set<LaneletType> &laneletTypeRight = {LaneletType::urban},
                                const std::set<LaneletType> &laneletTypeTop = {LaneletType::urban});
std::shared_ptr<RoadNetwork> create_narrow_road_network(double width);
std::shared_ptr<RoadNetwork> create_road_network_users(const std::set<ObstacleType> &userOneWayLanelet,
                                                       const std::set<ObstacleType> &userBidirectionalLanelet);
} // namespace utils_predicate_test
