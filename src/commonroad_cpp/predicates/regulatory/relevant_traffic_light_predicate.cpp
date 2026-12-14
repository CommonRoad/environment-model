#include <commonroad_cpp/obstacle/obstacle.h>
#include <commonroad_cpp/predicates/regulatory/relevant_traffic_light_predicate.h>
#include <commonroad_cpp/roadNetwork/lanelet/lane.h>
#include <commonroad_cpp/roadNetwork/regulatoryElements/regulatory_elements_utils.h>
#include <commonroad_cpp/roadNetwork/regulatoryElements/traffic_light.h>
#include <commonroad_cpp/roadNetwork/road_network.h>
#include <commonroad_cpp/world.h>

bool RelevantTrafficLightPredicate::booleanEvaluation(size_t timeStep, const std::shared_ptr<World> &world,
                                                      const std::shared_ptr<Obstacle> &obstacleK,
                                                      const std::shared_ptr<Obstacle> &obstacleP,
                                                      const std::vector<std::string> &additionalFunctionParameters,
                                                      bool setBased) {
    if (!regulatory_elements_utils::activeTrafficLights(timeStep, obstacleK, world->getRoadNetwork()).empty())
        return true;
    // the obstacle's own lanes at this time step, not all lanes ever created from the lanelet, so that the verdict does
    // not depend on the lanes requested before
    const auto occupiedLanes{obstacleK->getOccupiedLanes(world->getRoadNetwork(), timeStep)};
    for (const auto &lanelet : obstacleK->getOccupiedLaneletsByShape(world->getRoadNetwork(), timeStep)) {
        for (const auto &lane : occupiedLanes) {
            if (lane->getContainedLaneletIDs().count(lanelet->getId()) == 0)
                continue;
            auto relevantLanelets{lane->getSuccessorLanelets(lanelet)};
            for (const auto &let : relevantLanelets) {
                // TODO improve
                if (let->hasLaneletType(LaneletType::intersectionLeftOutgoing) or
                    let->hasLaneletType(LaneletType::intersectionRightOutgoing) or
                    let->hasLaneletType(LaneletType::intersectionStraightOutgoing))
                    break;
                for (const auto &light : let->getTrafficLights())
                    if (light->isActive() or light->getElementAtTime(timeStep).color != TrafficLightState::inactive)
                        return true;
            }
        }
    }
    return false;
}

double RelevantTrafficLightPredicate::robustEvaluation(size_t timeStep, const std::shared_ptr<World> &world,
                                                       const std::shared_ptr<Obstacle> &obstacleK,
                                                       const std::shared_ptr<Obstacle> &obstacleP,
                                                       const std::vector<std::string> &additionalFunctionParameters,
                                                       bool setBased) {
    throw std::runtime_error("RelevantTrafficLightPredicate does not support robust evaluation!");
}
Constraint RelevantTrafficLightPredicate::constraintEvaluation(
    size_t timeStep, const std::shared_ptr<World> &world, const std::shared_ptr<Obstacle> &obstacleK,
    const std::shared_ptr<Obstacle> &obstacleP, const std::vector<std::string> &additionalFunctionParameters,
    bool setBased) {
    throw std::runtime_error("RelevantTrafficLightPredicate does not support constraint evaluation!");
}
RelevantTrafficLightPredicate::RelevantTrafficLightPredicate() : CommonRoadPredicate(false) {}
