#include <algorithm>
#include <cmath>
#include <commonroad_cpp/obstacle/obstacle_reference.h>
#include <commonroad_cpp/roadNetwork/lanelet/lane_operations.h>
#include <commonroad_cpp/roadNetwork/lanelet/lanelet_operations.h>
#include <limits>
#include <numeric>

std::vector<std::shared_ptr<Lane>>
obstacle_reference::computeRef(Obstacle &obstacle, const std::shared_ptr<RoadNetwork> &roadNetwork, size_t timeStep) {

    auto refLaneTmp{obstacle_reference::computeRefGivenLanes(
        obstacle, roadNetwork, timeStep, obstacle.getOccupiedLanesAndAdjacent(roadNetwork, timeStep))};

    if (refLaneTmp.empty()) {
        // try adjacent lanes
        std::vector<std::shared_ptr<Lanelet>> relevantLanelets;
        for (const auto &letBase : obstacle.getOccupiedLaneletsByShape(roadNetwork, timeStep))
            for (const auto &adj : lanelet_operations::adjacentLanelets(letBase, false))
                relevantLanelets.push_back(adj);
        auto lanes{lane_operations::createLanesBySingleLanelets(
            relevantLanelets, roadNetwork, obstacle.getSensorParameters().getFieldOfViewRear(),
            obstacle.getSensorParameters().getFieldOfViewFront(),
            obstacle.getRoadNetworkParameters().numIntersectionsPerDirectionLaneGeneration, {})};
        refLaneTmp = obstacle_reference::computeRefGivenLanes(obstacle, roadNetwork, timeStep, lanes);
    }
    // use the lanes of the closest previous time step that yields a reference, otherwise of the closest next one
    for (size_t prevTime{timeStep}; refLaneTmp.empty() and prevTime > obstacle.getFirstTimeStep();) {
        --prevTime;
        if (!obstacle.timeStepExists(prevTime))
            break;
        refLaneTmp = obstacle_reference::computeRefGivenLanes(obstacle, roadNetwork, prevTime,
                                                              obstacle.getOccupiedLanes(roadNetwork, prevTime));
    }
    for (size_t nextTime{timeStep}; refLaneTmp.empty() and nextTime < obstacle.getFinalTimeStep();) {
        ++nextTime;
        if (!obstacle.timeStepExists(nextTime))
            break;
        refLaneTmp = obstacle_reference::computeRefGivenLanes(obstacle, roadNetwork, nextTime,
                                                              obstacle.getOccupiedLanes(roadNetwork, nextTime));
    }

    return refLaneTmp;
}

std::vector<std::shared_ptr<Lane>>
obstacle_reference::computeRefGivenLanes(Obstacle &obstacle, const std::shared_ptr<RoadNetwork> &roadNetwork,
                                         size_t timeStep, const std::vector<std::shared_ptr<Lane>> &lanes) {
    std::vector<std::shared_ptr<Lane>> relevantOccupiedLanes;
    // use currently occupied lanelets in driving direction as lane candidates, already return if lane contains lanelet
    // of initial and final time step
    bool startEnd{false};
    bool startOrEnd{false};
    for (const auto &lane : lanes)
        if (lane->contains(
                obstacle.getOccupiedLaneletsDrivingDirectionByShape(roadNetwork, obstacle.getFirstTimeStep())) and
            lane->contains(
                obstacle.getOccupiedLaneletsDrivingDirectionByShape(roadNetwork, obstacle.getFinalTimeStep()))) {
            if (startEnd)
                relevantOccupiedLanes.push_back(lane);
            else {
                startEnd = true;
                relevantOccupiedLanes = {lane};
            }
            continue;
        } else if (!startEnd and lane->contains(obstacle.getOccupiedLaneletsDrivingDirectionByShape(
                                     roadNetwork, obstacle.getFinalTimeStep()))) {
            if (startOrEnd)
                relevantOccupiedLanes.push_back(lane);
            else {
                startOrEnd = true;
                relevantOccupiedLanes = {lane};
            }
            continue;
        } else if (!startEnd and !startOrEnd)
            relevantOccupiedLanes.push_back(lane);

    relevantOccupiedLanes = countOccupanciesOverTime(obstacle, roadNetwork, timeStep, relevantOccupiedLanes);
    return relevantOccupiedLanes;
}

namespace {
/**
 * Distance of a point to the center line of a lane.
 */
double distanceToCenterLine(const Lane &lane, const double xPos, const double yPos) {
    const auto &center{lane.getCenterVertices()};
    if (center.size() == 1)
        return std::hypot(center.front().x - xPos, center.front().y - yPos);
    double distance{std::numeric_limits<double>::max()};
    for (size_t i{1}; i < center.size(); ++i) {
        const double dx{center[i].x - center[i - 1].x};
        const double dy{center[i].y - center[i - 1].y};
        const double squaredLength{dx * dx + dy * dy};
        const double ratio{
            squaredLength > 0.0
                ? std::clamp(((xPos - center[i - 1].x) * dx + (yPos - center[i - 1].y) * dy) / squaredLength, 0.0, 1.0)
                : 0.0};
        distance =
            std::min(distance, std::hypot(center[i - 1].x + ratio * dx - xPos, center[i - 1].y + ratio * dy - yPos));
    }
    return distance;
}

/**
 * Lanelet IDs of a lane in driving direction.
 */
std::vector<size_t> containedLaneletIds(const Lane &lane) {
    std::vector<size_t> ids;
    for (const auto &lanelet : lane.getContainedLanelets())
        ids.push_back(lanelet->getId());
    return ids;
}
} // namespace

std::vector<std::shared_ptr<Lane>>
obstacle_reference::countOccupanciesOverTime(Obstacle &obstacle, const std::shared_ptr<RoadNetwork> &roadNetwork,
                                             size_t timeStep,
                                             std::vector<std::shared_ptr<Lane>> &relevantOccupiedLanes) {
    if (relevantOccupiedLanes.size() > 1) { // iterate over all time steps starting from current time step and count
                                            // occupied lanelets in driving direction which are part of lanes
        // Ties between the candidates are broken by their order below (the first one is kept). The order must not
        // depend on the order in which lanes were created (e.g., via lane IDs): sort the candidates by the distance of
        // the obstacle's final position to their center lines, i.e., prefer the lane on which the obstacle ends up,
        // and then by their lanelet IDs.
        const auto finalState{obstacle.getStateByTimeStep(obstacle.getFinalTimeStep())};
        std::vector<std::pair<double, std::vector<size_t>>> keys;
        for (const auto &lane : relevantOccupiedLanes)
            keys.emplace_back(distanceToCenterLine(*lane, finalState->getXPosition(), finalState->getYPosition()),
                              containedLaneletIds(*lane));
        std::vector<size_t> order(relevantOccupiedLanes.size());
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(),
                  [&keys](const size_t lhs, const size_t rhs) { return keys[lhs] < keys[rhs]; });
        std::vector<std::shared_ptr<Lane>> sortedLanes;
        for (const auto idx : order)
            sortedLanes.push_back(relevantOccupiedLanes[idx]);
        relevantOccupiedLanes = sortedLanes;

        std::vector<size_t> numOccupancies(relevantOccupiedLanes.size(), 0);
        for (size_t newTimeStep{timeStep}; newTimeStep <= obstacle.getFinalTimeStep(); ++newTimeStep) {
            auto occLanelets{obstacle.getOccupiedLaneletsRoadByShape(roadNetwork, newTimeStep)};
            for (size_t i{0}; i < relevantOccupiedLanes.size(); ++i)
                if (relevantOccupiedLanes[i]->contains(occLanelets))
                    numOccupancies[i]++;
        }

        if (std::any_of(numOccupancies.begin(), numOccupancies.end(),
                        [](const size_t num) { return num > 0; })) { // find lane with most occupancies
            const size_t mostOcc{*std::max_element(numOccupancies.begin(), numOccupancies.end())};

            // add all lanes with the maximum number of occupancies to the result vector
            std::vector<std::shared_ptr<Lane>> maxOccupancyLanes;
            for (size_t i{0}; i < relevantOccupiedLanes.size(); ++i) {
                if (numOccupancies[i] == mostOcc) {
                    const auto &lane{relevantOccupiedLanes[i]};
                    auto idx{lane->findClosestIndex(obstacle.getStateByTimeStep(timeStep)->getXPosition(),
                                                    obstacle.getStateByTimeStep(timeStep)->getYPosition())};
                    if (lane->getPathLength().back() - lane->getPathLength().at(idx) >=
                            obstacle.getSensorParameters().getFieldOfViewFront() and
                        lane->getPathLength().at(idx) - lane->getPathLength().at(0) >=
                            obstacle.getSensorParameters().getFieldOfViewRear())
                        maxOccupancyLanes.push_back(lane);
                }
            }
            // if check for fov is too restrictive, do not consider it (e.g., end of road network)
            if (maxOccupancyLanes.empty())
                for (size_t i{0}; i < relevantOccupiedLanes.size(); ++i)
                    if (numOccupancies[i] == mostOcc)
                        maxOccupancyLanes.push_back(relevantOccupiedLanes[i]);
            relevantOccupiedLanes = maxOccupancyLanes;

            // consider all lanes with highest fov coverage percentage
            if (relevantOccupiedLanes.size() > 1) {
                std::vector<std::shared_ptr<Lane>> lanesTmp;
                double highestFovCoverage{0.0};
                for (const auto &lane : relevantOccupiedLanes) {
                    auto idx{lane->findClosestIndex(obstacle.getStateByTimeStep(timeStep)->getXPosition(),
                                                    obstacle.getStateByTimeStep(timeStep)->getYPosition())};
                    auto fov{std::min(obstacle.getSensorParameters().getFieldOfViewFront() /
                                          (lane->getPathLength().back() - lane->getPathLength().at(idx)),
                                      1.0)};
                    auto rear{std::min(
                        obstacle.getSensorParameters().getFieldOfViewRear() / lane->getPathLength().at(idx), 1.0)};

                    if (fov + rear > highestFovCoverage) {
                        highestFovCoverage = lane->getPathLength().back();
                        lanesTmp = {lane};
                    }
                    if (fov + rear == highestFovCoverage) {
                        highestFovCoverage = lane->getPathLength().back();
                        lanesTmp.push_back(lane);
                    }
                }
                relevantOccupiedLanes = lanesTmp;
            }

            // check there exist several top num occupancies and if yes select the one which has the longest distance in
            // front
            if (relevantOccupiedLanes.size() > 1) {
                std::shared_ptr<Lane> laneLongestDistanceAhead;
                double longestDistanceAhead = std::numeric_limits<double>::max();
                for (const auto &lane : relevantOccupiedLanes) {
                    auto idx{lane->findClosestIndex(obstacle.getStateByTimeStep(timeStep)->getXPosition(),
                                                    obstacle.getStateByTimeStep(timeStep)->getYPosition())};
                    if (lane->getPathLength().back() - lane->getPathLength().at(idx) < longestDistanceAhead) {
                        longestDistanceAhead = lane->getPathLength().back();
                        laneLongestDistanceAhead = lane;
                    }
                }
                relevantOccupiedLanes = {laneLongestDistanceAhead};
            }
        }
    }
    return relevantOccupiedLanes;
}
