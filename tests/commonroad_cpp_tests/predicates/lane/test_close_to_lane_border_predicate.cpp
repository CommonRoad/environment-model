
#include "test_close_to_lane_border_predicate.h"
#include "../../interfaces/utility_functions.h"
#include "../utils_predicate_test.h"
#include "commonroad_cpp/interfaces/commonroad/input_utils.h"
#include "commonroad_cpp/obstacle/obstacle.h"
#include "commonroad_cpp/world.h"
#include <boost/algorithm/string/classification.hpp>
#include <boost/algorithm/string/split.hpp>

void CloseToLaneBorderPredicateTest::setUpLeft() {

    std::shared_ptr<State> stateZeroEgoVehicle = std::make_shared<State>(0, 0, 6.9, 10, 0, 0);
    std::shared_ptr<State> stateOneEgoVehicle = std::make_shared<State>(1, 10, 6.5, 10, 0, 0);
    std::shared_ptr<State> stateTwoEgoVehicle = std::make_shared<State>(2, 20, 4.75, 10, 0, 0);
    std::shared_ptr<State> stateThreeEgoVehicle = std::make_shared<State>(3, 30, 4, 10, 0, 0);
    std::shared_ptr<State> stateFourEgoVehicle = std::make_shared<State>(4, 40, 6, 10, 0, 0);

    std::shared_ptr<State> stateTwoObstacleOne = std::make_shared<State>(2, 20, 7, 10, 0, 0);
    std::shared_ptr<State> stateThreeObstacleOne = std::make_shared<State>(3, 30, 7, 10, 0, 0);

    state_map_t trajectoryPredictionEgoVehicle{std::pair<int, std::shared_ptr<State>>(0, stateZeroEgoVehicle),
                                               std::pair<int, std::shared_ptr<State>>(1, stateOneEgoVehicle),
                                               std::pair<int, std::shared_ptr<State>>(2, stateTwoEgoVehicle),
                                               std::pair<int, std::shared_ptr<State>>(3, stateThreeEgoVehicle),
                                               std::pair<int, std::shared_ptr<State>>(4, stateFourEgoVehicle)};

    state_map_t trajectoryPredictionObstacleOne{std::pair<int, std::shared_ptr<State>>(2, stateTwoObstacleOne),
                                                std::pair<int, std::shared_ptr<State>>(3, stateThreeObstacleOne)};

    egoVehicle = std::make_shared<Obstacle>(1, ObstacleRole::DYNAMIC, stateZeroEgoVehicle, ObstacleType::car, 50, 10, 3,
                                            -10, 0.3, trajectoryPredictionEgoVehicle, 5, 2);

    obstacleOne = std::make_shared<Obstacle>(2, ObstacleRole::DYNAMIC, stateTwoObstacleOne, ObstacleType::car, 50, 10,
                                             3, -10, 0.3, trajectoryPredictionObstacleOne, 5, 2);

    auto roadNetwork{utils_predicate_test::create_road_network()};
    world = std::make_shared<World>(World("testWorld", 0, roadNetwork, {egoVehicle}, {}, 0.1));

    world2 = std::make_shared<World>(World("testWorld", 0, roadNetwork, {egoVehicle}, {obstacleOne}, 0.1));
}

void CloseToLaneBorderPredicateTest::setUpRight() {

    std::shared_ptr<State> stateZeroEgoVehicle = std::make_shared<State>(0, 0, 1.1, 10, 0, 0);
    std::shared_ptr<State> stateOneEgoVehicle = std::make_shared<State>(1, 10, 1.5, 10, 0, 0);
    std::shared_ptr<State> stateTwoEgoVehicle = std::make_shared<State>(2, 20, 3.25, 10, 0, 0);
    std::shared_ptr<State> stateThreeEgoVehicle = std::make_shared<State>(3, 30, 4, 10, 0, 0);
    std::shared_ptr<State> stateFourEgoVehicle = std::make_shared<State>(4, 40, 2, 10, 0, 0);

    std::shared_ptr<State> stateTwoObstacleOne = std::make_shared<State>(2, 20, 1, 10, 0, 0);
    std::shared_ptr<State> stateThreeObstacleOne = std::make_shared<State>(3, 30, 1, 10, 0, 0);

    state_map_t trajectoryPredictionEgoVehicle{std::pair<int, std::shared_ptr<State>>(0, stateZeroEgoVehicle),
                                               std::pair<int, std::shared_ptr<State>>(1, stateOneEgoVehicle),
                                               std::pair<int, std::shared_ptr<State>>(2, stateTwoEgoVehicle),
                                               std::pair<int, std::shared_ptr<State>>(3, stateThreeEgoVehicle),
                                               std::pair<int, std::shared_ptr<State>>(4, stateFourEgoVehicle)};

    state_map_t trajectoryPredictionObstacleOne{std::pair<int, std::shared_ptr<State>>(2, stateTwoObstacleOne),
                                                std::pair<int, std::shared_ptr<State>>(3, stateThreeObstacleOne)};

    egoVehicle = std::make_shared<Obstacle>(1, ObstacleRole::DYNAMIC, stateZeroEgoVehicle, ObstacleType::car, 50, 10, 3,
                                            -10, 0.3, trajectoryPredictionEgoVehicle, 5, 2);

    obstacleOne = std::make_shared<Obstacle>(2, ObstacleRole::DYNAMIC, stateTwoObstacleOne, ObstacleType::car, 50, 10,
                                             3, -10, 0.3, trajectoryPredictionObstacleOne, 5, 2);

    auto roadNetwork{utils_predicate_test::create_road_network()};
    world = std::make_shared<World>(World("testWorld", 0, roadNetwork, {egoVehicle}, {}, 0.1));

    world2 = std::make_shared<World>(World("testWorld", 0, roadNetwork, {egoVehicle}, {obstacleOne}, 0.1));
}

TEST_F(CloseToLaneBorderPredicateTest, BooleanEvaluationObjectsRight1) {
    setUpLeft();
    EXPECT_FALSE(pred.booleanEvaluation(0, world, egoVehicle, {}, {"right"}));
    EXPECT_FALSE(pred.booleanEvaluation(1, world, egoVehicle, {}, {"right"}));
    EXPECT_FALSE(pred.booleanEvaluation(2, world2, egoVehicle, {}, {"right"}));
    EXPECT_FALSE(pred.booleanEvaluation(3, world2, egoVehicle, {}, {"right"}));
    EXPECT_FALSE(pred.booleanEvaluation(4, world, egoVehicle, {}, {"right"}));
}

TEST_F(CloseToLaneBorderPredicateTest, BooleanEvaluationObjectsLeft1) {
    setUpLeft();
    EXPECT_TRUE(pred.booleanEvaluation(0, world, egoVehicle, {}, {"left"}));
    EXPECT_FALSE(pred.booleanEvaluation(1, world, egoVehicle, {}, {"left"}));
    EXPECT_FALSE(pred.booleanEvaluation(2, world2, egoVehicle, {}, {"left"}));
    EXPECT_FALSE(pred.booleanEvaluation(3, world2, egoVehicle, {}, {"left"}));
    EXPECT_FALSE(pred.booleanEvaluation(4, world, egoVehicle, {}, {"left"}));
}

TEST_F(CloseToLaneBorderPredicateTest, BooleanEvaluationObjectsRight2) {
    setUpRight();
    EXPECT_TRUE(pred.booleanEvaluation(0, world, egoVehicle, {}, {"right"}));
    EXPECT_FALSE(pred.booleanEvaluation(1, world, egoVehicle, {}, {"right"}));
    EXPECT_FALSE(pred.booleanEvaluation(2, world2, egoVehicle, {}, {"right"}));
    EXPECT_FALSE(pred.booleanEvaluation(3, world2, egoVehicle, {}, {"right"}));
    EXPECT_FALSE(pred.booleanEvaluation(4, world, egoVehicle, {}, {"right"}));
}

TEST_F(CloseToLaneBorderPredicateTest, BooleanEvaluationObjectsLeft2) {
    setUpRight();
    EXPECT_FALSE(pred.booleanEvaluation(0, world, egoVehicle, {}, {"left"}));
    EXPECT_FALSE(pred.booleanEvaluation(1, world, egoVehicle, {}, {"left"}));
    EXPECT_FALSE(pred.booleanEvaluation(2, world2, egoVehicle, {}, {"left"}));
    EXPECT_FALSE(pred.booleanEvaluation(3, world2, egoVehicle, {}, {"left"}));
    EXPECT_FALSE(pred.booleanEvaluation(4, world, egoVehicle, {}, {"left"}));
}

TEST_F(CloseToLaneBorderPredicateTest, RobustEvaluation) {
    EXPECT_THROW(pred.robustEvaluation(0, world, egoVehicle), std::runtime_error);
}

TEST_F(CloseToLaneBorderPredicateTest, ConstraintEvaluation) {
    EXPECT_THROW(pred.constraintEvaluation(0, world, egoVehicle), std::runtime_error);
}

TEST_F(CloseToLaneBorderPredicateTest, OutsideProjectionDomain) {
    // R_G8 scenario: obstacle 1000 occupies a lane (crossing road) whose curvilinear coordinate system cannot project
    // it
    const auto scenario{
        InputUtils::getDataFromCommonRoad(TestUtils::getTestScenarioDirectory() +
                                          "/predicates/DEU_TestRightBeforeLeft-1/DEU_TestRightBeforeLeft-1_3_T-1.pb")};
    auto obstacles{scenario.obstacles};
    const auto egoIt{std::find_if(obstacles.begin(), obstacles.end(),
                                  [](const std::shared_ptr<Obstacle> &obs) { return obs->getId() == 1001; })};
    const auto scenarioEgo{*egoIt};
    obstacles.erase(egoIt);
    const auto wp{WorldParameters(RoadNetworkParameters(), SensorParameters(250, 250),
                                  ActuatorParameters::egoDefaults(), TimeParameters(0, 0.3, scenario.timeStepSize),
                                  ActuatorParameters::vehicleDefaults())};
    const auto scenarioWorld{std::make_shared<World>("testWorld", 0, scenario.roadNetwork,
                                                     std::vector<std::shared_ptr<Obstacle>>{scenarioEgo}, obstacles,
                                                     scenario.timeStepSize, wp)};
    const auto obstacle{scenarioWorld->findObstacle(1000)};
    for (const auto &side : {"left", "right"})
        EXPECT_NO_THROW(EXPECT_FALSE(pred.booleanEvaluation(0, scenarioWorld, obstacle, nullptr, {side})));
    // no state at the time step
    EXPECT_NO_THROW(EXPECT_FALSE(pred.booleanEvaluation(1000, scenarioWorld, obstacle, nullptr, {"left"})));
}
