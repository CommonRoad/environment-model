#include <commonroad_cpp/roadNetwork/lanelet/lane_operations.h>
#include <commonroad_cpp/roadNetwork/lanelet/lanelet_operations.h>
#include <commonroad_cpp/roadNetwork/road_network.h>

#include "../../interfaces/utility_functions.h"
#include "test_lanelet_operations.h"
#include <algorithm>
#include <commonroad_cpp/interfaces/commonroad/input_utils.h>

void LaneletOperationsTest::SetUp() {
    setUpLane();
    setUpRoadNetwork();
}

TEST_F(LaneletOperationsTest, MatchStringToLaneletType) {
    EXPECT_EQ(lanelet_operations::matchStringToLaneletType("interstate"), LaneletType::interstate);
    EXPECT_EQ(lanelet_operations::matchStringToLaneletType("urban"), LaneletType::urban);
    EXPECT_EQ(lanelet_operations::matchStringToLaneletType("crosswalk"), LaneletType::crosswalk);
    EXPECT_EQ(lanelet_operations::matchStringToLaneletType("busStop"), LaneletType::busStop);
    EXPECT_EQ(lanelet_operations::matchStringToLaneletType("country"), LaneletType::country);
    EXPECT_EQ(lanelet_operations::matchStringToLaneletType("highway"), LaneletType::highway);
    EXPECT_EQ(lanelet_operations::matchStringToLaneletType("driveWay"), LaneletType::driveWay);
    EXPECT_EQ(lanelet_operations::matchStringToLaneletType("mainCarriageWay"), LaneletType::mainCarriageWay);
    EXPECT_EQ(lanelet_operations::matchStringToLaneletType("accessRamp"), LaneletType::accessRamp);
    EXPECT_EQ(lanelet_operations::matchStringToLaneletType("exitRamp"), LaneletType::exitRamp);
    EXPECT_EQ(lanelet_operations::matchStringToLaneletType("shoulder"), LaneletType::shoulder);
    EXPECT_EQ(lanelet_operations::matchStringToLaneletType("bicycleLane"), LaneletType::bicycleLane);
    EXPECT_EQ(lanelet_operations::matchStringToLaneletType("sidewalk"), LaneletType::sidewalk);
    EXPECT_EQ(lanelet_operations::matchStringToLaneletType("busLane"), LaneletType::busLane);
    EXPECT_THROW(lanelet_operations::matchStringToLaneletType("test"), std::logic_error);
}

TEST_F(LaneletOperationsTest, MatchStringToLineMarking) {
    EXPECT_EQ(lanelet_operations::matchStringToLineMarking("solid"), LineMarking::solid);
    EXPECT_EQ(lanelet_operations::matchStringToLineMarking("dashed"), LineMarking::dashed);
    EXPECT_EQ(lanelet_operations::matchStringToLineMarking("broad_solid"), LineMarking::broad_solid);
    EXPECT_EQ(lanelet_operations::matchStringToLineMarking("broad_dashed"), LineMarking::broad_dashed);
    EXPECT_EQ(lanelet_operations::matchStringToLineMarking("no_marking"), LineMarking::no_marking);
    EXPECT_EQ(lanelet_operations::matchStringToLineMarking("test"), LineMarking::unknown);
}

TEST_F(LaneletOperationsTest, ComputeLaneFromTwoPoints) {
    std::string pathToTestFileOne{TestUtils::getTestScenarioDirectory() + "/USA_Lanker-1/USA_Lanker-1_1_T-1.pb"};
    const auto &[obstaclesScenario, roadNetworkScenario, timeStepSize, planningProblems] =
        InputUtils::getDataFromCommonRoad(pathToTestFileOne);
    size_t globalID{123456789};
    auto globalIdRef{std::make_shared<size_t>(globalID)};
    roadNetworkScenario->setIdCounterRef(globalIdRef);
    auto lane{lane_operations::computeLaneFromTwoPoints({28.0, 3.75}, {-15.5, -2.5}, roadNetworkScenario)};
    EXPECT_EQ(lane->getContainedLaneletIDs().size(), 4);
    EXPECT_EQ(lane->getContainedLanelets().at(0)->getId(), 3524);
    EXPECT_EQ(lane->getContainedLanelets().back()->getId(), 3536);

    lane = {lane_operations::computeLaneFromTwoPoints({41.0, 2.0}, {-15.5, -2.5}, roadNetworkScenario)};
    EXPECT_EQ(lane->getContainedLaneletIDs().size(), 5);
    EXPECT_EQ(lane->getContainedLanelets().at(0)->getId(), 3499);
    EXPECT_EQ(lane->getContainedLanelets().back()->getId(), 3536);

    EXPECT_EQ(lane_operations::computeLaneFromTwoPoints({56.0, 2.0}, {-15.5, -2.5}, roadNetworkScenario), nullptr);
    EXPECT_EQ(lane_operations::computeLaneFromTwoPoints({28.0, 3.75}, {40.5, 10.5}, roadNetworkScenario), nullptr);
}

TEST_F(LaneletOperationsTest, CreateInterstateLanes) {
    std::string pathToTestFileOne{TestUtils::getTestScenarioDirectory() +
                                  "/predicates/DEU_TestOvertakingExitRamp-1/DEU_TestOvertakingExitRamp-1_1_T-1.pb"};
    const auto &[obstaclesScenarioOne, roadNetworkScenarioOne, timeStepSizeOne, planningProblemsOne] =
        InputUtils::getDataFromCommonRoad(pathToTestFileOne);
    size_t globalID{123456789};
    auto globalIdRef{std::make_shared<size_t>(globalID)};
    roadNetworkScenarioOne->setIdCounterRef(globalIdRef);
    auto lanes{lane_operations::createLanesBySingleLanelets({roadNetworkScenarioOne->findLaneletById(3)},
                                                            roadNetworkScenarioOne, 250, 250, 2, {})};
    EXPECT_EQ(lanes.size(), 1);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().size(), 10);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().front()->getId(), 11);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().back()->getId(), 9);

    lanes = lane_operations::createLanesBySingleLanelets({roadNetworkScenarioOne->findLaneletById(11)},
                                                         roadNetworkScenarioOne, 250, 250, 2, {});
    EXPECT_EQ(lanes.size(), 2);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().size(), 10);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().front()->getId(), 11);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().back()->getId(), 20);
    EXPECT_EQ(lanes.at(1)->getContainedLanelets().size(), 10);
    EXPECT_EQ(lanes.at(1)->getContainedLanelets().front()->getId(), 11);
    EXPECT_EQ(lanes.at(1)->getContainedLanelets().back()->getId(), 9);

    std::string pathToTestFileTwo{TestUtils::getTestScenarioDirectory() +
                                  "/predicates/DEU_TestSafeDistance-1/DEU_TestSafeDistance-1_1_T-1.pb"};
    const auto &[obstaclesScenarioTwo, roadNetworkScenarioTwo, timeStepSizeTwo, planningProblemsTwo] =
        InputUtils::getDataFromCommonRoad(pathToTestFileTwo);
    roadNetworkScenarioTwo->setIdCounterRef(globalIdRef);
    lanes = lane_operations::createLanesBySingleLanelets({roadNetworkScenarioTwo->findLaneletById(22)},
                                                         roadNetworkScenarioTwo, 250, 250, 2, {});
    EXPECT_EQ(lanes.size(), 1);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().size(), 10);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().front()->getId(), 21);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().back()->getId(), 30);

    std::string pathToTestFileThree{TestUtils::getTestScenarioDirectory() + "/DEU_Muc-2/DEU_Muc-2_1_T-1.pb"};
    const auto &[obstaclesScenarioThree, roadNetworkScenarioThree, timeStepSizeThree, planningProblemsThree] =
        InputUtils::getDataFromCommonRoad(pathToTestFileThree);
    roadNetworkScenarioThree->setIdCounterRef(globalIdRef);
    lanes = lane_operations::createLanesBySingleLanelets({roadNetworkScenarioThree->findLaneletById(34782)},
                                                         roadNetworkScenarioThree, 250, 250, 2, {});
    EXPECT_EQ(lanes.size(), 1);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().size(), 1);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().front()->getId(), 34782);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().back()->getId(), 34782);

    std::string pathToTestFileFour{TestUtils::getTestScenarioDirectory() +
                                   "/predicates/DEU_TestConsiderEnteringVehiclesForLaneChange-1/"
                                   "DEU_TestConsiderEnteringVehiclesForLaneChange-1_1_T-1.pb"};
    const auto &[obstaclesScenarioFour, roadNetworkScenarioFour, timeStepSizeFour, planningProblemsFour] =
        InputUtils::getDataFromCommonRoad(pathToTestFileFour);
    roadNetworkScenarioFour->setIdCounterRef(globalIdRef);
    lanes = lane_operations::createLanesBySingleLanelets({roadNetworkScenarioFour->findLaneletById(3)},
                                                         roadNetworkScenarioFour, 250, 250, 2, {});
    EXPECT_EQ(lanes.size(), 1);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().size(), 10);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().front()->getId(), 1);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().back()->getId(), 20);
    lanes = lane_operations::createLanesBySingleLanelets({roadNetworkScenarioFour->findLaneletById(20)},
                                                         roadNetworkScenarioFour, 250, 250, 2, {});
    EXPECT_EQ(lanes.size(), 2);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().size(), 10);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().front()->getId(), 1);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().back()->getId(), 20);
    EXPECT_EQ(lanes.at(1)->getContainedLanelets().size(), 10);
    EXPECT_EQ(lanes.at(1)->getContainedLanelets().front()->getId(), 11);
    EXPECT_EQ(lanes.at(1)->getContainedLanelets().back()->getId(), 20);
}

TEST_F(LaneletOperationsTest, CreateLanesIndependentOfEarlierRequests) {
    // the lanes of a lanelet at a position must not depend on the lanes requested before (e.g., at other positions):
    // the same requests in forward and in reverse order on two fresh road networks yield the same lanes
    for (const auto *scenario : {"/predicates/DEU_TestOvertakingExitRamp-1/DEU_TestOvertakingExitRamp-1_1_T-1.pb",
                                 "/predicates/ZAM_Test-2/ZAM_Test-2_1_T-1.pb", "/DEU_Muc-2/DEU_Muc-2_1_T-1.pb"}) {
        SCOPED_TRACE(scenario);
        const std::string path{TestUtils::getTestScenarioDirectory() + scenario};
        const auto &[obstaclesForward, roadNetworkForward, timeStepSizeForward, planningProblemsForward] =
            InputUtils::getDataFromCommonRoad(path);
        const auto &[obstaclesReverse, roadNetworkReverse, timeStepSizeReverse, planningProblemsReverse] =
            InputUtils::getDataFromCommonRoad(path);
        roadNetworkForward->setIdCounterRef(std::make_shared<size_t>(123456789));
        roadNetworkReverse->setIdCounterRef(std::make_shared<size_t>(123456789));

        // requests: every lanelet at the start, the middle, and the end of its center line
        std::vector<std::pair<size_t, vertex>> requests;
        for (const auto &lanelet : roadNetworkForward->getLaneletNetwork()) {
            const auto &center{lanelet->getCenterVertices()};
            for (const auto idx : {size_t{0}, center.size() / 2, center.size() - 1})
                requests.emplace_back(lanelet->getId(), center.at(idx));
        }

        const auto lanesOf{
            [](const std::shared_ptr<RoadNetwork> &roadNetwork, const size_t laneletId, const vertex &position) {
                std::vector<std::vector<size_t>> result;
                for (const auto &lane : lane_operations::createLanesBySingleLanelets(
                         {roadNetwork->findLaneletById(laneletId)}, roadNetwork, 50, 50, 2, position)) {
                    std::vector<size_t> ids;
                    for (const auto &let : lane->getContainedLanelets())
                        ids.push_back(let->getId());
                    result.push_back(ids);
                }
                std::sort(result.begin(), result.end());
                return result;
            }};
        std::vector<std::vector<std::vector<size_t>>> forward(requests.size());
        std::vector<std::vector<std::vector<size_t>>> reverse(requests.size());
        for (size_t i{0}; i < requests.size(); ++i)
            forward[i] = lanesOf(roadNetworkForward, requests[i].first, requests[i].second);
        for (size_t i{requests.size()}; i-- > 0;)
            reverse[i] = lanesOf(roadNetworkReverse, requests[i].first, requests[i].second);
        for (size_t i{0}; i < requests.size(); ++i)
            EXPECT_EQ(forward[i], reverse[i]) << "lanelet " << requests[i].first << " at (" << requests[i].second.x
                                              << ", " << requests[i].second.y << ")";
    }
}

TEST_F(LaneletOperationsTest, CreateLanesByLaneletsSingleSimpleIntersection) {
    std::string pathToTestFile{TestUtils::getTestScenarioDirectory() + "/predicates/ZAM_Test-2/ZAM_Test-2_1_T-1.pb"};
    const auto &[obstaclesScenario, roadNetworkScenario, timeStepSize, planningProblemsOne] =
        InputUtils::getDataFromCommonRoad(pathToTestFile);
    size_t globalID{123456789};
    auto globalIdRef{std::make_shared<size_t>(globalID)};
    roadNetworkScenario->setIdCounterRef(globalIdRef);
    auto lanes{lane_operations::createLanesBySingleLanelets({roadNetworkScenario->findLaneletById(10)},
                                                            roadNetworkScenario, 250, 250, 2, {})};
    EXPECT_EQ(lanes.size(), 3);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().size(), 3);
    EXPECT_EQ(lanes.at(1)->getContainedLanelets().size(), 3);
    EXPECT_EQ(lanes.at(2)->getContainedLanelets().size(), 3);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().front()->getId(), 10);
    EXPECT_EQ(lanes.at(1)->getContainedLanelets().front()->getId(), 10);
    EXPECT_EQ(lanes.at(2)->getContainedLanelets().front()->getId(), 10);
    std::set<size_t> endIds{lanes.at(0)->getContainedLanelets().back()->getId(),
                            lanes.at(1)->getContainedLanelets().back()->getId(),
                            lanes.at(2)->getContainedLanelets().back()->getId()};
    std::set<size_t> expEndIds{2, 7, 15};
    EXPECT_EQ(endIds, expEndIds);
    lanes = lane_operations::createLanesBySingleLanelets({roadNetworkScenario->findLaneletById(4)}, roadNetworkScenario,
                                                         250, 250, 2, {});
    EXPECT_EQ(lanes.size(), 1);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().size(), 3);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().front()->getId(), 10);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().back()->getId(), 2);
    lanes = lane_operations::createLanesBySingleLanelets({roadNetworkScenario->findLaneletById(2)}, roadNetworkScenario,
                                                         250, 250, 2, {});
    EXPECT_EQ(lanes.size(), 3);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().size(), 3);
    EXPECT_EQ(lanes.at(1)->getContainedLanelets().size(), 3);
    EXPECT_EQ(lanes.at(2)->getContainedLanelets().size(), 3);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().back()->getId(), 2);
    EXPECT_EQ(lanes.at(1)->getContainedLanelets().back()->getId(), 2);
    EXPECT_EQ(lanes.at(2)->getContainedLanelets().back()->getId(), 2);
    std::set<size_t> startIds{lanes.at(0)->getContainedLanelets().front()->getId(),
                              lanes.at(1)->getContainedLanelets().front()->getId(),
                              lanes.at(2)->getContainedLanelets().front()->getId()};
    std::set<size_t> expStartIds{10, 8, 16};
    EXPECT_EQ(startIds, expStartIds);
}

TEST_F(LaneletOperationsTest, CreateLanesByLaneletsSingleComplexIntersection1) {
    std::string pathToTestFile{TestUtils::getTestScenarioDirectory() + "/USA_Lanker-1/USA_Lanker-1_1_T-1.pb"};
    const auto &[obstaclesScenario, roadNetworkScenario, timeStepSize, planningProblemsOne] =
        InputUtils::getDataFromCommonRoad(pathToTestFile);
    size_t globalID{123456789};
    auto globalIdRef{std::make_shared<size_t>(globalID)};
    roadNetworkScenario->setIdCounterRef(globalIdRef);
    auto lanes{lane_operations::createLanesBySingleLanelets({roadNetworkScenario->findLaneletById(3454)},
                                                            roadNetworkScenario, 250, 250, 2, {})};
    EXPECT_EQ(lanes.size(), 1);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().size(), 7);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().front()->getId(), 3567);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().back()->getId(), 3467);
    lanes = lane_operations::createLanesBySingleLanelets({roadNetworkScenario->findLaneletById(3502)},
                                                         roadNetworkScenario, 250, 250, 2, {});
    EXPECT_EQ(lanes.size(), 2);
    std::set<size_t> expLaneSizes{7};
    std::set<size_t> laneSizes{lanes.at(0)->getContainedLanelets().size(), lanes.at(1)->getContainedLanelets().size()};
    EXPECT_EQ(expLaneSizes, laneSizes);
    auto startIds{std::set<size_t>{lanes.at(0)->getContainedLanelets().front()->getId(),
                                   lanes.at(1)->getContainedLanelets().front()->getId()}};
    auto expStartIds{std::set<size_t>{3502}};
    EXPECT_EQ(startIds, expStartIds);
    auto endIds{std::set<size_t>{lanes.at(0)->getContainedLanelets().back()->getId(),
                                 lanes.at(1)->getContainedLanelets().back()->getId()}};
    auto expEndIds{std::set<size_t>{3470, 3484}};
    EXPECT_EQ(endIds, expEndIds);
    lanes = lane_operations::createLanesBySingleLanelets({roadNetworkScenario->findLaneletById(3638)},
                                                         roadNetworkScenario, 250, 250, 2, {});
    EXPECT_EQ(lanes.size(), 2);
    expLaneSizes = {7, 5};
    laneSizes = {lanes.at(0)->getContainedLanelets().size(), lanes.at(1)->getContainedLanelets().size()};
    EXPECT_EQ(expLaneSizes, laneSizes);
    startIds = {lanes.at(0)->getContainedLanelets().front()->getId(),
                lanes.at(1)->getContainedLanelets().front()->getId()};
    expStartIds = {3499, 3561};
    EXPECT_EQ(startIds, expStartIds);
    endIds = {lanes.at(0)->getContainedLanelets().back()->getId(), lanes.at(1)->getContainedLanelets().back()->getId()};
    expEndIds = {3481};
    EXPECT_EQ(endIds, expEndIds);
    lanes = lane_operations::createLanesBySingleLanelets({roadNetworkScenario->findLaneletById(3530)},
                                                         roadNetworkScenario, 250, 250, 2, {});
    EXPECT_EQ(lanes.size(), 2);
    expLaneSizes = {5, 7};
    laneSizes = {lanes.at(0)->getContainedLanelets().size(), lanes.at(1)->getContainedLanelets().size()};
    EXPECT_EQ(expLaneSizes, laneSizes);
    startIds = {lanes.at(0)->getContainedLanelets().front()->getId(),
                lanes.at(1)->getContainedLanelets().front()->getId()};
    expStartIds = {3499};
    EXPECT_EQ(startIds, expStartIds);
    endIds = {lanes.at(0)->getContainedLanelets().back()->getId(), lanes.at(1)->getContainedLanelets().back()->getId()};
    expEndIds = {3536, 3481};
    EXPECT_EQ(endIds, expEndIds);
    lanes = lane_operations::createLanesBySingleLanelets({roadNetworkScenario->findLaneletById(3671)},
                                                         roadNetworkScenario, 250, 250, 2, {});
    EXPECT_EQ(lanes.size(), 1);
    EXPECT_EQ(lanes.at(0)->getContainedLanelets().size(), 5);
    EXPECT_EQ(3561, lanes.at(0)->getContainedLanelets().front()->getId());
    EXPECT_EQ(3481, lanes.at(0)->getContainedLanelets().back()->getId());
    lanes = lane_operations::createLanesBySingleLanelets(
        {roadNetworkScenario->findLaneletById(3664), roadNetworkScenario->findLaneletById(3492),
         roadNetworkScenario->findLaneletById(3680), roadNetworkScenario->findLaneletById(3678),
         roadNetworkScenario->findLaneletById(3495), roadNetworkScenario->findLaneletById(3676)},
        roadNetworkScenario, 250, 250, 2, {});
    EXPECT_EQ(lanes.size(), 4);
}

TEST_F(LaneletOperationsTest, CreateLanesByLaneletsSingleComplexIntersection2) {
    std::string pathToTestFile{TestUtils::getTestScenarioDirectory() + "/USA_Peach-4/USA_Peach-4_1_T-1.pb"};
    const auto &[obstaclesScenario, roadNetworkScenario, timeStepSize, planningProblemsOne] =
        InputUtils::getDataFromCommonRoad(pathToTestFile);
    size_t globalID{123456789};
    auto globalIdRef{std::make_shared<size_t>(globalID)};
    roadNetworkScenario->setIdCounterRef(globalIdRef);
    auto lanes{lane_operations::createLanesBySingleLanelets({roadNetworkScenario->findLaneletById(43205)},
                                                            roadNetworkScenario, 250, 250, 2, {})};
    EXPECT_EQ(lanes.size(), 2);
}

TEST_F(LaneletOperationsTest, CreateLanesByLaneletsSeveralComplexIntersections) {
    std::string pathToTestFile{TestUtils::getTestScenarioDirectory() + "/DEU_Guetersloh-25/DEU_Guetersloh-25_4_T-1.pb"};
    const auto &[obstaclesScenario, roadNetworkScenario, timeStepSize, planningProblemsOne] =
        InputUtils::getDataFromCommonRoad(pathToTestFile);
    size_t globalID{123456789};
    auto globalIdRef{std::make_shared<size_t>(globalID)};
    roadNetworkScenario->setIdCounterRef(globalIdRef);
    auto lanes{lane_operations::createLanesBySingleLanelets({roadNetworkScenario->findLaneletById(82817)},
                                                            roadNetworkScenario, 250, 250, 2, {})};
    EXPECT_EQ(lanes.size(), 3);
    std::set<size_t> expLaneSizes{5, 7};
    std::set<size_t> laneSizes{lanes.at(0)->getContainedLanelets().size(), lanes.at(1)->getContainedLanelets().size(),
                               lanes.at(2)->getContainedLanelets().size()};
    EXPECT_EQ(expLaneSizes, laneSizes);
    auto startIds{std::set<size_t>{lanes.at(0)->getContainedLanelets().front()->getId(),
                                   lanes.at(1)->getContainedLanelets().front()->getId(),
                                   lanes.at(2)->getContainedLanelets().front()->getId()}};
    auto expStartIds{std::set<size_t>{77695}};
    EXPECT_EQ(startIds, expStartIds);
    auto endIds{std::set<size_t>{lanes.at(0)->getContainedLanelets().back()->getId(),
                                 lanes.at(1)->getContainedLanelets().back()->getId(),
                                 lanes.at(2)->getContainedLanelets().back()->getId()}};
    auto expEndIds{std::set<size_t>{77071, 77236, 77301}};
    EXPECT_EQ(endIds, expEndIds);
    lanes = lane_operations::createLanesBySingleLanelets({roadNetworkScenario->findLaneletById(77065)},
                                                         roadNetworkScenario, 250, 250, 2, {});
    EXPECT_EQ(lanes.size(), 6);
    expLaneSizes = {5, 7};
    laneSizes = {lanes.at(0)->getContainedLanelets().size(), lanes.at(1)->getContainedLanelets().size(),
                 lanes.at(2)->getContainedLanelets().size(), lanes.at(3)->getContainedLanelets().size(),
                 lanes.at(4)->getContainedLanelets().size(), lanes.at(5)->getContainedLanelets().size()};
    EXPECT_EQ(expLaneSizes, laneSizes);
    startIds = {
        lanes.at(0)->getContainedLanelets().front()->getId(), lanes.at(1)->getContainedLanelets().front()->getId(),
        lanes.at(2)->getContainedLanelets().front()->getId(), lanes.at(3)->getContainedLanelets().front()->getId(),
        lanes.at(4)->getContainedLanelets().front()->getId(), lanes.at(5)->getContainedLanelets().front()->getId()};
    expStartIds = {77062, 77695};
    EXPECT_EQ(startIds, expStartIds);
    endIds = {lanes.at(0)->getContainedLanelets().back()->getId(), lanes.at(1)->getContainedLanelets().back()->getId(),
              lanes.at(2)->getContainedLanelets().back()->getId(), lanes.at(3)->getContainedLanelets().back()->getId(),
              lanes.at(4)->getContainedLanelets().back()->getId(), lanes.at(5)->getContainedLanelets().back()->getId()};
    expEndIds = {77071, 77236, 77301};
    EXPECT_EQ(endIds, expEndIds);
}

TEST_F(LaneletOperationsTest, LaneletsRightOfLanelet) {
    EXPECT_EQ(lanelet_operations::laneletsRightOfLanelet(laneletOne, true).size(), 1);
    EXPECT_EQ(lanelet_operations::laneletsRightOfLanelet(laneletTwo, true).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsRightOfLanelet(laneletThree, true).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsRightOfLanelet(laneletFour, true).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsRightOfLanelet(laneletFive, true).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsRightOfLanelet(laneletSix, true).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsRightOfLanelet(laneletSeven, true).size(), 0);

    EXPECT_EQ(lanelet_operations::laneletsRightOfLanelet(laneletOne, false).size(), 1);
    EXPECT_EQ(lanelet_operations::laneletsRightOfLanelet(laneletTwo, false).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsRightOfLanelet(laneletThree, false).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsRightOfLanelet(laneletFour, false).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsRightOfLanelet(laneletFive, false).size(), 2);
    EXPECT_EQ(lanelet_operations::laneletsRightOfLanelet(laneletSix, false).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsRightOfLanelet(laneletSeven, false).size(), 0);
}

TEST_F(LaneletOperationsTest, LaneletsLeftOfLanelet) {
    EXPECT_EQ(lanelet_operations::laneletsLeftOfLanelet(laneletOne, true).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsLeftOfLanelet(laneletTwo, true).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsLeftOfLanelet(laneletThree, true).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsLeftOfLanelet(laneletFour, true).size(), 1);
    EXPECT_EQ(lanelet_operations::laneletsLeftOfLanelet(laneletFive, true).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsLeftOfLanelet(laneletSix, true).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsLeftOfLanelet(laneletSeven, true).size(), 0);

    EXPECT_EQ(lanelet_operations::laneletsLeftOfLanelet(laneletOne, false).size(), 1);
    EXPECT_EQ(lanelet_operations::laneletsLeftOfLanelet(laneletTwo, false).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsLeftOfLanelet(laneletThree, false).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsLeftOfLanelet(laneletFour, false).size(), 2);
    EXPECT_EQ(lanelet_operations::laneletsLeftOfLanelet(laneletFive, false).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsLeftOfLanelet(laneletSix, false).size(), 0);
    EXPECT_EQ(lanelet_operations::laneletsLeftOfLanelet(laneletSeven, false).size(), 0);
}

TEST_F(LaneletOperationsTest, AdjacentLanelets) {
    EXPECT_EQ(lanelet_operations::adjacentLanelets(laneletOne, true).size(), 2);
    EXPECT_EQ(lanelet_operations::adjacentLanelets(laneletTwo, true).size(), 1);
    EXPECT_EQ(lanelet_operations::adjacentLanelets(laneletThree, true).size(), 1);
    EXPECT_EQ(lanelet_operations::adjacentLanelets(laneletFour, true).size(), 2);
    EXPECT_EQ(lanelet_operations::adjacentLanelets(laneletFive, true).size(), 1);
    EXPECT_EQ(lanelet_operations::adjacentLanelets(laneletSix, true).size(), 1);
    EXPECT_EQ(lanelet_operations::adjacentLanelets(laneletSeven, true).size(), 1);

    EXPECT_EQ(lanelet_operations::adjacentLanelets(laneletOne, false).size(), 3);
    EXPECT_EQ(lanelet_operations::adjacentLanelets(laneletTwo, false).size(), 1);
    EXPECT_EQ(lanelet_operations::adjacentLanelets(laneletThree, false).size(), 1);
    EXPECT_EQ(lanelet_operations::adjacentLanelets(laneletFour, false).size(), 3);
    EXPECT_EQ(lanelet_operations::adjacentLanelets(laneletFive, false).size(), 3);
    EXPECT_EQ(lanelet_operations::adjacentLanelets(laneletSix, false).size(), 1);
    EXPECT_EQ(lanelet_operations::adjacentLanelets(laneletSeven, false).size(), 1);
}

TEST_F(LaneletOperationsTest, AdjacentLanes) {
    EXPECT_TRUE(lanelet_operations::areLaneletsInDirectlyAdjacentLanes(laneOne, laneTwo, {laneletOne, laneletFour}));
    EXPECT_FALSE(lanelet_operations::areLaneletsInDirectlyAdjacentLanes(laneOne, laneTwo, {laneletOne}));
    EXPECT_FALSE(lanelet_operations::areLaneletsInDirectlyAdjacentLanes(laneOne, laneTwo, {laneletOne, laneletSix}));
    EXPECT_FALSE(
        lanelet_operations::areLaneletsInDirectlyAdjacentLanes(laneTwo, laneThree, {laneletFive, laneletFour}));
    EXPECT_TRUE(lanelet_operations::areLaneletsInDirectlyAdjacentLanes(laneThree, laneOne, {laneletFive, laneletOne}));
    EXPECT_FALSE(
        lanelet_operations::areLaneletsInDirectlyAdjacentLanes(laneThree, laneOne, {laneletFive, laneletSeven}));
}

TEST_F(LaneletOperationsTest, RoadWidth) {
    EXPECT_EQ(lanelet_operations::roadWidth(laneletOne, 10, 1.5), 9);
    EXPECT_EQ(lanelet_operations::roadWidth(laneletTwo, 70, 1.5), 3);
    EXPECT_EQ(lanelet_operations::roadWidth(laneletThree, -40, 1.5), 3);
    EXPECT_EQ(lanelet_operations::roadWidth(laneletFour, 70, -1.5), 9);
    EXPECT_EQ(lanelet_operations::roadWidth(laneletFive, 70, 4.5), 9);
    EXPECT_EQ(lanelet_operations::roadWidth(laneletSix, 70, 1.5), 3);
    EXPECT_NEAR(lanelet_operations::roadWidth(laneletSeven, -10, 4), 4.99998, 0.0005);
}

TEST_F(LaneletOperationsTest, bicycleLaneNextToRoad) {
    EXPECT_FALSE(lanelet_operations::bicycleLaneNextToRoad(laneletSix));

    laneletFive->setLaneletTypes({LaneletType::urban});
    laneletOne->setLaneletTypes({LaneletType::bicycleLane});
    laneletFour->setLaneletTypes({LaneletType::bicycleLane});
    EXPECT_FALSE(lanelet_operations::bicycleLaneNextToRoad(laneletFive));
    EXPECT_TRUE(lanelet_operations::bicycleLaneNextToRoad(laneletOne));
    EXPECT_TRUE(lanelet_operations::bicycleLaneNextToRoad(laneletFour));

    laneletFive->setLaneletTypes({LaneletType::bicycleLane});
    laneletOne->setLaneletTypes({LaneletType::bicycleLane});
    laneletFour->setLaneletTypes({LaneletType::urban});
    EXPECT_TRUE(lanelet_operations::bicycleLaneNextToRoad(laneletFive));
    EXPECT_TRUE(lanelet_operations::bicycleLaneNextToRoad(laneletOne));
    EXPECT_FALSE(lanelet_operations::bicycleLaneNextToRoad(laneletFour));

    laneletFive->setLaneletTypes({LaneletType::bicycleLane});
    laneletOne->setLaneletTypes({LaneletType::bicycleLane});
    laneletFour->setLaneletTypes({LaneletType::bicycleLane});
    EXPECT_FALSE(lanelet_operations::bicycleLaneNextToRoad(laneletFive));
    EXPECT_FALSE(lanelet_operations::bicycleLaneNextToRoad(laneletOne));
    EXPECT_FALSE(lanelet_operations::bicycleLaneNextToRoad(laneletFour));

    laneletFive->setLaneletTypes({LaneletType::bicycleLane});
    laneletOne->setLaneletTypes({LaneletType::bicycleLane});
    laneletFour->setLaneletTypes({LaneletType::sidewalk});
    EXPECT_FALSE(lanelet_operations::bicycleLaneNextToRoad(laneletFive));
    EXPECT_FALSE(lanelet_operations::bicycleLaneNextToRoad(laneletOne));
    EXPECT_FALSE(lanelet_operations::bicycleLaneNextToRoad(laneletFour));
}
