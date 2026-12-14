#pragma once

#include "commonroad_cpp/roadNetwork/intersection/outgoing_group.h"
#include "lanelet/lanelet_graph.h"
#include <boost/container_hash/hash.hpp>
#include <cstddef>
#include <memory>
#include <set>
#include <string>
#include <tsl/robin_map.h>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <commonroad_cpp/auxiliaryDefs/types_and_definitions.h>
#include <commonroad_cpp/geometry/types.h>

#include <commonroad_cpp/roadNetwork/types.h>

struct TrafficLightCycleElement;
using value = std::pair<box, unsigned>;

class Lanelet;
class Lane;
class IncomingGroup;
class TrafficLight;
class TrafficSign;
class Intersection;

/**
 * Class representing a road network.
 */
class RoadNetwork {
  public:
    /**
     * Constructor for RoadNetwork. Takes a lanelet network and automatically generates lanes out of them.
     * Additionally, creates and Rtree from the lanelets for faster access of lanelets and faster
     * occupancy computations of obstacles.
     *
     * @param network List of pointers to lanelets.
     * @param cou Country where road network is located.
     * @param signs List of traffic signs.
     * @param lights List of traffic lights.
     * @param inters List of intersections.
     */
    explicit RoadNetwork(
        const std::vector<std::shared_ptr<Lanelet>> &network,
        SupportedTrafficSignCountry cou = SupportedTrafficSignCountry::ZAMUNDA,
        std::vector<std::shared_ptr<TrafficSign>> signs = std::vector<std::shared_ptr<TrafficSign>>{},
        std::vector<std::shared_ptr<TrafficLight>> lights = std::vector<std::shared_ptr<TrafficLight>>{},
        std::vector<std::shared_ptr<Intersection>> inters = std::vector<std::shared_ptr<Intersection>>{});

    /**
     * Move assignment of road network.
     */
    RoadNetwork(RoadNetwork &&) noexcept;

    /*
     * Destructor of road network.
     */
    ~RoadNetwork();

    /**
     * Move constructor of road network.
     *
     * @return Road network.
     */
    RoadNetwork &operator=(RoadNetwork &&) noexcept;

    /**
     * Copy constructor of road network.
     */
    RoadNetwork(const RoadNetwork &) = delete;

    /**
     * Copy assignment of road network.
     *
     * @return Road network.
     */
    RoadNetwork &operator=(const RoadNetwork &) = delete;

    /**
     * Getter for lanelet network.
     *
     * @return list of pointers to lanelets
     */
    [[nodiscard]] const std::vector<std::shared_ptr<Lanelet>> &getLaneletNetwork() const;

    /**
     * Getter for traffic signs.
     *
     * @return list of traffic signs
     */
    [[nodiscard]] const std::vector<std::shared_ptr<TrafficSign>> &getTrafficSigns() const;

    /**
     * Getter for traffic lights.
     *
     * @return list of traffic lights
     */
    [[nodiscard]] const std::vector<std::shared_ptr<TrafficLight>> &getTrafficLights() const;

    /**
     * Getter for lanes.
     *
     * @return list of pointers to lanes
     */
    [[nodiscard]] std::vector<std::shared_ptr<Lane>> getLanes() const;

    /**
     * Getter for intersections.
     *
     * @return list of pointers to intersections.
     */
    [[nodiscard]] const std::vector<std::shared_ptr<Intersection>> &getIntersections() const;

    /**
     * Getter for intersection via ID.
     *
     * @param intersectionID ID of intersection
     * @return list of pointers to intersections.
     */
    [[nodiscard]] const std::shared_ptr<Intersection> &getIntersectionByID(size_t intersectionID) const;

    /**
     * Getter for country.
     *
     * @return Country where road network is located.
     */
    [[nodiscard]] SupportedTrafficSignCountry getCountry() const;

    /**
     * Given a polygon shape, finds the list of lanelets within the road network which intersect with the shape.
     *
     * @param polygonShape boost polygon
     * @return list of lanelet pointers
     */
    std::vector<std::shared_ptr<Lanelet>> findOccupiedLaneletsByShape(const multi_polygon_type &polygonShape);

    /**
     * Given a position, finds the list of lanelets within the road network which contain the point.
     *
     * @param xPos x-coordinate of point
     * @param yPos y-coordinate of point
     * @return list of lanelet pointers
     */
    std::vector<std::shared_ptr<Lanelet>> findLaneletsByPosition(double xPos, double yPos);

    /**
     * Returns the lanelet which corresponds to a given lanelet ID.
     *
     * @param laneletID lanelet ID
     * @return pointer to lanelet
     */
    std::shared_ptr<Lanelet> findLaneletById(size_t laneletID);

    /**
     * Returns the traffic light which corresponds to a given traffic light ID.
     *
     * @param lightID traffic light ID
     * @return pointer to lanelet
     */
    std::shared_ptr<TrafficLight> findTrafficLightById(size_t lightID);

    /**
     * Matches a string to country enum.
     *
     * @param name Name of country.
     * @return Country enum.
     */
    static SupportedTrafficSignCountry matchStringToCountry(const std::string &name);

    /**
     * Extracts traffic sign ID string from type object
     *
     * @param type Traffic sign type
     * @return Traffic sign ID string.
     */
    std::string extractTrafficSignIDForCountry(TrafficSignTypes type) const;

    /**
     * Adds lanes to road network. It it is checked whether lane already exists.
     *
     * @param newLanes Pointers to lanes which should be added.
     * @param initialLanelet Lanelet based on which the lanes were created.
     * @return List of lanes which were added or already existed.
     */
    std::vector<std::shared_ptr<Lane>> addLanes(const std::vector<std::shared_ptr<Lane>> &newLanes,
                                                size_t initialLanelet);

    /**
     * Searches for existing lanes which were created based on lanelet with provided ID.
     *
     * @param laneletID Lanelet ID to search for.
     * @return Pointers to existing lanes.
     */
    std::vector<std::shared_ptr<Lane>> findLanesByBaseLanelet(size_t laneletID);

    /**
     * Searches for existing lanes which contain lanelet with provided ID.
     *
     * @param laneletID Lanelet ID to search for.
     * @return Pointers to existing lanes.
     */
    std::vector<std::shared_ptr<Lane>> findLanesByContainedLanelet(size_t laneletID);

    /**
     * Searches for the existing lane which consists of exactly the lanelets with the provided IDs.
     *
     * @param laneletIDs IDs of the contained lanelets.
     * @return Pointer to the existing lane or nullptr if no such lane exists.
     */
    [[nodiscard]] std::shared_ptr<Lane> findLaneByContainedLanelets(const lanelet_id_set &laneletIDs) const;

    /**
     * Setter for idCounterRef.
     *
     * @param idCounter Pointer to ID counter of world object
     */
    void setIdCounterRef(const std::shared_ptr<size_t> &idCounter);

    /**
     * Getter for idCounterRef.
     *
     * @return Pointer to ID counter of world object
     */
    std::shared_ptr<size_t> getIdCounterRef() const;

    /**
     * Finds incoming object to which lanelet belongs. Returns empty pointer if lanelet is part of incoming.
     *
     * @param lanelet Lanelet of interest.
     * @return Incoming object
     */
    std::shared_ptr<IncomingGroup> findIncomingGroupByLanelet(const std::shared_ptr<Lanelet> &lanelet) const;

    /**
     * Finds incoming object to which outgoingGroup belongs. Returns empty pointer if outgoingGroup is part of incoming.
     *
     * @param outgoingGroup outgoingGroup of interest.
     * @return IncomingGroup object
     */
    std::shared_ptr<IncomingGroup>
    findIncomingGroupByOutgoingGroup(const std::shared_ptr<OutgoingGroup> &outgoingGroup) const;

    /**
     * Finds outgoingGroup to which lanelet belongs. Returns empty pointer if lanelet is part of outgoingGroup.
     *
     * @param lanelet Lanelet of interest.
     * @return OutgoingGroup object
     */
    std::shared_ptr<OutgoingGroup> findOutgoingGroupByLanelet(const std::shared_ptr<Lanelet> &lanelet) const;

    /**
     * Returns intersections whose member lanelets contain the given lanelet ID.
     * The result is built lazily on first call and cached for subsequent calls.
     * Requires self (shared_ptr to this RoadNetwork) to trigger getMemberLanelets().
     *
     * @param laneletId Lanelet ID to look up.
     * @param self Shared pointer to this RoadNetwork instance.
     * @return Reference to the (possibly empty) list of matching intersections.
     */
    [[nodiscard]] const std::vector<std::shared_ptr<Intersection>> &
    findIntersectionsByLaneletId(size_t laneletId, const std::shared_ptr<RoadNetwork> &self) const;

    /**
     * Getter for topological map of road network.
     *
     * @return Lanelet graph.
     */
    const std::shared_ptr<LaneletGraph> &getTopologicalMap() const;

  private:
    std::vector<std::shared_ptr<Lanelet>> laneletNetwork;     //**< set of lanelets contained in road network */
    SupportedTrafficSignCountry country;                      //**< country where road network is located */
    std::vector<std::shared_ptr<TrafficSign>> trafficSigns;   //**< set of traffic signs contained in road network */
    std::vector<std::shared_ptr<TrafficLight>> trafficLights; //**< set of traffic lights contained in road network */
    std::vector<std::shared_ptr<Intersection>> intersections; //**< set of intersections contained in road network */
    mutable std::shared_ptr<LaneletGraph> topologicalMap;

    std::unordered_map<lanelet_id_set, std::pair<lanelet_id_set, std::shared_ptr<Lane>>, boost::hash<lanelet_id_set>>
        lanes;
    //**< map of lanes contained in road network with the following structure: contained lanelet IDs, <base lanelets
    // used for creation of lane, lane object> */
    const std::unordered_map<TrafficSignTypes, std::string> *trafficSignIDLookupTable; //**< mapping of traffic signs*/
    std::shared_ptr<size_t> idCounterRef; //**< Pointer to ID counter of world object */

    //**< Lazily populated O(1) ID lookup indices. mutable so they can be filled in const methods. */
    mutable tsl::robin_map<size_t, std::shared_ptr<Lanelet>> laneletByIdIndex_;
    mutable tsl::robin_map<size_t, std::shared_ptr<Intersection>> intersectionByIdIndex_;
    mutable tsl::robin_map<size_t, std::shared_ptr<Lane>> laneByIdIndex_;
    mutable tsl::robin_map<size_t, std::shared_ptr<TrafficLight>> trafficLightByIdIndex_;

    //**< Lane reverse indices populated eagerly in addLanes(). */
    mutable tsl::robin_map<size_t, std::vector<std::shared_ptr<Lane>>> lanesByContainedLaneletIndex_;
    mutable tsl::robin_map<size_t, std::vector<std::shared_ptr<Lane>>> lanesByBaseLaneletIndex_;

    //**< Incoming/outgoing group reverse indices populated lazily on first query. */
    mutable tsl::robin_map<size_t, std::shared_ptr<IncomingGroup>> incomingByLaneletIndex_;
    mutable tsl::robin_map<size_t, std::shared_ptr<OutgoingGroup>> outgoingByLaneletIndex_;
    mutable tsl::robin_map<size_t, std::shared_ptr<IncomingGroup>> incomingByOutgoingGroupIndex_;

    //**< Lanelet-to-intersection index populated lazily on first query. */
    mutable tsl::robin_map<size_t, std::vector<std::shared_ptr<Intersection>>> intersectionsByLaneletIdIndex_;
    mutable bool intersectionsByLaneletIdBuilt_ = false;

    //**< Struct for private fields including R-Tree */
    struct impl;
    std::unique_ptr<impl> pImpl;
};

// Required for lanes unordered_map in RoadNetwork class (unordered_set used as key).
// IMPORTANT: must use a commutative combiner because unordered_set iteration order
// is implementation-defined; two equal sets must hash to the same value.
// We hash each element with an avalanche mix, then XOR the results together: XOR is
// commutative and associative, ensuring the same set always produces the same hash.
namespace std {
template <typename V, typename H, typename P, typename A>
std::size_t hash_value(std::unordered_set<V, H, P, A> const &val) {
    H hasher;
    std::size_t result = 0;
    for (auto const &elem : val) {
        // splitmix64-style avalanche to spread bits before XOR-combining
        std::size_t h = hasher(elem);
        h ^= h >> 33;
        h *= 0xff51afd7ed558ccdULL;
        h ^= h >> 33;
        h *= 0xc4ceb9fe1a85ec53ULL;
        h ^= h >> 33;
        result ^= h;
    }
    return result;
}
} // namespace std
