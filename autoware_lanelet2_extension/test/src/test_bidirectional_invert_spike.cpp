// Copyright 2026 Autoware.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// NOLINTBEGIN(readability-identifier-naming)

// Phase 0 de-risking spike for the "bidirectional driving" migration.
//
// This is a standalone (non-ROS-node) gtest that confirms, outside of any
// Autoware node, that lanelet2's own RoutingGraph -- built with *exactly*
// the TrafficRules construction Autoware actually uses
// (lanelet::traffic_rules::TrafficRulesFactory::create(Locations::Germany,
// Participants::Vehicle), see route_handler.cpp:250 and
// autoware_lanelet2_extension/lib/message_conversion.cpp fromBinMsg()) --
// really does produce inverted-lanelet routing edges and a flipped
// centerline for a lanelet tagged one_way=no. There is no hidden Autoware
// TrafficRules subclass involved anywhere in this repo (verified by grep,
// see bidirectional_plan/02-phase0-spike.md step 1) so this is testing the
// exact mechanism RouteHandler relies on.

#include "autoware_lanelet2_extension/projection/mgrs_projector.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_io/Io.h>
#include <lanelet2_routing/Route.h>
#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_traffic_rules/TrafficRulesFactory.h>

#include <gtest/gtest.h>

#include <memory>
#include <string>

namespace
{
std::string test_map_path()
{
  const std::string package_share =
    ament_index_cpp::get_package_share_directory("autoware_lanelet2_extension");
  return package_share + "/test_map/straight_bidirectional.osm";
}
}  // namespace

class BidirectionalInvertSpikeTest : public ::testing::Test
{
public:
  void SetUp() override
  {
    lanelet::projection::MGRSProjector projector;
    lanelet::ErrorMessages errors;
    map_ = lanelet::load(test_map_path(), "autoware_osm_handler", projector, &errors);
    ASSERT_TRUE(errors.empty()) << "map load errors: " << (errors.empty() ? "" : errors.front());
    ASSERT_NE(map_, nullptr);

    // Mirror route_handler.cpp:250 / message_conversion.cpp fromBinMsg()
    // *exactly* -- same factory call, same Locations/Participants.
    traffic_rules_ = lanelet::traffic_rules::TrafficRulesFactory::create(
      lanelet::Locations::Germany, lanelet::Participants::Vehicle);
    ASSERT_NE(traffic_rules_, nullptr);

    routing_graph_ = lanelet::routing::RoutingGraph::build(*map_, *traffic_rules_);
    ASSERT_NE(routing_graph_, nullptr);
  }

  lanelet::ConstLanelet lanelet_by_id(lanelet::Id id) const
  {
    return static_cast<lanelet::ConstLanelet>(map_->laneletLayer.get(id));
  }

  lanelet::LaneletMapPtr map_;
  lanelet::traffic_rules::TrafficRulesUPtr traffic_rules_;
  lanelet::routing::RoutingGraphPtr routing_graph_;
};

// Sanity check: the tag actually made it into the loaded map, and lanelet2's
// stock TrafficRules (no Autoware override anywhere in the codebase --
// re-verified via grep in this same spike) reads it as "not one way".
TEST_F(BidirectionalInvertSpikeTest, OneWayTagIsReadAsBidirectional)
{
  const auto ll1002 = lanelet_by_id(1002);
  EXPECT_EQ(ll1002.attribute("one_way").value(), "no");
  EXPECT_FALSE(traffic_rules_->isOneWay(ll1002));
}

// Forward-view routing: 1001 -> 1002 -> 1003, no previous before 1001, no
// following after 1003 (straight open-ended sequence).
TEST_F(BidirectionalInvertSpikeTest, ForwardRoutingGraphTraversal)
{
  const auto ll1001 = lanelet_by_id(1001);
  const auto ll1002 = lanelet_by_id(1002);
  const auto ll1003 = lanelet_by_id(1003);

  const auto following_1001 = routing_graph_->following(ll1001);
  ASSERT_EQ(following_1001.size(), 1U);
  EXPECT_EQ(following_1001.front().id(), ll1002.id());

  const auto previous_1002 = routing_graph_->previous(ll1002);
  ASSERT_EQ(previous_1002.size(), 1U);
  EXPECT_EQ(previous_1002.front().id(), ll1001.id());

  const auto following_1002 = routing_graph_->following(ll1002);
  ASSERT_EQ(following_1002.size(), 1U);
  EXPECT_EQ(following_1002.front().id(), ll1003.id());

  EXPECT_TRUE(routing_graph_->following(ll1003).empty());
  EXPECT_TRUE(routing_graph_->previous(ll1001).empty());
}

// The core claim from findings doc §1: RoutingGraph::build() adds edges for
// BOTH orientations of a non-one-way lanelet, and .invert()'s following()
// mirrors the forward view's previous() (and vice versa) -- with the same
// underlying lanelet Id, per lanelet2_core/primitives/Lanelet.h.
TEST_F(BidirectionalInvertSpikeTest, InvertedViewTraversalMirrorsForwardView)
{
  const auto ll1002 = lanelet_by_id(1002);
  const auto ll1002_inv = ll1002.invert();

  // Id is unchanged across the forward/inverted view.
  EXPECT_EQ(ll1002_inv.id(), ll1002.id());
  EXPECT_TRUE(ll1002_inv.inverted());
  EXPECT_FALSE(ll1002.inverted());

  // Forward view: 1001 -> 1002 -> 1003.
  // Inverted view of 1002 should drive "backward" along the same sequence:
  // its following() should land on (the inverted view of) 1001, i.e. what
  // is `previous()` in the forward view; its previous() should land on
  // (the inverted view of) 1003, i.e. what is `following()` in the forward
  // view.
  const auto following_1002_inv = routing_graph_->following(ll1002_inv);
  ASSERT_EQ(following_1002_inv.size(), 1U);
  EXPECT_EQ(following_1002_inv.front().id(), 1001);
  EXPECT_TRUE(following_1002_inv.front().inverted());

  const auto previous_1002_inv = routing_graph_->previous(ll1002_inv);
  ASSERT_EQ(previous_1002_inv.size(), 1U);
  EXPECT_EQ(previous_1002_inv.front().id(), 1003);
  EXPECT_TRUE(previous_1002_inv.front().inverted());

  // Chain it: from the tail lanelet's inverted view, following() should walk
  // all the way back to the head.
  const auto ll1003_inv = lanelet_by_id(1003).invert();
  const auto step1 = routing_graph_->following(ll1003_inv);
  ASSERT_EQ(step1.size(), 1U);
  EXPECT_EQ(step1.front().id(), 1002);
  const auto step2 = routing_graph_->following(step1.front());
  ASSERT_EQ(step2.size(), 1U);
  EXPECT_EQ(step2.front().id(), 1001);
}

// Centerline "free flip" claim: .invert().centerline() returns the same
// points as the forward view's centerline, but in reverse order (and, for
// this straight test map, negated direction).
TEST_F(BidirectionalInvertSpikeTest, InvertedCenterlineIsReversed)
{
  const auto ll1002 = lanelet_by_id(1002);
  const auto ll1002_inv = ll1002.invert();

  const auto forward_centerline = ll1002.centerline();
  const auto inverted_centerline = ll1002_inv.centerline();

  ASSERT_EQ(forward_centerline.size(), inverted_centerline.size());
  ASSERT_GE(forward_centerline.size(), 2U);

  const size_t n = forward_centerline.size();
  for (size_t i = 0; i < n; ++i) {
    const auto & fwd_pt = forward_centerline[i];
    const auto & inv_pt = inverted_centerline[n - 1 - i];
    EXPECT_NEAR(fwd_pt.x(), inv_pt.x(), 1e-6);
    EXPECT_NEAR(fwd_pt.y(), inv_pt.y(), 1e-6);
  }

  // Sanity: the forward centerline for this straight west->east lanelet
  // increases in x; the inverted centerline decreases in x. Confirms this
  // isn't a degenerate all-equal-points false pass.
  EXPECT_LT(forward_centerline.front().x(), forward_centerline.back().x());
  EXPECT_GT(inverted_centerline.front().x(), inverted_centerline.back().x());
}

// NOLINTEND(readability-identifier-naming)
