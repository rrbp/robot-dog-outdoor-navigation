from pathlib import Path
R=Path('/home/zhaolab/outdoor_navigation/runs/nav17_validated_fix_20261117/candidate_planner/source/nav2_smac_planner')
h=R/'include/nav2_smac_planner/node_lattice.hpp';s=h.read_text();old='  float & getAngleFromBin(const unsigned int & bin_idx);';assert old in s;s=s.replace(old,old+'\n\n  // Analytic poses retain a continuous heading between lattice bins.\n  float getAngleFromBin(const float & bin_idx);');h.write_text(s)
p=R/'src/node_lattice.cpp';s=p.read_text();old='''double LatticeMotionTable::getAngle(const double & theta)
{
  return getClosestAngularBin(theta);
}''';new='''float LatticeMotionTable::getAngleFromBin(const float & bin_idx)
{
  const auto & angles = lattice_metadata.heading_angles;
  const unsigned int i = static_cast<unsigned int>(std::floor(bin_idx)) % angles.size();
  const float u = bin_idx - std::floor(bin_idx);
  const float hi = i + 1 < angles.size() ? angles[i + 1] : 2.0f * M_PI;
  return angles[i] + u * (hi - angles[i]);
}

double LatticeMotionTable::getAngle(const double & theta)
{
  // Search still uses getClosestAngularBin. Only analytic samples use this
  // invertible continuous heading representation, preserving body orientation.
  const auto & angles = lattice_metadata.heading_angles;
  const double a = std::fmod(theta + 2.0 * M_PI, 2.0 * M_PI);
  const auto upper = std::upper_bound(angles.begin(), angles.end(), a);
  const unsigned int i = upper == angles.begin() ? 0 : std::distance(angles.begin(), upper) - 1;
  const double hi = i + 1 < angles.size() ? angles[i + 1] : 2.0 * M_PI;
  return i + (a - angles[i]) / (hi - angles[i]);
}''';assert old in s;s=s.replace(old,new);s=s.replace('getAngleFromBin(heading)','getAngleFromBin(static_cast<unsigned int>(heading))');p.write_text(s)
h=R/'include/nav2_smac_planner/analytic_expansion.hpp';s=h.read_text();old='''    Coordinates proposed_coords;
  };''';new='''    Coordinates proposed_coords;
    // Lattice analytic samples are checked directly, without graph-node caches.
    float sample_cost{0.0f};
  };''';assert old in s;s=s.replace(old,new);h.write_text(s)
p=R/'src/analytic_expansion.cpp';s=p.read_text();s='#include <type_traits>\n'+s
s=s.replace('const float & weight = expansion[0].node->motion_table.cost_penalty;', 'const float & weight = node->motion_table.cost_penalty;')
old='''  for (const auto & node_pose : possible_nodes) {
    const auto & n = node_pose.node;
    n->setPose(node_pose.initial_coords);
  }''';new='''  if constexpr (!std::is_same_v<NodeT, NodeLattice>) {
    for (const auto & node_pose : possible_nodes) {
      node_pose.node->setPose(node_pose.initial_coords);
    }
  }''';assert old in s;s=s.replace(old,new)
old='''              normalized_cost = iter->node->getCost() / 252.0f;''';new='''              if constexpr (std::is_same_v<NodeT, NodeLattice>) {
                normalized_cost = iter->sample_cost / 252.0f;
              } else {
                normalized_cost = iter->node->getCost() / 252.0f;
              }''';assert old in s;s=s.replace(old,new)
old='''  unsigned int num_intervals = static_cast<unsigned int>(std::floor(d / sqrt_2));''';new='''  unsigned int num_intervals = static_cast<unsigned int>(std::floor(d / sqrt_2));
  if constexpr (std::is_same_v<NodeT, NodeLattice>) {
    // d is in cells. Match the dense supplied lattice primitives in metres.
    const double step_cells = 0.025 / _collision_checker->getCostmap()->getResolution();
    num_intervals = static_cast<unsigned int>(std::ceil(d / step_cells));
  }''';assert old in s;s=s.replace(old,new)
old='''    angle = node->motion_table.getAngle(theta);

    // Turn the pose into a node, and check if it is valid''';new='''    angle = node->motion_table.getAngle(theta);

    if constexpr (std::is_same_v<NodeT, NodeLattice>) {
      // Every analytic pose has a new continuous position and heading. The
      // validity cached for a previous pose in the same cell is not applicable.
      const double checker_bin = theta * _collision_checker->getPrecomputedAngles().size() /
        (2.0 * M_PI);
      if (_collision_checker->inCollision(
          reals[0], reals[1], checker_bin, _traverse_unknown, false))
      {
        failure = true;
        break;
      }
      Coordinates initial = node->pose;
      proposed_coordinates = {static_cast<float>(reals[0]), static_cast<float>(reals[1]), angle};
      NodePtr sample_node = nullptr;
      possible_nodes.emplace_back(sample_node, initial, proposed_coordinates);
      possible_nodes.back().sample_cost = _collision_checker->getCost();
      node_costs.emplace_back(_collision_checker->getCost());
      continue;
    }

    // Turn the pose into a node, and check if it is valid''';assert old in s;s=s.replace(old,new)
old='''  // Legitimate final path - set the parent relationships, states, and poses
  NodePtr prev = node;''';new='''  // Legitimate final path - set the parent relationships, states, and poses
  NodePtr prev = node;
  if constexpr (std::is_same_v<NodeT, NodeLattice>) {
    // Preserve all dense samples, including multiple poses within one cell.
    // They belong to the accepted analytic edge, not the A* node cache.
    for (const auto & sample : expanded_nodes) {
      _detached_nodes.push_back(std::make_unique<NodeT>(-1));
      auto n = _detached_nodes.back().get();
      n->parent = prev;
      n->pose = sample.proposed_coords;
      n->setMotionPrimitive(nullptr);
      n->visited();
      prev = n;
    }
    goal_node->parent = prev;
    cleanNode(goal_node);
    goal_node->visited();
    return goal_node;
  }''';assert old in s;s=s.replace(old,new)
p.write_text(s)
print('isolated dense analytic patch applied')
