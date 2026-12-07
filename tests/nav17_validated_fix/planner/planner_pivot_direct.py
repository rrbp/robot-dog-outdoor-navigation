from pathlib import Path
R=Path('/home/zhaolab/outdoor_navigation/runs/nav17_validated_fix_20261117/candidate_planner/source/nav2_smac_planner')
p=R/'src/analytic_expansion.cpp';s=p.read_text()
a=s.index('      // The supplied lattice can retain omni metadata');b=s.index('      AnalyticExpansionNodes analytic_nodes =',a)
s=s[:a]+'''      // Forward-only lattices retain an admissible pivot-capable heuristic.
      // Their complete analytic edge uses the same legal motions: rotate in
      // place, advance along the line, then rotate in place to the goal yaw.
      auto analytic_state_space = current_node->motion_table.state_space;
      bool forward_only_analytic = false;
      if constexpr (std::is_same_v<NodeT, NodeLattice>) {
        forward_only_analytic = current_node->motion_table.lattice_metadata.forward_only;
      }
'''+s[b:]
s=s.replace('if (node->motion_table.motion_model == MotionModel::OMNI && !forward_only_analytic) {','if (node->motion_table.motion_model == MotionModel::OMNI || forward_only_analytic) {')
s=s.replace('if (node->motion_table.motion_model == MotionModel::DUBIN || forward_only_analytic) {','if (node->motion_table.motion_model == MotionModel::DUBIN) {')
old='''  float d = state_space->distance(from(), to());'''
new='''  bool forward_pivot_path = false;
  if constexpr (std::is_same_v<NodeT, NodeLattice>) {
    forward_pivot_path = node->motion_table.lattice_metadata.forward_only;
  }
  const double line_yaw = std::atan2(to[1] - from[1], to[0] - from[0]);
  float d = forward_pivot_path ? std::hypot(to[0] - from[0], to[1] - from[1]) :
    state_space->distance(from(), to());'''
assert old in s;s=s.replace(old,new)
old='''  // Check intermediary poses (non-goal, non-start)
  for (float i = 1; i <= num_intervals; i++) {
    state_space->interpolate(from(), to(), i / num_intervals, s());
    reals = s.reals();'''
new='''  // Every in-place turn is swept at <= 0.02 rad, including both endpoints.
  // A turn does not become a translating segment or a holonomic shortcut.
  auto append_pivot = [&](double x, double y, double start_yaw, double end_yaw) {
      if constexpr (std::is_same_v<NodeT, NodeLattice>) {
        const double delta = std::remainder(end_yaw - start_yaw, 2.0 * M_PI);
        const int count = std::max(1, static_cast<int>(std::ceil(std::abs(delta) / 0.02)));
        for (int i = 0; i <= count; ++i) {
          const double yaw = std::fmod(start_yaw + delta * i / count + 2.0 * M_PI, 2.0 * M_PI);
          const double checker_bin = yaw * _collision_checker->getPrecomputedAngles().size() /
            (2.0 * M_PI);
          if (_collision_checker->inCollision(x, y, checker_bin, _traverse_unknown, false)) {
            failure = true;
            return;
          }
          Coordinates coords = {static_cast<float>(x), static_cast<float>(y),
            static_cast<float>(node->motion_table.getAngle(yaw))};
          possible_nodes.emplace_back(nullptr, node->pose, coords);
          possible_nodes.back().sample_cost = _collision_checker->getCost();
          node_costs.emplace_back(_collision_checker->getCost());
        }
      }
    };
  if (forward_pivot_path) {
    append_pivot(from[0], from[1], from[2], line_yaw);
  }

  // Check intermediary poses (non-goal, non-start)
  for (float i = 1; i <= num_intervals && !failure; i++) {
    if (forward_pivot_path) {
      const double u = i / num_intervals;
      reals = {from[0] + u * (to[0] - from[0]), from[1] + u * (to[1] - from[1]), line_yaw};
    } else {
      state_space->interpolate(from(), to(), i / num_intervals, s());
      reals = s.reals();
    }'''
assert old in s;s=s.replace(old,new)
old='''  if (!failure) {
    // We found 'a' valid expansion.''';new='''  if (forward_pivot_path && !failure) {
    append_pivot(to[0], to[1], line_yaw, to[2]);
  }

  if (!failure) {
    // We found 'a' valid expansion.''';assert old in s;s=s.replace(old,new)
s=s.replace('feasible Dubins connection, which can insert unnecessary lateral curves.','feasible partial connection, which can insert unnecessary lateral curves.')
p.write_text(s)
print('forward edge: pivot-line-pivot, dense body checks')
