from pathlib import Path
R=Path('/home/zhaolab/outdoor_navigation/runs/nav17_validated_fix_20261117/candidate_planner/source/nav2_smac_planner')
p=R/'include/nav2_smac_planner/types.hpp';s=p.read_text();old='  std::string motion_model;';assert old in s;s=s.replace(old,old+'\n  bool forward_only{false};');p.write_text(s)
p=R/'include/nav2_smac_planner/utils.hpp';s=p.read_text();old='  json.at("motion_model").get_to(lattice_metadata.motion_model);';assert old in s;s=s.replace(old,old+'\n  lattice_metadata.forward_only = json.value("forward_only", false);');p.write_text(s)
p=R/'src/analytic_expansion.cpp';s=p.read_text();old='''      AnalyticExpansionNodes analytic_nodes =
        getAnalyticPath(current_node, goal_node, getter, current_node->motion_table.state_space);'''
new='''      // The supplied lattice can retain omni metadata for its admissible
      // pivot-capable heuristic while containing only forward primitives.
      // Its analytic edge must obey forward-only body kinematics as well.
      auto analytic_state_space = current_node->motion_table.state_space;
      bool forward_only_analytic = false;
      if constexpr (std::is_same_v<NodeT, NodeLattice>) {
        forward_only_analytic = current_node->motion_table.lattice_metadata.forward_only;
        if (forward_only_analytic) {
          analytic_state_space = std::make_shared<ompl::base::DubinsStateSpace>(
            current_node->motion_table.min_turning_radius);
        }
      }
      AnalyticExpansionNodes analytic_nodes =
        getAnalyticPath(current_node, goal_node, getter, analytic_state_space);'''
assert old in s;s=s.replace(old,new);s=s.replace('getAnalyticPath(test_node, goal_node, getter, test_node->motion_table.state_space)','getAnalyticPath(test_node, goal_node, getter, analytic_state_space)');s=s.replace('if (node->motion_table.motion_model == MotionModel::OMNI) {','if (node->motion_table.motion_model == MotionModel::OMNI && !forward_only_analytic) {');s=s.replace('if (node->motion_table.motion_model == MotionModel::DUBIN) {','if (node->motion_table.motion_model == MotionModel::DUBIN || forward_only_analytic) {');p.write_text(s)
print('forward metadata now selects Dubins analytic; pivot heuristic retained')
