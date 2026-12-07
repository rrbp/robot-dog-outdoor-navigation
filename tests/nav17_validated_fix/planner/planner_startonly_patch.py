from pathlib import Path
R=Path('/home/zhaolab/outdoor_navigation/runs/nav17_validated_fix_20261117/candidate_planner/source/nav2_smac_planner')
p=R/'include/nav2_smac_planner/types.hpp';s=p.read_text();old='  bool analytic_expansion_max_cost_override{false};';assert old in s;s=s.replace(old,old+'\n  bool analytic_expansion_start_only{false};');p.write_text(s)
p=R/'src/smac_planner_lattice.cpp';s=p.read_text();old='  double analytic_expansion_max_length_m;';assert old in s;s=s.replace(old,old+'\n  nav2_util::declare_parameter_if_not_declared(\n    node, name + ".analytic_expansion_start_only", rclcpp::ParameterValue(false));\n  node->get_parameter(name + ".analytic_expansion_start_only",\n    _search_info.analytic_expansion_start_only);')
old='      } else if (name == _name + ".analytic_expansion_max_cost_override") {';assert old in s;s=s.replace(old,'      } else if (name == _name + ".analytic_expansion_start_only") {\n        _search_info.analytic_expansion_start_only = parameter.as_bool();\n        reinit_a_star = true;\n'+old);p.write_text(s)
p=R/'src/analytic_expansion.cpp';s=p.read_text();old='''  // This must be a valid motion model for analytic expansion to be attempted''';assert old in s;s=s.replace(old,'''  // A direct complete-route candidate can be tried at the start. If blocked,
  // preserve the lattice search instead of terminating at its first later
  // feasible Dubins connection, which can insert unnecessary lateral curves.
  if constexpr (std::is_same_v<NodeT, NodeLattice>) {
    if (_search_info.analytic_expansion_start_only && current_node->parent) {
      return NodePtr(nullptr);
    }
  }

'''+old);p.write_text(s)
print('start-only candidate added')
