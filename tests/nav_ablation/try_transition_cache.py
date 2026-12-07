from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_ablation_20261114'
p=root/'third_party/navigation2_1_3_13/nav2_smac_planner/src/node_lattice.cpp'
old=p.read_text();anchor='  // Already found, we can return the result\n  if (!std::isnan(_cell_cost)) {'
assert old.count(anchor)==1
(out/'node_lattice.before.cpp').write_bytes(p.read_bytes())
new='  // Endpoint validity cannot stand in for a different incoming primitive:\n  // each transition has its own swept body footprint and obstacle costs.\n  if (!motion_primitive && !std::isnan(_cell_cost)) {'
p.write_text(old.replace(anchor,new))
print('Changed transition cache only; stored original source.')
