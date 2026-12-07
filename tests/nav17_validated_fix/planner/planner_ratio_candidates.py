from pathlib import Path
p=Path('/home/zhaolab/outdoor_navigation/tests/nav17_validated_fix/planner/planner_ablation.py');s=p.read_text();old="'dubins_long':(.1,3.,{'GridBased.analytic_expansion_max_length':120.}),"
new=old+"\n 'dubins95':(.1,3.,{'GridBased.analytic_expansion_max_length':95.}),\n 'dubins95_ratio1':(.1,3.,{'GridBased.analytic_expansion_max_length':95.,'GridBased.analytic_expansion_ratio':1.}),\n 'dubins95_ratio7':(.1,3.,{'GridBased.analytic_expansion_max_length':95.,'GridBased.analytic_expansion_ratio':7.}),"
assert old in s;s=s.replace(old,new);p.write_text(s)
