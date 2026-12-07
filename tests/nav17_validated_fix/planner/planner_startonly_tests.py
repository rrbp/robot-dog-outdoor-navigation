from pathlib import Path
p=Path('/home/zhaolab/outdoor_navigation/tests/nav17_validated_fix/planner/planner_ablation.py');s=p.read_text()
s=s.replace("'dubins_long':(.1,3.,{'GridBased.analytic_expansion_max_length':120.}),","'dubins_long':(.1,3.,{'GridBased.analytic_expansion_max_length':120.}),\n 'startonly':(.1,3.,{'GridBased.analytic_expansion_max_length':120.,'GridBased.analytic_expansion_start_only':True}),")
s=s.replace("[str(OUT/'native_build/planner_native'),'--ros-args'","[os.environ.get('PLANNER_NATIVE',str(OUT/'native_build/planner_native')),'--ros-args'")
old="for file in OUT.glob('analytic_thin*.npz'):"
new="""for name,goal in [('near_behind',[10.,12.,0.]),('near_side',[12.,14.,0.]),('near_diagonal',[12.1,14.,0.]),('near_front_turn',[12.3,12.,math.pi]),('open_same_turn',[12.,12.,math.pi])]:
 g=curve.copy();cases[name]=(g,{'resolution':.3,'origin':[0.,0.]},[12.,12.,0.],goal,g.copy())
"""+old
assert old in s;s=s.replace(old,new);s=s.replace("(OUT/('results_'+args.cases.replace(',','_')+'.json')).write_text(json.dumps(results,indent=2))","(OUT/('results_'+args.cases.replace(',','_')+'.json')).write_text(json.dumps(results,indent=2))\nos.sync()")
p.write_text(s)
