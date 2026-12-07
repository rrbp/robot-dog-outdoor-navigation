from verify import *
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from PIL import Image
from matplotlib.font_manager import FontProperties,fontManager
fontManager.addfont('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc');plt.rcParams['font.family']=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc').get_name();plt.rcParams['axes.unicode_minus']=False
data=json.loads((O/'1731.json').read_text());ts=1794907988.4120455;tf=at(data['/tf'],ts)[0]
def world(p):
 c,s=math.cos(tf[2]),math.sin(tf[2]);p=np.asarray(p);return np.column_stack([tf[0]+c*p[:,0]-s*p[:,1],tf[1]+s*p[:,0]+c*p[:,1]])
runtime=yaml.safe_load((S/'nav2_runtime_parameters.yaml').read_text());meta=next(v['ros__parameters']['map_meta'] for v in runtime.values() if 'map_meta' in v.get('ros__parameters',{}));m=yaml.safe_load(Path(meta).read_text());print('META',m)
gridpath=Path(meta).parent/'nav_grid.yaml'
if not gridpath.exists():
 candidates=list(Path(meta).parent.rglob('*.yaml'));gridpath=next(p for p in candidates if isinstance(yaml.safe_load(p.read_text()),dict) and 'image' in yaml.safe_load(p.read_text()))
gcfg=yaml.safe_load(gridpath.read_text());image=np.array(Image.open(gridpath.parent/gcfg['image']));res=gcfg['resolution'];ox,oy=gcfg['origin'][:2];extent=[ox,ox+image.shape[1]*res,oy,oy+image.shape[0]*res]
a=np.load(O/'baseline_closed_1731_1.npy');b=np.load(O/'candidate_closed_1731_1.npy');aw=world(a[:,1:3]);bw=world(b[:,1:3]);r=np.array([[t,*p[:3]] for t,p in data['/navigation/odom'] if ts<=t<=ts+3]);rw=world(r[:,1:3]);plan=np.array(data['/plan_smoothed'][1][1]['points']);start=world(np.array([at(data['/navigation/odom'],ts)[:2]]))[0]
fig=plt.figure(figsize=(14,9));gs=fig.add_gridspec(2,2,height_ratios=[3,1],width_ratios=[1,1.1]);ax=fig.add_subplot(gs[0,0]);zoom=fig.add_subplot(gs[0,1]);speed=fig.add_subplot(gs[1,:]);axes=[ax,zoom]
for z in axes:
 z.imshow(image,cmap='gray',vmin=0,vmax=255,origin='upper',extent=extent)
 z.plot(plan[:,0],plan[:,1],'--',color='#2673ba',lw=1.4,label='现场这次重规划路线')
 z.plot(rw[:,0],rw[:,1],color='black',lw=3,label='现场录包随后3秒轨迹')
 z.plot(aw[:,0],aw[:,1],color='#cd583e',lw=2,label='旧代码：同图3秒模拟')
 z.plot(bw[:,0],bw[:,1],color='#008979',lw=2.5,label='修改后：同图3秒模拟')
 z.scatter(*start,c='red',s=25,zorder=10);z.set_xlabel('地图 X / 米');z.set_ylabel('地图 Y / 米');z.set_aspect('equal')
xlo,xhi=start[0]-2.3,start[0]+2.3;ylo,yhi=start[1]-2.3,start[1]+2.3
zoom.set_xlim(xlo,xhi);zoom.set_ylim(ylo,yhi);ax.add_patch(Rectangle((xlo,ylo),xhi-xlo,yhi-ylo,fill=False,color='#cc8500',lw=2));ax.set_title('完整加载地图：橙框为右图范围');zoom.set_title('17:33:08 换路处：保留全局地图坐标')
refs=[json.loads(s) for s in (O/'candidate_closed_1731_1_reference.jsonl').read_text().splitlines()];refs=[x for x in refs if x['topic']=='/navigation/controller_reference' and len(x['points'])>10]
if refs:
 ref=np.array(refs[-1]['points']);zoom.plot(ref[:,0],ref[:,1],':',color='#008979',lw=1.5,label='修改后控制器接回参考线')
zoom.scatter(*aw[-1],marker='s',s=45,facecolor='none',edgecolor='#cd583e',zorder=12);zoom.scatter(*bw[-1],s=35,c='#008979',zorder=12)
grid=at(data['/local_costmap/costmap_raw'],ts);g=np.fromfile(grid['file'],np.uint8).reshape(grid['ny'],grid['nx']);iy,ix=np.where(g==254);cells=world(np.column_stack([grid['ox']+(ix+.5)*grid['res'],grid['oy']+(iy+.5)*grid['res']]));zoom.scatter(cells[:,0],cells[:,1],s=12,c='#8f659e',marker='s',alpha=.65,label='当时局部地图障碍格');zoom.legend(loc='best',fontsize=9)
speed.plot(a[:,0],a[:,7],color='#cd583e',label='旧代码前进指令');speed.plot(b[:,0],b[:,7],color='#008979',label='修改后前进指令');speed.set_ylabel('前进指令 / m/s');speed.set_xlabel('换路后的时间 / 秒');speed.legend();speed.grid(alpha=.2)
fig.suptitle('换路停顿对照：从当前位置连续接入新路线',fontsize=20);fig.text(.5,.015,'使用现场真实路径、位姿、速度与代价地图；两组模拟固定该时刻地图、同一延迟底盘模型。绿色为离线模拟轨迹。',ha='center',fontsize=10);fig.tight_layout(rect=[0,.035,1,.95]);fig.savefig(O/'handoff_comparison.png',dpi=150);plt.close(fig)
regs=json.loads((O/'regression.json').read_text());closed=json.loads((O/'closed_recorded.json').read_text());syn=json.loads((O/'synthetic.json').read_text());(O/'summary.json').write_text(json.dumps({'case_count':5,'closed_recorded':[{k:v for k,v in x.items() if k!='errors'}|{'errors_count':len(x['errors'])} for x in closed],'unchanged_regression':regs,'synthetic':[{k:v for k,v in x.items() if k!='errors'}|{'errors_count':len(x['errors'])} for x in syn],'map_meta':meta},indent=2))
