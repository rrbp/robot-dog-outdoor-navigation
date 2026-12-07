"""Source-time comparisons for the authorized 480s full mapping run; no fitting/replay."""
import csv
import json
import sqlite3
import re
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image
from scipy import ndimage
import yaml

PROJECT = Path(__file__).parents[2]
ROOT = PROJECT / 'maps/lite3_480s_stride4'
OLD = PROJECT / 'maps/lite3_480s_b/localization'
RAW_MAX_GAP = .15
ANALYZE_GRID = True  # The single native export completed; this block only reads its grid.


def graph(path):
    doc = json.loads(path.read_text())
    nodes = sorted(doc['nodes'], key=lambda n: n['stamp'])
    transforms = np.array([n['map_from_base_link'] for n in nodes])
    return np.column_stack(([n['stamp'] for n in nodes], transforms[:, :3, 3],
                            Rotation.from_matrix(transforms[:, :3, :3]).as_quat())), nodes


def at(p, stamps):
    xyz = np.column_stack([np.interp(stamps, p[:, 0], p[:, k]) for k in (1, 2, 3)])
    return xyz, Slerp(p[:, 0], Rotation.from_quat(p[:, 4:]))(stamps)


def supported(p, stamps, maximum_gap=RAW_MAX_GAP):
    right = np.searchsorted(p[:, 0], stamps).clip(1, len(p)-1)
    exact = np.minimum(abs(stamps-p[right, 0]), abs(stamps-p[right-1, 0])) < 1e-6
    return ((stamps >= p[0, 0]) & (stamps <= p[-1, 0]) &
            (exact | ((p[right, 0]-p[right-1, 0]) <= maximum_gap)))


def origin(raw, optimized):
    # First retained graph pose defines each graph's map<-odom gauge; no path fit.
    t = optimized[0, 0]
    x, r = at(raw, np.array([t]))
    rot = Rotation.from_quat(optimized[0, 4:]) * r[0].inv()
    result = np.eye(4)
    result[:3, :3] = rot.as_matrix()
    result[:3, 3] = optimized[0, 1:4]-rot.apply(x[0])
    return result


def transform(p, matrix):
    out = p.copy()
    rot = Rotation.from_matrix(matrix[:3, :3])
    out[:, 1:4] = rot.apply(p[:, 1:4])+matrix[:3, 3]
    out[:, 4:] = (rot*Rotation.from_quat(p[:, 4:])).as_quat()
    return out


def comparison(a, b, name, mask, pair_indices=None):
    stamps = a[:, 0][mask]
    ax, ar = at(a, stamps)
    if pair_indices is None:
        bx, br = at(b, stamps)
    else:
        bx, br = b[pair_indices,1:4], Rotation.from_quat(b[pair_indices,4:])
    delta = ax-bx
    angle = np.degrees((br.inv()*ar).magnitude())
    rows = np.column_stack((stamps, np.linalg.norm(delta[:, :2], axis=1), delta[:, 2], angle))
    np.savetxt(ROOT/(name+'.csv'), rows, delimiter=',',
               header='source_stamp,xy_m,signed_z_m,rotation_deg', comments='')
    summary = {'supported_samples': len(stamps), 'excluded_samples': len(a)-len(stamps),
               'first_last_source_stamp': [float(stamps[0]), float(stamps[-1])]}
    for key, values in [('xy_m', rows[:, 1]), ('absolute_z_m', abs(rows[:, 2])),
                        ('rotation_deg', rows[:, 3])]:
        summary[key] = dict(zip(('p50', 'p95', 'max'), map(float, np.percentile(values, [50, 95, 100]))))
    return rows, summary


def database(path):
    db = sqlite3.connect('file:'+path.as_posix()+'?mode=ro', uri=True)
    weights = dict(db.execute('SELECT weight,count(*) FROM Node GROUP BY weight'))
    fields = [r[1] for r in db.execute('PRAGMA table_info(Data)')]
    retained = {field: db.execute('SELECT count(*) FROM Data WHERE length("'+field+'")>0').fetchone()[0]
                for field in fields if field in ('image', 'depth', 'scan', 'ground_cells', 'obstacle_cells', 'empty_cells')}
    links = list(db.execute('SELECT from_id,to_id,type FROM Link'))
    unique = sorted(set((min(a,b), max(a,b), kind) for a,b,kind in links))
    result = {'nodes_by_weight': weights, 'data_retained': retained, 'directed_links': len(links),
              'undirected_links': len(unique), 'undirected_links_by_type':
              {str(k): sum(link[2] == k for link in unique) for k in sorted({l[2] for l in unique})}}
    result['payloads_by_weight'] = {}
    for label, condition in [('normal','Node.weight>=0'),('intermediate','Node.weight=-1'),('other_negative','Node.weight<0 AND Node.weight!=-1')]:
        result['payloads_by_weight'][label] = {field: db.execute('SELECT count(*) FROM Node JOIN Data ON Node.id=Data.id WHERE '+condition+' AND length("'+field+'")>0').fetchone()[0]
            for field in ('image','depth','scan')}
    db.close()
    return result, unique


odom_rows = list(csv.DictReader((ROOT/'odom.csv').open()))
new_raw = np.array([[int(r['source_ns'])/1e9]+[float(r[k]) for k in ('x','y','z','qx','qy','qz','qw')] for r in odom_rows])
old_raw = np.array(json.loads((OLD/'odometry.json').read_text()))
pure_rows=list(csv.DictReader((PROJECT/'tests/output/map_policy/480s_stride4/odom.csv').open()))
pure_raw=np.array([[int(r['source_ns'])/1e9]+[float(r[k]) for k in ('x','y','z','qx','qy','qz','qw')] for r in pure_rows])
new_graph, new_nodes = graph(ROOT/'localization/optimized_poses.json')
old_graph, old_nodes = graph(OLD/'optimized_poses.json')
new_graph_native = new_graph.copy()
scans = list(csv.DictReader((PROJECT/'tests/output/lite3_480s_input/decoded/scans.csv').open()))
scan_starts = np.array([int(r['start_utc_ns']) for r in scans],dtype=np.int64)
scan_ends = np.array([int(r['end_utc_ns']) for r in scans],dtype=np.int64)
raw_scan_ids = {}
for name, raw, ns in [('new',new_raw,np.array([int(r['source_ns']) for r in odom_rows])),
                      ('old',old_raw,np.rint(old_raw[:,0]*1e9).astype(np.int64)),
                      ('pure_latest',pure_raw,np.array([int(r['source_ns']) for r in pure_rows]))]:
    indices = np.searchsorted(scan_ends,ns).clip(0,len(scans)-1)
    valid = (ns>=scan_starts[indices]) & (ns<=scan_ends[indices])
    raw_scan_ids[name] = {int(index):i for i,index in enumerate(indices) if valid[i]}
# Graph interpolation support follows each actual median retained-node spacing, not a fixed 2Hz assumption.
# Additionally reject every interval whose underlying raw scans have a coverage hole.
graph_gap = {name:1.5*float(np.median(np.diff(p[:,0]))) for name,p in [('new',new_graph),('old',old_graph)]}
raw_holes = {name:np.where(np.diff(raw[:,0])>RAW_MAX_GAP)[0] for name,raw in [('new',new_raw),('old',old_raw)]}
graph_support = {}
for name,p,raw in [('new',new_graph,new_raw),('old',old_graph,old_raw)]:
    interval_good = np.diff(p[:,0])<=graph_gap[name]
    for hole in raw_holes[name]:
        interval_good &= ~((p[:-1,0]<raw[hole+1,0]) & (p[1:,0]>raw[hole,0]))
    graph_support[name] = interval_good
old_origin = origin(old_raw, old_graph)
new_origin = origin(new_raw, new_graph)
new_map_to_old_map = old_origin @ np.linalg.inv(new_origin)
new_graph = transform(new_graph, new_map_to_old_map)
new_raw = transform(new_raw, old_origin)
old_raw = transform(old_raw, old_origin)
pure_raw = transform(pure_raw,old_origin)
summary = {'comparison_label': 'new_stride4_unthrottled', 'coordinate_convention': 'Old B map is common frame. Raw paths use old first-graph map<-odom. New graph gauge uses old_origin @ inverse(new_origin), each origin from first graph pose and source-time raw interpolation, never full-path fitting.',
           'raw_maximum_interpolation_gap_s': RAW_MAX_GAP, 'graph_maximum_interpolation_gap_s': graph_gap,
           'graph_supported_intervals': {k:int(v.sum()) for k,v in graph_support.items()},
           'raw_scan_support': {k:{'matched_unique_scans':len(v),'first_last_index':[min(v),max(v)],
               'missing_internal':[i for i in range(min(v),max(v)+1) if i not in v]} for k,v in raw_scan_ids.items()},
           'old_map_from_odom': old_origin.tolist(),
           'new_map_from_odom': new_origin.tolist(), 'old_map_from_new_map': new_map_to_old_map.tolist(),
           'first_source_stamps': {'old_raw': float(old_raw[0,0]), 'new_raw': float(new_raw[0,0]),
                                   'old_graph': float(old_graph[0,0]), 'new_graph': float(new_graph[0,0])},
           'counts': {'new_raw': len(new_raw), 'old_raw': len(old_raw), 'new_graph': len(new_graph), 'old_graph': len(old_graph)},
           'comparison_is_not_ground_truth': True}
common_scans = sorted(raw_scan_ids['new'].keys() & raw_scan_ids['old'].keys())
new_pair = [raw_scan_ids['new'][i] for i in common_scans]
old_pair = [raw_scan_ids['old'][i] for i in common_scans]
raw_mask = np.zeros(len(new_raw),dtype=bool);raw_mask[new_pair]=True
graph_right = np.searchsorted(old_graph[:,0],new_graph[:,0]).clip(1,len(old_graph)-1)
graph_exact=np.minimum(abs(new_graph[:,0]-old_graph[graph_right,0]),abs(new_graph[:,0]-old_graph[graph_right-1,0]))<1e-6
graph_mask = supported(old_graph,new_graph[:,0],graph_gap['old']) & (graph_exact | graph_support['old'][graph_right-1])
graph_mask &= supported(new_raw,new_graph[:,0]) & supported(old_raw,new_graph[:,0])
comparisons = {}
for name, a, b, mask, pairs in [('new_graph_vs_new_raw',new_graph,new_raw,supported(new_raw,new_graph[:,0]),None),
                   ('new_graph_vs_old_graph',new_graph,old_graph,graph_mask,None),
                   ('old_graph_vs_old_raw',old_graph,old_raw,supported(old_raw,old_graph[:,0]),None),
                   ('new_raw_vs_old_raw',new_raw,old_raw,raw_mask,old_pair)]:
    rows, summary[name] = comparison(a,b,name,mask,pairs)
    comparisons[name] = rows
summary['new_raw_vs_old_raw']['pairing'] = 'Original source scan interval/index, not interpolated node IDs'
pure_common=sorted(raw_scan_ids['new'].keys() & raw_scan_ids['pure_latest'].keys())
pure_mask=np.zeros(len(new_raw),dtype=bool);pure_mask[[raw_scan_ids['new'][i] for i in pure_common]]=True
pure_pairs=[raw_scan_ids['pure_latest'][i] for i in pure_common]
rows,summary['new_raw_vs_latest_lio_only']=comparison(new_raw,pure_raw,'new_raw_vs_latest_lio_only',pure_mask,pure_pairs)
comparisons['new_raw_vs_latest_lio_only']=rows
excluded=np.flatnonzero(~graph_mask)
with (ROOT/'graph_primary_excluded_support.csv').open('w',newline='') as stream:
    writer=csv.writer(stream);writer.writerow(['new_node_id','source_stamp','old_left_stamp','old_right_stamp','old_bracket_gap_s'])
    writer.writerows([new_nodes[i]['id'],new_graph[i,0],old_graph[graph_right[i]-1,0],old_graph[graph_right[i],0],
        old_graph[graph_right[i],0]-old_graph[graph_right[i]-1,0]] for i in excluded)
summary['new_graph_vs_old_graph']['exclusion_is_not_database_node_loss']=True
summary['new_graph_vs_old_graph']['excluded_old_bracket_gap_s']={
    'min':float(min(old_graph[graph_right[excluded],0]-old_graph[graph_right[excluded]-1,0])) if len(excluded) else None,
    'max':float(max(old_graph[graph_right[excluded],0]-old_graph[graph_right[excluded]-1,0])) if len(excluded) else None}
# Sensitivity only: allow longer old retained-node brackets, still no raw holes/extrapolation.
sensitivity_mask=(new_graph[:,0]>=old_graph[0,0])&(new_graph[:,0]<=old_graph[-1,0])
sensitivity_mask &= supported(new_raw,new_graph[:,0]) & supported(old_raw,new_graph[:,0])
for hole in raw_holes['old']:
    sensitivity_mask &= ~((old_graph[graph_right-1,0]<old_raw[hole+1,0])&(old_graph[graph_right,0]>old_raw[hole,0]))
_,summary['new_graph_vs_old_graph_long_bracket_sensitivity']=comparison(new_graph,old_graph,
    'new_graph_vs_old_graph_long_bracket_sensitivity',sensitivity_mask)
summary['new_graph_vs_old_graph_long_bracket_sensitivity']['maximum_old_bracket_s']=float(max(np.diff(old_graph[:,0])))
summary['new_graph_vs_old_graph_long_bracket_sensitivity']['interpretation']='Sensitivity with longer retained-graph interpolation, not extra observations or ground truth; continuous raw support only.'
new_inventory, new_links = database(ROOT/'localization/rtabmap.db')
summary['new_database'] = new_inventory
old_inventory, old_links = database(OLD/'rtabmap.db')
summary['old_database'] = old_inventory
for inventory,nodes,links in [(new_inventory,new_nodes,new_links),(old_inventory,old_nodes,old_links)]:
    node_ids={n['id'] for n in nodes}
    graph_links=[link for link in links if link[0] in node_ids and link[1] in node_ids]
    inventory['links_with_both_endpoints_in_fixed_graph']=len(graph_links)
    inventory['fixed_graph_links_by_type']={str(k):sum(l[2]==k for l in graph_links) for k in sorted({l[2] for l in graph_links})}
    stamps=np.array([n['stamp'] for n in nodes])
    inventory['fixed_graph_nodes']=len(nodes)
    inventory['fixed_graph_normal_nodes']=sum(n['weight']>=0 for n in nodes)
    inventory['fixed_graph_intermediate_nodes']=sum(n['weight']==-1 for n in nodes)
    inventory['fixed_graph_other_negative_nodes']=sum(n['weight']<0 and n['weight']!=-1 for n in nodes)
    inventory['fixed_graph_source_spacing_s']={'median':float(np.median(np.diff(stamps))),
        'p95':float(np.percentile(np.diff(stamps),95)),'max':float(max(np.diff(stamps)))}
    inventory['fixed_graph_source_span_s']=float(stamps[-1]-stamps[0])
    inventory['effective_saved_node_rate_per_source_s']=(len(stamps)-1)/(stamps[-1]-stamps[0])
info = json.loads((ROOT/'info.json').read_text())
summary['info_events'] = {'count':len(info),'visual':sum(r['loop_closure_id']>0 for r in info),
    'proximity':sum(r['proximity_detection_id']>0 for r in info),
    'unique_visual_pairs':len({tuple(sorted((r['ref_id'],r['loop_closure_id']))) for r in info if r['loop_closure_id']>0}),
    'unique_proximity_pairs':len({tuple(sorted((r['ref_id'],r['proximity_detection_id']))) for r in info if r['proximity_detection_id']>0})}
stat_keys = sorted(set().union(*(r['stats'].keys() for r in info)))
summary['info_statistics'] = {key:{'count':len(values),'p50':float(np.median(values)),
    'p95':float(np.percentile(values,95)),'max':float(max(values))}
    for key in stat_keys for values in [[r['stats'][key] for r in info if key in r['stats']]]}
with (ROOT/'loop_events.csv').open('w',newline='') as stream:
    writer=csv.writer(stream);writer.writerow(['source_stamp','ref_id','visual_id','proximity_id'])
    writer.writerows([r[k] for k in ('stamp','ref_id','loop_closure_id','proximity_detection_id')] for r in info if r['loop_closure_id']>0 or r['proximity_detection_id']>0)
fig, axes = plt.subplots(1, 2, figsize=(15, 7))
for p, label, style in [(old_raw,'Old B raw','--'),(new_raw,'New C unthrottled raw','--'),
                         (old_graph,'Old B optimized','-'),(new_graph,'New C unthrottled optimized','-')]:
    axes[0].plot(p[:,1],p[:,2],style,label=label,linewidth=1)
    axes[1].plot(p[:,0]-old_raw[0,0],p[:,3],style,label=label,linewidth=1)
for nodes, p, links, color in [(old_nodes,old_graph,old_links,'C2'), (new_nodes,new_graph,new_links,'C3')]:
    lookup = {n['id']: i for i,n in enumerate(nodes)}
    for a,b,kind in links:
        if kind in (1,2) and a in lookup and b in lookup:
            pair=p[[lookup[a],lookup[b]]]
            axes[0].plot(pair[:,1],pair[:,2],color=color,alpha=.5,linewidth=.6)
            axes[0].scatter(pair[-1,1],pair[-1,2],color=color,s=12)
axes[0].set(xlabel='X (m), old B map',ylabel='Y (m)',title='Optimized graphs + raw; retained loop/proximity edges')
axes[0].set_aspect('equal',adjustable='datalim')
axes[1].set(xlabel='Source seconds from old raw start',ylabel='Z (m)',title='Height in common start-gauge frame')
for ax in axes: ax.grid(alpha=.2); ax.legend()
fig.tight_layout();fig.savefig(ROOT/'trajectory_comparison.png',dpi=180);plt.close(fig)
fig, axes = plt.subplots(2,1,figsize=(13,8),sharex=True)
for name,rows in comparisons.items():
    axes[0].plot(rows[:,0]-old_raw[0,0],rows[:,1],label=name,linewidth=.7)
    axes[1].plot(rows[:,0]-old_raw[0,0],rows[:,2],label=name,linewidth=.7)
axes[0].set(ylabel='XY disagreement (m)')
axes[1].set(xlabel='Source seconds from old raw start',ylabel='Signed Z difference (m)')
for ax in axes: ax.grid(alpha=.2); ax.legend()
fig.tight_layout();fig.savefig(ROOT/'temporal_disagreement.png',dpi=180);plt.close(fig)
if ANALYZE_GRID:
    grid_summary = {}
    grids = {}
    for name,directory in [('old',OLD.parent),('new',ROOT)]:
        config = yaml.safe_load((directory/'nav_grid.yaml').read_text())
        pixels = np.flipud(np.asarray(Image.open(directory/'nav_grid.pgm')))
        resolution = config['resolution']; origin_xy = np.array(config['origin'][:2])
        labels,components = ndimage.label(pixels==254,structure=np.array([[0,1,0],[1,1,1],[0,1,0]]))
        sizes = np.bincount(labels.ravel())[1:]
        grid_summary[name] = {'resolution_m':resolution,'origin':config['origin'],
            'free_cells':int(sum((pixels==254).ravel())), 'free_area_m2':float(sum((pixels==254).ravel())*resolution**2),
            'occupied_cells':int(sum((pixels==0).ravel())), 'four_neighbor_free_components':components,
            'largest_free_component_cells':int(max(sizes))}
        # Query trajectory positions in each grid's native map frame, not transformed gauge.
        path=new_graph_native if name=='new' else old_graph
        indices=np.floor((path[:,1:3]-origin_xy)/resolution).astype(int)
        inside=(indices[:,0]>=0)&(indices[:,0]<pixels.shape[1])&(indices[:,1]>=0)&(indices[:,1]<pixels.shape[0])
        path_labels=np.zeros(len(path),dtype=int)
        path_labels[inside]=labels[indices[inside,1],indices[inside,0]]
        supported_labels=path_labels[path_labels>0]
        grid_summary[name]['retained_graph_position_cells']={'positions':len(path),
            'outside_map':int(sum(~inside)),'in_free':int(sum(path_labels>0)),
            'free_component_ids':np.unique(supported_labels).tolist(),
            'positions_by_free_component':{str(k):int(sum(path_labels==k)) for k in np.unique(supported_labels)},
            'all_positions_in_one_free_component':bool(np.all(path_labels>0) and len(np.unique(supported_labels))==1),
            'interpretation':'Only cell containing each retained pose position; not swept path, footprint clearance or safety validation.'}
        source_nodes=new_nodes if name=='new' else old_nodes
        grid_summary[name]['retained_graph_position_cells']['non_free_positions']=[
            {'id':source_nodes[i]['id'],'source_stamp':float(path[i,0]),'xy_native_map':path[i,1:3].tolist(),
             'cell_xy':indices[i].tolist(),'pgm_class':int(pixels[indices[i,1],indices[i,0]]) if inside[i] else 'outside'}
            for i in np.flatnonzero(path_labels==0)]
        grids[name] = (pixels,resolution,origin_xy)
    historical_queries=[]
    pixels,resolution,xy=grids['new']
    for target in (1793847360.9763,1793847361.9796):
        i=int(np.argmin(abs(new_graph_native[:,0]-target)))
        ij=np.floor((new_graph_native[i,1:3]-xy)/resolution).astype(int)
        historical_queries.append({'historical_2hz_source_stamp':target,'nearest_new_node_id':new_nodes[i]['id'],'nearest_new_source_stamp':float(new_graph_native[i,0]),'absolute_stamp_difference_s':float(abs(new_graph_native[i,0]-target)),'nearest_new_node_native_xy':new_graph_native[i,1:3].tolist(),'nearest_new_position_pgm_class':int(pixels[ij[1],ij[0]]),'interpretation':'Class at nearest actually retained new pose, not node-ID correspondence, old-map recreation or physical obstacle truth.'})
    grid_summary['historical_2hz_source_neighborhood']=historical_queries
    # Resample class labels only, on a union lattice in the old map frame.
    # New grid cells represent z=0 in new map; apply the known map-gauge XY projection.
    corners = []
    for name,(pixels,resolution,xy) in grids.items():
        bounds = np.array([[xy[0],xy[1]],[xy[0]+pixels.shape[1]*resolution,xy[1]],
            [xy[0],xy[1]+pixels.shape[0]*resolution],[xy[0]+pixels.shape[1]*resolution,xy[1]+pixels.shape[0]*resolution]])
        if name=='new': bounds = bounds @ new_map_to_old_map[:2,:2].T + new_map_to_old_map[:2,3]
        corners.extend(bounds)
    low=np.floor(np.min(corners,axis=0)/.3)*.3; high=np.ceil(np.max(corners,axis=0)/.3)*.3
    xx,yy=np.meshgrid(np.arange(low[0]+.15,high[0],.3),np.arange(low[1]+.15,high[1],.3))
    centers=np.column_stack((xx.ravel(),yy.ravel()))
    projected={}
    for name,(pixels,resolution,xy) in grids.items():
        positions=centers if name=='old' else (centers-new_map_to_old_map[:2,3]) @ np.linalg.inv(new_map_to_old_map[:2,:2]).T
        indices=np.floor((positions-xy)/resolution).astype(int)
        valid=(indices[:,0]>=0)&(indices[:,0]<pixels.shape[1])&(indices[:,1]>=0)&(indices[:,1]<pixels.shape[0])
        sampled=np.full(len(centers),205,dtype=np.uint8)
        sampled[valid]=pixels[indices[valid,1],indices[valid,0]]
        projected[name]=sampled.reshape(xx.shape)
    old_free=projected['old']==254;new_free=projected['new']==254
    intersection=int((old_free&new_free).sum());union=int((old_free|new_free).sum())
    grid_summary['common_lattice']={'resolution_m':.3,'origin_xy':low.tolist(),
        'free_intersection_cells':intersection,'free_union_cells':union,'free_iou':intersection/union,
        'old_only_free_cells':int((old_free&~new_free).sum()),'new_only_free_cells':int((new_free&~old_free).sum()),
        'policy':'Nearest containing-cell label at common cell centers; known map-gauge XY projection of z=0 plane. No registration fitting or safety interpretation.'}
    overlay=np.full((*xx.shape,3),.83)
    overlay[old_free&~new_free]=[.2,.45,.9];overlay[new_free&~old_free]=[.95,.4,.15];overlay[old_free&new_free]=[.3,.7,.4]
    fig,axes=plt.subplots(1,3,figsize=(18,7))
    for ax,name in zip(axes[:2],('old','new')):
        ax.imshow(projected[name],origin='lower',extent=[low[0],high[0],low[1],high[1]],vmin=0,vmax=254,cmap='gray',interpolation='nearest');ax.set_title(name+' grid in old map frame')
    axes[2].imshow(overlay,origin='lower',extent=[low[0],high[0],low[1],high[1]],interpolation='nearest')
    axes[2].set_title('Free: common green / old blue / new orange')
    for ax in axes:ax.set_aspect('equal');ax.set(xlabel='X (m)',ylabel='Y (m)')
    fig.tight_layout();fig.savefig(ROOT/'nav_grid_comparison.png',dpi=180);plt.close(fig)
    pixels,resolution,xy=grids['new']
    extent=[xy[0],xy[0]+pixels.shape[1]*resolution,xy[1],xy[1]+pixels.shape[0]*resolution]
    bad=grid_summary['new']['retained_graph_position_cells']['non_free_positions']
    bad_xy=np.array([r['xy_native_map'] for r in bad]).reshape(-1,2)
    if bad:
        fig,axes=plt.subplots(1,2,figsize=(14,8))
        for ax in axes:
            ax.imshow(pixels,origin='lower',extent=extent,vmin=0,vmax=254,cmap='gray',interpolation='nearest')
            ax.plot(new_graph_native[:,1],new_graph_native[:,2],color='C0',linewidth=.7,label='Retained optimized positions')
            ax.scatter(bad_xy[:,0],bad_xy[:,1],color='red',marker='x',s=55,label='Pose cell not Free')
            ax.set_aspect('equal');ax.set(xlabel='X (m), new map',ylabel='Y (m)');ax.legend()
        axes[0].set_title('Candidate only; position-cell check is not safety validation')
        axes[1].set_xlim(bad_xy[:,0].min()-3,bad_xy[:,0].max()+3)
        axes[1].set_ylim(bad_xy[:,1].min()-3,bad_xy[:,1].max()+3)
        axes[1].set_title(str(len(bad))+' retained pose cells are not Free')
        for row in bad:axes[1].annotate(str(row['id']),row['xy_native_map'],xytext=(6,6),textcoords='offset points',color='red')
        fig.tight_layout();fig.savefig(ROOT/'nav_grid_validation.png',dpi=180);plt.close(fig)
        groups=np.split(np.arange(len(bad)),np.flatnonzero(np.diff([r['source_stamp'] for r in bad])>10)+1)
        fig,axes=plt.subplots(len(groups),2,figsize=(13,6*len(groups)),squeeze=False)
        for row_axes,group in zip(axes,groups):
            group_rows=[bad[i] for i in group]
            group_xy=bad_xy[group]
            low_stamp=min(r['source_stamp'] for r in group_rows)-5
            high_stamp=max(r['source_stamp'] for r in group_rows)+5
            nearby=(new_graph_native[:,0]>=low_stamp)&(new_graph_native[:,0]<=high_stamp)
            old_nearby=(old_graph[:,0]>=low_stamp)&(old_graph[:,0]<=high_stamp)
            for ax,name in zip(row_axes,('old','new')):
                pixels,resolution,xy=grids[name]
                extent=[xy[0],xy[0]+pixels.shape[1]*resolution,xy[1],xy[1]+pixels.shape[0]*resolution]
                marked=new_graph[nearby] if name=='old' else new_graph_native[nearby]
                points=(group_xy @ new_map_to_old_map[:2,:2].T+new_map_to_old_map[:2,3]) if name=='old' else group_xy
                ax.imshow(pixels,origin='lower',extent=extent,vmin=0,vmax=254,cmap='gray',interpolation='nearest')
                old_context=old_graph if name=='old' else transform(old_graph,np.linalg.inv(new_map_to_old_map))
                ax.plot(old_context[old_nearby,1],old_context[old_nearby,2],color='C2',label='Old optimized nearby',linewidth=1.5)
                ax.plot(marked[:,1],marked[:,2],color='C3',label='New optimized nearby',linewidth=1.5)
                ax.scatter(points[:,0],points[:,1],color='red',marker='x',s=90)
                for row,point in zip(group_rows,points):ax.annotate(str(row['id']),point,xytext=(7,8),textcoords='offset points',color='red',weight='bold')
                ax.set(xlim=(points[:,0].min()-2,points[:,0].max()+2),ylim=(points[:,1].min()-3,points[:,1].max()+3),xlabel='Native map X (m)',ylabel='Y (m)',title=name+' native PGM: black Occupied / gray Unknown / white Free')
                ax.set_aspect('equal');ax.legend(fontsize=8)
        fig.suptitle('Non-Free source neighborhoods: classification evidence, not identified physical obstacles')
        fig.tight_layout();fig.savefig(ROOT/'occupancy_gap_detail.png',dpi=180);plt.close(fig)
    summary['navigation_grid_comparison']=grid_summary
    (ROOT/'nav_grid_comparison.json').write_text(json.dumps(grid_summary,indent=2))
# Audit completed native logs and independent probes without another replay.
frame_rows = [{k:float(v) for k,v in re.findall(r'(\w+)=([\d.eE+\-]+)',line)}
              for line in (ROOT/'lio.log').read_text().splitlines() if '[LIO_FRAME]' in line]
runtime = {'native_lio_frames':len(frame_rows), 'native_stages_ms':{}, 'source_coverage':{}}
for key in ('total_ms','core_ms','downsample_ms','icp_ms','map_ms'):
    values=np.array([r[key] for r in frame_rows])
    runtime['native_stages_ms'][key]=dict(zip(('p50','p95','max'),map(float,np.percentile(values,[50,95,100]))))
runtime['native_total_over_ms']={str(threshold):sum(r['total_ms']>threshold for r in frame_rows) for threshold in (100,200,300)}
for name,stamps in [('native_lio',np.array([r['stamp'] for r in frame_rows])),('header_probe',np.array([int(r['source_ns'])/1e9 for r in odom_rows])),('map_probe',np.array(json.loads((ROOT/'odometry.json').read_text()))[:,0])]:
    ns=np.rint(stamps*1e9).astype(np.int64)
    ids=np.searchsorted(scan_ends,ns).clip(0,len(scans)-1)
    valid=(ns>=scan_starts[ids])&(ns<=scan_ends[ids])
    unique=set(map(int,ids[valid]))
    runtime['source_coverage'][name]={'samples':len(stamps),'unique_scans':len(unique),'first_last_index':[min(unique),max(unique)],'first_last_stamp':[float(stamps[0]),float(stamps[-1])],'missing_internal':[i for i in range(min(unique),max(unique)+1) if i not in unique],'unmatched_samples':int(sum(~valid))}
text=(ROOT/'lio.log').read_text()
runtime['imu_jump_warning_count']=len(re.findall('imu[^\n]*jump',text,re.I))
process=list(csv.DictReader((ROOT/'process.csv').open()))
runtime['peak_rss_mib_by_command']={name:max(int(r['rss_kib']) for r in process if r['command']==name)/1024 for name in sorted({r['command'] for r in process})}
rtab_lines=[line for line in (ROOT/'system.log').read_text().splitlines() if 'RTAB-Map=' in line and 'delay=' in line]
runtime['rtab_native_log']={'samples':len(rtab_lines),'interpretation':'Native logged delay, not wall end-to-end camera latency.'}
for key,pattern in [('conversion_s',r'Conversion=([\d.]+)s'),('processing_s',r'RTAB-Map=([\d.]+)s'),('delay_s',r'delay=([\d.]+)s')]:
    values=[float(re.search(pattern,line)[1]) for line in rtab_lines]
    runtime['rtab_native_log'][key]=dict(zip(('p50','p95','max'),map(float,np.percentile(values,[50,95,100]))))
node_weights={n['id']:n['weight'] for n in new_nodes}
for label,normal in [('normal',True),('intermediate',False)]:
    lines=[line for line in rtab_lines if (node_weights[int(re.search(r'rtabmap \((\d+)\)',line)[1])]>=0)==normal]
    runtime['rtab_native_log'][label]={'samples':len(lines)}
    for key,pattern in [('processing_s',r'RTAB-Map=([\d.]+)s'),('delay_s',r'delay=([\d.]+)s')]:
        values=[float(re.search(pattern,line)[1]) for line in lines]
        runtime['rtab_native_log'][label][key]=dict(zip(('p50','p95','max'),map(float,np.percentile(values,[50,95,100]))))
system_text=(ROOT/'system.log').read_text()
runtime['sync_warning_lines']=[line for line in system_text.splitlines() if 'warn' in line.lower() and any(k in line.lower() for k in ('sync','queue','drop','receive'))]
summary['runtime']=runtime
(ROOT/'runtime_metrics.json').write_text(json.dumps(runtime,indent=2))
(ROOT/'comparison_summary.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary,indent=2))
