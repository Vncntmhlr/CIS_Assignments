"""Build report figures/tables from measured Assignment 3 artifacts only."""
from pathlib import Path
import hashlib,json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
from src import load_sur,load_patch_boxes
from src.student import workflow,icp,closest_point

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'report/CIS_Assignment3_Overleaf'
FIG=OUT/'figures'; TAB=OUT/'tables'
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.titlesize':10,'axes.labelsize':9,
                     'xtick.labelsize':8,'ytick.labelsize':8,'savefig.bbox':'tight','axes.spines.top':False,'axes.spines.right':False})
BLUE='#244B72'; TEAL='#2B7990'; RED='#B04B3A'; GREY='#758392'
mesh=load_sur(ROOT/'data/ProximalFemurMeshFile.sur')
boxes=load_patch_boxes(ROOT/'data/box-centroids-rotations-world.json')
head=json.loads((ROOT/'submission/verification/headless_report.json').read_text())
package=json.loads((ROOT/'submission/verification/package_execution.json').read_text())
batch=json.loads((ROOT/'experiments/results/step8/step8_practice_summary.json').read_text())
bench=json.loads((ROOT/'experiments/results/step4_benchmark.json').read_text())
scene=workflow.design_scene()
ref=np.array([p.vec.ravel() for p in scene.ref_marker_positions]); ptr=np.array([p.vec.ravel() for p in scene.ptr_marker_positions]); tip=scene.p_tip.vec.ravel()
plan=workflow.plan_patches(boxes,46,4); chosen=list(dict.fromkeys(plan))
valid=[r for r in head['samples'] if r['d_ref'] is not None]
d=np.array([r['d_ref'] for r in valid]); used=np.array([r['used'] for r in valid]); residual=np.array([r['residual_mm'] for r in valid])
by_patch={}
for row in valid: by_patch.setdefault(row['patch_id'],[]).append(row['d_ref'])
coarse=icp.coarse_registration({k:np.array(v) for k,v in by_patch.items()},boxes)
replay=icp.icp(d,mesh,coarse)
F=np.eye(4);F[:3,:3]=replay.F_reg.R.matrix;F[:3,3]=replay.F_reg.p.vec.ravel()
assert np.allclose(F,head['F_reg'],atol=1e-10,rtol=0)
assert np.array_equal(replay.inlier_mask,used)
assert np.allclose(replay.residuals,residual,atol=1e-10,rtol=0)

def save(fig,name):
 fig.savefig(FIG/(name+'.pdf'),bbox_inches='tight');fig.savefig(FIG/(name+'.png'),dpi=180,bbox_inches='tight');plt.close(fig)

fig=plt.figure(figsize=(7.1,3.9))
for k,(P,title) in enumerate([(ref,'(a) Reference body'),(ptr,'(b) Pointer')],1):
 ax=fig.add_subplot(1,2,k,projection='3d')
 ax.scatter(*P.T,s=42,c=BLUE,depthshade=False)
 for i in range(4):
  for j in range(i+1,4): ax.plot(*P[[i,j]].T,color=TEAL,lw=.8,alpha=.55)
 for i,p in enumerate(P):
  offset=np.array([2,2,1])
  if k==2 and i==1: offset=np.array([9,-4,9])
  if k==2 and i==3: offset=np.array([5,7,-14])
  ax.text(*(p+offset),f'm{i+1}',fontsize=8)
 if k==1:
  corners=np.array([[-45,-28,0],[39,-28,0],[39,37,0],[-45,37,0]])
  ax.add_collection3d(Poly3DCollection([corners],facecolors=GREY,alpha=.12,edgecolor=GREY,linestyle='--'))
  for p in P: ax.plot([p[0],p[0]],[p[1],p[1]],[0,p[2]],color=GREY,lw=.6,ls=':')
  ax.set_zlim(0,40);ax.set_box_aspect((1,1,.55));ax.view_init(22,-62)
  ax.set_xticks([-40,0,40]);ax.set_yticks([-20,0,20]);ax.set_zticks([0,20,40])
 else:
  ax.plot([0,0],[0,0],[-110,0],color=GREY,lw=3)
  ax.scatter(*tip,s=40,c=RED,marker='v',depthshade=False)
  ax.text(4,2,-110,'tip (0, 0, -110)',fontsize=8,color=RED)
  ax.text(-35,-25,-65,'110 mm axial\norigin-to-tip',fontsize=8)
  ax.set_zlim(-118,25);ax.set_box_aspect((.75,.7,1.5));ax.view_init(13,-65)
  ax.set_xticks([-30,0,30]);ax.set_yticks([-20,0,20]);ax.set_zticks([-110,-60,0,20])
 ax.set_xlabel('x (mm)',labelpad=1);ax.set_ylabel('y (mm)',labelpad=1);ax.set_zlabel('z (mm)',labelpad=1)
 ax.set_title(title,pad=12);ax.tick_params(pad=0)
fig.subplots_adjust(wspace=.19,left=.01,right=.96);save(fig,'device_geometry')

fig,ax=plt.subplots(figsize=(7.1,2.6))
z=np.array([1000,2200]); w=np.array([500,1000])
ax.fill([1000,2200,2200,1000],[-500,-1000,1000,500],color=TEAL,alpha=.11)
ax.plot(z,w,color=TEAL);ax.plot(z,-w,color=TEAL)
ax.axvline(1000,color=GREY,ls='--',lw=.8);ax.axvline(2200,color=GREY,ls='--',lw=.8)
ax.scatter([0],[0],c=BLUE,marker='s',s=48);ax.text(35,180,'Tracker\nworkspace z = -1600 mm',fontsize=8)
ax.scatter([1600],[0],c=RED,s=45);ax.text(1620,120,'Workspace origin / nominal bone region',fontsize=8)
ax.annotate('',xy=(1600,-250),xytext=(0,-250),arrowprops={'arrowstyle':'<->','color':BLUE});ax.text(570,-415,'1600 mm stand-off',fontsize=8,color=BLUE)
ax.set(xlim=(-60,2280),ylim=(-1080,1120),xlabel='Tracker depth z (mm)',ylabel='Tracker x or y (mm)')
ax.set_xticks([0,1000,1600,2200]);ax.grid(alpha=.18);fig.tight_layout();save(fig,'tracker_frustum')

fig=plt.figure(figsize=(7.1,3.8))
ax=fig.add_subplot(111,projection='3d')
poly=Poly3DCollection(mesh.tri_vertices,facecolor='#C7CDD3',edgecolor='none',alpha=.24)
ax.add_collection3d(poly)
centers=np.array([b.p for b in boxes]); ax.scatter(*centers.T,c=GREY,s=12,label='All 46 patch centers',alpha=.7)
sel=np.array([boxes[i].p for i in chosen]);ax.scatter(*sel.T,c=TEAL,s=24,label='Selected 33 patches')
for i in chosen[::4]:
 p=boxes[i].p;n=boxes[i].normal
 ax.quiver(*p,*n,length=8,color=BLUE,arrow_length_ratio=.3,lw=.8)
 ax.text(*(p+2*n),str(i),fontsize=7)
lims=np.stack([mesh.vertices.min(0),mesh.vertices.max(0)])
for setter,i in [(ax.set_xlim,0),(ax.set_ylim,1),(ax.set_zlim,2)]: setter(lims[0,i]-8,lims[1,i]+8)
ax.set_xlabel('CT x (mm)');ax.set_ylabel('CT y (mm)');ax.set_zlabel('CT z (mm)')
ax.xaxis.set_major_locator(MaxNLocator(4));ax.yaxis.set_major_locator(MaxNLocator(4));ax.zaxis.set_major_locator(MaxNLocator(4))
ax.view_init(19,-55);ax.set_box_aspect(np.ptp(mesh.vertices,axis=0));ax.legend(loc='upper left',fontsize=8,frameon=False)
fig.tight_layout();save(fig,'patch_coverage')

fig,axs=plt.subplots(1,2,figsize=(7.1,2.9))
ids=np.arange(4);labels=['1','2','3','1 repeat']
actual=np.array([r['actual_tre_mm']['rms'] for r in batch['runs']]);pred=np.array([r['predicted_tre_mm']['rms'] for r in batch['runs']])
axs[0].bar(ids-.17,actual,.34,color=BLUE,label='Actual TRE RMS');axs[0].bar(ids+.17,pred,.34,color=TEAL,label='Predicted RMS')
axs[0].set_xticks(ids,labels);axs[0].set(xlabel='Practice seed',ylabel='Distance (mm)',title='(a) Measured versus predicted')
axs[0].legend(fontsize=7,frameon=False);axs[0].set_ylim(0,.19)
for r,label,color in [('initial_tre_mm','Initial guess',GREY),('coarse_tre_mm','Coarse',TEAL),('actual_tre_mm','Final ICP',BLUE)]:
 axs[1].plot(ids,[x[r]['rms'] for x in batch['runs']],marker='o',ms=4,label=label,color=color)
axs[1].set_xticks(ids,labels);axs[1].set_yscale('log');axs[1].set(xlabel='Practice seed',ylabel='Actual TRE RMS (mm)',title='(b) Initialization and refinement');axs[1].legend(fontsize=7,frameon=False,loc='lower left',bbox_to_anchor=(0.0,1.0),ncol=3,columnspacing=.8,handlelength=1.0)
axs[1].set_title('(b) Initialization and refinement',pad=30)
for ax in axs:ax.grid(axis='y',alpha=.15)
fig.tight_layout(w_pad=1.4);save(fig,'practice_performance')

fig,axs=plt.subplots(1,2,figsize=(7.1,2.9))
idx=np.array([r['sample_index'] for r in valid])
axs[0].scatter(idx[used],residual[used],c=BLUE,s=13,label='Used (112)')
axs[0].scatter(idx[~used],residual[~used],c=RED,s=18,marker='x',label='MAD rejected (20)')
threshold=np.median(residual)+3*max(1.4826*np.median(abs(residual-np.median(residual))),.01)
axs[0].axhline(threshold,c=GREY,ls='--',lw=.8,label='Final MAD gate')
axs[0].set_yscale('log');axs[0].set(xlabel='Original placement index',ylabel='Surface residual (mm)',title='(a) All 132 measured samples')
axs[0].legend(fontsize=6.8,frameon=False,loc='lower left',bbox_to_anchor=(0,1.0),ncol=3,columnspacing=.8,handlelength=1.0)
axs[0].set_title('(a) All 132 measured samples',pad=27)
axs[1].hist(residual[used],bins=12,color=TEAL,edgecolor='white');axs[1].set(xlabel='Surface residual (mm)',ylabel='Used-sample count',title='(b) Residuals of accepted tips')
fig.tight_layout(w_pad=1.4);save(fig,'residuals')

fig,ax=plt.subplots(figsize=(6.8,2.5))
ax.plot(np.arange(1,len(replay.history)+1),replay.history,c=BLUE,marker='o',ms=2.5,lw=1.2)
ax.set(xlabel='ICP iteration',ylabel='Used-sample RMS (mm)',title='Saved headless observations: deterministic offline replay')
ax.grid(alpha=.18);fig.tight_layout();save(fig,'icp_convergence')

# Tables are generated directly from JSON to avoid copying numbers between sessions.
def write(name,text):
 lines=[line+chr(92) if line.endswith(chr(92)) and not line.endswith(chr(92)*2) else line for line in text.splitlines()]
 (TAB/name).write_text('\n'.join(lines)+'\n')
rows=[]
for i,r in enumerate(batch['runs'],1):
 t=r['actual_tre_mm']; rows.append(f"{i} / {r['seed']} & {t['rms']:.4f} & {t['max']:.4f} & {t['p90']:.4f} & {r['predicted_tre_mm']['rms']:.4f} & {r['residual_rms_mm']:.4f} & {r['t_wall_workflow_seconds']:.2f} \\")
write('practice_rows.tex','\n'.join(rows))
rows=[]
for i,r in enumerate(batch['runs'],1):
 o=r['outliers'];rows.append(f"{i} / {r['seed']} & {r['n_used']} & {o['tp']} & {o['fp']} & {o['fn']} & {o['precision']:.3f} & {o['recall']:.3f} & {r['n_icp_iterations']} \\")
write('outlier_rows.tex','\n'.join(rows))
rows=[]
for r in head['patches']: rows.append(f"{r['patch_id']} & {r['n_samples']} & {r['n_used']} & {r['n_rejected']} \\")
write('patch_rows.tex','\n'.join(rows))
rows=[]
for r in head['samples']:
 v=r['d_ref'];flag='used' if r['used'] else 'MAD'
 rows.append(f"{r['sample_index']} & {r['patch_id']} & {v[0]:.4f} & {v[1]:.4f} & {v[2]:.4f} & {r['residual_mm']:.5f} & {flag} \\")
write('sample_rows.tex','\n'.join(rows))
write('rejected_indices.tex',', '.join(str(r['sample_index']) for r in head['samples'] if not r['used']))
write('used_indices.tex',', '.join(str(r['sample_index']) for r in head['samples'] if r['used']))
C=np.array(head['eta_reg']['C_reg']); scale=np.array([.001]*3+[.01]*3);scaled=C/scale[:,None]/scale[None,:]
write('covariance_matrix.tex','\\\n'.join(' & '.join(f'{v:.4f}' for v in row) for row in scaled))
write('frame_matrix.tex','\\\n'.join(' & '.join(f'{v:.5f}' for v in row) for row in np.array(head['F_reg'])))
write('correction_vector.tex',' & '.join(f'{v:.6f}' for v in head['eta_reg']['mu']))
rms=float(np.sqrt(np.mean(residual[used]**2)))
evidence={'headless':head,'notebook_package':package,'practice_batch':batch,'benchmark':bench,
 'replay':{'kind':'offline deterministic replay of saved headless measurements','n_iter':replay.n_iter,'history':replay.history,'pose_max_abs_difference':float(abs(F-np.array(head['F_reg'])).max()),'used_residual_rms_mm':rms},
 'geometry':{'reference_markers_mm':ref.tolist(),'pointer_markers_mm':ptr.tolist(),'tip_mm':tip.tolist(),'selected_patch_ids':chosen,'reference_min_separation_mm':float(min(np.linalg.norm(a-b) for i,a in enumerate(ref) for b in ref[i+1:])),'pointer_min_separation_mm':float(min(np.linalg.norm(a-b) for i,a in enumerate(ptr) for b in ptr[i+1:]))},
 'inputs_sha256':{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [ROOT/'submission/verification/headless_report.json',ROOT/'submission/verification/package_execution.json',ROOT/'experiments/results/step8/step8_practice_summary.json',ROOT/'src/student/workflow.py',ROOT/'src/student/icp.py',ROOT/'src/student/uncertainty.py',ROOT/'src/student/closest_point.py']}}
(ROOT/'report/evidence/evidence_summary.json').write_text(json.dumps(evidence,indent=2)+'\n')
print(json.dumps({'assets':'six vector-PDF figures + generated tables','headless_used':int(used.sum()),'headless_surface_rms_mm':rms,'headless_MAD_threshold_mm':threshold,'headless_covariance_std':np.sqrt(np.diag(C)).tolist(),'replay_pose_difference':evidence['replay']['pose_max_abs_difference']}))

# Package alignment-safe data macros once, before document environments.
names={'practice_rows': 'PracticeRows', 'outlier_rows': 'OutlierRows', 'patch_rows': 'PatchRows', 'sample_rows': 'SampleRows', 'rejected_indices': 'RejectedIndices', 'used_indices': 'UsedIndices', 'covariance_matrix': 'CovarianceMatrix', 'frame_matrix': 'FrameMatrix', 'correction_vector': 'CorrectionVector'}
text='% Automatically generated from saved measured artifacts.\n'
for file,macro in names.items():
 text+=chr(92)+'newcommand{'+chr(92)+'Report'+macro+'}{%\n'+(TAB/(file+'.tex')).read_text().rstrip()+'%\n}\n'
(TAB/'data.tex').write_text(text)
