# Draws the img/c_*.jpg robot pictures from the CAD model. Written for a scratch folder: fix the paths before running.
import trimesh,pyvista as pv,numpy as np
from PIL import Image
D='/Users/sushil/dev/BioHORS/advantagescope/Robot_BioHORS_V3/'; pv.OFF_SCREEN=True
P=(-0.020396,0,0.287376); M=[]
for n in('model','model_0','model_1','model_2','model_3'):
    for g in trimesh.load(D+n+'.glb').dump():
        bc=getattr(getattr(g.visual,'material',None),'baseColorFactor',None)
        c=np.array([x/255 if x>1 else x for x in bc[:3]] if bc is not None else [.8]*3,float); c=.13+c*.87   # black parts lifted so they show
        m=pv.wrap(g).clean(); M.append((n,m,c,m.extract_feature_edges(35,boundary_edges=False,non_manifold_edges=False,manifold_edges=False)))
print(len(M),'parts',{tuple(np.round(c,2)) for _,_,c,_ in M}.__len__(),'colours')
def shot(name,pos,foc,zoom,size=(1500,1150),hood=0):
    pl=pv.Plotter(off_screen=True,window_size=size); pl.set_background('#8b929b',top='#c3c8ce')
    for n,m,c,e in M:
        if n=='model_3' and hood: m=m.rotate_y(hood,point=P); e=e.rotate_y(hood,point=P)
        pl.add_mesh(m,color=c,ambient=.28,diffuse=.85,specular=.25,specular_power=20)
        if e.n_points: pl.add_mesh(e,color='#101114',line_width=1.1)
    pl.camera_position=[pos,foc,(0,0,1)]; pl.camera.zoom(zoom); pl.enable_anti_aliasing('ssaa'); a=pl.screenshot(return_img=True); pl.close()
    i=Image.fromarray(a).convert('RGB'); i.thumbnail((1200,1200)); i.save(f'guide/docs/guides/source/img/c_{name}.jpg',quality=88)
f=(.05,0,.16)
shot('robot',(.95,-.85,.62),f,1.25,(1700,1250))
shot('turret',(.55,-.95,.62),(-.01,0,.27),2.1)
shot('shooter',(-.75,-.75,.55),(-.02,0,.28),2.3)
shot('hood_down',(.04,-1.2,.27),(.04,0,.27),2.6); shot('hood_up',(.04,-1.2,.27),(.04,0,.27),2.6,hood=-10)
shot('flower',(1.05,-.65,.55),(.17,0,.17),1.55)
shot('intake',(.95,-.12,.55),(.17,0,.06),2.1); shot('intake_top',(.2,-.001,1.0),(.2,0,.05),2.0)
shot('under',(.05,-.45,-1.0),(.05,0,.05),1.3); shot('back',(-1.0,-.5,.45),f,1.35)
shot('side',(.05,-1.3,.3),f,1.45); shot('top',(.05,-.001,1.3),(.05,0,.16),1.4)
