# Draws the graphs in img/*.svg. Written for a scratch folder: fix the paths before running.
import numpy as np, matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt, matplotlib.patches as mp, json, csv, os
plt.rcParams.update({'font.family':'Helvetica Neue','font.size':12,'axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#777','svg.fonttype':'path','axes.titleweight':'bold','axes.titlelocation':'left'})
P,O,G,R,B,K='#6d28d9','#e08a00','#15803d','#dc2626','#2563eb','#333'
S='guide/TeamCode/build/sim/'
def save(n): plt.savefig(f'gd/img/{n}.svg',bbox_inches='tight',pad_inches=.06); plt.close()
D=[36,40,44,48,52,56,60,64,68,72];H=[15,15,17,18,19,21,23,24,25,25];M=[3180,3180,3190,3220,3250,3270,3280,3320,3330,3350]
pos=[.5-(25-h)/300 for h in H]
# table graph
f,a=plt.subplots(1,3,figsize=(11,3.3))
for x,y,c,t,u in ((a[0],H,P,'Hood angle','degrees back'),(a[1],pos,R,'Hood servo number','servo position'),(a[2],M,O,'Shooter speed','rpm')):
    x.plot(D,y,'-o',color=c,lw=2.5); x.set_title(t); x.set_ylabel(u); x.set_xlabel('distance to the cell (inches)'); x.grid(alpha=.25)
plt.tight_layout(); save('table')
# interpolation
f,x=plt.subplots(figsize=(7,3.1)); x.plot([44,48,52],[17,18,19],'o-',color=P,lw=2.5,ms=9); x.plot([46,46,43],[16.6,17.5,17.5],'--',color=O,lw=2); x.plot(46,17.5,'D',color=O,ms=10)
x.annotate('Robot is at 46 in: halfway\nbetween the two rows, so\nthe hood goes to 17.5 deg',(46,17.5),(47.6,16.75),arrowprops=dict(arrowstyle='->',color=K)); x.set(xlabel='distance (inches)',ylabel='hood (degrees)',xlim=(43,53),ylim=(16.6,19.3)); x.grid(alpha=.25); save('interp')
# shooter model: first-order wheel, delayed and averaged reading
TOP=1889.1*60/28
def sim(kP=.02,kD=.0006,kF=1.,bb=100,T=4,target=3120,shots=(),tau=.75,dt=.005,delay=.0,shot=130,v0=0):
    n=int(T/dt); v=v0; hist=[v0]*200; out=[]; pw=0; prev=v0; d=0; nxt=list(shots); t=0; p=0
    for i in range(n):
        t=i*dt
        if nxt and t>=nxt[0]: v-=shot; nxt.pop(0)
        if i%4==0:
            m=np.mean(hist[-int(delay/dt)-5:-int(delay/dt) or None]); d=.6*(-(m-prev)/.02)+.4*d; prev=m; e=target-m
            p=kF*target/TOP+kP*e*28/28+kD*d
            if bb and abs(e)>bb: p=1. if e>0 else 0.
            p=min(1,max(0,p))
        v+=(p*TOP-v)/tau*dt; hist.append(v); out.append((t,v,p))
    return np.array(out).T
def pl(x,r,c,l=None,**k): x.plot(r[0],r[1],color=c,lw=2.2,label=l,**k)
def base(x,T,t,tg=3120): x.axhspan(tg-50,tg+50,color=G,alpha=.13); x.axhline(tg,color=G,ls='--',lw=1.3); x.set_title(t); x.set_xlabel('seconds'); x.set_xlim(0,T); x.grid(alpha=.2)
f,a=plt.subplots(1,3,figsize=(11,3.1),sharey=True)
for x,k,t,c in ((a[0],.0002,'kP too LOW: slow to come back',O),(a[1],.0035,'kP GOOD: quick, then steady',G),(a[2],.075,'kP too HIGH: it rings',R)):
    base(x,3,t); pl(x,sim(kP=k,kD=0,bb=0,T=3,shots=(.5,),shot=330,v0=3120),c); x.set_ylim(2700,3400)
a[0].set_ylabel('wheel rpm'); plt.tight_layout(); save('kp')
f,a=plt.subplots(1,3,figsize=(11,3.1),sharey=True)
for x,k,t,c in ((a[0],.85,'kF too LOW: settles under',O),(a[1],1.,'kF GOOD: settles on the line',G),(a[2],1.12,'kF too HIGH: settles over',R)):
    base(x,4.5,t); pl(x,sim(kP=0,kD=0,kF=k,bb=0,T=4.5),c); x.set_ylim(0,3900)
a[0].set_ylabel('wheel rpm'); plt.tight_layout(); save('kf')
f,x=plt.subplots(figsize=(9.5,3.3)); base(x,2.5,'Bang-bang: the same wheel, spun up from 500 rpm'); pl(x,sim(kD=0,kP=.0003,bb=0,T=2.5,v0=500),O,'PIDF only (soft kP)'); pl(x,sim(kD=0,kP=.0035,bb=100,T=2.5,v0=500),P,'with bangBangRpm = 100'); x.legend(frameon=False,loc='lower right'); x.set_ylabel('wheel rpm'); x.set_ylim(400,3500); save('bang')
f,x=plt.subplots(figsize=(10,3.4)); r=sim(kD=0,kP=.0035,T=3,shots=(.6,1.0,1.4,1.8),shot=300,v0=3120); base(x,3,'4 pollen shot in a row'); pl(x,r,P); x.set_ylim(2700,3300); x.set_ylabel('wheel rpm')
i=np.argmin(np.where(r[0]>1.7,r[1],9e9)); x.annotate('the DIP: a pollen takes\nenergy from the wheel',(r[0][i],r[1][i]),(2.15,2800),arrowprops=dict(arrowstyle='->')); x.annotate('RECOVERY: back in the\ngreen before the next pollen',(.85,3085),(.1,2725),arrowprops=dict(arrowstyle='->')); save('dip')
# spin-up annotated
f,x=plt.subplots(figsize=(9.5,3.3)); r=sim(kD=0,kP=.0035,T=3,v0=0); base(x,3,'What a good spin-up looks like'); pl(x,r,P); x.set_ylim(0,3700); x.set_ylabel('wheel rpm'); x.text(.35,900,'spinning up',color=P); x.annotate('target (green line)\nand the +-50 rpm band',(2.2,3120),(1.9,2100),arrowprops=dict(arrowstyle='->')); save('good')
# field
F=json.load(open('/Users/sushil/dev/BioHORS/autos/field/biobuzz.field.json')); W=70.674
def field(x,blue=True,light=False):
    x.add_patch(mp.Rectangle((-W,-W),2*W,2*W,fc='#f4f2f8',ec=K,lw=2.5))
    for g in np.arange(-47.1,48,23.56): x.plot([g,g],[-W,W],color='#ddd8e6',lw=.8); x.plot([-W,W],[g,g],color='#ddd8e6',lw=.8)
    for s,c in ((-1,R),(1,B)):
        x.add_patch(mp.Rectangle((s*12.75-10,-18.58),20,37.16,fc=c,alpha=.14,ec=c,lw=1.5))
        for yy in (14.2,-14.2): x.add_patch(mp.Rectangle((s*12.75-10,yy-4.4),20,8.8,fc=c,alpha=.18,ec='none'))
    x.add_patch(mp.Rectangle((-70.674,23.907),11.573,22.692,fc=R,alpha=.15,ec=R,ls='--')); x.add_patch(mp.Rectangle((59.101,-46.599),11.573,22.692,fc=B,alpha=.15,ec=B,ls='--'))
    for fx,fy in ((-24,68.5),(-68.5,-24),(68.5,24),(24,-68.5)): x.add_patch(mp.Circle((fx,fy),2.6,fc='#f9a8d4',ec='#be185d'))
    for k in range(4): x.add_patch(mp.Circle((-69.2+2.9*k,-69.2),1.4,fc='#facc15',ec=K,lw=.5)); x.add_patch(mp.Circle((69.2-2.9*k,69.2),1.4,fc='#facc15',ec=K,lw=.5))
    x.set_aspect('equal'); x.set_xlim(-74,74); x.set_ylim(-74,74); x.axis('off')
def bot(x,px,py,h,c=P,a=.25,l=None):
    ca,sa=np.cos(h),np.sin(h); q=[(9.89,6.61),(9.89,-6.61),(-7.02,-6.61),(-7.02,6.61)]
    x.add_patch(mp.Polygon([(px+u*ca-v*sa,py+u*sa+v*ca) for u,v in q],fc=c,alpha=a,ec=c)); x.add_patch(mp.Polygon([(px+u*ca-v*sa,py+u*sa+v*ca) for u,v in q],fill=False,ec=c,lw=1.6))
    x.annotate('',(px+13*ca,py+13*sa),(px,py),arrowprops=dict(arrowstyle='-|>',color=c,lw=2)); x.plot(px,py,'o',color=c,ms=4)
f,x=plt.subplots(figsize=(6.6,6.6)); field(x); x.annotate('',(52,0),(0,0),arrowprops=dict(arrowstyle='-|>',color=G,lw=3)); x.annotate('',(0,52),(0,0),arrowprops=dict(arrowstyle='-|>',color=G,lw=3)); x.plot(0,0,'o',color=G,ms=11)
x.text(38,3,'+X (to BLUE)',color=G,weight='bold'); x.text(2.5,48,'+Y (away from audience)',color=G,weight='bold'); x.text(3,-8,'(0, 0) = field centre',color=G,weight='bold')
bot(x,-13,-63.4,np.pi/2); x.text(-4,-60,'START: x -13, y -63.4\nheading 90 (facing up)',color=P,weight='bold',fontsize=10.5)
x.text(-56,51,'RED loading\nzone (park)',color=R,ha='center',fontsize=10); x.text(-12.75,22,'RED hive',color=R,ha='center',weight='bold'); x.text(12.75,22,'BLUE hive',color=B,ha='center',weight='bold'); x.text(-24,60,'flower 1',ha='center',color='#9d174d',fontsize=10); x.text(-62,-24,'flower 0',va='center',color='#9d174d',fontsize=10); x.text(-55,-66,'garden pollen',fontsize=10,color='#92400e',va='bottom')
save('field')
# heading dial
f,x=plt.subplots(figsize=(3,3)); x.add_patch(mp.Circle((0,0),1,fill=False,ec=K,lw=2))
for d,t in ((0,'0'),(90,'90'),(180,'180'),(270,'-90')):
    q=np.radians(d); x.annotate('',(.95*np.cos(q),.95*np.sin(q)),(0,0),arrowprops=dict(arrowstyle='-|>',color=P,lw=2.2)); x.text(1.22*np.cos(q),1.22*np.sin(q),t,ha='center',va='center',weight='bold',fontsize=15)
x.set_xlim(-1.45,1.45); x.set_ylim(-1.45,1.45); x.axis('off'); x.set_aspect('equal'); save('dial')
# shooting test spots along the hive's line, south side
f,x=plt.subplots(figsize=(6.2,6.2)); field(x); c=(-12.75,-14.2) 
cy=9.264; c=(-12.75,-cy)
def spot(d,px): return px,-cy-np.sqrt(d*d-(px+12.75)**2)
for d,px,col in ((40,-12.75,G),(52,-24,O),(70,-60,R)):
    X,Y=spot(d,px); print('spot',d,round(X,1),round(Y,1)); x.plot([c[0],X],[c[1],Y],'--',color=col,lw=2); bot(x,X,Y,np.pi/2,col); x.text(X+(12 if d!=70 else 11),Y,f'{d} in',color=col,weight='bold',fontsize=13,va='center')
x.plot(*c,'*',color=R,ms=18); x.text(-12.75,24,'aim point: middle of\nthe cell that is UP',ha='center',fontsize=10.5); save('spots')
# auto zone
f,x=plt.subplots(figsize=(6,6)); field(x); g=np.linspace(-W+7,-3,170); gy=np.linspace(-W+7,W-7,330); X,Y=np.meshgrid(g,gy)
Z=np.zeros_like(X)
for s in (1,-1): r=np.hypot(X+12.75,Y-s*cy); Z+=((r>=40)&(r<=58)&(s*Y>21.58))
x.contourf(X,Y,Z,levels=[.5,2],colors=[G],alpha=.4); x.text(-40,0,'Not here:\nbeside the hive',ha='center',color=R,weight='bold'); 
bot(x,-13,-63.4,np.pi/2); bot(x,-24,49,0); save('zone')

# hood map
rows=list(csv.DictReader(open(S+'shot-map.csv')))
f,a=plt.subplots(1,2,figsize=(10.5,5.4))
for x,k,cm,t in ((a[0],'hood_pos','viridis','Hood servo number the code picks'),(a[1],None,None,'Did the simulated shot go in?')):
    field(x); x.set_xlim(-73,3); x.set_ylim(-73,73); x.set_title(t)
    X=[float(r['x']) for r in rows]; Y=[float(r['y']) for r in rows]
    if k: q=x.scatter(X,Y,c=[float(r[k]) for r in rows],cmap=cm,s=62,marker='s'); plt.colorbar(q,ax=x,shrink=.75)
    else:
        col=[G if r['safe_of_6']=='6' and r['scores']=='1' else O if r['scores']=='1' else R for r in rows]; x.scatter(X,Y,c=col,s=62,marker='s')
        for n,cc in (('in, with room for error',G),('in, but only just',O),('miss',R)): x.scatter([],[],c=cc,marker='s',s=62,label=n)
        x.legend(loc='center left',fontsize=9.5,frameon=True,bbox_to_anchor=(-.02,.5))
plt.tight_layout(); save('map'); print('map',len(rows),sum(r['scores']=='1' for r in rows),sum(r['safe_of_6']=='6' and r['scores']=='1' for r in rows),'2000:',sum(r['scores_at_2000rpm']=='1' for r in rows))
# practice auto: route + timeline
T=[r for r in csv.DictReader(open(S+'practice-auto-red-physics.trace.csv')) if float(r['t'])>=0 and r['step'] not in ('null','INIT')]
cols={'SHOOT_PRELOADS':G,'TO_GARDEN':P,'SWEEP_GARDEN':O,'LEAVE_GARDEN':P,'TO_NORTH':'#a78bfa','SHOOT_GARDEN':G,'PARK':B,'DONE':'#999'}
seg=[]
for r in T:
    if not seg or seg[-1][0]!=r['step']: seg.append([r['step'],float(r['t']),float(r['t'])])
    seg[-1][2]=float(r['t'])
print(seg)
f,x=plt.subplots(figsize=(6.6,6.6)); field(x)
for n,a0,b0 in seg:
    q=[r for r in T if r['step']==n]; x.plot([float(r['x']) for r in q],[float(r['y']) for r in q],color=cols[n],lw=4)
for n,t0,l,dx,dy in (('SHOOT_PRELOADS',0,'1 SHOOT_PRELOADS',12,8),('SWEEP_GARDEN',-1,'3 SWEEP',14,-7),('SHOOT_GARDEN',-1,'6 SHOOT_GARDEN',12,-13),('DONE',-1,'7 PARK (automatic)',12,-14)):
    q=[r for r in T if r['step']==n][t0]; X,Y,h=float(q['x']),float(q['y']),float(q['heading']); bot(x,X,Y,h,cols[n]); x.text(X+dx,Y+dy,l,color=K,weight='bold',fontsize=11)
x.text(-44,-51,'2 TO_GARDEN',color=P,weight='bold',fontsize=11); x.text(-50,-30,'4, 5 up the lane',color=P,weight='bold',fontsize=11)
save('route')
f,x=plt.subplots(figsize=(10.5,3.2))
for i,(n,a0,b0) in enumerate(seg[:-1]): x.barh(-i,b0-a0,left=a0,color=cols[n]); x.text(b0+.25,-i,f'{n}  {b0-a0:.1f} s',va='center',fontsize=11)
x.axvspan(26,30,color=R,alpha=.15); x.text(28,-3,'last 4 s:\nPARK\nno matter\nwhat',ha='center',va='center',color=R,weight='bold'); x.set_xlim(0,30); x.set_yticks([]); x.set_xlabel('seconds of the 30 second auto'); x.spines['left'].set_visible(False); x.grid(axis='x',alpha=.25); save('gantt')
# together / when timing
f,x=plt.subplots(figsize=(10,2.7)); i0=[s for s in seg if s[0]=='TO_GARDEN'][0]; tt=[float(r['t']) for r in T if r['step']=='TO_GARDEN' and np.hypot(float(r['x'])+36,float(r['y'])+59.8)<=12][0]
x.barh(1,i0[2]-i0[1],left=i0[1],color=P); x.text(i0[1]+.05,1,'drive to GARDEN_START',color='w',va='center',weight='bold')
x.barh(0,tt-i0[1],left=i0[1],color='#ddd'); x.text(i0[1]+.05,0,'waiting: more than 12 in away',va='center')
x.barh(0,i0[2]-tt,left=tt,color=G); x.text(tt+.03,0,'intake ON',color='w',va='center',weight='bold'); x.axvline(tt,color=O,lw=2.5,ls='--'); x.text(tt+.03,1.62,'now 12 in from GARDEN_START',color=O,weight='bold')
x.set_ylim(-.6,1.9); x.set_yticks([]); x.set_xlabel('seconds since the auto started'); x.spines['left'].set_visible(False); save('when')
# speeds by row, worked example of RPM_SCALE and one-row fix
f,a=plt.subplots(1,2,figsize=(10.5,3.3),sharey=True)
a[0].plot(D,M,'--o',color='#999',label='before'); a[0].plot(D,[m*1.02 for m in M],'-o',color=O,lw=2.5,label='shotTableSpeedScale = 1.02'); a[0].set_title('ALL distances short: scale'); a[0].legend(frameon=False)
M2=list(M); M2[7]=3335;M2[8]=3360;M2[9]=3380; a[1].plot(D,M,'--o',color='#999',label='before'); a[1].plot(D,M2,'-o',color=O,lw=2.5,label='rows 68, 72 up 30; row 64 up 15'); a[1].set_title('ONE distance short: change its rows'); a[1].legend(frameon=False)
for x in a: x.set_xlabel('distance (inches)'); x.grid(alpha=.25)
a[0].set_ylabel('rpm'); plt.tight_layout(); save('fix')
