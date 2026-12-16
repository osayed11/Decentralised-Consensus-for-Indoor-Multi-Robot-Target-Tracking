from analyse import *
fig, axes=plt.subplots(2,2,figsize=(11,7.4),layout='constrained')
blue,orange,green='#2057A3','#B4461C','#007566'
for ax in axes.flat:
    ax.spines[['top','right','left']].set_visible(False)
    ax.grid(axis='y',color='#dde3ea')
    ax.set_axisbelow(True)
    ax.tick_params(length=0,pad=6)
def err(ax,x,y,col,lab):
    ar=np.array([ci(v)[1:] for v in y])
    ax.errorbar(x,ar[:,0],yerr=ar[:,2]-ar[:,0],marker='o',capsize=3,color=col,label=lab,lw=1.8)
ax=axes[0,0]
for i,st in enumerate([I,C,D]):
    n,u,l,h=ci(get(st).rmse_mean)
    ax.bar(i,u,color=['#6A7688',blue,green][i],width=.6,yerr=h-u,capsize=4)
    ax.text(i,1,f'{u:.2f}',ha='center',color='white',weight='bold')
ax.set_xticks(range(3),['Independent','Centralised','Decentralised'])
ax.set(title='Normal operation · 50 seeds',ylabel='Tracking RMSE (m)')
ax=axes[0,1]
for c,col in [('baseline',blue),('outage',orange),('crash',green)]:
    a=get(C,c,20)
    err(ax,range(3),[a[k] for k in ['rmse_0_100','rmse_100_160','rmse_160_300']],col,c.capitalize())
ax.set_xticks(range(3),['0–100','100–160','160–300'])
ax.set(title='Centralised tracking · 20 matched seeds',xlabel='Simulation interval (s)',ylabel='Interval RMSE (m)')
ax.legend(frameon=False,fontsize=8,loc='upper left',ncol=3)
ax.set_ylim(0,ax.get_ylim()[1]*1.18)
ax=axes[1,0]
for j,col,lab in [(1,blue,'Centralised'),(2,green,'Decentralised')]:
    err(ax,[r[0]*100 for r in loss],[r[j].rmse_mean for r in loss],col,lab)
ax.legend(frameon=False,fontsize=9,ncol=2,loc='upper left')
ax.set(title='Packet loss · 20 matched seeds',xlabel='Loss probability (%)',ylabel='Tracking RMSE (m)')
ax.set_ylim(top=ax.get_ylim()[1]+.4)
ax=axes[1,1]
for k,col in [(1,orange),(3,blue)]:
    z=g[g.confirm==k]
    ax.plot(range(len(z)),100*z.false/z.good,'o-',label=f'Confirm {k}',color=col)
ax.set_xticks(range(len(z)),[f'{p:g}' for p in z.p],rotation=25)
ax.legend(frameon=False)
ax.set(title='Coordinator gate · 20 matched seeds',xlabel='Gate probability',ylabel='False resets per good prior (%)')
fig.suptitle('Indoor target tracking  /  Centralised fusion',fontsize=16,weight='bold')
fig.supxlabel('Error bars show pointwise 95% confidence intervals across seeds. Gate rates pool eligible decisions.',fontsize=9)
fig.savefig(out/'tracking.png',dpi=200)
fig.savefig(out/'preview.png',dpi=85)
fig.savefig(out/'tracking.pdf')

