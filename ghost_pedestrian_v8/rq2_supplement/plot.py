"""Render the two paper figures from the exported CSV tables."""
import csv
from pathlib import Path
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

ROOT = Path(__file__).resolve().parent
mpl.rcParams.update({'font.size':10,'pdf.fonttype':42,'font.family':'DejaVu Sans',
                     'text.color':'#162d41','axes.labelcolor':'#162d41'})
blue, gold, gray, dark = '#155983','#e9a43b','#c6d2db','#162d41'


def rows(name):
    with (ROOT/'results'/name).open(encoding='utf-8') as f:
        return list(csv.DictReader(f))


def save(fig, name):
    (ROOT/'figures').mkdir(exist_ok=True)
    for ext in ('pdf','png'):
        fig.savefig(ROOT/'figures'/(name+'.'+ext),dpi=320,bbox_inches='tight',
                    pad_inches=.11,metadata={'CreationDate':None} if ext=='pdf' else {})
    plt.close(fig)


def bypass():
    fig, ax = plt.subplots(figsize=(6.7,2.6))
    table = rows('c2_routes.csv')
    detour = [r for r in table if r['route']=='local_bypass']
    direct = [r for r in table if r['route']=='direct'][6:9]
    def draw(seq,color,style):
        ax.plot([float(r['v']) for r in seq],[float(r['dt']) for r in seq],
                lw=2.6,c=color,ls=style,zorder=1)
    draw(direct,'#a26105','--')
    draw(detour,blue,'-')
    for r in detour+[direct[1]]:
        h = r['state']=='H'
        x,y = float(r['v']),float(r['dt'])
        ax.scatter(x,y,s=2600,c=blue if h else gold,marker='o' if h else 's',zorder=3)
        ax.text(x,y,r['state']+'\n'+r['k']+'/'+r['n'],ha='center',va='center',
                color='white' if h else dark,weight='bold',fontsize=10,zorder=4)
    ax.set(xlim=(6.685,7.065),ylim=(.127,.62),xticks=[6.75,6.875,7],
           xticklabels=['6.750','6.875','7.000'],yticks=[.25,.5],yticklabels=['+0.25','+0.50'],
           xlabel='Target ego speed (m/s)',ylabel='Arrival offset (s)')
    ax.tick_params(length=0,pad=5)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.legend(handles=[Line2D([0],[0],color=blue,lw=2.6,label='Confirmed bypass'),
                       Line2D([0],[0],color='#a26105',ls='--',lw=2.6,label='Unresolved direct path')],
              loc='lower center',bbox_to_anchor=(.5,1),ncol=2,frameon=False)
    save(fig,'c2_bypass')


def compare():
    table = rows('blocks.csv')
    fig, axes = plt.subplots(1,2,figsize=(8.4,2.25))
    fig.subplots_adjust(wspace=.48)
    for i,ax in enumerate(axes):
        ax.set(xlim=(0,1),ylim=(-.48,1.48),yticks=[1,0],yticklabels=['D1','D2'],xticks=[])
        ax.set_title(['(a) High-node overlap','(b) Shared endpoint pairs'][i],fontsize=11,
                     weight='bold',color=dark,pad=12)
        for s in ax.spines.values():
            s.set_visible(False)
        ax.tick_params(length=0)
        for y,r in zip([1,0],table):
            a,b = (int(r['common_H']),int(r['union_H'])) if not i else (int(r['both_confirmed']),int(r['pairs']))
            ax.barh(y,1,height=.45,color=gray if not i else gold)
            ax.barh(y,a/b,height=.45,color=blue)
            if i:
                ax.text(a/b/2,y,str(a),ha='center',va='center',color='white',weight='bold')
                if b>a:
                    ax.text(.5+a/b/2,y,str(b-a),ha='center',va='center',weight='bold')
            else:
                ax.text(.97,y,f'{a}/{b}   J = {a/b:.3f}',ha='right',va='center',weight='bold')
        names = [('Shared H','One system H only'),('Both confirmed','LEAD confirmed, VAD unresolved')][i]
        ax.legend([mpl.patches.Patch(color=blue),mpl.patches.Patch(color=gold if i else gray)],
                  names,loc='upper left',bbox_to_anchor=(-.04,.03),frameon=False,fontsize=9)
    save(fig,'overlap_pairs')


if __name__=='__main__':
    bypass()
    compare()
