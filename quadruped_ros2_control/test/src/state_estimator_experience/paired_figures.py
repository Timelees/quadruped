"""One independent figure per metric and per trajectory, from delivered tables."""
import csv
from pathlib import Path
import sys
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from metrics import FIELDS
from whole_robot import METHODS, ROUTES

LABELS = ['Straight','Left turn','Right turn','Circle','Sine curve','Slippery patches',
          'Low friction','Payload','IMU noise','Uneven ground','Push']
COLORS = ['#2456be','#171c23','#00957b','#9c53ad','#419cc2','#db781c','#244a64','#bf4274','#658921']
MARKS = ['^','D','s','v','o','P','X','<','>']
STYLES = ['-','-','-.','--',':','-','--','-.',':']
mpl.rcParams.update({'pdf.fonttype':42,'svg.fonttype':'none','font.size':8,'axes.labelsize':9,
                     'axes.edgecolor':'#273340','axes.linewidth':.75,'legend.frameon':False,
                     'legend.fontsize':8,'path.simplify':False,'axes.axisbelow':True})


def canvas():
    fig,ax=plt.subplots(figsize=(183/25.4,114/25.4))
    fig.subplots_adjust(left=.114,right=.972,bottom=.142,top=.80)
    ax.tick_params(direction='in',top=True,right=True,pad=5)
    ax.grid(axis='y',color='#dae1e6',linewidth=.45)
    return fig,ax


def finish(fig,ax,path):
    handles,labels=ax.get_legend_handles_labels()
    fig.legend(handles,labels,ncol=5,loc='upper center',bbox_to_anchor=(.53,.992),
               handlelength=2.4,columnspacing=1.25,labelspacing=.85)
    fig.canvas.draw()
    for label in [ax.xaxis.label,ax.yaxis.label,*ax.get_xticklabels(),*ax.get_yticklabels(),*fig.legends]:
        if label in ax.get_xticklabels() and not ax.get_xlim()[0]<=label.get_position()[0]<=ax.get_xlim()[1]: continue
        if label in ax.get_yticklabels() and not ax.get_ylim()[0]<=label.get_position()[1]<=ax.get_ylim()[1]: continue
        box=label.get_window_extent()
        if box.width and not (fig.bbox.contains(*box.p0) and fig.bbox.contains(*box.p1)):
            raise ValueError(f'Clipped text in {path}')
    for ext in ('.pdf','.png','.svg'):
        fig.savefig(path.with_suffix(ext),dpi=600)
    plt.close(fig)


def plot(out):
    folder=out/'figures'
    folder.mkdir(exist_ok=True)
    with (out/'results/metrics.csv').open() as f:
        scores={(v['method'],v['route']):v for v in csv.DictReader(f)}
    for key in FIELDS:
        fig,ax=canvas()
        fig.subplots_adjust(bottom=.21)
        x=np.arange(1,len(ROUTES)+1)
        for j,name in enumerate(METHODS):
            vals=[1000*float(scores[name,r][key]) for r in ROUTES]
            ax.plot(x,vals,label=name,color=COLORS[j],marker=MARKS[j],lw=1.2,
                    ls=STYLES[j],ms=4.8,mec='white',mew=.35)
        ax.set_xticks(x,['%d\n%s'%(i,label.replace(' ','\n')) for i,label in enumerate(LABELS,1)])
        ax.tick_params(axis='x',labelsize=7)
        ax.set_xlim(.65,11.35)
        ax.set_ylim(bottom=0)
        ax.set_xlabel('Trajectory ID',labelpad=6)
        ax.set_ylabel(key.replace('_',' ')+(' (mm)' if key.endswith('pos') else ' (mrad)'))
        finish(fig,ax,folder/key)

    tracks={r:[] for r in ROUTES}
    with (out/'trajectory.csv').open() as f:
        reader=csv.reader(f)
        next(reader)
        for r,t,*row in reader:
            tracks[r].append(row)
    for k,r in enumerate(ROUTES):
        a=np.asarray(tracks[r],float).reshape(-1,10,3)
        fig,ax=canvas()
        ax.plot(*a[:,0,:2].T,label='Gazebo truth',ls=(0,(4,3)),lw=1.0,c='#d1262a',zorder=6)
        for j,name in enumerate(METHODS):
            ax.plot(*a[:,j+1,:2].T,label=name,c=COLORS[j],ls=STYLES[j],lw=.85,
                    marker=MARKS[j],markevery=(int(len(a)*(j+1)/100),len(a)//9),
                    ms=3.3,mew=.3,mec='white')
        ax.set(xlabel='X (m)',ylabel='Y (m)')
        ax.set_title(f'{k+1}   {LABELS[k]}',loc='left',fontsize=9,weight='bold',pad=7)
        ax.margins(.055)
        if r=='circle':
            ax.set_aspect('equal',adjustable='box')
        finish(fig,ax,folder/f'{k+1:02}_{r}')


if __name__=='__main__':
    plot(Path(sys.argv[1]))
