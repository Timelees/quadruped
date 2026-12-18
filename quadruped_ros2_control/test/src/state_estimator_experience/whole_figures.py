"""Python quantitative grids, 183 mm wide. Editable PDF/SVG, 600 dpi PNG.
Question: do methods with low absolute drift also limit local error across courses?
Read global translation and rotation together, then the two 1 m increments.
Red dashed tracks are run-specific references. Full XY panels preserve actual paths.
"""
import csv
import sys
from pathlib import Path

import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator, LogLocator, FuncFormatter, NullFormatter
import numpy as np
from audit_panel_alignment import require_matplotlib_panel_alignment
from whole_robot import METHODS, ROUTES, FLAT

mpl.rcParams.update({"font.family": "sans-serif", "font.sans-serif": ["Arial", "Helvetica", "DejaVu Sans"],'font.size':7,'pdf.fonttype':42,'svg.fonttype':'none',
                     'axes.linewidth':.65,'xtick.labelsize':6.5,'ytick.labelsize':6.5,'axes.labelsize':7,
                     'axes.edgecolor':'#354252','text.color':'#172739','axes.labelcolor':'#172739',
                     'axes.titleweight':'bold','axes.titlesize':7.5,'legend.fontsize':6.5,
                     'legend.frameon':False,'path.simplify':False})
LABELS=['Straight','Left turn','Right turn','Circle','Sinusoidal path','Four slippery patches',
        'Low friction','Added payload','IMU noise','Uneven ground','Lateral push']
PALETTE=['#284e87','#111827','#00897b','#9561ad','#5086af','#cb7918','#136886','#a44575','#608839']
STYLES=['-','-','-.','--',':','-','-','--','-.']
RED='#ce332a'
FIELDS=['ATE_pos','ATE_att','RPE_pos','RPE_att']


def export(fig,folder,name):
    qa=folder/'qa'
    qa.mkdir(exist_ok=True)
    fig.canvas.draw()
    require_matplotlib_panel_alignment(fig,json_out=qa/(name+'.alignment.json'),
                                       overlay_svg=qa/(name+'.alignment.svg'),
                                       tolerance_pt=1.5,gutter_tolerance_pt=1.5,strict=True)
    fig.savefig(folder/(name+'.pdf'),dpi=600)
    fig.savefig(folder/(name+'.svg'),dpi=600)
    fig.savefig(folder/(name+'.png'),dpi=600)
    fig.savefig(folder/(name+'.tiff'),dpi=600,pil_kwargs={'compression':'tiff_lzw'})
    plt.close(fig)


def panel(ax,i,title):
    ax.text(-.012,1.074,chr(97+i),fontsize=9,weight='bold',transform=ax.transAxes,va='baseline')
    ax.text(.075,1.074,title,fontsize=7.5,weight='bold',transform=ax.transAxes,va='baseline')
    ax.set_axisbelow(True)
    ax.grid(color='#dbe2e7',lw=.45)
    ax.tick_params(length=2.4,width=.6,pad=3)


def metrics(folder,rows):
    common=[r for r in ROUTES if all(rows[n,r]['status']=='ok' for n in METHODS)]
    fig,axes=plt.subplots(2,2,figsize=(183/25.4,151/25.4))
    fig.subplots_adjust(left=.146,right=.973,top=.853,bottom=.098,wspace=.48,hspace=.45)
    groups=[('Flat courses','#4889b0','o'),('Disturbances','#c17b37','^'),('Common-course mean','#142d42','D')]
    fig.legend([Line2D([],[],ls='',marker=m,color=c,ms=4) for _,c,m in groups],
               [g[0] for g in groups],ncol=3,loc='upper center',bbox_to_anchor=(.51,.995))
    titles=['Absolute position','Absolute attitude','Relative position over 1 m','Relative attitude over 1 m']
    for i,(ax,key) in enumerate(zip(axes.flat,FIELDS)):
        panel(ax,i,titles[i])
        ax.spines[['top','right']].set_visible(False)
        ax.grid(False,axis='y')
        ax.set_yticks(range(9),list(METHODS))
        ax.tick_params(axis='y',length=0)
        ax.set_ylim(8.6,-.6)
        for j,n in enumerate(METHODS):
            vals=[]
            for k,r in enumerate(ROUTES):
                row=rows[n,r]
                if row['status']!='ok':
                    continue
                value=1000*float(row[key])
                if value <= 0: raise ValueError("Log axes require strictly positive values")
                _,c,m=groups[int(r not in FLAT)]
                ax.scatter(value,j+(k-5)*.064,s=8,marker=m,c=c,lw=0,alpha=.85)
                if r in common:
                    vals.append(value)
            ax.scatter(np.mean(vals),j,s=20,marker='D',color=groups[-1][1],edgecolors='white',linewidth=.4,zorder=4)
        ax.set_xscale('log')
        ax.margins(x=.09)
        ax.xaxis.set_major_locator(LogLocator(base=10,subs=[1,2,5]))
        ax.xaxis.set_major_formatter(FuncFormatter(lambda x,pos:f'{x:g}'))
        ax.xaxis.set_minor_formatter(NullFormatter())
        ax.tick_params(which='minor',length=1.5)
        ax.set_xlabel(('ATE' if i<2 else 'RPE')+(' (mm)' if i%2==0 else ' (mrad)'))
    fig.text(.5,.017,f'One run per method and course    /    Means across {len(common)} shared courses    /    Logarithmic axes',ha='center',fontsize=6.5)
    export(fig,folder,'errors')


def tracks(folder,rows):
    xy={r:[] for r in ROUTES}
    with (folder.parent/'trajectory.csv').open() as f:
        data=csv.reader(f)
        next(data)
        for row in data:
            xy[row[0]].append([float(x) if x else np.nan for x in row[2:]])
    fig,axes=plt.subplots(4,3,figsize=(183/25.4,220/25.4))
    fig.subplots_adjust(left=.085,right=.974,top=.94,bottom=.064,hspace=.60,wspace=.37)
    for k,route in enumerate(ROUTES):
        ax=axes.flat[k]
        panel(ax,k,LABELS[k])
        a=np.asarray(xy[route]).reshape(-1,9,6)
        for j,name in enumerate(METHODS):
            ax.plot(a[:,j,3],a[:,j,4],lw=.75,c=PALETTE[j],ls=STYLES[j])
        for j in range(9):
            ax.plot(a[:,j,0],a[:,j,1],lw=.6,c=RED,ls=(0,(3,3)),alpha=.74)
        ax.set(xlabel='X (m)',ylabel='Y (m)')
        ax.tick_params(direction='in',right=True,top=True)
        ax.margins(.08)
        ax.xaxis.set_major_locator(MaxNLocator(4))
        ax.yaxis.set_major_locator(MaxNLocator(4))
        if route=='circle':
            ax.set_aspect('equal',adjustable='datalim')
        if any(rows[n,route]['status']!='ok' for n in METHODS):
            ax.text(.96,1.074,'*',transform=ax.transAxes,color=RED,ha='right',weight='bold')
    fig.delaxes(axes[-1,-1])
    handles=[Line2D([],[],ls='--',color=RED,lw=1.2,label='Gazebo truth')]+[
        Line2D([],[],ls=style,color=c,lw=1.2,label=n) for style,c,n in zip(STYLES,PALETTE,METHODS)]
    fig.legend(handles=handles,loc='center left',bbox_to_anchor=(.731,.146),handlelength=2.6,labelspacing=.53)
    fig.text(.5,.012,'Red dashes show each run’s Gazebo truth.    * Uneven ground includes drift after the OPESKF+STA safety stop.',fontsize=6.5,ha='center')
    export(fig,folder,'trajectory')


if __name__=='__main__':
    root=Path(sys.argv[1])
    folder=root/'figures'
    folder.mkdir(exist_ok=True)
    with (root/'results/metrics.csv').open() as f:
        rows={(r['method'],r['route']):r for r in csv.DictReader(f)}
    metrics(folder,rows)
    tracks(folder,rows)
