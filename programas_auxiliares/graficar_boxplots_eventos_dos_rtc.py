#!/usr/bin/env python3
"""Boxplot con los dos RTC (calibrado y corregido por Kalman) ante eventos físicos comunes."""
import argparse
import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

TICK_US = 1e6 / 32768
SERIES = [('diferencia_rtc_us', 'RTC calibrado', '#E58B35'),
          ('diferencia_kalman_us', 'RTC corregido por Kalman', '#8E44AD')]

def plot(series, labels, colors, title, filename, out, ylim, figsize):
    fig, ax = plt.subplots(figsize=figsize, layout='constrained')
    bp = ax.boxplot(series, widths=.45, patch_artist=True, whis=1.5,
                    showfliers=False,
                    medianprops={'color':'#202020','linewidth':1.8},
                    whiskerprops={'color':'#555555'}, capprops={'color':'#555555'})
    for i, (v, color, box) in enumerate(zip(series, colors, bp['boxes']),1):
        box.set(facecolor=color, alpha=.27, edgecolor=color, linewidth=1.6)
        ax.scatter(i+np.linspace(-.15,.15,len(v)), v, s=34, color=color,
                   edgecolor='white', linewidth=.5, zorder=4)
    ax.set_xticks(range(1,len(series)+1), labels)
    ax.axhline(0,color='.45',lw=1,ls='--',zorder=0)
    for y in (-TICK_US,TICK_US):
        ax.axhline(y,ls=':',color='.35',lw=1.25,zorder=1)
    ax.grid(axis='y',alpha=.23); ax.set_axisbelow(True)
    ax.spines[['top','right']].set_visible(False)
    ax.set(title=title, ylabel='Diferencia temporal P1 − P2 (µs)', ylim=ylim)
    ax.legend(handles=[
        Line2D([],[],color='.45',ls='--',label='0 µs'),
        Line2D([],[],color='.35',ls=':',label='±1 tick (30,52 µs)')], loc='upper right')
    for ext in ('png','svg'):
        fig.savefig(out/f'{filename}.{ext}',dpi=300,bbox_inches='tight')
    plt.close(fig)

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('csv',type=Path,help='CSV de eventos (separador ;)')
    ap.add_argument('--salida',type=Path,default=Path('boxplots_eventos_dos_rtc'))
    a=ap.parse_args(); a.salida.mkdir(parents=True,exist_ok=True)
    with a.csv.open(encoding='utf-8-sig',newline='') as f:
        rows=list(csv.DictReader(f,delimiter=';'))
    data=[np.array([float(r[k]) for r in rows if r[k].strip() not in ('','-','—')]) for k,_,_ in SERIES]
    plt.rcParams.update({'font.size':11,'axes.titlesize':13,'axes.labelsize':11,'svg.fonttype':'none'})
    labels=[f'{name}\n(n = {len(v)})' for (_,name,_),v in zip(SERIES,data)]
    colors=[c for _,_,c in SERIES]
    plot(data, labels, colors,
         'Diferencias temporales entre prototipos ante eventos físicos comunes',
         'Boxplot_dos_RTC_eventos', a.salida, (-50,250), (8.0,5.1))
    for (_,name,_),v in zip(SERIES,data):
        print(name, len(v), np.percentile(v,[0,25,50,75,100]), 'MAE', np.mean(abs(v)))

if __name__=='__main__':
    main()
