#!/usr/bin/env python3
"""Boxplots de diferencias temporales GNSS–RTC y entre prototipos.
Uso: python3 graficar_comparacion_prototipos_final.py logs_finales.zip eventos_fisicos.csv
La entrada debe contener el log reconstruido del 09/11, no el original.
El CSV de eventos fija la selección y emparejamiento de los eventos físicos.
Figura 5.28 del Borrador (7): diferencias_prototipos_boxplot.png (con signo).
Variante absoluta: separacion_prototipos_boxplot.png (sin rombo del MAE).
No modifica los logs ni vuelve a entrenar Kalman.
Requiere numpy y matplotlib.
"""
import argparse
import csv
import io
import json
import re
from collections import defaultdict
from datetime import datetime
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

CORRIDAS = ('20261109_090458', '20261121_115436', '20261121_154728',
            '20261122_094359', '20261123_181142', '20261124_092859', '20261127_190850')
EVENTOS = ('20261103_174206', '20261121_115436', '20261127_190850')
PATRON = re.compile(r'log_(\d{8}_\d{6})_(?:esp32-)?prototipo-([12])\.(txt|jsonl)$')
TICK_US = 1e6 / 32768
AZUL, VERDE = '#2878B5', '#2A8C55'
NARANJA, VIOLETA = '#E58B35', '#8E44AD'
plt.rcParams.update({'font.size': 11, 'axes.titlesize': 13, 'axes.labelsize': 12,
                     'svg.fonttype': 'none', 'axes.spines.top': False,
                     'axes.spines.right': False})


def buscar(ruta):
    candidatos = {}
    def agregar(nombre, contenido):
        m = PATRON.fullmatch(Path(nombre).name)
        if not m or m[1] not in set(CORRIDAS + EVENTOS):
            return
        k = (m[1], int(m[2]), m[3])
        if k in candidatos:
            raise ValueError(f'Log duplicado: {nombre}')
        candidatos[k] = contenido
    def leer_zip(z):
        for f in z.infolist():
            if f.is_dir():
                continue
            if f.filename.lower().endswith('.zip'):
                with ZipFile(io.BytesIO(z.read(f))) as interior:
                    leer_zip(interior)
            elif PATRON.fullmatch(Path(f.filename).name):
                agregar(f.filename, z.read(f))
    if ruta.is_dir():
        for f in sorted(ruta.rglob('*')):
            if not f.is_file():
                continue
            if f.suffix.lower() == '.zip':
                with ZipFile(f) as z:
                    leer_zip(z)
            elif PATRON.fullmatch(f.name):
                agregar(f.name, f.read_bytes())
    else:
        with ZipFile(ruta) as z:
            leer_zip(z)
    for c in dict.fromkeys(CORRIDAS + EVENTOS):
        for p in (1, 2):
            contenido = candidatos.get((c, p, 'jsonl')) or candidatos.get((c, p, 'txt'))
            if contenido is None:
                raise ValueError(f'Falta {c} P{p}')
            yield c, p, contenido


def relojes(r):
    # Criterio histórico de comparación: GNSS válido y las cuatro marcas disponibles.
    if 'schema' in r:
        return (r.get('gnss'), r.get('rtc'), r.get('kalman'),
                r.get('rtc_fisico'), r.get('utc_validada') is True)
    return (r.get('reloj_gnss_pps'), r.get('reloj_rtc_32k'), r.get('reloj_kalman'),
            r.get('reloj_rtc_calendario_sqw'), r.get('gnss_valido') is True)


def diferencia_us(a, b):
    d = a - b
    return (d.days * 86400 + d.seconds) * 1000000 + d.microseconds


def cargar(origen):
    pps, eventos = {}, {}
    for c, p, contenido in buscar(origen):
        comunes, ev = {}, defaultdict(list)
        for linea in io.BytesIO(contenido):
            if not linea.strip():
                continue
            r = json.loads(linea)
            g, rtc, k, fisico, valido = relojes(r)
            modo = r.get('modo', '')
            if modo.startswith('PPS') and valido and all(isinstance(v, str) for v in (g, rtc, k, fisico)):
                fecha = datetime.fromisoformat(g)
                comunes[fecha] = tuple(diferencia_us(datetime.fromisoformat(v), fecha) for v in (rtc, k))
            elif modo == 'EVENTO_FISICO' and isinstance(g, str):
                ev[datetime.fromisoformat(g).strftime('%H:%M:%S.%f')].append((g, rtc, k, fisico))
        pps[c,p], eventos[c,p] = comunes, ev
    return pps, eventos


def guardar_csv(path, encabezado, filas):
    with path.open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.writer(f, delimiter=';')
        w.writerow(encabezado)
        w.writerows(filas)


def guardar(fig, out, nombre):
    fig.tight_layout()
    for ext in ('png', 'svg'):
        fig.savefig(out / f'{nombre}.{ext}', dpi=300, bbox_inches='tight', facecolor='white')
    plt.close(fig)


def cajas(ax, series, etiquetas, colores):
    # Los puntos representan todas las observaciones, también los atípicos.
    # Bigotes de Tukey (1,5 IQR); se evita duplicar los marcadores de atípicos.
    b = ax.boxplot(series, widths=.45, patch_artist=True, whis=1.5, showfliers=False,
                   medianprops={'color': '#202020', 'linewidth': 1.8},
                   whiskerprops={'color': '#555555'}, capprops={'color': '#555555'})
    for i, (v, color, box) in enumerate(zip(series, colores, b['boxes']), 1):
        box.set(facecolor=color, alpha=.27, edgecolor=color, linewidth=1.6)
        # Separación horizontal determinista, sin modificar valores verticales.
        x = i + np.linspace(-.15, .15, len(v))
        ax.scatter(x, v, s=30, color=color, edgecolor='white', linewidth=.5, zorder=4)
    ax.set_xticks(range(1,len(series)+1), etiquetas)
    ax.axhline(0, color='0.45', lw=1, ls='--', zorder=0)
    ax.grid(axis='y', alpha=.23)
    ax.set_axisbelow(True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('logs', type=Path)
    ap.add_argument('eventos', type=Path, help='CSV con los eventos previamente seleccionados')
    ap.add_argument('--salida', type=Path, default=Path('comparacion_prototipos'))
    a = ap.parse_args()
    out = a.salida
    out.mkdir(parents=True, exist_ok=True)
    pps, ev = cargar(a.logs)
    filas = []
    for c in CORRIDAS:
        p1,p2 = pps[c,1],pps[c,2]
        t = max(p1.keys() & p2.keys())
        r1,k1 = p1[t]
        r2,k2 = p2[t]
        filas.append([c,t.isoformat(timespec='microseconds'),r1,r2,k1,k2,r1-r2,k1-k2])
    guardar_csv(out/'ultimo_registro_comun.csv',
        ['corrida','gnss_comun','rtc_p1_us','rtc_p2_us','kalman_p1_us','kalman_p2_us',
         'rtc_p1_menos_p2_us','kalman_p1_menos_p2_us'],filas)
    v = np.asarray([f[2:] for f in filas], dtype=float).T
    r1,r2,k1,k2,dr,dk = v
    fig,ax=plt.subplots(figsize=(8.8,4.8))
    cajas(ax,[r1,r2,k1,k2],['RTC P1','RTC P2','Kalman P1','Kalman P2'],[AZUL,VERDE,AZUL,VERDE])
    ax.set(title='Diferencias horarias respecto del GNSS\nÚltima muestra común de cada corrida (n = 7 por caja)', ylabel='Reloj − GNSS (µs)')
    guardar(fig,out,'diferencias_gnss_boxplot')
    # Variante con escala propia de cada reloj para apreciar la dispersión de Kalman.
    fig,axs=plt.subplots(1,2,figsize=(9.4,4.8))
    for ax, ss, titulo in zip(axs,[[r1,r2],[k1,k2]],['RTC calibrado','RTC corregido por Kalman']):
        cajas(ax,ss,['Prototipo 1','Prototipo 2'],[AZUL,VERDE])
        ax.set(title=titulo,ylabel='Reloj − GNSS (µs)')
    fig.suptitle('Diferencias respecto del GNSS en la última muestra común\n(n = 7 por caja; escalas verticales diferentes)',fontsize=13)
    guardar(fig,out,'diferencias_gnss_boxplot_detalle')
    fig,ax=plt.subplots(figsize=(7.4,4.8))
    cajas(ax,[dr,dk],['RTC calibrado','RTC corregido por Kalman'],[NARANJA,VIOLETA])
    ax.set(title='Diferencias temporales entre prototipos (n = 7 por caja)',ylabel='P1 − P2 (µs)')
    guardar(fig,out,'diferencias_prototipos_boxplot')
    fig,ax=plt.subplots(figsize=(7.4,4.8))
    cajas(ax,[abs(dr),abs(dk)],['RTC calibrado','RTC corregido por Kalman'],[NARANJA,VIOLETA])
    ax.set(title='Separación temporal absoluta entre prototipos (n = 7 por caja)',ylabel='|P1 − P2| (µs)')
    ax.set_ylim(bottom=-max(abs(dr))*.035)
    guardar(fig,out,'separacion_prototipos_boxplot')
    # Comparación de las medias absolutas (una diferencia por corrida).
    maes=[np.mean(abs(dr)),np.mean(abs(dk))]
    fig,ax=plt.subplots(figsize=(7.4,4.6))
    bars=ax.bar([0,1],maes,color=[NARANJA,VIOLETA],width=.52)
    ax.set_xticks([0,1],['RTC calibrado','RTC corregido por Kalman'])
    ax.bar_label(bars,labels=[f'{m:,.2f}'.replace(',','X').replace('.',',').replace('X','.') for m in maes],padding=5)
    ax.set(title='Separación absoluta media entre prototipos (n = 7 por reloj)',ylabel='MAE (µs)',ylim=(0,max(maes)*1.18))
    ax.grid(axis='y',alpha=.23);ax.set_axisbelow(True)
    guardar(fig,out,'separacion_prototipos_mae')
    # Se conserva la selección anterior de eventos; no se buscan pares nuevos.
    eventos=[]
    with a.eventos.open(encoding='utf-8-sig',newline='') as f:
        for row in csv.DictReader(f,delimiter=';'):
            c,g1,g2=row['corrida'],row['gnss_p1'],row['gnss_p2']
            d=diferencia_us(datetime.strptime(g1,'%H:%M:%S.%f'),datetime.strptime(g2,'%H:%M:%S.%f'))
            if d!=int(row['diferencia_p1_menos_p2_us']):
                raise ValueError(f'Diferencia GNSS inconsistente: {c} {g1}')
            # Sólo recuperar marcas asociadas si existen de forma inequívoca.
            a1,a2=ev[c,1].get(g1,[]),ev[c,2].get(g2,[])
            diffs=[]
            for i in (1,2):
                if len(a1)==len(a2)==1 and all(isinstance(x[0][i],str) for x in (a1,a2)):
                    diffs.append(diferencia_us(datetime.fromisoformat(a1[0][i]),datetime.fromisoformat(a2[0][i])))
                else:
                    diffs.append(None)
            eventos.append([c,g1,g2,d,*diffs])
    guardar_csv(out/'eventos_fisicos.csv',['corrida','gnss_p1','gnss_p2','diferencia_p1_menos_p2_us','rtc_p1_menos_p2_us','kalman_p1_menos_p2_us'],eventos)
    y=np.array([f[3] for f in eventos])
    fig,ax=plt.subplots(figsize=(6.4,4.8))
    cajas(ax,[y],[f'GNSS P1 − P2 (n = {len(y)})'],[AZUL])
    for tick in (-TICK_US,TICK_US):ax.axhline(tick,ls=':',color='.35',lw=1.25)
    ax.set(title='Diferencias GNSS ante eventos físicos comunes',ylabel='Diferencia temporal (µs)',xlim=(.5,1.5),ylim=(-40,40))
    ax.legend(handles=[Line2D([],[],color='.35',ls=':',label='±1 tick (30,52 µs)')],loc='lower right')
    ax.annotate(f'{sum(y==0)} coincidencias',xy=(1,0),xytext=(1.20,-11),ha='center',arrowprops={'arrowstyle':'->','color':'.4'},fontsize=10)
    guardar(fig,out,'eventos_fisicos_boxplot')
    print('Últimos registros comunes:')
    for f in filas:print(*f)
    print('MAE RTC / Kalman:',*maes,'µs')
    print('Eventos:',len(y),'coincidentes:',sum(y==0),'con RTC:',sum(f[4] is not None for f in eventos),'con Kalman:',sum(f[5] is not None for f in eventos))
    print('Archivos en',out.resolve())

if __name__=='__main__':
    main()
