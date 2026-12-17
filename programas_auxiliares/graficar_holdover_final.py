#!/usr/bin/env python3
"""Genera exclusivamente las Figuras 5.21–5.24 de la tesina GNSS–RTC.

Uso:
    python3 graficar_holdover_final.py logs_finales.zip --salida figuras_holdover

Conserva las funciones de las versiones definitivas:
- graficar_holdover_doble.py: distribución y evolución (5.21 y 5.22).
- graficar_holdover.py: discrepancias y horas comparables (5.23 y 5.24).
No excluye la corrida 20261121_115436 en estas figuras.
El CSV de los 223 episodios se genera directamente desde los logs.
"""

import argparse
from bisect import bisect_left, bisect_right
from datetime import datetime
import io
import json
import re
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import pandas as pd

TICK_US = 1e6 / 32768
CORRIDAS = (
    '20261109_090458',
    '20261121_115436',
    '20261121_154728',
    '20261122_094359',
    '20261123_181142',
    '20261124_092859',
    '20261127_190850',
)
PATRON = re.compile(r'log_(\d{8}_\d{6})_(?:esp32-)?prototipo-([12])\.(txt|jsonl)$')
COLORES = {1: '#2878B5', 2: '#2A8C55'}

ESTILO_DOBLE = {
    'font.size': 12,
    'axes.titlesize': 15,
    'axes.labelsize': 13,
    'legend.fontsize': 11,
    'xtick.labelsize': 12,
    'ytick.labelsize': 12,
    'svg.fonttype': 'none',
}

def buscar(ruta: Path):
    candidatos = {}

    def agregar(nombre, contenido):
        m = PATRON.fullmatch(Path(nombre).name)
        if not m or m[1] not in CORRIDAS:
            return
        k = (m[1], int(m[2]), m[3])
        if k in candidatos:
            raise ValueError(f'Archivo duplicado: {nombre}')
        candidatos[k] = (nombre, contenido)

    def leer_zip(z, origen):
        for info in z.infolist():
            if info.is_dir():
                continue
            if info.filename.lower().endswith('.zip'):
                with ZipFile(io.BytesIO(z.read(info))) as interior:
                    leer_zip(interior, origen + '/' + info.filename)
            elif PATRON.fullmatch(Path(info.filename).name):
                agregar(origen + '/' + info.filename, z.read(info))

    if ruta.is_dir():
        for f in sorted(ruta.rglob('*')):
            if not f.is_file():
                continue
            if f.suffix.lower() == '.zip':
                with ZipFile(f) as z:
                    leer_zip(z, str(f))
            elif PATRON.fullmatch(f.name):
                agregar(str(f), f.read_bytes())
    else:
        with ZipFile(ruta) as z:
            leer_zip(z, str(ruta))

    for c in CORRIDAS:
        for p in (1, 2):
            log = candidatos.get((c, p, 'jsonl')) or candidatos.get((c, p, 'txt'))
            if log is None:
                raise ValueError(f'Falta {c}, P{p}')
            yield c, p, log


def leer(contenido):
    rows = []
    for line in io.BytesIO(contenido):
        if not line.strip():
            continue
        rows.append(json.loads(line))
    if any(b['ms'] < a['ms'] for a, b in zip(rows, rows[1:])):
        raise ValueError('ms no monótono')
    return rows


def episodios(rows, c, p):
    prev_pps = None
    ultima_actualizacion = None
    episodio = None
    bloque = None
    out = []

    def cerrar(e, u):
        e['update'] = u
        a = e['prev']
        y = u.get('kalman_y_phi') if u else None
        e['intervalo_s'] = (u['ms'] - a['ms']) / 1000 if a is not None and u is not None else None
        e['diferencia_us'] = float(y) * TICK_US if isinstance(y, (float, int)) else None
        out.append(e)

    for i, r in enumerate(rows):
        modo = r.get('modo', '')
        if modo == 'HOLDOVER':
            if episodio is None:
                episodio = {
                    'corrida': c,
                    'prototipo': p,
                    'prev': ultima_actualizacion,
                    'first': r,
                    'last': r,
                    'n': 0,
                    'bloques': [],
                    'max_gap_ms': 0,
                }
            if bloque is None:
                bloque = {'prev': prev_pps, 'first': r, 'last': r, 'n': 0, 'next': None}
                episodio['bloques'].append(bloque)
            bloque['last'] = r
            bloque['n'] += 1
            episodio['last'] = r
            episodio['n'] += 1
        if episodio is not None and i > 0:
            episodio['max_gap_ms'] = max(episodio['max_gap_ms'], r['ms'] - rows[i - 1]['ms'])
        if modo.startswith('PPS'):
            if bloque is not None:
                bloque['next'] = r
                bloque = None
            if r.get('kalman_actualizado') is True:
                if episodio is not None:
                    cerrar(episodio, r)
                    episodio = None
                ultima_actualizacion = r
            prev_pps = r
    if episodio is not None:
        cerrar(episodio, None)
    return out


def guardar(fig, out: Path, nombre: str):
    fig.tight_layout()
    for ext in ('png', 'svg'):
        fig.savefig(out / f'{nombre}.{ext}', dpi=300, bbox_inches='tight', facecolor='white')
    plt.close(fig)


def seleccionar_ejemplo(all_data, corrida_objetivo, prototipo_objetivo=1):
    """Devuelve el episodio completo más largo de una corrida/prototipo."""
    rows = all_data[(corrida_objetivo, prototipo_objetivo)]['rows']
    eps = [e for e in all_data[(corrida_objetivo, prototipo_objetivo)]['eps'] if e['intervalo_s'] is not None]
    if not eps:
        return None, None
    e = max(eps, key=lambda x: x['intervalo_s'])
    return e, rows


def graficar_evolucion(e, rows, out: Path, nombre: str, titulo: str,
                       pre_ms=180_000, post_ms=120_000,
                       ylim=None):
    """Grafica la historia previa, el holdover y la recuperación."""
    t0 = e['prev']['ms'] - pre_ms
    t1 = e['update']['ms'] + post_ms
    sub = [r for r in rows if t0 <= r['ms'] <= t1]
    if not sub:
        return

    t = np.array([(r['ms'] - e['prev']['ms']) / 60000 for r in sub])
    z = np.array([
        float(r['offset_ticks']) * TICK_US
        if r.get('kalman_actualizado') is True and isinstance(r.get('offset_ticks'), (int, float))
        else np.nan
        for r in sub
    ])
    phi = np.array([
        float(r['kalman_phi']) * TICK_US
        if isinstance(r.get('kalman_phi'), (int, float))
        else np.nan
        for r in sub
    ])
    t_rec = e['intervalo_s'] / 60.0
    t_up = (e['update']['ms'] - e['prev']['ms']) / 60000.0

    fig, ax = plt.subplots(figsize=(11, 5.8))
    ax.axvspan(0, t_rec, color='#E2B64C', alpha=0.18, label='Intervalo sin actualización de Kalman', zorder=1)
    ax.plot(t, z, color='0.25', lw=1.4, drawstyle='steps-post',
            label='Offset medido (actualizaciones válidas)', zorder=3)
    ax.plot(t, phi, color=COLORES[2], lw=2.2,
            label='Offset estimado por Kalman', zorder=4)
    ax.axvline(0, color='0.45', ls=':', lw=1)
    ax.axvline(t_up, color='0.45', ls=':', lw=1)

    y0 = e['prev'].get('offset_ticks', 0) * TICK_US
    y1 = e['update'].get('kalman_phi', 0) * TICK_US

    ax.annotate('Última actualización anterior',
                xy=(0, y0), xytext=(-pre_ms / 60000 * 0.42, y0 + 18),
                fontsize=10.5, ha='center',
                arrowprops=dict(arrowstyle='->', color='0.35'))
    ax.annotate('Primera actualización posterior',
                xy=(t_up, y1), xytext=(t_up + post_ms / 60000 * 0.35, y1 + 18),
                fontsize=10.5, ha='center',
                arrowprops=dict(arrowstyle='->', color='0.35'))

    ax.text((0 + t_rec) / 2, 0.965,
            'Holdover\nSólo predicción de Kalman',
            transform=ax.get_xaxis_transform(), ha='center', va='top', fontsize=11)

    ax.set_xlabel('Tiempo respecto de la última actualización anterior (min)')
    ax.set_ylabel('Offset acumulado (µs)')
    ax.set_title(titulo)
    ax.grid(alpha=0.22)
    ax.set_axisbelow(True)
    ax.legend(loc='lower left', frameon=True)

    xmin = -pre_ms / 60000
    xmax = t_up + post_ms / 60000
    ax.set_xlim(xmin, xmax)
    if ylim is not None:
        ax.set_ylim(*ylim)
    guardar(fig, out, nombre)


def figura_521(all_eps, out):
    completos = [e for e in all_eps if e['intervalo_s'] is not None and e['intervalo_s'] > 0]
    limites = [0, 5, 10, 30, 60, 300, 600, float('inf')]
    labels = ['0–5 s', '5–10 s', '10–30 s', '30–60 s', '1–5 min', '5–10 min', '≥10 min']
    x = np.arange(len(labels))
    fig, ax = plt.subplots(figsize=(10.5, 5))
    ymax = 1
    for p in (1, 2):
        v = [e['intervalo_s'] for e in completos if e['prototipo'] == p]
        cnt, _ = np.histogram(v, bins=limites)
        ymax = max(ymax, cnt.max() if len(cnt) else 1)
        b = ax.bar(x + (-0.19 if p == 1 else 0.19), cnt, width=0.36,
                   color=COLORES[p], label=f'Prototipo {p} (n = {len(v)})')
        ax.bar_label(b, labels=[str(n) if n else '' for n in cnt], padding=4, fontsize=10.5)
    ax.set_xticks(x, labels, ha='center')
    ax.set_xlabel('Intervalo entre actualizaciones de Kalman', labelpad=12)
    ax.set_ylabel('Cantidad de episodios')
    ax.set_title('Distribución de los episodios de holdover')
    ax.set_ylim(0, ymax * 1.15)
    ax.grid(axis='y', alpha=0.22)
    ax.set_axisbelow(True)
    ax.legend(loc='upper right')
    guardar(fig, out, 'Figura_5_21_frecuencia_holdover')

  


def recuperar_offsets(episodios, muestras):
    filas = []
    for e in episodios.itertuples(index=False):
        a = muestras[(e.corrida,e.prototipo,e.ms_antes)]
        b = muestras[(e.corrida,e.prototipo,e.ms_despues)]
        filas.append(dict(episodio=e.episodio,corrida=e.corrida,prototipo=e.prototipo,
                          duracion_s=e.duracion_s,
                          residuo_antes_us=(a['offset_ticks']-a['kalman_phi'])*TICK_US,
                          innovacion_despues_us=b['kalman_y_phi']*TICK_US,
                          offset_medido_antes_ticks=a['offset_ticks'],
                          offset_medido_despues_ticks=b['offset_ticks']))
    return pd.DataFrame(filas)

def figura_523(datos,salida):
    import numpy as np
    from matplotlib.lines import Line2D
    from matplotlib.ticker import FixedLocator, FixedFormatter, NullLocator

    # Intervalos cerrados a la izquierda: [0, 5), [5, 10), etc.
    limites = [0, 5, 10, 30, 60, 300, 600, np.inf]
    etiquetas = ['0–5 s', '5–10 s', '10–30 s', '30–60 s',
                 '1–5 min', '5–10 min', '≥10 min']
    colores = {1: '#1f77b4', 2: '#21884a'}
    desplazamientos = {1: -.18, 2: .18}
    datos = datos.copy()
    datos['grupo'] = pd.cut(datos.duracion_s, limites, right=False,
                            labels=False, include_lowest=True)
    if datos['grupo'].isna().any():
        raise ValueError('Hay duraciones fuera de los intervalos definidos')
    rng = np.random.default_rng(42)
    # Mismo desplazamiento visual en A y B para cada episodio.
    datos['jitter'] = rng.uniform(-.105, .105, len(datos))
    fig, axes = plt.subplots(2, 1, figsize=(13.8, 8.1), sharex=True, sharey=True)
    fig.suptitle('Discrepancias antes y después del holdover', fontsize=20, y=.98)
    ticks = [-1000,-100,-10,-1,0,1,10,100,1000]
    for i, (ax, col, titulo) in enumerate(zip(axes,
        ['residuo_antes_us', 'innovacion_despues_us'],
        ['(a) Discrepancia antes del holdover (residuo posterior a la actualización)',
         '(b) Discrepancia al recuperar la referencia (innovación)'])):
        for j in range(len(etiquetas)):
            if j % 2 == 0:
                ax.axvspan(j-.5, j+.5, color='#f5f5f5', zorder=0)
        ax.set_axisbelow(True)
        ax.grid(axis='y', color='#dedede', lw=.8, alpha=.8)
        ax.axhline(0,color='#777777',ls='--',lw=1)
        for j in range(len(etiquetas)):
            for proto in [1,2]:
                g = datos.loc[(datos.grupo==j) & (datos.prototipo==proto)]
                if g.empty:
                    continue
                centro = j + desplazamientos[proto]
                ax.scatter(centro+g.jitter, g[col], s=27, color=colores[proto],
                           alpha=.60, edgecolors='none', zorder=3)
                mediana = g[col].median()
                ax.hlines(mediana, centro-.12, centro+.12, color='black', lw=2.3, zorder=4)
                if i==0:
                    ax.text(centro, .966, f'n={len(g)}', color=colores[proto],
                            ha='center', va='top', fontsize=11,
                            transform=ax.get_xaxis_transform())
        ax.set_yscale('symlog', linthresh=1, linscale=.9)
        ax.set_ylim(-1000, 3500)
        ax.yaxis.set_major_locator(FixedLocator(ticks))
        ax.yaxis.set_major_formatter(FixedFormatter([str(t) for t in ticks]))
        ax.yaxis.set_minor_locator(NullLocator())
        ax.set_xlim(-.5, len(etiquetas)-.5)
        ax.set_ylabel('Diferencia (µs)', fontsize=13)
        ax.set_title(titulo, loc='left', fontsize=15, pad=6)
        ax.tick_params(axis='both',labelsize=12)
    axes[-1].set_xticks(range(len(etiquetas)), etiquetas)
    axes[-1].set_xlabel('Intervalo entre actualizaciones registradas de Kalman',fontsize=14)
    leyenda = [Line2D([],[],marker='o',linestyle='none',color=colores[p],markersize=8,
                      label=f'Prototipo {p}') for p in [1,2]]
    leyenda.append(Line2D([],[],color='black',lw=2.3,label='Mediana con signo'))
    fig.legend(handles=leyenda,loc='lower center',bbox_to_anchor=(.5,.012),
               ncol=3,frameon=False,fontsize=12,columnspacing=2.6)
    fig.subplots_adjust(left=.083,right=.987,top=.89,bottom=.15,hspace=.20)
    fig.savefig(salida/'Figura_5_23_holdover_AB.png',dpi=300,facecolor='white')
    plt.close(fig)

def figura_524(datos,salida):
    # Se conserva el criterio de comparación directa del CSV original.
    comparables=datos.loc[datos.comparacion_directa].copy()
    columnas=['rtc_antes_us','kalman_antes_us','rtc_despues_us','kalman_despues_us']
    if comparables[columnas].isna().any().any():
        raise ValueError('Hay horas faltantes en episodios comparables')
    fig,axes=plt.subplots(2,1,figsize=(8.2,7.1),layout='constrained')
    for ax,proto in zip(axes,[1,2]):
        g=comparables[comparables.prototipo==proto]
        v=g[columnas].copy()  # Diferencias horarias con signo, sin normalizar.
        bp=ax.boxplot([v[c] for c in columnas],positions=[1,2,4,5],widths=.65,
                      patch_artist=True,whis=1.5,showfliers=True,
                      medianprops={'color':'black','linewidth':1.4},
                      flierprops={'marker':'o','markersize':3,'markerfacecolor':'none','alpha':.65})
        colores=['#E58B35','#8E44AD']
        for caja,c in zip(bp['boxes'],[colores[0],colores[1]]*2):
            caja.set_facecolor(c); caja.set_alpha(.45)
        ax.set_xticks([1,2,4,5],['RTC calibrado\nAntes','Kalman\nAntes','RTC calibrado\nDespués','Kalman\nDespués'])
        ax.axvline(3,color='gray',lw=.8,ls=':')
        ax.axhline(0,color='gray',lw=1,ls='--',zorder=0)
        ax.set_ylabel('Diferencia respecto del GNSS (µs)')
        letra='a' if proto==1 else 'b'
        ax.set_title(f'{letra}) Prototipo {proto} (n = {len(g)})',loc='left',fontsize=11)
        ax.grid(axis='y',alpha=.23)
        print(f'Prototipo {proto}: {len(g)} episodios; medianas con signo: {v.median().to_dict()}')
        for reloj in ['rtc','kalman']:
            cambio=v[reloj+'_despues_us']-v[reloj+'_antes_us']
            print(f'  {reloj}: mediana del cambio={cambio.median()} µs; rango=[{cambio.min()}, {cambio.max()}] µs; sin cambio={(cambio==0).sum()}')
    fig.savefig(salida/'Figura_5_24_holdover_boxplots_con_signo.png',dpi=300)
    plt.close(fig)

def diferencias_horarias(r):
    """Devuelve las diferencias enteras entre las marcas temporales del mismo PPS.

    Para los dos formatos de registro se usan las marcas de los tres relojes
    disponibles en una actualización de Kalman, no los offsets internos del filtro.
    """
    if r.get('kalman_actualizado') is not True or not r.get('modo', '').startswith('PPS'):
        return None
    if 'schema' in r:
        g, rtc, k = (r.get(campo) for campo in ('gnss', 'rtc', 'kalman'))
    else:
        g, rtc, k = (r.get(campo) for campo in ('reloj_gnss_pps', 'reloj_rtc_32k', 'reloj_kalman'))
    if not all(isinstance(v, str) for v in (g, rtc, k)):
        return None
    origen = datetime.fromisoformat(g)
    def diferencia_us(marca):
        delta = datetime.fromisoformat(marca) - origen
        return (delta.days * 86400 + delta.seconds) * 1000000 + delta.microseconds
    return diferencia_us(rtc), diferencia_us(k)


def tabla_episodios(rows, eps):
    """Genera la tabla de horas de los episodios sin modificar su detección.

    Las muestras horarias auxiliares más próximas se guardan para trazabilidad.
    Solo se considera comparación directa si ambas corresponden exactamente a
    las actualizaciones que delimitan el episodio y no hubo reanclaje.
    """
    horas = []
    for r in rows:
        d = diferencias_horarias(r)
        if d is not None:
            horas.append((r, d))
    ms_horas = [r['ms'] for r, _ in horas]
    filas = []
    for e in eps:
        if e['intervalo_s'] is None or e['intervalo_s'] <= 0:
            continue
        ma, mb = e['prev']['ms'], e['update']['ms']
        i = bisect_right(ms_horas, ma) - 1
        j = bisect_left(ms_horas, mb)
        if i < 0 or j >= len(horas):
            raise ValueError(f'Falta una marca horaria anterior o posterior: {e["corrida"]} P{e["prototipo"]} {ma}–{mb}')
        a, (ra, ka) = horas[i]
        b, (rb, kb) = horas[j]
        sa, sb = a.get('relojes_segmento'), b.get('relojes_segmento')
        ea, eb = a.get('relojes_estado'), b.get('relojes_estado')
        reanclaje = (sa is not None and sb is not None and sa != sb)
        directa = (a['ms'] == ma and b['ms'] == mb and not reanclaje)
        filas.append(dict(
            corrida=e['corrida'], prototipo=e['prototipo'],
            ms_antes=ma, ms_despues=mb, duracion_s=e['intervalo_s'],
            ms_hora_antes=a['ms'], ms_hora_despues=b['ms'],
            retardo_hora_despues_s=(b['ms'] - mb)/1000,
            rtc_antes_us=ra, rtc_despues_us=rb,
            kalman_antes_us=ka, kalman_despues_us=kb,
            segmento_antes=sa, segmento_despues=sb,
            estado_antes=ea, estado_despues=eb,
            retardo_hora_antes_s=(ma - a['ms'])/1000,
            reanclaje=reanclaje, comparacion_directa=directa,
            rtc_cambio_us=rb-ra, kalman_cambio_us=kb-ka,
        ))
    return filas


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('logs', type=Path)
    ap.add_argument('--salida', type=Path, default=Path('figuras_holdover'))
    args = ap.parse_args()

    filas = []
    muestras = {}
    all_eps = []
    ejemplo = None

    for c, p, (name, content) in buscar(args.logs):
        rows = leer(content)
        eps = episodios(rows, c, p)
        all_eps.extend(eps)
        filas.extend(tabla_episodios(rows, eps))
        print(c, p, len(eps), flush=True)

        # Se recuperan las mismas actualizaciones, por ms, que en graficar_holdover.py.
        pendientes = {r['ms'] for e in eps if e['intervalo_s'] is not None and e['intervalo_s'] > 0
                      for r in (e['prev'], e['update'])}
        for r in rows:
            if not pendientes:
                break
            if r['ms'] not in pendientes or r.get('kalman_actualizado') is not True:
                continue
            if any(r.get(k) is None for k in ('offset_ticks', 'kalman_phi', 'kalman_y_phi')):
                continue
            muestras[(c, p, r['ms'])] = r
            pendientes.discard(r['ms'])
        if pendientes:
            raise ValueError(f'Faltan muestras de los logs finales en {(c,p)}: {sorted(pendientes)}')

        # Único ejemplo temporal utilizado en la tesina: Prototipo 1, 09/11.
        if (c, p) == ('20261109_090458', 1):
            ejemplo = seleccionar_ejemplo({(c,p): {'rows': rows, 'eps': eps}}, c, p)

    completos = [e for e in all_eps if e['intervalo_s'] is not None and e['intervalo_s'] > 0]
    datos = pd.DataFrame(filas)
    datos.insert(0, 'episodio', range(1, len(datos) + 1))
    n_comparables = datos.loc[datos.comparacion_directa].groupby('prototipo').size().to_dict()
    if len(completos) != 223 or len(datos) != 223 or n_comparables != {1: 6, 2: 194}:
        raise ValueError('No coincide el conjunto de la tesina (223 episodios y 200 comparables: 6 + 194). Revisá los logs finales.')
    if ejemplo is None or ejemplo[0] is None:
        raise ValueError('Falta el episodio de ejemplo de la corrida del 09/11')

    out = args.salida
    out.mkdir(parents=True, exist_ok=True)
    datos.to_csv(out/'diferencias_horarias_holdover_223_episodios.csv', index=False)
    offsets = recuperar_offsets(datos, muestras)
    print('Offset medido sin cambio:', (offsets.offset_medido_antes_ticks == offsets.offset_medido_despues_ticks).sum())
    offsets.to_csv(out/'offsets_figura_5_23.csv', index=False)

    # Mantener el estilo original de cada uno de los dos programas.
    with plt.rc_context(ESTILO_DOBLE):
        figura_521(all_eps, out)
        graficar_evolucion(
            ejemplo[0], ejemplo[1], out,
            nombre='Figura_5_22_evolucion_holdover',
            titulo='Holdover y recuperación — Prototipo 1, 09/11/2026',
            pre_ms=2520000, post_ms=900000,
        )
    figura_523(offsets, out)
    figura_524(datos, out)
    print('Listo: Figuras 5.21–5.24 y ambos CSV en', out.resolve())


if __name__ == '__main__':
    main()
