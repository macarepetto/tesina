#!/usr/bin/env python3
"""Genera las Figuras 6.1 a 6.8 de la tesina GNSS–RTC.
Uso: python3 graficar_capitulo_6.py logs_finales.zip --salida figuras_capitulo_6
Requiere numpy, pandas y matplotlib. Genera los CSV desde los logs.
La corrida 20261121_115436 se excluye únicamente en las Figuras 6.3, 6.5 y 6.8.
"""
import argparse
import csv
import io
import json
import re
from bisect import bisect_left, bisect_right
from pathlib import Path
from datetime import datetime
from zipfile import ZipFile
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
from matplotlib.ticker import MultipleLocator, FuncFormatter

TICK_US = 1e6 / 32768
AZUL, VERDE = "#0072B2", "#009E39"
NARANJA, VIOLETA = "#E58B35", "#8E44AD"
EXCLUIDA = "20261121_115436"
CORRIDAS = ('20261109_090458', '20261121_115436', '20261121_154728',
            '20261122_094359', '20261123_181142', '20261124_092859', '20261127_190850')
PATRON = re.compile(r'log_(\d{8}_\d{6})_(?:esp32-)?prototipo-([12])\.(txt|jsonl)$')


def buscar(ruta):
    """Localiza los 14 logs exactos; prefiere JSONL a TXT sin duplicarlos."""
    candidatos = {}
    def agregar(nombre, contenido):
        m = PATRON.fullmatch(Path(nombre).name)
        if not m or m[1] not in CORRIDAS:
            return
        clave = (m[1], int(m[2]), m[3])
        if clave in candidatos:
            raise ValueError(f'Archivo duplicado: {nombre}; {candidatos[clave][0]}')
        candidatos[clave] = (nombre, contenido)
    def leer_zip(z, origen):
        for info in z.infolist():
            if info.is_dir():
                continue
            nombre = info.filename
            if nombre.lower().endswith('.zip'):
                with ZipFile(io.BytesIO(z.read(info))) as interior:
                    leer_zip(interior, origen + '/' + nombre)
            else:
                m = PATRON.fullmatch(Path(nombre).name)
                if m and m[1] in CORRIDAS:
                    agregar(origen + '/' + nombre, z.read(info))
    if ruta.is_dir():
        for archivo in sorted(ruta.rglob('*')):
            if not archivo.is_file():
                continue
            if archivo.suffix.lower() == '.zip':
                with ZipFile(archivo) as z:
                    leer_zip(z, str(archivo))
            elif PATRON.fullmatch(archivo.name) and PATRON.fullmatch(archivo.name)[1] in CORRIDAS:
                agregar(str(archivo), archivo.read_bytes())
    else:
        with ZipFile(ruta) as z:
            leer_zip(z, str(ruta))
    for corrida in CORRIDAS:
        for proto in (1, 2):
            log = candidatos.get((corrida, proto, 'jsonl')) or candidatos.get((corrida, proto, 'txt'))
            if log is None:
                raise ValueError(f'Falta {corrida}, prototipo {proto}')
            yield corrida, proto, log

def diferencia_us(reloj, gnss):
    d = datetime.fromisoformat(reloj) - datetime.fromisoformat(gnss)
    return (d.days * 86400 + d.seconds) * 1_000_000 + d.microseconds

def analizar(contenido, proto):
    n = invalidas = 0
    suma = [0, 0]
    abs_suma = [0, 0]
    primero = ultimo = None
    anterior = None
    for linea in io.BytesIO(contenido):
        if not linea.strip():
            continue
        try:
            r = json.loads(linea)
        except (json.JSONDecodeError, UnicodeDecodeError):
            invalidas += 1
            continue
        if r['id'] not in (f'prototipo-{proto}', f'esp32-prototipo-{proto}'):
            raise ValueError('ID de prototipo inesperado')
        t = r['ms']
        if anterior is not None and t < anterior:
            raise ValueError('Tiempo no monótono: revisar reinicios del contador ms')
        anterior = t
        if not r.get('modo', '').startswith('PPS'):
            continue
        # Misma duración que en la Tabla 5.3: primer y último PPS con offset numérico.
        if type(r.get('offset_ticks')) in (int, float):
            if primero is None:
                primero = t
            ultimo = t
        # Mismo conjunto comparable que los anexos III y V originales.
        # Se exige disponibilidad del RTC físico únicamente para preservar
        # la selección histórica; no se calcula ni exporta su diferencia.
        if 'schema' not in r:
            g, rtc, k, fisico = (r.get(x) for x in ('reloj_gnss_pps', 'reloj_rtc_32k', 'reloj_kalman', 'reloj_rtc_calendario_sqw'))
            valido = r.get('gnss_valido') is True
        else:
            g, rtc, k, fisico = (r.get(x) for x in ('gnss', 'rtc', 'kalman', 'rtc_fisico'))
            valido = r.get('utc_validada') is True
        if not valido or not all(isinstance(x, str) for x in (g, rtc, k, fisico)):
            continue
        # Cada diferencia se calcula con las marcas del mismo registro PPS.
        # No se acumulan diferencias entre registros ni se exige update Kalman.
        for i, reloj in enumerate((rtc, k)):
            e = diferencia_us(reloj, g)
            suma[i] += e
            abs_suma[i] += abs(e)
        n += 1
    if n == 0 or primero is None or ultimo <= primero:
        raise ValueError('No hay datos comparables o duración positiva')
    horas = (ultimo - primero) / 3_600_000
    return n, horas, suma, abs_suma, invalidas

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

def relojes(r):
    # Criterio histórico de comparación: GNSS válido y las cuatro marcas disponibles.
    if 'schema' in r:
        return (r.get('gnss'), r.get('rtc'), r.get('kalman'),
                r.get('rtc_fisico'), r.get('utc_validada') is True)
    return (r.get('reloj_gnss_pps'), r.get('reloj_rtc_32k'), r.get('reloj_kalman'),
            r.get('reloj_rtc_calendario_sqw'), r.get('gnss_valido') is True)

def guardar_csv(path, encabezado, filas):
    with path.open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.writer(f, delimiter=';')
        w.writerow(encabezado)
        w.writerows(filas)

def resumen(filas, excluir=False):
    resultados = []
    for proto in (1, 2):
        g = [r for r in filas if r[1] == proto and (not excluir or r[0] != EXCLUIDA)]
        assert len(g) == (6 if excluir else 7)
        n = sum(r[2] for r in g)
        for i, reloj in enumerate(("RTC calibrado", "RTC corregido por Kalman")):
            resultados.append(dict(corridas=len(g), prototipo=proto, reloj=reloj,
                n=n, media_us=sum(r[4][i] for r in g)/n,
                mae_us=sum(r[5][i] for r in g)/n,
                media_us_h=sum(r[4][i]/r[3] for r in g)/n,
                mae_us_h=sum(r[5][i]/r[3] for r in g)/n))
    return resultados

def fmt(v):
    return f"{v:.2f}".replace(".",",").replace("-","−")

def graficar_mae_media(datos, salida):
    plt.rcParams.update({"font.family":"DejaVu Sans", "font.size":13.5,
                         "axes.labelsize":13.5, "axes.titlesize":16})
    fig, axes = plt.subplots(1,2,figsize=(13,6.44))
    fig.suptitle("Diferencias horarias respecto del GNSS", fontsize=20,
                 fontweight="bold", y=.98)
    fig.subplots_adjust(left=.066, right=.988, top=.84, bottom=.2, wspace=.28)
    colores=[AZUL, VERDE]
    x=np.arange(2)
    w=.32
    for k,(ax, campo, titulo, ylabel, lim) in enumerate(zip(
        axes,["mae_us_h","media_us_h"],["(a) MAE normalizado","(b) Media normalizada"],
        ["MAE (µs/h)","Media (µs/h)"],[(0,120),(-120,60 if datos[0]["corridas"] == 7 else 80)])):
        ax.set_title(titulo,fontweight="bold",pad=14)
        ax.set_ylim(lim)
        ax.set_xlim(-.54,1.54)
        ax.set_ylabel(ylabel)
        ax.yaxis.set_major_locator(MultipleLocator(20))
        ax.grid(axis="y",ls="--",lw=.7,color="#e7e7e7")
        ax.set_axisbelow(True)
        for side in ("top","right"): ax.spines[side].set_visible(False)
        for side in ("bottom","left"): ax.spines[side].set_color("#999999")
        ax.tick_params(length=0,pad=7)
        ax.set_xticks(x,["RTC\ncalibrado","RTC corregido\npor Kalman"])
        if k==1: ax.axhline(0,color="#555555",lw=1.2)
        for p,color in enumerate(colores,1):
            v=[r[campo] for r in datos if r["prototipo"]==p]
            bars=ax.bar(x+(p-1.5)*w,v,width=w,color=color,label=f"Prototipo {p}",zorder=3)
            for b,val in zip(bars,v):
                ax.annotate(fmt(val),(b.get_x()+b.get_width()/2,val),
                            xytext=(0,5 if val>=0 else -5),textcoords="offset points",
                            ha="center",va="bottom" if val>=0 else "top",fontsize=12.5,color="#202020")
    fig.legend(*axes[0].get_legend_handles_labels(),loc="lower center",ncol=2,
               frameon=False, bbox_to_anchor=(.5,.015))
    fig.savefig(salida,dpi=300,facecolor="white")
    fig.savefig(salida.with_suffix(".svg"),facecolor="white")
    plt.close(fig)

CLASES = [
    (0, 5, "0–5 s", "#0072B2", "o"),
    (5, 10, "5–10 s", "#009E73", "o"),
    (10, 30, "10–30 s", "#E69F00", "^"),
    (30, 60, "30–60 s", "#CC79A7", "D"),
    (60, 300, "1–5 min", "#E69F00", "s"),
    (300, 600, "5–10 min", "#56B4E9", "v"),
    (600, float("inf"), "≥10 min", "#754499", "P"),
]
X = "residuo_antes_us"
Y = "innovacion_despues_us"


def puntos(ax, datos, size=38):
    for lo, hi, _, color, marker in CLASES:
        g = datos[(datos.duracion_s >= lo) & (datos.duracion_s < hi)]
        if len(g):
            ax.scatter(g[X], g[Y], s=size, marker=marker, color=color,
                       alpha=0.85, edgecolors="none", zorder=3)

def preparar_ejes(ax, lim, paso, *, rejilla=True):
    ax.set_xlim(lim)
    ax.set_ylim(lim)
    ax.set_aspect("equal", adjustable="box")
    ax.xaxis.set_major_locator(MultipleLocator(paso))
    ax.yaxis.set_major_locator(MultipleLocator(paso))
    ax.plot(lim, lim, "--", color="#666666", lw=1.15, zorder=1)
    ax.axhline(0, color="#a0a0a0", lw=0.75, zorder=1)
    ax.axvline(0, color="#a0a0a0", lw=0.75, zorder=1)
    if rejilla:
        ax.grid(True, color="#e2e2e2", lw=0.75)
    ax.set_axisbelow(True)

def graficar_discrepancias(a, salida, excluir=False):
    if len(a) != 223 or a.groupby("prototipo").size().to_dict() != {1: 7, 2: 216}:
        raise ValueError("Se esperaban los 223 episodios de la Figura 5.23 (7 + 216).")
    if a[[X, Y, "duracion_s"]].isna().any().any():
        raise ValueError("Faltan valores; no se omiten muestras automáticamente.")

    if excluir:
        a = a[a.corrida != EXCLUIDA].copy()
        if len(a) != 190 or a.groupby("prototipo").size().to_dict() != {1: 7, 2: 183}:
            raise ValueError("Se esperaban 190 episodios (7 + 183).")

    # Escala común para ambos prototipos y ambos ejes.
    lim = (-350, 750)
    mn = a[[X, Y]].min().min()
    mx = a[[X, Y]].max().max()
    if not lim[0] <= mn <= mx <= lim[1]:
        raise ValueError("La escala fijada no contiene todos los puntos.")

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 12,
                         "axes.labelsize": 13, "axes.titlesize": 14,
                         "xtick.labelsize": 11, "ytick.labelsize": 11})
    fig, axes = plt.subplots(1, 2, figsize=(13, 7.1), dpi=150)
    fig.suptitle("Discrepancias antes y al recuperar la referencia GNSS",
                 fontsize=18, fontweight="bold", y=0.975)
    fig.subplots_adjust(left=0.075, right=0.98, top=0.89, bottom=0.22, wspace=0.27)
    for p, ax in enumerate(axes, 1):
        g = a[a.prototipo == p]
        ax.set_title(f"({'ab'[p-1]}) Prototipo {p} (n = {len(g)})", pad=8)
        preparar_ejes(ax, lim, 200)
        puntos(ax, g)
        ax.set_xlabel("Discrepancia antes (µs)")
        ax.set_ylabel("Discrepancia al recuperar (µs)")

        # Los insets aportan detalle sin cambiar la escala de los ejes principales.
        zoom = (-30, 200) if p == 1 else (-40, 40)
        loc = [0.08, 0.54, 0.41, 0.41]
        ins = ax.inset_axes(loc)
        preparar_ejes(ins, zoom, 100 if p == 1 else 40, rejilla=False)
        puntos(ins, g, size=28)
        ins.set_title("Ampliación −30 a 200 µs" if p == 1 else "Ampliación ±40 µs",
                      fontsize=9, pad=3)
        ins.tick_params(labelsize=8, length=2, pad=2)
        for spine in ins.spines.values():
            spine.set_color("#666666")
        rect = Rectangle((zoom[0], zoom[0]), zoom[1]-zoom[0], zoom[1]-zoom[0],
                         fill=False, linestyle=":", lw=1.15, color="#777777", zorder=2)
        ax.add_patch(rect)
        if p == 1:
            for _, r in g[g.duracion_s >= 600].iterrows():
                etiqueta = f"{r.duracion_s/60:.2f}".replace(".", ",") + " min"
                ins.annotate(etiqueta, (r[X], r[Y]), xytext=(4, 3),
                             textcoords="offset points", fontsize=8,
                             color="#754499", va="bottom")

    handles = []
    for lo, hi, label, color, marker in CLASES:
        # Solo clases realmente presentes, como en la figura original.
        if ((a.duracion_s >= lo) & (a.duracion_s < hi)).any():
            handles.append(Line2D([0], [0], color=color, marker=marker,
                                  linestyle="none", markersize=7, label=label))
    handles.append(Line2D([0], [0], color="#666666", linestyle="--",
                          label="Sin cambio (y = x)"))
    fig.legend(handles=handles, title="Duración entre actualizaciones",
               loc="lower center", bbox_to_anchor=(0.5, 0.025),
               ncol=4, frameon=False, fontsize=11, title_fontsize=12)
    salida.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(salida, dpi=300, facecolor="white")
    fig.savefig(salida.with_suffix(".svg"), facecolor="white")
    print(f"{len(a)} episodios; escala común: {lim} µs. Guardado: {salida}")


    plt.close(fig)

def signed(v):
    return f"{int(v):+d}".replace("-", "−") if v != 0 else "0"

def graficar_prolongado(df, salida):
    g = df[(df.prototipo == 1) & (df.comparacion_directa == True)]
    g = g.nlargest(2, "duracion_s").sort_values("duracion_s")
    cols = ["rtc_antes_us", "rtc_despues_us", "kalman_antes_us", "kalman_despues_us"]
    if len(g) != 2 or g[cols].isna().any().any():
        raise ValueError("No se encontraron los dos episodios de la Tabla 5.9.")

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 12,
                         "axes.labelsize": 13, "axes.titlesize": 14,
                         "xtick.labelsize": 12, "ytick.labelsize": 11})
    fig, axes = plt.subplots(1, 2, figsize=(11.8, 5.6), sharey=True)
    fig.suptitle(r"Diferencias horarias respecto del GNSS en episodios prolongados de $\it{holdover}$",
                 fontsize=16, fontweight="bold", y=0.96)
    fig.subplots_adjust(left=0.10, right=0.97, top=0.80, bottom=0.25, wspace=0.25)
    x = np.arange(2)
    w = 0.32
    for i, (ax, (_, r)) in enumerate(zip(axes, g.iterrows())):
        duracion = f"{r.duracion_s/60:.2f}".replace(".", ",")
        ax.set_title(f"({'ab'[i]}) {duracion} min\nCorrida {r.corrida}", fontweight="bold", pad=10)
        rtc = [r.rtc_antes_us, r.rtc_despues_us]
        kal = [r.kalman_antes_us, r.kalman_despues_us]
        b1 = ax.bar(x-w/2, rtc, w, label="RTC calibrado", color=NARANJA)
        b2 = ax.bar(x+w/2, kal, w, label="RTC corregido mediante Kalman", color=VIOLETA)
        for bars in [b1, b2]:
            ax.bar_label(bars, labels=[signed(v.get_height()) for v in bars],
                         padding=4, fontsize=11)
        ax.set_xticks(x, ["Antes", "Después"])
        ax.axhline(0, lw=1.0, color="#555555")
        ax.set_ylim(-100, 450)
        ax.yaxis.set_major_locator(MultipleLocator(100))
        ax.grid(axis="y", linestyle="--", color="#dedede", linewidth=0.8)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.spines[["bottom", "left"]].set_color("#999999")
    axes[0].set_ylabel("Diferencia horaria (µs)")
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=2, frameon=False,
               bbox_to_anchor=(0.5, 0.06), fontsize=12)
    salida.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(salida, dpi=300, facecolor="white")
    fig.savefig(salida.with_suffix(".svg"), facecolor="white")
    print("Datos utilizados:")
    print(g[["corrida", "duracion_s"]+cols].to_string(index=False))
    print(f"Guardado: {salida}")

    plt.close(fig)

def fmt_es(v,n=0):
    return f"{v:,.{n}f}".replace(",","_").replace(".",",").replace("_",".").replace("-","−")

def graficar_separacion(d, salida, excluir=False):
    assert len(d)==7 and d.corrida.nunique()==7 and EXCLUIDA in set(d.corrida)
    d=d[d.corrida!=EXCLUIDA].copy() if excluir else d.copy()
    d=d.sort_values("corrida")
    labels=[datetime.strptime(c,"%Y%m%d_%H%M%S").strftime("%d/%m – %H:%M:%S") for c in d.corrida]
    columnas=["rtc_p1_menos_p2_us","kalman_p1_menos_p2_us"]
    v=d[columnas].abs().to_numpy()
    media=v.mean(axis=0)
    y=np.r_[np.arange(len(d)),len(d)+.35]
    v=np.vstack([v,media])
    labels.append("Media de los ensayos")
    plt.rcParams.update({"font.family":"DejaVu Sans","font.size":14})
    fig,ax=plt.subplots(figsize=(13,8.42))
    fig.subplots_adjust(left=.204,right=.96,top=.91,bottom=.197)
    fig.suptitle("Separación temporal entre ambos prototipos",fontsize=20,y=.966)
    ax.axhspan(y[-1]-.5,y[-1]+.5,color="#e8edf1",zorder=0)
    ax.grid(axis="x",color="#dddddd",linestyle="--",linewidth=.7)
    ax.set_axisbelow(True)
    for i,(nombre,color) in enumerate(zip(
        ["RTC calibrados","Relojes corregidos mediante Kalman"],[NARANJA,VIOLETA])):
        bars=ax.barh(y+(i-.5)*.30,v[:,i],height=.30,color=color,label=nombre,zorder=3)
        for j,(b,val) in enumerate(zip(bars,v[:,i])):
            ax.annotate(fmt_es(val,2 if j==len(d) else 0),(val,b.get_y()+b.get_height()/2),
                        xytext=(5,0),textcoords="offset points",ha="left",va="center",
                        fontsize=13,color="#202020")
    ax.set_yticks(y,labels)
    ax.tick_params(axis="y",length=0,pad=9)
    ax.set_ylim(y[-1]+.56,-.56)
    ax.set_xlim(0,10100)
    ax.xaxis.set_major_locator(MultipleLocator(2000))
    ax.xaxis.set_major_formatter(FuncFormatter(lambda x,_:fmt_es(x)))
    ax.set_xlabel("Diferencia horaria absoluta entre prototipos (µs)",labelpad=12)
    for side in ("top","right"):ax.spines[side].set_visible(False)
    for side in ("bottom","left"):ax.spines[side].set_color("#a0a0a0")
    fig.legend(*ax.get_legend_handles_labels(),loc="lower center",bbox_to_anchor=(.58,.025),
               ncol=2,frameon=False)
    ruta=salida
    fig.savefig(ruta,dpi=300,facecolor="white")
    fig.savefig(ruta.with_suffix(".svg"),facecolor="white")
    plt.close(fig)
    print("Medias absolutas (µs):",media,"; máximos (µs):",v[:-1].max(axis=0))
    print("Reducción de la media:",100*(1-media[1]/media[0]),"%")


def graficar_offset(datos, salida):
    # Anexo II: variación neta en ticks / duración del registro.
    d = datos.pivot(index="corrida", columns="prototipo", values="offset_us_h").reindex(CORRIDAS)
    tot = datos.groupby("prototipo")[["offset_us", "horas"]].sum()
    tasas = (tot.offset_us / tot.horas).reindex([1, 2]).to_numpy()
    v = np.vstack([d.to_numpy(), tasas])
    y = np.r_[np.arange(len(d)), len(d)+.35]
    labels = [datetime.strptime(c,"%Y%m%d_%H%M%S").strftime("%d/%m – %H:%M:%S") for c in d.index]
    labels.append("Total de ensayos")
    plt.rcParams.update({"font.family":"DejaVu Sans","font.size":14})
    fig, ax = plt.subplots(figsize=(13,8.7))
    fig.subplots_adjust(left=.158,right=.985,top=.90,bottom=.17)
    fig.suptitle(r"Tasa de acumulación del $\it{offset}$ por corrida",fontsize=20,y=.965)
    ax.axhspan(y[-1]-.5,y[-1]+.5,color="#e8edf1",zorder=0)
    ax.grid(axis="x",color="#dddddd",linestyle="--",linewidth=.7)
    ax.set_axisbelow(True)
    ax.axvline(0,color="#555555",lw=1.2)
    for i,color in enumerate([AZUL,VERDE]):
        bars=ax.barh(y+(i-.5)*.32,v[:,i],height=.32,color=color,label=f"Prototipo {i+1}",zorder=3)
        for b,val in zip(bars,v[:,i]):
            ax.annotate(fmt_es(val,2),(val,b.get_y()+b.get_height()/2),
                        xytext=(6 if val>=0 else -6,0),textcoords="offset points",
                        ha="left" if val>=0 else "right",va="center",fontsize=12.5)
    ax.set_yticks(y,labels)
    ax.set_ylim(y[-1]+.9,-.55)
    ax.set_xlim(-1900,520)
    ax.xaxis.set_major_locator(MultipleLocator(400))
    ax.xaxis.set_major_formatter(FuncFormatter(lambda x,_:fmt_es(x)))
    ax.tick_params(axis="y",length=0,pad=10)
    ax.set_xlabel(r"Variación del $\it{offset}$ por hora (µs/h)",labelpad=12)
    for side in ("top","right","left"): ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color("#a0a0a0")
    fig.legend(*ax.get_legend_handles_labels(),loc="lower center",bbox_to_anchor=(.57,.025),
               ncol=2,frameon=False)
    fig.savefig(salida,dpi=300,facecolor="white")
    fig.savefig(salida.with_suffix(".svg"),facecolor="white")
    plt.close(fig)
    print("Tasas globales de acumulación (µs/h):",tasas)

def procesar(logs, out):
    filas, tasas, filas_hold, muestras, finales = [], [], [], {}, []
    # Se procesan las 14 series una vez por corrida y prototipo. El análisis
    # reproduce los criterios de los anexos y los programas originales.
    comunes_p1 = None
    for c,p,(_,contenido) in buscar(logs):
        n,h,s,a,_ = analizar(contenido,p)
        filas.append((c,p,n,h,s,a))
        rows = leer(contenido)
        pps = [r for r in rows if r.get("modo","").startswith("PPS")
               and type(r.get("offset_ticks")) in (int,float)]
        primero, ultimo = pps[0],pps[-1]
        ticks = ultimo["offset_ticks"] - primero["offset_ticks"]
        tasas.append(dict(corrida=c,prototipo=p,horas=h,offset_ticks=ticks,
                          offset_us=ticks*TICK_US,offset_us_h=ticks*TICK_US/h))
        eps=episodios(rows,c,p)
        filas_hold.extend(tabla_episodios(rows,eps))
        pendientes={r["ms"] for e in eps if e["intervalo_s"] is not None and e["intervalo_s"]>0
                    for r in (e["prev"],e["update"])}
        comunes={}
        for r in rows:
            if (r["ms"] in pendientes and r.get("kalman_actualizado") is True
                and all(r.get(k) is not None for k in ("offset_ticks","kalman_phi","kalman_y_phi"))):
                muestras[c,p,r["ms"]]=r
                pendientes.discard(r["ms"])
            g,rtc,k,fisico,valido=relojes(r)
            if r.get("modo","").startswith("PPS") and valido and all(isinstance(v,str) for v in (g,rtc,k,fisico)):
                fecha=datetime.fromisoformat(g)
                comunes[fecha]=(diferencia_us(rtc,g),diferencia_us(k,g))
        if pendientes: raise ValueError(f"Faltan actualizaciones: {c} P{p}")
        if p==1: comunes_p1=comunes
        else:
            t=max(comunes_p1.keys() & comunes.keys())
            r1,k1=comunes_p1[t];r2,k2=comunes[t]
            finales.append([c,t.isoformat(timespec="microseconds"),r1,r2,k1,k2,r1-r2,k1-k2])
            comunes_p1=None
        print(f"{c} P{p}: {n} muestras comparables; {h*60:.2f} min; offset {ticks} ticks",flush=True)
        del rows,pps,comunes
    datos=pd.DataFrame(filas_hold)
    datos.insert(0,"episodio",range(1,len(datos)+1))
    if len(datos)!=223 or datos.loc[datos.comparacion_directa].groupby("prototipo").size().to_dict()!={1:6,2:194}:
        raise ValueError("No coincide el conjunto final: 223 episodios, 200 comparables.")
    offsets=recuperar_offsets(datos,muestras)
    tasas=pd.DataFrame(tasas)
    resumen7,resumen6=resumen(filas),resumen(filas,True)
    pd.DataFrame(resumen7+resumen6).to_csv(out/"resumen_mae_media_7_y_6_corridas.csv",index=False)
    tasas.to_csv(out/"tasas_offset_anexo_II.csv",index=False)
    datos.to_csv(out/"diferencias_horarias_holdover_223_episodios.csv",index=False)
    offsets.to_csv(out/"offsets_figura_5_23.csv",index=False)
    campos=["corrida","gnss_comun","rtc_p1_us","rtc_p2_us","kalman_p1_us","kalman_p2_us",
            "rtc_p1_menos_p2_us","kalman_p1_menos_p2_us"]
    guardar_csv(out/"ultimo_registro_comun.csv",campos,finales)
    return tasas,resumen7,resumen6,datos,offsets,pd.DataFrame(finales,columns=campos)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs",type=Path)
    parser.add_argument("--salida",type=Path,default=Path("figuras_capitulo_6"))
    a=parser.parse_args()
    a.salida.mkdir(parents=True,exist_ok=True)
    t,r7,r6,d,off,fin=procesar(a.logs,a.salida)
    tareas=[
        (graficar_offset,(t,a.salida/"Figura_6_1_offset_por_hora.png")),
        (graficar_mae_media,(r7,a.salida/"Figura_6_2_MAE_y_media_normalizados.png")),
        (graficar_mae_media,(r6,a.salida/"Figura_6_3_MAE_y_media_sin_corrida.png")),
        (graficar_discrepancias,(off,a.salida/"Figura_6_4_discrepancias_holdover.png",False)),
        (graficar_discrepancias,(off,a.salida/"Figura_6_5_discrepancias_sin_corrida.png",True)),
        (graficar_prolongado,(d,a.salida/"Figura_6_6_holdover_prolongado.png")),
        (graficar_separacion,(fin,a.salida/"Figura_6_7_separacion_temporal.png",False)),
        (graficar_separacion,(fin,a.salida/"Figura_6_8_separacion_sin_corrida.png",True))]
    for funcion,args in tareas:
        with plt.rc_context():
            funcion(*args)
    print("Listo. Ocho figuras PNG y SVG en",a.salida.resolve())

if __name__=="__main__":
    main()
