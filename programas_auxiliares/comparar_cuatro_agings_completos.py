#!/usr/bin/env python3
"""Compara cuatro ensayos de aging por prototipo.

Las regresiones utilizan la duración completa de los registros de offset
seleccionados por el criterio original (sesión más larga).
Con --proto2 se generan los gráficos de ambos prototipos y la comparación de pendientes.
Ambas figuras de evolución temporal muestran solamente los primeros 18 minutos
(0–0,30 h) y mantienen el eje vertical entre −0,75 y +1 ms.
Este recorte es exclusivamente visual y no afecta a las regresiones.
Orden obligatorio de los logs: aging 0, -13, -14, -10 en ambos grupos.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MultipleLocator


TICKS_POR_SEGUNDO = 32768.0

# Configuración visual (tamaños en puntos).
FONT_TITLE = 20
FONT_AXIS = 20
FONT_TICKS = 18
FONT_LEGEND = 17
GRAPH_DPI = 300
FIG_SIZE = (14, 8)
COLORS = ('#1f77b4', '#2ca02c', '#9467bd', '#d62728')

plt.rcParams.update({
    'axes.titlesize': FONT_TITLE,
    'axes.labelsize': FONT_AXIS,
    'xtick.labelsize': FONT_TICKS,
    'ytick.labelsize': FONT_TICKS,
    'legend.fontsize': FONT_LEGEND,
})


def cargar_registros(ruta: Path) -> list[dict]:
    registros: list[dict] = []

    with ruta.open("r", encoding="utf-8", errors="replace") as archivo:
        for numero_linea, linea in enumerate(archivo, start=1):
            linea = linea.strip()

            if not linea:
                continue

            try:
                dato = json.loads(linea)
            except json.JSONDecodeError:
                print(f"{ruta.name}: línea {numero_linea} ignorada")
                continue

            if isinstance(dato, dict) and "ms" in dato and "pps_seq" in dato:
                registros.append(dato)

    return registros


def separar_sesiones(registros: list[dict]) -> list[list[dict]]:
    sesiones: list[list[dict]] = []
    actual: list[dict] = []

    ms_anterior: int | None = None
    seq_anterior: int | None = None

    for dato in registros:
        ms = int(dato["ms"])
        seq = int(dato["pps_seq"])

        reinicio = (
            ms_anterior is not None
            and (
                ms < ms_anterior
                or seq <= (seq_anterior if seq_anterior is not None else seq)
            )
        )

        if reinicio and actual:
            sesiones.append(actual)
            actual = []

        actual.append(dato)
        ms_anterior = ms
        seq_anterior = seq

    if actual:
        sesiones.append(actual)

    return sesiones


def regresion_lineal(
    x: list[float],
    y: list[float],
) -> tuple[float, float, float]:
    if len(x) != len(y) or len(x) < 2:
        raise ValueError("No hay suficientes puntos para la regresión.")

    n = float(len(x))
    suma_x = sum(x)
    suma_y = sum(y)
    suma_xx = sum(valor * valor for valor in x)
    suma_xy = sum(a * b for a, b in zip(x, y))

    denominador = n * suma_xx - suma_x * suma_x

    if denominador == 0:
        raise ValueError("No se puede calcular la regresión.")

    pendiente = (
        n * suma_xy - suma_x * suma_y
    ) / denominador

    intercepto = (
        suma_y - pendiente * suma_x
    ) / n

    predichos = [
        pendiente * valor + intercepto
        for valor in x
    ]

    promedio_y = suma_y / n

    ss_res = sum(
        (real - predicho) ** 2
        for real, predicho in zip(y, predichos)
    )

    ss_tot = sum(
        (real - promedio_y) ** 2
        for real in y
    )

    r2 = 1.0 - ss_res / ss_tot if ss_tot != 0 else 1.0

    return pendiente, intercepto, r2


def extraer_serie(
    ruta: Path,
    normalizar: bool,
) -> tuple[list[float], list[float]]:
    registros = cargar_registros(ruta)

    if not registros:
        raise ValueError(f"{ruta.name}: no contiene registros válidos.")

    sesiones = separar_sesiones(registros)
    sesion = max(sesiones, key=len)

    inicio_ms = int(sesion[0]["ms"])
    tiempos_h: list[float] = []
    offsets_ms: list[float] = []

    for dato in sesion:
        if dato.get("offset_ticks") is None:
            continue

        tiempo_h = (
            int(dato["ms"]) - inicio_ms
        ) / 3_600_000.0

        offset_ms = (
            float(dato["offset_ticks"])
            * 1000.0
            / TICKS_POR_SEGUNDO
        )

        tiempos_h.append(tiempo_h)
        offsets_ms.append(offset_ms)

    if len(tiempos_h) < 2:
        raise ValueError(f"{ruta.name}: no hay suficientes datos.")

    if normalizar:
        offset_inicial = offsets_ms[0]
        offsets_ms = [
            valor - offset_inicial
            for valor in offsets_ms
        ]

    return tiempos_h, offsets_ms



DEFAULT_NAME = "Prototipo 1"
OTHER_NAME = "Prototipo 2"
DEFAULT_OUTPUT = "Figura_5_5_aging_prototipo_1.png"
OTHER_OUTPUT = "Figura_5_6_aging_prototipo_2.png"

def cargar_ensayos(archivos, labels, normalizar, nombre):
    series = []
    print(f"\n{nombre}: duraciones disponibles desde el primer offset")
    for ruta, etiqueta in zip(archivos, labels):
        if not ruta.is_file():
            raise SystemExit(f"No existe el archivo: {ruta}")
        tiempos, offsets = extraer_serie(ruta, normalizar=normalizar)
        origen = tiempos[0]
        tiempos = [t - origen for t in tiempos]
        print(f"  {etiqueta}: {tiempos[-1]:.6f} h")
        series.append((etiqueta, tiempos, offsets))
    return series


def preparar_ensayos(series):
    preparados = []
    for etiqueta, tiempos, offsets in series:
        pendiente, intercepto, r2 = regresion_lineal(tiempos, offsets)
        preparados.append((etiqueta, tiempos, offsets, pendiente, intercepto, r2))
    return preparados


def graficar(series, normalizar, salida, nombre, show):
    figura, ax = plt.subplots(figsize=FIG_SIZE)
    resumen = []
    for (etiqueta, tiempos_h, offsets_ms, pendiente, intercepto, r2), color in zip(series, COLORS):
        regresion = [pendiente * t + intercepto for t in tiempos_h]
        ax.plot(tiempos_h, offsets_ms, color=color, linewidth=1.6,
                label=f"{etiqueta} (m={pendiente:.4f} ms/h)")
        ax.plot(tiempos_h, regresion, color=color, linestyle='--', linewidth=1.8,
                label='_nolegend_')
        resumen.append((etiqueta, pendiente, r2, pendiente / 3.6,
                        tiempos_h[-1] - tiempos_h[0]))
    ax.axhline(0, color='#555555', linestyle=':', linewidth=1.2,
               label='Offset ideal: 0')
    handles, labels = ax.get_legend_handles_labels()
    handles.append(Line2D([0], [0], color='#555555', linestyle='--', linewidth=1.8))
    labels.append('Regresión lineal (mismo color)')
    titulo = f'{nombre} — Comparación de cuatro valores de aging'
    if normalizar:
        titulo += '\nOffset normalizado al inicio'
    ax.set_title(titulo)
    ax.set_xlabel('Tiempo desde el primer offset disponible (h)')
    ax.set_ylabel('Offset acumulado (ms)')
    # Solo límites de visualización; la regresión ya se calculó con todos los datos.
    ax.set_ylim(-0.75, 1.0)
    ax.yaxis.set_major_locator(MultipleLocator(0.25))
    ax.set_xlim(0, 0.30)
    ax.grid(True, alpha=.55)
    ax.legend(handles, labels, loc='best')
    figura.tight_layout()
    salida.parent.mkdir(parents=True, exist_ok=True)
    figura.savefig(salida, dpi=GRAPH_DPI)
    figura.savefig(salida.with_suffix(".svg"))
    print(f"\nCOMPARACIÓN DE ENSAYOS — {nombre}")
    print(f"{'Ensayo':<20}{'Pendiente (ms/h)':>20}{'|Pendiente|':>15}"
          f"{'R²':>12}{'ppm':>12}{'Duración (h)':>15}")
    for etiqueta, pendiente, r2, ppm, duracion_h in resumen:
        print(f"{etiqueta:<20}{pendiente:>20.6f}{abs(pendiente):>15.6f}"
              f"{r2:>12.6f}{ppm:>12.6f}{duracion_h:>15.6f}")
    mejor = min(resumen, key=lambda fila: abs(fila[1]))
    print(f"Menor pendiente absoluta: {mejor[0]} ({mejor[1]:.6f} ms/h)")
    print(f"Gráfico guardado en: {salida.resolve()}")
    if not show:
        plt.close(figura)


def graficar_pendientes(series_p1, series_p2, salida, show):
    # Orden de entrada: aging 0, -13, -14, -10.
    orden = [2, 1, 3, 0]
    aging = [-14, -13, -10, 0]
    proto1 = [series_p1[i][3] for i in orden]
    proto2 = [series_p2[i][3] for i in orden]

    fig, ax = plt.subplots(figsize=(9, 4.6))
    ax.plot(aging, proto1, 'o-', color='#0072BD', linewidth=1.5,
            markersize=5.5, label='Prototipo 1')
    ax.plot(aging, proto2, 'o-', color='#009900', linewidth=1.5,
            markersize=5.5, label='Prototipo 2')
    ax.axhline(0, color='0.35', linestyle=':', linewidth=1.2,
               label='Pendiente ideal: 0')
    ax.set_title('Comparación de pendientes del offset acumulado', fontsize=13)
    ax.set_xlabel('Valor de aging', fontsize=12)
    ax.set_ylabel('Pendiente (ms/h)', fontsize=12)
    ax.set_xticks(aging)
    ax.tick_params(labelsize=11)
    ax.set_xlim(-14.8, 1.0)
    ax.set_ylim(-3.2, 3.4)
    # Evita recortar valores si se analizan otros ensayos.
    ylo, yhi = ax.get_ylim()
    vmin, vmax = min(proto1 + proto2), max(proto1 + proto2)
    if vmin < ylo or vmax > yhi:
        margen = 0.05 * (vmax - vmin)
        ax.set_ylim(min(ylo, vmin - margen), max(yhi, vmax + margen))
    ax.grid(True, color='0.8', linewidth=0.6, alpha=0.65)
    ax.set_axisbelow(True)
    ax.legend(loc='upper left', fontsize=10)
    fig.tight_layout()
    salida.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(salida, dpi=GRAPH_DPI, bbox_inches='tight', facecolor='white')
    fig.savefig(salida.with_suffix('.svg'), bbox_inches='tight', facecolor='white')
    print(f"Gráfico guardado en: {salida.resolve()}")
    if not show:
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archivos', nargs=4, type=Path,
                        help='Cuatro logs del prototipo principal, en orden 0, -13, -14, -10.')
    parser.add_argument('--labels', nargs=4, metavar='ETIQUETA',
                        help='Etiquetas en el mismo orden que los archivos.')
    parser.add_argument('--proto2', nargs=4, type=Path, metavar='LOG',
                        help='Cuatro logs del otro prototipo, en orden 0, -13, -14, -10.')
    parser.add_argument('--sin-normalizar', action='store_true',
                        help='Conserva el offset inicial de cada ensayo.')
    parser.add_argument('--show', action='store_true', help='Abre los gráficos además de guardarlos.')
    parser.add_argument('--salida', type=Path, default=Path(DEFAULT_OUTPUT),
                        help='Ruta del PNG principal.')
    parser.add_argument('--salida-proto2', type=Path, default=Path(OTHER_OUTPUT),
                        help='Ruta del segundo PNG cuando se usa --proto2.')
    parser.add_argument('--salida-pendientes', type=Path, default=Path('Figura_5_7_pendientes_aging.png'),
                        help='Ruta del PNG de comparación de pendientes.')
    args = parser.parse_args()
    if args.proto2 and len({p.resolve() for p in (args.salida, args.salida_proto2, args.salida_pendientes)}) != 3:
        parser.error('Los tres gráficos deben tener rutas de salida diferentes.')
    if not args.show:
        plt.switch_backend('Agg')
    normalizar = not args.sin_normalizar
    labels = args.labels or ['aging 0', 'aging -13', 'aging -14', 'aging -10']
    grupos = [(DEFAULT_NAME, cargar_ensayos(args.archivos, labels, normalizar, DEFAULT_NAME), args.salida)]
    if args.proto2:
        labels2 = labels
        grupos.append((OTHER_NAME, cargar_ensayos(args.proto2, labels2, normalizar, OTHER_NAME), args.salida_proto2))
    grupos_preparados = [(nombre, preparar_ensayos(series), salida)
                         for nombre, series, salida in grupos]

    for nombre, preparados, salida in grupos_preparados:
        graficar(preparados, normalizar,
                 salida, nombre, args.show)

    if args.proto2:
        graficar_pendientes(grupos_preparados[0][1], grupos_preparados[1][1],
                            args.salida_pendientes, args.show)
    if args.show:
        plt.show()


if __name__ == '__main__':
    main()
