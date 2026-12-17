#!/usr/bin/env python3
"""Compara cuatro ensayos de aging por prototipo.

Las regresiones utilizan las ventanas ya seleccionadas para la tesina.
Con --proto2 se generan los gráficos de ambos prototipos.
Con --duracion HORAS se limita solamente la visualización.
Orden obligatorio de los logs: aging 0, -13, -14, -10 en ambos grupos.
"""

from __future__ import annotations

import argparse
import json
import math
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
DEFAULT_OUTPUT = "comparacion_cuatro_agings_proto1.png"
OTHER_OUTPUT = "comparacion_cuatro_agings_proto2.png"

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


def preparar_ensayos(series, duracion):
    preparados = []
    for etiqueta, tiempos, offsets in series:
        pares = [(t, y) for t, y in zip(tiempos, offsets)
                 if t <= duracion + 1e-12]
        if len(pares) < 2:
            raise SystemExit(f"{etiqueta}: no hay suficientes datos en la ventana común.")
        x, y = map(list, zip(*pares))
        pendiente, intercepto, r2 = regresion_lineal(x, y)
        preparados.append((etiqueta, x, y, pendiente, intercepto, r2))
    return preparados


def graficar(series, duracion, normalizar, salida, nombre, show):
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
    ax.set_ylim(-0.75, 1.0)
    ax.yaxis.set_major_locator(MultipleLocator(0.25))
    ax.set_xlim(0, 0.30)
    ax.grid(True, alpha=.55)
    ax.legend(handles, labels, loc='best')
    figura.tight_layout()
    salida.parent.mkdir(parents=True, exist_ok=True)
    figura.savefig(salida, dpi=GRAPH_DPI)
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archivos', nargs=4, type=Path,
                        help='Cuatro logs del prototipo principal, en orden 0, -13, -14, -10.')
    parser.add_argument('--labels', nargs=4, metavar='ETIQUETA',
                        help='Etiquetas en el mismo orden que los archivos.')
    parser.add_argument('--proto2', nargs=4, type=Path, metavar='LOG',
                        help='Cuatro logs del otro prototipo, en orden 0, -13, -14, -10.')
    parser.add_argument('--duracion', type=float, metavar='HORAS',
                        help='Límite visual en horas. No modifica las regresiones. Por defecto: 86 min para P1 y 17 min para P2.')
    parser.add_argument('--sin-normalizar', action='store_true',
                        help='Conserva el offset inicial de cada ensayo.')
    parser.add_argument('--show', action='store_true', help='Abre los gráficos además de guardarlos.')
    parser.add_argument('--salida', type=Path, default=Path(DEFAULT_OUTPUT),
                        help='Ruta del PNG principal.')
    parser.add_argument('--salida-proto2', type=Path, default=Path(OTHER_OUTPUT),
                        help='Ruta del segundo PNG cuando se usa --proto2.')
    args = parser.parse_args()
    if args.duracion is not None and (not math.isfinite(args.duracion) or args.duracion <= 0):
        parser.error('--duracion debe ser un número positivo y finito')
    if args.proto2 and args.salida.resolve() == args.salida_proto2.resolve():
        parser.error('Los dos gráficos deben tener rutas de salida diferentes.')
    if not args.show:
        plt.switch_backend('Agg')
    normalizar = not args.sin_normalizar
    labels = args.labels or [p.stem for p in args.archivos]
    grupos = [(DEFAULT_NAME, cargar_ensayos(args.archivos, labels, normalizar, DEFAULT_NAME), args.salida)]
    if args.proto2:
        labels2 = args.labels or [p.stem for p in args.proto2]
        grupos.append((OTHER_NAME, cargar_ensayos(args.proto2, labels2, normalizar, OTHER_NAME), args.salida_proto2))
    # Ventanas de cálculo de las pendientes utilizadas en la tesina.
    # Orden de archivos: aging 0, -13, -14, -10.
    ventanas_min = {
        DEFAULT_NAME: [80, 86, 86, 65],
        OTHER_NAME: [12, 8.1667, 9.45, 17]
    }

    for nombre, series, salida in grupos:
        preparados = []

        for ensayo, minutos in zip(series, ventanas_min[nombre]):
            preparados.extend(
                preparar_ensayos([ensayo], minutos / 60)
            )

        # Duración utilizada únicamente para visualizar.
        duracion_visual = 86 / 60 if nombre == DEFAULT_NAME else 17 / 60

        if args.duracion is not None:
            duracion_visual = min(duracion_visual, args.duracion)

        graficar(preparados, duracion_visual, normalizar,
                 salida, nombre, args.show)
    if args.show:
        plt.show()


if __name__ == '__main__':
    main()