#!/usr/bin/env python3
"""comparación del MAE global con eje Y logarítmico.

Uso:
  python3 graficar_mae_diferencias.py resultados_mae/Resumen_global.csv
  python3 graficar_mae_diferencias.py resultados_mae/Resumen_global.csv --normalizado

Lee el resumen generado por calcular_media_mae_con_duracion.py.
No modifica los datos ni vuelve a calcular las estadísticas.
"""
import argparse
import csv
import math
from pathlib import Path
import matplotlib.pyplot as plt
from matplotlib.ticker import LogLocator, NullFormatter, FuncFormatter


def numero(s):
    return float(s.replace(',', '.'))


def formato_es(x, decimales=2):
    return f'{x:,.{decimales}f}'.translate(str.maketrans(',.', '.,'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path, help='Ruta de Resumen_global.csv')
    parser.add_argument('--normalizado', action='store_true',
                        help='Usar el MAE normalizado por duración (µs/h)')
    parser.add_argument('--salida', type=Path, default=Path('.'))
    parser.add_argument('--show', action='store_true')
    args = parser.parse_args()
    columna = ('MAE normalizado por duración (µs/h)' if args.normalizado
               else 'MAE (µs)')
    unidad = 'µs/h' if args.normalizado else 'µs'
    relojes = ('RTC calibrado', 'RTC corregido por Kalman')
    datos = {}
    with args.csv.open(encoding='utf-8-sig', newline='') as f:
        for fila in csv.DictReader(f, delimiter=';'):
            if fila['Reloj'] not in relojes:
                continue
            clave = (int(fila['Prototipo']), fila['Reloj'])
            if clave in datos:
                raise ValueError(f'Fila duplicada: {clave}')
            datos[clave] = (numero(fila[columna]), int(fila['Muestras comparables']))
    esperadas = {(p, r) for p in (1, 2) for r in relojes}
    if set(datos) != esperadas:
        raise ValueError(f'Se esperaban cuatro filas. Faltan: {esperadas - set(datos)}')
    valores = [v for v, _ in datos.values()]
    if any(not math.isfinite(v) or v <= 0 for v in valores):
        raise ValueError('El eje logarítmico requiere MAE positivos y finitos.')
    for p in (1, 2):
        if datos[p, relojes[0]][1] != datos[p, relojes[1]][1]:
            raise ValueError(f'Diferente número de muestras en el prototipo {p}')

    fig, ax = plt.subplots(figsize=(9.2, 4.9))
    ancho = .32
    base = 10**math.floor(math.log10(min(valores)))
    techo = 10**math.ceil(math.log10(max(valores)*1.2))
    ax.set_yscale('log')
    for p, color, delta in ((1, '#266294', -ancho/2), (2, '#009E39', ancho/2)):
        ys = [datos[p,r][0] for r in relojes]
        # Altura desde el límite inferior del eje hasta el MAE real.
        barras = ax.bar([i+delta for i in range(2)], [v-base for v in ys],
                        bottom=base, width=ancho, color=color, label=f'Prototipo {p}', zorder=3)
        for b, v in zip(barras, ys):
            ax.annotate(formato_es(v), (b.get_x()+b.get_width()/2, v),
                        xytext=(0,5), textcoords='offset points', ha='center',
                        va='bottom', fontsize=11, color='#303030')
    ax.set_ylim(base, techo)
    ax.set_xlim(-.52, 1.52)
    ax.set_xticks([0, 1], ['RTC calibrado', 'Kalman'])
    ax.set_ylabel(f'MAE global ({unidad})', fontsize=12)
    titulo = 'Diferencias horarias respecto del GNSS: MAE global'
    if args.normalizado:
        titulo = 'Diferencias horarias respecto del GNSS: MAE normalizado'
    ax.set_title(titulo, fontsize=13, fontweight='bold', pad=13)
    ax.yaxis.set_major_locator(LogLocator(base=10))
    ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: formato_es(v, 0)))
    ax.yaxis.set_minor_locator(LogLocator(base=10, subs=(2,3,4,5,6,7,8,9)))
    ax.yaxis.set_minor_formatter(NullFormatter())
    ax.grid(axis='y', which='major', color='#d7d7d7', lw=.85)
    ax.grid(axis='y', which='minor', color='#e8e8e8', lw=.45)
    ax.set_axisbelow(True)
    ax.tick_params(axis='both', labelsize=11)
    ax.spines[['top','right']].set_visible(False)
    ax.spines[['left','bottom']].set_color('#999999')
    # Ubicar leyenda por encima de los datos, sin cubrir las etiquetas de barras.
    ax.legend(loc='upper right', frameon=False, fontsize=10, ncol=2)
    n1,n2 = [datos[p,relojes[0]][1] for p in (1,2)]
    fig.text(.5,.025, f'Siete corridas · P1: {formato_es(n1,0)} muestras · P2: {formato_es(n2,0)} muestras · Eje Y logarítmico',
             ha='center', fontsize=9, color='#555555')
    fig.tight_layout(rect=(0,.065,1,1))
    args.salida.mkdir(parents=True, exist_ok=True)
    nombre = 'mae_diferencias' + ('_normalizado' if args.normalizado else '')
    for ext in ('png','svg'):
        fig.savefig(args.salida/f'{nombre}.{ext}', dpi=300, facecolor='white', bbox_inches='tight')
    if args.show:
        plt.show()
    plt.close(fig)


if __name__ == '__main__':
    main()
