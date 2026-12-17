#!/usr/bin/env python3
"""Compara E1–E12 combinando los errores de dos ensayos independientes.
Requiere comparar_kalman_qr.py junto a este archivo, numpy y matplotlib.
Uso: python3 graficar_metricas_kalman_globales.py LOG_SEPT LOG_OCT
Cada filtro se inicializa por separado en cada log. No se concatenan estados.
Los MAE globales se calculan directamente sobre todos los errores individuales (µs).
"""
import argparse
import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from comparar_kalman_qr import cargar_jsonl, simular_kalman, TICK_US

CONFIGS = {
    'E1': (1e-4, 1e-7, 1), 'E2': (1e-5, 1e-9, 1),
    'E3': (1e-6, 1e-10, 1), 'E4': (1e-6, 1e-11, 1),
    'E5': (1e-6, 1e-12, 1), 'E6': (1e-6, 1e-10, .02),
    'E7': (1e-6, 1e-10, 1/12), 'E8': (1e-6, 1e-10, .25),
    'E9': (1e-6, 1e-10, .5), 'E10': (1e-6, 1e-10, 4),
    'E11': (1e-6, 1e-10, 9), 'E12': (1e-6, 1e-10, 25),
}
METRICAS = (
    ('MAE_residual_us', 'n_residual', 'MAE residual', 'mae_residual_global'),
    ('MAE_pred_5min_us', 'n_5min', 'MAE de predicción a 5 minutos', 'mae_prediccion_5min_global'),
    ('MAE_pred_10min_us', 'n_10min', 'MAE de predicción a 10 minutos', 'mae_prediccion_10min_global'),
)

def errores_prediccion(rows, phi, f, horizonte_s, cada_s=300):
    """Se finge perder el GNSS en diversos puntos; se compara la prediccion
    sin actualizaciones con el offset medido H segundos despues.
    NO es un ensayo real de corte GNSS ni una medida absoluta independiente.
    """
    valid = {int(r['pps_seq']): i for i, r in enumerate(rows)
             if r.get('modo') == 'PPS_KALMAN_Z_PHI'
             and isinstance(r.get('pps_seq'), int)
             and r.get('offset_ticks') is not None}
    if not valid:
        return np.asarray([], dtype=float)
    first = min(valid)
    errores = []
    for seq, i in sorted(valid.items()):
        if (seq - first) % cada_s != 0:
            continue
        j = valid.get(seq + horizonte_s)
        if j is None:
            continue
        pred_phi = phi[i] + f[i] * horizonte_s
        medido_futuro = float(rows[j]['offset_ticks'])
        errores.append(abs(pred_phi - medido_futuro) * TICK_US)
    if not errores:
        return np.asarray([], dtype=float)
    return np.asarray(errores, dtype=float)



def calcular(log):
    rows = cargar_jsonl(log)
    rows.sort(key=lambda r: (float(r['ms']), int(r.get('pps_seq') or 0)))
    if len(rows) < 30 or len({r.get('id') for r in rows}) > 1:
        raise ValueError(f'Log inválido o con múltiples dispositivos: {log}')
    duracion_h = (rows[-1]['ms'] - rows[0]['ms']) / 3_600_000
    offset = np.asarray([float(r.get('offset_ticks') or 0)*TICK_US for r in rows])
    validos = np.asarray([r.get('modo') == 'PPS_KALMAN_Z_PHI' and r.get('offset_ticks') is not None for r in rows])
    resultados = []
    errores = {}
    for config, (qphi, qf, R) in CONFIGS.items():
        phi, f = simular_kalman(rows, qphi, qf, R)
        e5 = errores_prediccion(rows, phi, f, 300, 300)
        e10 = errores_prediccion(rows, phi, f, 600, 300)
        er = np.abs(offset[validos] - phi[validos]*TICK_US)
        errores[config] = {'MAE_residual_us': er, 'MAE_pred_5min_us': e5,
                           'MAE_pred_10min_us': e10}
        if any(not len(v) or not np.isfinite(v).all() for v in errores[config].values()):
            raise ValueError(f'Métrica sin datos válidos: {log}, {config}')
        mae5, n5 = float(np.mean(e5)), len(e5)
        mae10, n10 = float(np.mean(e10)), len(e10)
        residual = float(np.mean(er))
        resultados.append(dict(log=log.name, config=config, q_phi=qphi, q_f=qf,
            R_phi=R, duracion_h=duracion_h, n_registros=len(rows),
            MAE_residual_us=residual, n_residual=int(validos.sum()),
            MAE_pred_5min_us=mae5, n_5min=n5,
            MAE_pred_10min_us=mae10, n_10min=n10))
    print(f'{log.name}: {duracion_h:.9f} h; {len(rows)} registros; {int(validos.sum())} residuos; {n5}/{n10} predicciones')
    return resultados, errores

def combinar(a, b, errores_a, errores_b):
    globales = []
    for r1, r2 in zip(a, b):
        assert r1['config'] == r2['config']
        fila = {k:r1[k] for k in ('config','q_phi','q_f','R_phi')}
        fila['duracion_h'] = r1['duracion_h'] + r2['duracion_h']
        for mae, n, _, _ in METRICAS:
            # Se unen errores individuales, nunca estados ni MAE por corrida.
            valores = np.concatenate((errores_a[fila['config']][mae],
                                      errores_b[fila['config']][mae]))
            fila[n] = len(valores)
            fila[mae] = float(np.mean(valores))
        globales.append(fila)
    return globales

def guardar_csv(path, filas):
    with path.open('w', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(filas[0]))
        w.writeheader(); w.writerows(filas)

def graficar(out, filas, metrica, n, titulo, nombre):
    x = np.arange(len(filas))
    valores = [r[metrica] for r in filas]
    fig, ax = plt.subplots(figsize=(10, 4.8))
    ax.axvspan(1.5, 2.5, color='#EAEAEA', zorder=0)
    barras = ax.bar(x, valores, width=.64, color=['#29965e' if r['config']=='E3' else '#7FB3D5' for r in filas],
                    edgecolor='black', linewidth=.65, zorder=3)
    ax.bar_label(barras, labels=[f'{v:.2f}'.replace('.',',') for v in valores], padding=3, fontsize=10)
    ax.set(xticks=x, xticklabels=[r['config'] for r in filas], xlabel='Escenario',
           ylabel=titulo+' (µs)', title='Comparación global del '+titulo,
           ylim=(0, max(valores)*1.22))
    ax.text(.99,.96, f"Ambas corridas · n = {filas[0][n]:,}".replace(',','.'), transform=ax.transAxes,
            ha='right', va='top', fontsize=10)
    ax.grid(axis='y', alpha=.25); ax.set_axisbelow(True)
    ax.tick_params(labelsize=11); fig.tight_layout()
    for ext in ('png','svg'):
        fig.savefig(out/(nombre+'.'+ext), dpi=300, bbox_inches='tight')
    plt.close(fig)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('septiembre', type=Path); p.add_argument('octubre', type=Path)
    p.add_argument('--salida', type=Path, default=Path('metricas_kalman_directas'))
    args=p.parse_args()
    a, errores_a=calcular(args.septiembre)
    b, errores_b=calcular(args.octubre)
    filas=combinar(a,b,errores_a,errores_b)
    args.salida.mkdir(parents=True, exist_ok=True)
    guardar_csv(args.salida/'metricas_por_corrida.csv', a+b)
    guardar_csv(args.salida/'metricas_globales.csv', filas)
    for m,n,t,archivo in METRICAS:
        graficar(args.salida, filas, m,n,t,archivo)
    for r in filas:
        print(r['config'], *(f'{r[m]:.4f}' for m,_,_,_ in METRICAS))
    print('Resultados guardados en', args.salida.resolve())

if __name__ == '__main__':
    main()
