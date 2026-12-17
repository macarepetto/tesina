#!/usr/bin/env python3
"""Compara los escenarios E1–E12.

Adaptación de comparar_kalman_qr_claro.py: conserva el simulador y la
lectura original de comparar_kalman_qr.py (debe estar en la misma carpeta).
Dependencias: numpy, matplotlib.

Uso (septiembre):
  python3 comparar_kalman_qr_claro.py 'log_20260906_112339_kalman.txt' --salida comparacion_septiembre3
Uso (octubre, sólo gráfico completo E3 y métricas de todos los escenarios):
  python3 comparar_kalman_qr_claro.py 'log_20261005_133141_8hs.txt' --solo-completa --salida comparacion_octubre
Achicar intevalo:
python3 comparar_kalman_qr_claro.py "log_20260906_112339_kalman.txt" \
  --minuto-inicial 66.0 --minuto-final 73.8 \
  --cambio-inicial 148.8 --cambio-final 158.8 \
  --salida comparacion_septiembre2  
Las ventanas sólo recortan la visualización. El filtro se ejecuta desde el
inicio del log y las métricas se calculan sobre la corrida completa.
"""
import argparse
import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from comparar_kalman_qr import cargar_jsonl, simular_kalman, evaluar_prediccion, TICK_US

CONFIGS = {
    'E1':  (1e-4, 1e-7, 1),
    'E2':  (1e-5, 1e-9, 1),
    'E3':  (1e-6, 1e-10, 1),
    'E4':  (1e-6, 1e-11, 1),
    'E5':  (1e-6, 1e-12, 1),
    'E6':  (1e-6, 1e-10, 0.02),
    'E7':  (1e-6, 1e-10, 1/12),  # Cuantización ideal, mostrado como 0,0833
    'E8':  (1e-6, 1e-10, 0.25),
    'E9':  (1e-6, 1e-10, 0.5),
    'E10': (1e-6, 1e-10, 4),
    'E11': (1e-6, 1e-10, 9),
    'E12': (1e-6, 1e-10, 25),
}
MOSTRAR_Q = ('E1', 'E2', 'E3', 'E4', 'E5')
MOSTRAR_R = ('E6', 'E7', 'E8', 'E9', 'E3', 'E10', 'E11', 'E12')
COLORES = {
    'E1':'#D97706', 'E2':'#E11D48', 'E3':'#047857',
    'E4':'#2563EB', 'E5':'#9333EA', 'E6':'#B91C1C',
    'E7':'#EA580C', 'E8':'#A16207', 'E9':'#0891B2',
    'E10':'#2563EB', 'E11':'#9333EA', 'E12':'#475569',
}
ESTILOS = {
    'E1':'-', 'E2':'--', 'E3':'-', 'E4':'-.', 'E5':':',
    'E6':'-', 'E7':'--', 'E8':'-.', 'E9':':',
    'E10':'-', 'E11':'--', 'E12':':',
}


def graficar(destino, t, offset, simulaciones, mostrar, mask, titulo, limites_y=None):
    fig, ax = plt.subplots(figsize=(10, 4.8))
    ax.step(t[mask], offset[mask], where='post', lw=1, alpha=.75,
            color='#808080', label='Offset registrado', zorder=1)
    for name in mostrar:
        phi, _ = simulaciones[name]
        ax.plot(t[mask], phi[mask]*TICK_US,
                lw=2 if name == 'E3' else 1.35,
                color=COLORES[name], linestyle=ESTILOS[name],
                label=name + (' (adoptada)' if name == 'E3' else ''),
                zorder=4 if name == 'E3' else 3)
    ax.set(xlabel='Tiempo desde el primer registro (min)',
           ylabel='Offset (µs)', title=titulo,
           xlim=(t[mask][0], t[mask][-1]))
    if limites_y is not None:
        ax.set_ylim(*limites_y)
    ax.grid(alpha=.2)
    ax.set_axisbelow(True)
    ax.title.set_fontsize(13)
    ax.xaxis.label.set_size(12)
    ax.yaxis.label.set_size(12)
    ax.tick_params(axis='both', labelsize=11)
    ax.legend(loc='upper left',
          ncol=3 if len(mostrar)>5 else 2,
          fontsize=10,
          frameon=True)
    fig.tight_layout()
    for ext in ('png', 'svg'):
        fig.savefig(destino.with_suffix('.'+ext), dpi=300, bbox_inches='tight')
    plt.close(fig)


def graficar_tramo(out, prefijo, t, offset, simulaciones, inicio, fin, titulo):
    mask = (t >= inicio) & (t <= fin)
    # Misma escala vertical para Q y R en un mismo tramo.
    valores = [offset[mask]] + [phi[mask]*TICK_US for phi, _ in simulaciones.values()]
    ymin = min(np.min(v) for v in valores)
    ymax = max(np.max(v) for v in valores)
    margen = max((ymax-ymin)*.05, 1)
    limites_y = (ymin-margen, ymax+margen)
    graficar(out/(prefijo+'_Q'), t, offset, simulaciones, MOSTRAR_Q, mask,
             titulo+' — variación de Q (R = 1)', limites_y)
    graficar(out/(prefijo+'_R'), t, offset, simulaciones, MOSTRAR_R, mask,
             titulo+' — variación de R (Q fija)', limites_y)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log',type=Path)
    parser.add_argument('--salida',type=Path,default=Path('comparacion_clara'))
    parser.add_argument('--minuto-inicial',type=float,default=66,
                        help='Inicio del tramo de pendiente estable (min)')
    parser.add_argument('--minuto-final',type=float,default=78,
                        help='Fin del tramo de pendiente estable (min)')
    parser.add_argument('--cambio-inicial',type=float,default=150,
                        help='Inicio del tramo con cambio de pendiente (min)')
    parser.add_argument('--cambio-final',type=float,default=180,
                        help='Fin del tramo con cambio de pendiente (min)')
    parser.add_argument('--solo-completa',action='store_true',
                        help='Omitir gráficos por tramos (mantiene las métricas de E1–E12)')
    args=parser.parse_args()
    if not args.log.is_file():parser.error('No se encuentra el archivo de log')
    # Lectura, orden y conversión del programa original.
    registros=cargar_jsonl(args.log)
    registros=[r for r in registros if r.get('modo') in ('PPS_INICIAL','PPS_KALMAN_Z_PHI','PPS_SIN_UPDATE_KALMAN','PPS_REENGANCHE','HOLDOVER')]
    ids={r.get('id') for r in registros}
    if len(ids)>1:parser.error('Log con mas de un dispositivo; separar por id antes de analizar')
    registros.sort(key=lambda r: (float(r['ms']),int(r.get('pps_seq')or 0)))
    if len(registros)<30:parser.error('Muy pocos registros validos')
    t=np.asarray([(r['ms']-registros[0]['ms'])/60000 for r in registros])
    offset=np.asarray([float(r.get('offset_ticks') or 0)*TICK_US for r in registros])
    if not args.solo_completa:
        for inicio, fin in ((args.minuto_inicial,args.minuto_final),(args.cambio_inicial,args.cambio_final)):
            if not 0 <= inicio < fin <= t[-1] or np.count_nonzero((t>=inicio)&(t<=fin))<20:
                parser.error(f'Tramo inválido: {inicio}–{fin} min; duración del log: {t[-1]:.2f} min')
    # Se mantiene el simulador importado, sin reiniciarlo en los tramos.
    simulaciones={name:simular_kalman(registros,*config) for name,config in CONFIGS.items()}
    args.salida.mkdir(parents=True,exist_ok=True)

    # Métricas originales sobre la corrida completa; se añade el MAE residual
    # posterior a la actualización, sólo en registros usados como medición.
    validos=np.asarray([r.get('modo')=='PPS_KALMAN_Z_PHI' and r.get('offset_ticks') is not None for r in registros])
    resultados=[]
    for name,(qphi,qf,R) in CONFIGS.items():
        phi,f=simulaciones[name]
        mae5,n5=evaluar_prediccion(registros,phi,f,300,300)
        mae10,n10=evaluar_prediccion(registros,phi,f,600,300)
        residual=np.abs(offset[validos]-phi[validos]*TICK_US)
        resultados.append({'config':name,'q_phi':qphi,'q_f':qf,'R_phi':R,
                           'MAE_residual_us':round(float(np.mean(residual)),4),
                           'n_residual':int(validos.sum()),
                           'MAE_pred_5min_us':round(mae5,4),'n_5min':n5,
                           'MAE_pred_10min_us':round(mae10,4),'n_10min':n10})
    with (args.salida/'metricas.csv').open('w',newline='',encoding='utf8') as file:
        writer=csv.DictWriter(file,list(resultados[0]));writer.writeheader();writer.writerows(resultados)
    for row in resultados:
        print(f"{row['config']:4s} residual: {row['MAE_residual_us']:.2f} us; 5 min: {row['MAE_pred_5min_us']:.2f} us; 10 min: {row['MAE_pred_10min_us']:.2f} us")

    if not args.solo_completa:
        graficar_tramo(args.salida,'01_pendiente_estable',t,offset,simulaciones,
                       args.minuto_inicial,args.minuto_final,'Pendiente aproximadamente constante')
        graficar_tramo(args.salida,'02_cambio_pendiente',t,offset,simulaciones,
                       args.cambio_inicial,args.cambio_final,'Cambio de pendiente')
    graficar(args.salida/'03_corrida_completa_E3',t,offset,simulaciones,('E3',),
             np.ones(len(t),dtype=bool),'Corrida completa — configuración adoptada')
    print('\nArchivos guardados en',args.salida.resolve())

if __name__=='__main__':main()
