#!/usr/bin/env python3
"""Análisis offline de logs JSONL anteriores al 21/11, GNSS–RTC. Python 3.10+.
Dependencias: numpy matplotlib openpyxl. No modifica los logs.
"""
import argparse
import json
import math
from datetime import datetime, timezone
from collections import Counter
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from openpyxl import Workbook
from openpyxl.styles import Font, PatternFill, Alignment
from openpyxl.utils import get_column_letter
from openpyxl.drawing.image import Image

TICK_US = 1e6 / 32768
CLOCKS = {'GNSS': 'gnss_us', 'RTC calendario/SQW': 'rtc_fisico_us',
          'RTC lógico 32 kHz': 'rtc_us', 'Kalman': 'kalman_us'}
COLORS = {'GNSS':'#222222','RTC calendario/SQW':'#c44e52','RTC lógico 32 kHz':'#dd8452','Kalman':'#2ca02c'}
# ============================================================
# CONFIGURACIÓN VISUAL DE LOS GRÁFICOS (no cambia los cálculos)
# Tamaños de letra en puntos. Modificar aquí para los tres PNG.
# ============================================================
FONT_TITLE = 18       # Títulos
FONT_AXIS = 18        # Nombres de los ejes
FONT_TICKS = 16       # Números y marcas de los ejes
FONT_LEGEND = 16      # Leyendas
GRAPH_DPI = 300       # Resolución de los PNG

# Nombres de los ejes
LABEL_TIME = 'Tiempo transcurrido (h)'
LABEL_CLOCK_ERROR = 'Desfase temporal con respecto al GNSS (µs)'
LABEL_OFFSET = 'Offset (ticks)'
LABEL_FREQ = 'Deriva (ppm)'
LABEL_PPS = 'Error (ticks)'
LABEL_UTC = 'Estado UTC'
LABEL_CORRECTION = 'Corrección (µs)'

plt.rcParams.update({
    'axes.titlesize': FONT_TITLE,
    'axes.labelsize': FONT_AXIS,
    'xtick.labelsize': FONT_TICKS,
    'ytick.labelsize': FONT_TICKS,
    'legend.fontsize': FONT_LEGEND,
})

NUM = ['ms','sample_ticks','aging',*CLOCKS.values(),'pps_seq','pps_pending','pps_discarded',
       'pps_ticks','pps_diff_ticks','pps_period_us','pps_error_ticks','offset_ticks',
       'kalman_phi','kalman_f','kalman_y_phi','kalman_k_phi','kalman_k_f','kalman_p00',
       'kalman_p01','kalman_p10','kalman_p11','satelites','pdop','hdop','holdover_steps',
       'ms_since_last_pps','diff','seq_delta','desfase_rtc_us','desfase_kalman_us','evento_num','evento_retardo_registro_us',
       'evento_descartados','offset_rtc_gnss_us','offset_kalman_gnss_us','kalman_menos_rtc_us']
FLAGS = ['rtc_aligned','rtc_calibrado','kalman_trained','pps_valid','interval_valid',
         'utc_referencia_lista','offset_medido_disponible','diff_outlier','kalman_prediccion','kalman_actualizado','evento_captura_ok',
         'gnss_evento_interpolado_32k']
TEXT = ['modo','detalle','gnss','rtc_fisico','rtc','kalman','escala_hora']

def number(x):
    return isinstance(x,(int,float)) and not isinstance(x,bool) and math.isfinite(x)

def iso_us(value):
    if not isinstance(value,str): return None
    try:
        dt=datetime.fromisoformat(value.replace('Z','+00:00'))
        if dt.tzinfo is not None: dt=dt.astimezone(timezone.utc).replace(tzinfo=None)
        delta=dt-datetime(1970,1,1)
        return (delta.days*86400+delta.seconds)*1000000+delta.microseconds
    except (ValueError,OverflowError): return None


def load(path):
    groups, issues, counts = {}, [], Counter()
    with path.open(encoding='utf-8-sig',errors='replace') as f:
        for i,line in enumerate(f,1):
            if not line.strip(): counts['vacías']+=1; continue
            try: d=json.loads(line)
            except ValueError:
                counts['JSON inválido']+=1; issues.append((i,'JSON inválido',line[:240].strip())); continue
            mode=d.get('modo') if isinstance(d,dict) else None
            if (not isinstance(d,dict) or d.get('schema')==2 or not number(d.get('ms'))
                or not isinstance(mode,str) or not (mode.startswith('PPS_') or mode=='HOLDOVER')
                or not any(k in d for k in ('reloj_gnss_pps','reloj_rtc_32k','reloj_kalman'))):
                counts['Formato incompatible']+=1; issues.append((i,'Formato incompatible',line[:240].strip())); continue
            ident=str(d.get('id') or 'sin_id')
            row={k:d.get(k) for k in NUM+FLAGS+TEXT}; row['linea']=i; row['id']=ident
            row['modo']='HOLDOVER' if mode=='HOLDOVER' else 'PPS'; row['detalle']=mode
            # Claves internas reutilizadas; no implican equivalencia con el RTC final.
            for target,source in [('gnss','reloj_gnss_pps'),('rtc_fisico','reloj_rtc_calendario_sqw'),('rtc','reloj_rtc_32k'),('kalman','reloj_kalman')]:
                row[target]=d.get(source); row[target+'_us']=iso_us(row[target])
                if row[target] is not None and row[target+'_us'] is None:
                    issues.append((i,'Hora ISO inválida: '+source,str(row[target])))
            row['sample_ticks']=d.get('ticks_raw') if row['modo']=='PPS' else None
            row['pps_ticks']=d.get('ticks_window')
            row['pps_diff_ticks']=d.get('diff')
            row['pps_error_ticks']=d['ticks_window']-32768 if number(d.get('ticks_window')) else None
            row['rtc_aligned']=d.get('rtc_sync_utc')
            row['escala_hora']='ISO publicada (zona no especificada)'
            groups.setdefault(ident,[]).append(row); counts['Válidos']+=1
    return groups,issues,counts

def sessions(rows):
    out=[]; cur=[]; prev=None; wrap=0
    for r in rows:
        ms=r['ms']; ticks=r['sample_ticks']; r['orden_anomalo']=False
        if prev is not None and ms<prev['ms']:
            pt=prev['sample_ticks']
            if prev['ms']>2**32-100000 and ms<100000 and number(ticks) and number(pt) and ticks>=pt:
                wrap+=2**32
            elif prev['ms']-ms>1000 and ((number(ticks) and number(pt) and ticks<pt) or r['detalle']=='PPS_INICIAL'):
                out.append(cur);cur=[];wrap=0
            else: r['orden_anomalo']=True
        r['ms_ext']=ms+wrap;cur.append(r);prev=r
    if cur: out.append(cur)
    return out

def arr(rows,k):
    return np.array([r[k] if number(r.get(k)) else np.nan for r in rows],dtype=float)

def flag(rows,k): return np.array([r.get(k) is True for r in rows],dtype=bool)
def stats(a):
    a=a[np.isfinite(a)]
    if not len(a): return [0]+[None]*10
    return [len(a),float(np.mean(a)),float(np.std(a)),float(np.sqrt(np.mean(a*a))),
            float(np.mean(np.abs(a))),float(np.median(a)),float(np.percentile(np.abs(a),95)),
            float(np.min(a)),float(np.max(a)),float(np.max(np.abs(a))),float(np.ptp(a))]

def regression(t,y):
    m=np.isfinite(t)&np.isfinite(y); x=t[m]; a=y[m]
    if len(a)<2 or np.ptp(x)==0:return [None]*3
    xc=x-x.mean(); ac=a-a.mean(); slope=float(np.dot(xc,ac)/np.dot(xc,xc)); ss=float(np.dot(ac,ac))
    r2=1-float(np.dot(ac-slope*xc,ac-slope*xc))/ss if ss else None
    return [slope,slope/3600,r2] # x horas, y us: us/h y ppm

def clean(v):
    if isinstance(v,np.generic): v=v.item()
    if isinstance(v,float) and not math.isfinite(v):return None
    if isinstance(v,str) and v.startswith(('=','+','-','@')):return "'"+v
    return v

def sheet(wb,name,headers,data,widths=None):
    ws=wb.create_sheet(name[:31]); ws.freeze_panes='A2'
    for i,h in enumerate(headers,1): ws.column_dimensions[get_column_letter(i)].width=(widths[i-1] if widths and i<=len(widths) else min(32,max(15,len(h)+2)))
    for col,h in enumerate(headers,1):
        c=ws.cell(1,col,h); c.fill=PatternFill('solid',fgColor='203B53'); c.font=Font(bold=True,color='FFFFFF');c.alignment=Alignment(wrap_text=True,vertical='center')
    ws.row_dimensions[1].height=32
    for row in data:ws.append([clean(v) for v in row])
    ws.auto_filter.ref=ws.dimensions
    return ws

def big_sheet(wb,name,headers,data):
    # Sólo para --datos: hojas de detalle pueden ser grandes.
    ws=sheet(wb,name,headers,[])
    for row in data:ws.append([clean(v) for v in row])
    ws.auto_filter.ref=ws.dimensions
    return ws

STAT_HEAD=['N','Media','Desv. estándar (pobl.)','RMS','MAE','Mediana','P95 absoluto','Mínimo','Máximo','Máximo absoluto','Pico a pico']

def analyse(rows,tag,plot_title,folder,wb,summary,errors,diagnostics,holds,events,anomalies,dist,quality,with_data,show):
    ms=arr(rows,'ms_ext'); t=(ms-ms[0])/3.6e6
    modes=np.array([r['modo'] for r in rows]); details=np.array([r.get('detalle') or '' for r in rows]); pps=modes=='PPS'; hold=modes=='HOLDOVER'; ev=modes=='EVENTO_FISICO'; periodic=pps|hold
    utc=flag(rows,'utc_referencia_lista'); utc_known=np.array([isinstance(r.get('utc_referencia_lista'),bool) for r in rows]); upd=flag(rows,'kalman_actualizado'); pred=flag(rows,'kalman_prediccion'); valid=flag(rows,'interval_valid'); aligned=flag(rows,'rtc_aligned')
    clocks={k:arr(rows,v) for k,v in CLOCKS.items()}; gn=clocks['GNSS']; comparable=pps&np.isfinite(gn); available_clocks=[k for k,a in clocks.items() if np.isfinite(a).any()]
    common=comparable.copy()
    for k in available_clocks:common &= np.isfinite(clocks[k])
    if len(available_clocks)<2:common[:]=False
    nclocks=len(available_clocks)
    diff={k:a-gn for k,a in clocks.items()}; ticks=arr(rows,'pps_error_ticks'); period=arr(rows,'pps_period_us'); offset=arr(rows,'offset_ticks'); phi=arr(rows,'kalman_phi'); freq=arr(rows,'kalman_f'); seq=arr(rows,'pps_seq'); pending=arr(rows,'pps_pending')
    counts=Counter(zip(modes,details)); span=float(np.max(t)-np.min(t)); npps=int(pps.sum())
    summary.extend([[tag,k,v] for k,v in [('Prototipo',next(iter({r.get('id') for r in rows if r.get('id')}),tag.split('_S')[0])),('Aging observado',', '.join(map(str,sorted({r['aging'] for r in rows if number(r['aging'])})))),('Registros',len(rows)),('Duración registrada (h)',span),('PPS',npps),('HOLDOVER (registros)',int(hold.sum())),('Eventos físicos (no soportados por formato verificado)',None),('PPS con GNSS',int(comparable.sum())),('Relojes con datos',', '.join(available_clocks)),(f'PPS con los {nclocks} relojes disponibles',int(common.sum()) if nclocks>=2 else None),('PPS con UTC referencia lista',int((pps&utc).sum()) if (pps&utc_known).any() else None),('PPS intervalo válido',int((pps&valid).sum())),('PPS update Kalman',int((pps&upd).sum())),('Predicciones sin update',int((pred&~upd).sum())),('PPS reenganche',int((pps&(details=='PPS_REENGANCHE')).sum())),('Registros con orden anómalo',sum(r['orden_anomalo'] for r in rows))]])
    for k in ('gnss','rtc_fisico','rtc','kalman'):
        available=[r[k] for r in rows if r.get(k)]
        summary.extend([[tag,f'Primer {k} publicado',available[0] if available else None],[tag,f'Último {k} publicado',available[-1] if available else None]])
    for limit in (1,2,3,10):
        summary.append([tag,f'Updates con |diff registrado| > {limit} (sólo diagnóstico)',int((pps&upd&(np.abs(arr(rows,'diff'))>limit)).sum()) if (pps&upd&np.isfinite(arr(rows,'diff'))).any() else None])
    for k,a in clocks.items():
        summary.append([tag,f'{k}: disponibilidad en PPS (%)',100*int((pps&np.isfinite(a)).sum())/npps if npps and k in available_clocks else None])
    common3=comparable&np.isfinite(clocks['RTC lógico 32 kHz'])&np.isfinite(clocks['Kalman'])
    for k,a in clocks.items():
        if k=='GNSS' or k not in available_clocks:continue
        own=comparable&np.isfinite(a)
        for label,mask in [('Pares disponibles',own),(f'Mismos {nclocks} relojes',common),(f'Mismos {nclocks} + UTC referencia lista',common&utc)]:
            y=np.where(mask,diff[k],np.nan); errors.append([tag,k+' − GNSS',label,*stats(y),*regression(t,y)])
        if nclocks==4 and k in ('RTC lógico 32 kHz','Kalman'):
            y=np.where(common3,diff[k],np.nan); errors.append([tag,k+' − GNSS','Mismos 3 relojes (sin calendario/SQW)',*stats(y),*regression(t,y)])
    # Estadísticas del diagnóstico separadas según criterio real del firmware.
    regular=pps&valid&(pending==1)&(arr(rows,'seq_delta')==1)&(period>0)&(details!='PPS_REENGANCHE')
    for label,mask in [('Todos los PPS con período',pps&(period>0)),('Intervalo válido, pending=1, sin reenganche',regular),('Update Kalman',pps&upd),('Update Kalman, UTC referencia no lista',pps&upd&utc_known&~utc)]:
        for name,a in [('Conteo ventana − 32768 (ticks)',ticks),('diff registrado (ticks)',arr(rows,'diff')),('Período ESP − 1 s (µs)',period-1e6)]:
            diagnostics.append([tag,name,label,*stats(np.where(mask,a,np.nan))])
        vals=ticks[mask&np.isfinite(ticks)]; c=Counter(vals.tolist())
        for v,n in sorted(c.items()):dist.append([tag,label,v,n])
    for name,a,mask in [('Offset acumulado (ticks)',offset,pps),('Offset con medición disponible (ticks)',offset,pps&flag(rows,'offset_medido_disponible')),('Phi (ticks)',phi,pps|hold),('f (ticks/paso)',freq,pps|hold),('Innovación (ticks)',arr(rows,'kalman_y_phi'),pps&upd),('Kalman − RTC (µs)',clocks['Kalman']-clocks['RTC lógico 32 kHz'],hold),('Satélites',arr(rows,'satelites'),pps),('PDOP registrado',arr(rows,'pdop'),pps),('HDOP registrado',arr(rows,'hdop'),pps)]:
        diagnostics.append([tag,name,'Registros correspondientes',*stats(np.where(mask,a,np.nan))])
    for name in ('desfase_rtc_us','desfase_kalman_us'):
        a=arr(rows,name); y=np.where(comparable,a,np.nan)
        if np.isfinite(y).any():errors.append([tag,name+' (valor directo JSON)','PPS con GNSS publicado',*stats(y),*regression(t,y)])
    for (m,d),n in sorted(counts.items()):quality.append([tag,m,d,n])
    # Reconstrucción retrospectiva entre anclas publicadas. Sólo diagnóstico, no corrige offset.
    anchor=np.flatnonzero(comparable&utc&np.isfinite(offset)&np.isfinite(arr(rows,'sample_ticks')))
    pcnt=arr(rows,'sample_ticks'); gapdiff=np.full(len(rows),np.nan)
    if len(anchor):
        i=anchor[0]; anchor=anchor[((gn[anchor]-gn[i])%1e6)==0]; gapdiff[anchor]=(pcnt[anchor]-pcnt[i])-32768*(gn[anchor]-gn[i])/1e6-(offset[anchor]-offset[i])
        diagnostics.append([tag,'PCNT−GNSS menos variación offset (ticks)','Anclas PPS con UTC referencia lista y offset disponible',*stats(gapdiff)])
    # Episodios: bloques HOLDOVER en registros periódicos (eventos no los interrumpen).
    ix=np.flatnonzero(periodic); starts=[]; j=0
    while j<len(ix):
        if not hold[ix[j]]:j+=1;continue
        b=j
        while j<len(ix) and hold[ix[j]]:j+=1
        first,last=ix[b],ix[j-1]; before=ix[b-1] if b else None; after=ix[j] if j<len(ix) else None
        a0=anchor[anchor<first]; a1=anchor[anchor>last]; ia=int(a0[-1]) if len(a0) else None; ib=int(a1[0]) if len(a1) else None
        measured=delta=res=None
        if ia is not None and ib is not None:
            sec=(gn[ib]-gn[ia])/1e6
            if sec>0 and sec.is_integer():
                measured=(pcnt[ib]-pcnt[ia])-32768*sec;delta=offset[ib]-offset[ia];res=delta-measured
        holds.append([tag,len(starts)+1,t[first],t[last],j-b,(ms[last]-ms[first])/1000,
                      (ms[after]-ms[before])/1000 if before is not None and after is not None else None,
                      rows[after]['linea'] if after is not None else None,t[ib] if ib is not None else None,
                      offset[ia] if ia is not None else None,offset[ib] if ib is not None else None,measured,delta,res,
                      'Cerrado' if after is not None else 'Abierto al fin del log'])
        starts.append((t[before] if before is not None else t[first],t[after] if after is not None else t[last]))
    prevseq=None; gaps=0; prev_offset=None
    for i,r in enumerate(rows):
        if ev[i]:events.append([tag,r['linea'],t[i],r['evento_num'],r['evento_captura_ok'],r['gnss_evento_interpolado_32k'],r['ms_since_last_pps'],*[r.get(k) for k in ('gnss','rtc_fisico','rtc','kalman')],*[diff[k][i] for k in list(CLOCKS)[1:]]]);continue
        if not pps[i]:continue
        reasons=[]
        if not valid[i]:reasons.append('intervalo inválido')
        if np.isfinite(ticks[i]) and abs(ticks[i])>10:reasons.append('|error| >10 (diagnóstico)')
        if upd[i] and utc_known[i] and not utc[i]:reasons.append('update con UTC referencia no lista')
        if r.get('diff_outlier') is True:reasons.append('diff_outlier registrado')
        if not upd[i] and aligned[i]:reasons.append('sin update después de sincronización inicial')
        if np.isfinite(pending[i]) and pending[i]>1:reasons.append('pending >1')
        if np.isfinite(seq[i]):
            if prevseq is not None and seq[i]-prevseq>1:gaps+=int(seq[i]-prevseq-1);reasons.append('salto de secuencia')
            prevseq=seq[i]
        delta_o=None
        if np.isfinite(offset[i]):
            if prev_offset is not None:delta_o=offset[i]-prev_offset
            prev_offset=offset[i]
        if reasons:anomalies.append([tag,r['linea'],t[i],r['detalle'],r['pps_seq'],r['pps_error_ticks'],r['pps_period_us'],r['offset_ticks'],delta_o,r['utc_referencia_lista'],r['kalman_actualizado'],r['satelites'],r['pdop'],'; '.join(reasons)])
    summary.extend([[tag,'PPS no observados según saltos de secuencia',gaps],[tag,'Episodios HOLDOVER registrados',len(starts)],[tag,'Mayor intervalo entre límites de HOLDOVER (s)',max(((r-l)*3600 for l,r in starts),default=None)]])
    # Gráficas: todos los puntos, sin conectar huecos de referencia.
    if not with_data and len(rows)==1 and not any(np.isfinite(a).any() for a in clocks.values()) and not np.isfinite(offset).any():
        return []
    def series(ax,a,mask,label,color=None):
        y=np.where(mask,a,np.nan)
        # Insertar NaN entre muestras separadas >2 s sin quitar ninguna.
        gaps=np.flatnonzero(np.diff(t)>2/3600)+1
        ax.plot(np.insert(t,gaps,np.nan),np.insert(y,gaps,np.nan),lw=.85,marker='.',markersize=1,label=label,color=color)
    def finish(fig,name):
        fig.tight_layout(); path=folder/f'{tag}_{name}.png';fig.savefig(path,dpi=GRAPH_DPI)
        if not show:plt.close(fig)
        return path
    def shade(ax):
        for l,r in starts:ax.axvspan(l,r,color='#dddddd',alpha=.5,lw=0)
    # Un solo eje: comparación medida y estado phi registrado (magnitudes distintas).
    # El RTC físico se conserva en las estadísticas y el Excel.
    fig,ax=plt.subplots(figsize=(12,6))
    legend_labels={'GNSS':'GNSS','RTC lógico 32 kHz':'RTC calibrado','Kalman':'RTC corregido por Kalman'}
    for k in ('GNSS','RTC lógico 32 kHz','Kalman'):
        if not np.isfinite(clocks[k]).any():continue
        mask=comparable
        series(ax,diff[k],mask,legend_labels[k],COLORS[k])
    # Phi es el offset acumulado estimado por el filtro, no el error residual
    # del reloj corregido. No se resta el origen ni se inventa GNSS.
    ix_plot=np.flatnonzero(periodic)
    tp=t[ix_plot]; yp=phi[ix_plot]*TICK_US
    gaps=np.flatnonzero(np.diff(tp)>2/3600)+1
    if np.isfinite(yp).any():
        ax.plot(np.insert(tp,gaps,np.nan),np.insert(yp,gaps,np.nan),
                lw=1.2,ls='--',marker='.',markersize=1,color='#8055a5',
                label='Offset estimado por Kalman (φ)',zorder=4)

    shade(ax);ax.grid(alpha=.3);ax.set_ylabel('Desfase / offset estimado (µs)');ax.set_xlabel(LABEL_TIME)
    if ax.get_legend_handles_labels()[0]:ax.legend(loc='best')
    ax.set_title(f'{plot_title} - tres relojes y offset estimado',wrap=True)
    p1=finish(fig,'3_relojes') if comparable.any() or np.isfinite(phi[periodic]).any() else None
    if p1 is None:plt.close(fig)
    fig,axes=plt.subplots(4,1,figsize=(12,11),sharex=True)
    series(axes[0],offset,periodic,'Offset registrado');series(axes[0],phi,periodic,'Phi estimado');axes[0].set_ylabel(LABEL_OFFSET);axes[0].legend()
    series(axes[1],freq*1e6/32768,periodic,'f / 32768 × 10⁶');axes[1].set_ylabel(LABEL_FREQ)
    axes[2].scatter(t[pps],ticks[pps],s=2,label='Error PPS');axes[2].set_ylabel(LABEL_PPS);axes[2].axhline(0,color='gray',lw=.7)
    series(axes[3],utc.astype(float),periodic&utc_known,'UTC referencia lista (1/0)');axes[3].set_ylabel(LABEL_UTC);axes[3].legend();axes[3].set_xlabel(LABEL_TIME)
    for ax in axes:shade(ax);ax.grid(alpha=.3)
    p2=finish(fig,'diagnostico')
    fig,ax=plt.subplots(figsize=(12,4));series(ax,clocks['Kalman']-clocks['RTC lógico 32 kHz'],periodic,'Kalman − RTC lógico 32 kHz');shade(ax);ax.set_ylabel(LABEL_CORRECTION);ax.set_xlabel(LABEL_TIME);ax.set_title('Kalman − RTC lógico 32 kHz, incluso durante HOLDOVER\n(no es error GNSS)');ax.grid(alpha=.3);p3=finish(fig,'correccion_holdover')
    if with_data:
        hdr=['Línea','Horas',*TEXT,*NUM,*FLAGS,'PCNT−GNSS menos variación offset (ticks)']
        for start in range(0,len(rows),1000000):
            stop=min(start+1000000,len(rows));big_sheet(wb,f'Datos_{tag[:15]}_{start//1000000+1}',hdr,([rows[i]['linea'],t[i],*[rows[i].get(k) for k in TEXT+NUM+FLAGS],gapdiff[i]] for i in range(start,stop)))
    return [p for p in (p1,p2,p3) if p is not None]

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('logs',nargs='+',type=Path);parser.add_argument('--salida',type=Path,default=Path('analisis_gnss_rtc_anteriores_graficos_v4'));parser.add_argument('--datos',action='store_true',help='Añade todas las muestras al Excel (puede ser grande)');parser.add_argument('--show',action='store_true');args=parser.parse_args()
    if not args.show:plt.switch_backend('Agg')
    args.salida.mkdir(parents=True,exist_ok=True)
    for path in args.logs:
        print(f'Analizando {path}...',flush=True); groups,issues,counts=load(path)
        if not groups:print('Sin registros compatibles del formato anterior. Para schema 2 usar el analizador original.');continue
        folder=args.salida/path.stem;folder.mkdir(exist_ok=True)
        wb=Workbook();wb.remove(wb.active);summary=[['Archivo','Ruta',str(path)],*([ 'Archivo',k,v] for k,v in counts.items())];errors=[];diag=[];holds=[];events=[];anom=[];dist=[];quality=[];images=[]
        for ident,rows in groups.items():
            for n,s in enumerate(sessions(rows),1):
                tag=f'{"".join(c if c.isalnum() or c in "-_" else "_" for c in ident)}_S{n}';print(f'  {tag}: {len(s)} registros',flush=True)
                images+=analyse(s,tag,path.stem,folder,wb,summary,errors,diag,holds,events,anom,dist,quality,args.datos,args.show)
        notes=[
            ['Formato','Logs JSONL 27/10 y 09/11. Se analizan por separado; no se cruzan nodos. No se acepta schema 2.'],
            ['Relojes','reloj_gnss_pps, reloj_rtc_32k, reloj_kalman y, si existe, reloj_rtc_calendario_sqw. RTC lógico 32 kHz no equivale necesariamente al RTC calibrado final. No se usa rtc_hora ni gnss_hora como sustitutos.'],
            ['Comparación','Diferencias de marcas ISO del mismo registro PPS. La simultaneidad y fase absoluta dependen del firmware de cada ensayo; no se certifican por el JSON. Marcas ISO convertidas a microsegundos enteros.'],
            ['Desfases originales','desfase_rtc_us y desfase_kalman_us se informan por separado: pueden conservar fracciones de microsegundo que las marcas ISO redondean.'],
            ['Tiempo','Eje millis del ESP relativo al primer registro. No es autonomía desde encendido. Zona horaria ISO no especificada.'],
            ['Sesiones','Retroceso de ms >1 s con retroceso PCNT o PPS_INICIAL; wrap si PCNT sigue creciendo. No garantiza detectar todos los reinicios.'],
            ['Muestras comunes','PPS con GNSS publicado y todos los relojes que tienen algún dato en la sesión; si hay cuatro, también se informa el conjunto de tres sin calendario/SQW.'],
            ['UTC','utc_referencia_lista es el indicador original, no utc_validada de schema 2. No certifica fase PPS.'],
            ['Estadística','RMS respecto de cero; MAE error absoluto medio; P95 de |error|; desv. estándar poblacional. Pendiente mínimos cuadrados global; ppm = µs/h / 3600. Saltos pueden sesgarla.'],
            ['PPS','Error de captura = ticks_window −32768; puede ser grande si faltan PPS o seq_delta>1. diff original se conserva aparte. Período medido por ESP32, no jitter absoluto GNSS. ±10 sólo diagnóstico.'],
            ['HOLDOVER','Bloques HOLDOVER; intervalo entre PPS vecinos aproximado. No se inventa GNSS. Offset registrado puede quedar congelado; no implica nueva medición.'],
            ['Anclas','PCNT entre PPS con GNSS publicado, utc_referencia_lista=true y offset disponible. No garantiza fase correcta. Residuo HOLDOVER = variación offset − diferencia PCNT; diagnóstico global tiene signo contrario.'],
            ['Datos','null = ausencia, no cero. No se recalcula Kalman ni se descartan outliers por magnitud.'],
            ['GPS y eventos','Satélites, PDOP, HDOP y eventos no están registrados en los ejemplos antiguos verificados; sin datos no equivale a cero satélites o ausencia física de eventos.'],
        ]
        notes.append(['Gráfico 3 relojes','Un solo eje: GNSS, RTC lógico 32 kHz y reloj corregido con GNSS publicado; curva violeta discontinua: kalman_phi registrado × 10^6/32768 en PPS y HOLDOVER. Las predicciones sin update en HOLDOVER se destacan. Phi es el offset estimado, no el error residual del reloj corregido. No se inventa GNSS ni se rellena null. El RTC físico/calendario se conserva en el Excel y no se grafica.'])
        sheet(wb,'Resumen',['Sesión','Indicador','Valor'],summary,[24,48,55]);sheet(wb,'Errores horarios',['Sesión','Reloj','Conjunto',*STAT_HEAD,'Pendiente (µs/h)','Pendiente (ppm)','R²'],errors);sheet(wb,'Diagnóstico',['Sesión','Magnitud','Conjunto',*STAT_HEAD],diag);sheet(wb,'Distribución ticks',['Sesión','Conjunto','Error (ticks)','Frecuencia'],dist,[24,48,20,20]);sheet(wb,'Modos',['Sesión','Modo','Detalle','Cantidad'],quality);sheet(wb,'HOLDOVER',['Sesión','Episodio','Inicio h','Fin h','N registros','Entre registros (s)','Entre PPS vecinos (s)','Línea reenganche','Ancla posterior h','Offset previo ticks','Offset posterior ticks','PCNT medido ticks','Variación offset ticks','Residuo ticks','Estado'],holds);sheet(wb,'Eventos físicos',['Sesión','Línea','Hora relativa h','Evento','Captura OK','GNSS interpolado','Edad PPS ms','GNSS','RTC calendario/SQW','RTC lógico 32 kHz','Kalman','Calendario/SQW−GNSS µs','RTC lógico−GNSS µs','Kalman−GNSS µs'],events);sheet(wb,'Anomalías',['Sesión','Línea','Hora relativa h','Detalle','Seq','Error captura ticks','Periodo µs','Offset ticks','Delta offset ticks','UTC referencia lista','Update','Satélites','PDOP','Motivo'],anom);sheet(wb,'Lectura',['Línea','Motivo','Fragmento'],issues,[16,28,90]);sheet(wb,'Metodología',['Tema','Descripción'],notes,[26,115]);
        ws=wb['Metodología'];
        for row in ws.iter_rows(min_row=2):row[1].alignment=Alignment(wrap_text=True,vertical='top');ws.row_dimensions[row[1].row].height=48
        ws=wb.create_sheet('Gráficos'); pos=1
        for p in images:
            ws.cell(pos,1,p.name);im=Image(str(p));ratio=min(1,1050/im.width);im.width=int(im.width*ratio);im.height=int(im.height*ratio);ws.add_image(im,f'A{pos+1}');pos+=int(im.height/20)+4
        wb.active=wb.sheetnames.index('Resumen');output=folder/'informe.xlsx';wb.save(output);print(f'  Excel: {output}',flush=True)
    if args.show:plt.show()

if __name__=='__main__':main()
