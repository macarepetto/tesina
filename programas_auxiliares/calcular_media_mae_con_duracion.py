#!/usr/bin/env python3
"""Media y MAE de RTC calibrado y Kalman respecto del GNSS.
Uso: python3 calcular_media_mae_con_duracion.py logs_finales_reconstruccion_0911.zip --salida resultados_mae
También acepta una carpeta con logs descomprimidos o ZIP internos.
Sólo Python estándar. No modifica los logs.
"""
import argparse
import csv
import io
import json
import re
from pathlib import Path
from datetime import datetime
from zipfile import ZipFile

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


def guardar(ruta, encabezado, filas):
    def fmt(x):
        return f'{x:.9f}'.replace('.', ',') if isinstance(x, float) else x
    with ruta.open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.writer(f, delimiter=';')
        w.writerow(encabezado)
        w.writerows([fmt(x) for x in fila] for fila in filas)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('origen', type=Path)
    p.add_argument('--salida', type=Path, default=Path('resultados_mae'))
    args = p.parse_args()
    resultados = []
    for corrida, proto, (nombre, contenido) in buscar(args.origen):
        n, h, s, a, invalidas = analizar(contenido, proto)
        resultados.append((corrida, proto, n, h, s, a, invalidas, nombre))
        print(f'{corrida} P{proto}: {n} muestras, {h*60:.6f} min ({h:.6f} h); JSON inválidos={invalidas}')
        for i, reloj in enumerate(('RTC calibrado', 'Kalman')):
            print(f'  {reloj}: media={s[i]/n:.2f} µs; MAE={a[i]/n:.2f} µs; '
                  f'media normalizada={s[i]/n/h:.2f} µs/h; MAE normalizado={a[i]/n/h:.2f} µs/h')
    args.salida.mkdir(parents=True, exist_ok=True)
    for i, reloj, archivo in [(0,'RTC calibrado','Anexo_III_RTC_calibrado.csv'), (1,'RTC corregido por Kalman','Anexo_V_Kalman.csv')]:
        filas = []
        for corrida, proto, n, h, s, a, invalidas, nombre in resultados:
            media, mae = s[i]/n, a[i]/n
            filas.append([corrida, proto, n, h*60, h, media, mae, media/h, mae/h, invalidas, nombre])
        guardar(args.salida / archivo, ['Corrida','Prototipo','Muestras comparables','Duración (min)','Duración (h)','Media (µs)','MAE (µs)','Media normalizada por duración (µs/h)','MAE normalizado por duración (µs/h)','Líneas JSON inválidas','Archivo'], filas)
    # Global directo: suma de errores de TODOS los registros / total de muestras.
    # Normalizado: suma de errores individuales divididos por la duración
    # de SU corrida / total de muestras. No es promedio simple de corridas.
    filas = []
    for proto in (1, 2):
        grupo = [r for r in resultados if r[1] == proto]
        total = sum(r[2] for r in grupo)
        duracion_total_h = sum(r[3] for r in grupo)
        for i, reloj in enumerate(('RTC calibrado', 'RTC corregido por Kalman')):
            filas.append([proto, reloj, total, duracion_total_h * 60, duracion_total_h,
                sum(r[4][i] for r in grupo)/total,
                sum(r[5][i] for r in grupo)/total,
                sum(r[4][i]/r[3] for r in grupo)/total,
                sum(r[5][i]/r[3] for r in grupo)/total])
    guardar(args.salida/'Resumen_global.csv', ['Prototipo','Reloj','Muestras comparables','Duración total (min)','Duración total (h)','Media (µs)','MAE (µs)','Media normalizada por duración (µs/h)','MAE normalizado por duración (µs/h)'], filas)
    print('\nResumen global (ponderado por cantidad de muestras):')
    for proto, reloj, n, min_tot, h_tot, media, mae, media_norm, mae_norm in filas:
        print(f'  P{proto} - {reloj}: {n} muestras, {h_tot:.6f} h; '
              f'media={media:.2f} µs; MAE={mae:.2f} µs; '
              f'media normalizada={media_norm:.2f} µs/h; MAE normalizado={mae_norm:.2f} µs/h')
    print('Resultados en', args.salida)


if __name__ == '__main__':
    main()
