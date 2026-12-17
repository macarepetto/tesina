#!/usr/bin/env python3
import argparse
import csv
import json
import re
from collections import Counter, defaultdict
from pathlib import Path

CORRIDAS_SELECCIONADAS = {
    "20261109_090458",
    "20261121_115436",
    "20261121_154728",
    "20261122_094359",
    "20261123_181142",
    "20261124_092859",
    "20261127_190850",
}

def contar_diff(archivo):
    cantidades = Counter()
    invalidas = sin_diff = 0
    with archivo.open(encoding='utf-8-sig') as f:
        for linea in f:
            if not linea.strip():
                continue
            try:
                registro = json.loads(linea)
            except json.JSONDecodeError:
                invalidas += 1
                continue
            if not isinstance(registro, dict):
                invalidas += 1
                continue
            # Mismo criterio de la Figura 5.6: actualizaciones de Kalman.
            if registro.get('kalman_actualizado') is not True:
                continue
            # Los logs anteriores usan diff; los nuevos, pps_error_ticks.
            diff = registro.get('diff', registro.get('pps_error_ticks'))
            if type(diff) is not int:
                sin_diff += 1
                continue
            cantidades[diff] += 1
    if invalidas or sin_diff:
        print(f'AVISO {archivo.name}: {invalidas} líneas inválidas; '
              f'{sin_diff} actualizaciones sin diff entero.')
    return cantidades


def guardar_tabla(archivo, p1, p2):
    # Mostrar también los valores intermedios con frecuencia cero.
    valores = set(range(-10, 11)) | p1.keys() | p2.keys()
    with archivo.open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.writer(f, delimiter=';')
        writer.writerow(['diff (ticks)', 'Prototipo 1 - cantidad', 'Prototipo 2 - cantidad'])
        for diff in sorted(valores):
            writer.writerow([diff, p1[diff], p2[diff]])
        writer.writerow(['Total', sum(p1.values()), sum(p2.values())])


def main():
    parser = argparse.ArgumentParser(description='Cuenta los valores de diff por corrida y prototipo.')
    parser.add_argument('carpeta', type=Path, help='Carpeta con los logs descomprimidos (también busca en subcarpetas)')
    args = parser.parse_args()
    archivos = defaultdict(dict)
    patron = re.compile(r'log_(\d{8}_\d{6})_(?:esp32-)?prototipo-([12])\.(txt|jsonl)$')
    for archivo in sorted(args.carpeta.rglob('*')):
        m = patron.fullmatch(archivo.name)
        if not m or not archivo.is_file():
            continue
        corrida, proto, extension = m.groups()
        # La corrida del 03/11 se reservó para eventos físicos.
        if corrida not in CORRIDAS_SELECCIONADAS:
             continue
        clave = (int(proto), extension)
        if clave in archivos[corrida]:
            parser.error(f'Hay dos archivos para {corrida}, prototipo {proto}, formato {extension}. Revisá la carpeta.')
        archivos[corrida][clave] = archivo
    if not archivos:
        parser.error('No se encontraron logs. Descomprimí los ZIP primero.')
    salida = args.carpeta / 'tablas_diff'
    salida.mkdir(exist_ok=True)
    totales = {1: Counter(), 2: Counter()}
    for corrida, grupo in sorted(archivos.items()):
        cantidades = {}
        for proto in (1, 2):
            # Si existen ambos formatos, usar JSONL (no duplicar la corrida).
            archivo = grupo.get((proto, 'jsonl')) or grupo.get((proto, 'txt'))
            if archivo is None:
                parser.error(f'Falta el prototipo {proto} de la corrida {corrida}.')
            print(f'Procesando {archivo.name}')
            cantidades[proto] = contar_diff(archivo)
            totales[proto].update(cantidades[proto])
            print(f'  Total: {sum(cantidades[proto].values())}')
        guardar_tabla(salida / f'diff_{corrida}.csv', cantidades[1], cantidades[2])
    guardar_tabla(salida / 'diff_total.csv', totales[1], totales[2])
    print(f'Tablas guardadas en {salida}')


if __name__ == '__main__':
    main()
