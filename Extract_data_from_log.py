#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import csv
import re
import sys

def extraer_datos_csv(archivo_entrada, archivo_salida):
    """
    Lee un archivo de log, extrae las líneas de datos (que comienzan con '>'
    y terminan con ';'), y genera un archivo CSV con cabecera.
    """
    try:
        with open(archivo_entrada, 'r', encoding='utf-8') as f:
            lineas = f.readlines()
    except FileNotFoundError:
        print(f"Error: No se encontró el archivo '{archivo_entrada}'.")
        sys.exit(1)
    except Exception as e:
        print(f"Error al leer el archivo: {e}")
        sys.exit(1)

    # Buscar la línea de cabecera (nombres de columnas)
    cabecera = None
    for linea in lineas:
        # La cabecera suele ser una línea que termina con ';', no empieza con '>'
        # y contiene nombres (no símbolos como '[' o ']' que tiene la línea de unidades)
        if (linea.strip().endswith(';') and
            not linea.strip().startswith('>') and
            ',' in linea and
            '[' not in linea and ']' not in linea):
            # Limpiar: quitar ';' final y espacios/tabuladores alrededor de cada campo
            cabecera = [campo.strip() for campo in linea.strip().rstrip(';').split(',')]
            break

    # Si no se encontró, usar nombres genéricos
    if cabecera is None:
        print("Aviso: No se encontró una línea de cabecera. Usando nombres genéricos.")
        # Tomamos la primera línea de datos para saber el número de columnas
        for linea in lineas:
            if linea.strip().startswith('>') and linea.strip().endswith(';'):
                datos = linea.strip().lstrip('>').rstrip(';').split(',')
                cabecera = [f"col{i+1}" for i in range(len(datos))]
                break
        else:
            print("Error: No se encontraron líneas de datos en el archivo.")
            sys.exit(1)

    # Extraer las líneas de datos
    filas = []
    for linea in lineas:
        linea = linea.strip()
        if linea.startswith('>') and linea.endswith(';'):
            # Quitar '>' y ';', dividir por coma y limpiar espacios
            valores = [campo.strip() for campo in linea.lstrip('>').rstrip(';').split(',')]
            # Asegurar que tenemos el mismo número de columnas que la cabecera
            if len(valores) != len(cabecera):
                print(f"Advertencia: Número de campos ({len(valores)}) no coincide con la cabecera ({len(cabecera)}). Se descarta la línea.")
                continue
            filas.append(valores)

    if not filas:
        print("Error: No se encontraron datos válidos para exportar.")
        sys.exit(1)

    # Escribir al archivo CSV
    try:
        with open(archivo_salida, 'w', newline='', encoding='utf-8') as csvfile:
            writer = csv.writer(csvfile, delimiter=',', quoting=csv.QUOTE_MINIMAL)
            writer.writerow(cabecera)
            writer.writerows(filas)
        print(f"✅ Datos exportados correctamente a '{archivo_salida}'.")
        print(f"   Se exportaron {len(filas)} filas y {len(cabecera)} columnas.")
    except Exception as e:
        print(f"Error al escribir el archivo CSV: {e}")
        sys.exit(1)


if __name__ == "__main__":
    # Si se ejecuta directamente, se pueden pasar argumentos:
    # python script.py archivo_log.log salida.csv
    if len(sys.argv) == 3:
        archivo_entrada = sys.argv[1]
        archivo_salida = sys.argv[2]
    else:
        # Si no, usar nombres fijos (cambiar según necesidad)
        archivo_entrada = "log.txt"   # <--- Cambia aquí el nombre de tu archivo de entrada
        archivo_salida = "datos.csv"  # <--- Cambia aquí el nombre de salida

    extraer_datos_csv(archivo_entrada, archivo_salida)