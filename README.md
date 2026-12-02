# GNSS–RTC | Tesina de Licenciatura en Informática

**Caracterización de técnicas de sincronización horaria de sistemas distribuidos mediante tecnología GNSS y RTC de bajo costo para telemetría a escala global.**

## Descripción del proyecto

Este proyecto tiene como objetivo desarrollar y caracterizar experimentalmente una arquitectura de sincronización horaria de bajo costo, utilizando una referencia temporal GNSS y un reloj de tiempo real (RTC) sobre una plataforma ESP32.

La solución implementa un modelo dinámico del reloj mediante un filtro de Kalman, que permite estimar y compensar por software los errores temporales del RTC, incluyendo períodos de pérdida de la referencia GNSS (*holdover*).

## Hardware utilizado

- Microcontrolador ESP32-WROOM (DevKit V1).
- Receptor GNSS u-blox NEO-6M.
- RTC DS3231SN.
- Pulsador para la captura de eventos físicos compartidos.

## Funcionalidades principales

- Adquisición de las señales 1PPS, SQW y 32,768 kHz.
- Conteo de pulsos mediante el periférico PCNT del ESP32.
- Estimación del *offset* y el *skew* mediante un filtro de Kalman.
- Obtención de cuatro representaciones temporales: GNSS, RTC físico, RTC calibrado y RTC corregido mediante Kalman.
- Funcionamiento en modo *holdover*.
- Captura de eventos físicos para la comparación temporal entre prototipos independientes.
- Transmisión de registros en formato JSON mediante WiFi y TCP.
- Procesamiento y análisis de los datos experimentales mediante Python.

## Tecnologías utilizadas

- C++ / Arduino / PlatformIO.
- FreeRTOS.
- Python.

## Resultados experimentales

Los ensayos realizados con dos prototipos independientes permitieron obtener reducciones del error absoluto medio (MAE) del RTC calibrado respecto del GNSS del 98,86 % y 95,70 %, respectivamente, mediante la aplicación del filtro de Kalman.

Asimismo, se obtuvo una reducción del 96,23 % en la separación temporal absoluta media entre ambos prototipos, considerando los últimos instantes comparables de las siete corridas principales.

## Contexto académico

Tesina de grado de la Licenciatura en Informática.

Facultad de Ingeniería – Universidad Nacional de la Patagonia San Juan Bosco (UNPSJB).

Grupo de Geomática Aplicada – IPGP, CONICET-CENPAT.

**Autora:** María Macarena Repetto.

**Año:** 2026.
