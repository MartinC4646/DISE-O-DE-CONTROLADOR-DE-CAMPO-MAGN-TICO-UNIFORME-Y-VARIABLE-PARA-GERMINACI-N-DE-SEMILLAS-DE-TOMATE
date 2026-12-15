# Controlador-Campo-Magnetico
Controlador electrónico de campo magnético

Proyecto de grado — Ingeniería Mecatrónica

Universidad Tecnológica del Uruguay (UTEC).

Autores: Martin Caporale y Nicolás Achigar.

Descripción

Repositorio correspondiente al firmware desarrollado para el controlador electrónico de campo magnético destinado a su aplicación en el proceso de germinación de semillas de tomate.

Características técnicas

Microcontrolador ATmega328P.

Frecuencia PWM de 40 kHz.

Convertidor DC-DC Buck.

Sensor de campo magnético TMAG5170.

Comunicación mediante comandos AT.

Rampa de accionamiento progresivo.

Lenguaje de programación C.

Códigos fuente

Archivo

Descripción

Código 1

Controlador principal en lazo abierto mediante la ecuación de calibración experimental.

Código 2

Accionamiento manual para ensayos experimentales.

Código 3

Base de programación para la futura implementación del control en lazo cerrado.

Code Python

Script desarrollado en Python para el procesamiento y análisis de las mediciones experimentales del campo magnético. Permite calcular indicadores estadísticos de uniformidad y generar mapas de contorno 2D y representaciones tridimensionales (3D) de la distribución espacial del campo magnético en el plano de trabajo del electroimán.
