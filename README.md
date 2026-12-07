# Proyecto Manhattan — Ball and Beam

**Instituto Tecnológico de Costa Rica | Escuela de Ingeniería Electrónica | Laboratorio de Control Automático | Fase 2 | II semestre 2026**

## Descripción y objetivos

Sistema experimental de control de posición de una bola sobre una viga de 75 cm. El objetivo es alcanzar referencias seleccionadas, reducir oscilaciones y recuperar la posición ante perturbaciones. La referencia inicial es 37,5 cm y la banda de llegada utilizada en la prueba final fue ±0,7 cm.

## Demostración

[Videos del proyecto en YouTube](https://youtube.com/playlist?list=PLRIsTmI2iVik&si=gGADwMEawjVQLCAg)

## Planta y hardware

Base de MDF y acrílico, Arduino Nano, sensor LiDAR TF-Luna, driver DRV8825 y motor paso a paso NEMA-17. La PCB integra el controlador y el driver. El motor trabaja a paso completo.

| Señal | Arduino |
|---|---|
| TF-Luna TX | D10 |
| DIR | D5 |
| STEP | D6 |
| M2 / M1 / M0 | D7 / D8 / D9 |

## Calibración e identificación experimental

Se empleó interpolación lineal por tramos entre seis puntos de calibración:

| Regla (cm) | TF-Luna (cm) |
|---:|---:|
| 0 | 7,21 |
| 5 | 12,00 |
| 15 | 20,70 |
| 35 | 41,65 |
| 55 | 62,05 |
| 75 | 83,30 |

Se realizaron seis ensayos con órdenes alternadas de +6 y -6 pasos desde la horizontal. Los ensayos 1–4 se utilizaron para ajustar por mínimos cuadrados la ganancia del modelo; los ensayos 5–6 se reservaron para validación independiente. Se reconstruyó la entrada a partir de los tiempos reales de los pulsos STEP.

El modelo local obtenido es un doble integrador:

$G(s)=\frac{-0.618404}{s^2}$

![Función de transferencia identificada en MATLAB](Resultados/funcion_transferencia.webp)

La ganancia tiene unidades de cm/(s²·paso). El signo negativo corresponde al sentido del montaje.

| Ensayo | Uso | RMSE (cm) |
|---|---|---:|
| 1 | Ajuste | 0,623 |
| 2 | Ajuste | 0,713 |
| 3 | Ajuste | 0,800 |
| 4 | Ajuste | 0,553 |
| 5 | Validación | 0,708 |
| 6 | Validación | 1,013 |

## Controlador

Se diseñó un PID con derivada filtrada mediante asignación de polos y ajuste en MATLAB PID Tuner. El firmware adapta el diseño lineal mediante un perfil de avance dependiente de la distancia, frenado por velocidad filtrada, acción integral condicionada, saturación y refuerzo ante atascos.

| Parámetro | Valor base en Arduino |
|---|---:|
| Kp | -0,3003 |
| Ki | -0,01406 |
| Kd | -1,575 |
| Tf | 0,1834 s |
| Periodo nominal de control | 100 ms |
| Límite de posición del motor | ±14 pasos |
| Umbral de recuperación en espera | 5 cm |

La confirmación de llegada exige cinco lecturas válidas consecutivas dentro de la tolerancia. Después, el motor vuelve a la horizontal. Si el error supera 5 cm durante la espera, se reactiva la búsqueda de la referencia guardada.

## Resultados

- En lazo abierto, las inclinaciones de signo contrario generaron desplazamientos opuestos sin regulación de posición.
- En PID Tuner, el sobreimpulso simulado disminuyó aproximadamente de 27 % a 14 % con el ajuste.
- En la maqueta se observó una aproximación rápida con algunas oscilaciones alrededor de la referencia.
- La tolerancia de ±0,7 cm es el criterio de llegada configurado para la prueba final, no una garantía de permanencia indefinida en banda. No se dispone aquí de registros cuantitativos completos de las pruebas físicas en lazo cerrado.

## Organización y reproducción

No se utilizó Simulink. El diseño de PCB se documenta mediante imágenes; no se dispone del archivo editable original.

- [Arduino/](Arduino/): firmware del controlador.
- [MATLAB/](MATLAB/): script de identificación, diseño y simulación, junto al registro experimental original.
- [Resultados/](Resultados/): función de transferencia y gráficas de identificación y control.
- [CAD/](CAD/): modelo mecánico de Fusion 360. [Descargar archivos CAD (.f3z) desde Google Drive](https://drive.google.com/drive/folders/1dlLnAqvTp9L1Pq4aI9ada-_tUjvYTo2W?usp=drive_link).
- [PCB/](PCB/): imágenes del diseño electrónico.
- [Imagenes/](Imagenes/): fotografías de la maqueta y vistas CAD.
- [Documentacion/](Documentacion/): informe final.
- [Datasheets/](Datasheets/): hojas de datos de los componentes.

Las carpetas de documentación e imágenes están preparadas para recibir los archivos pendientes de carga.

Para reproducir la identificación, abrir MATLAB en la carpeta MATLAB y ejecutar las secciones 1–6 de `identificar_ball_beam.m`. Se requiere Control System Toolbox para el diseño y simulación. La sección 7 abre PID Tuner; para la sección 8, exportar el controlador como `C_ajustado` antes de ejecutarla.

Para utilizar el firmware, abrir el sketch en Arduino IDE, seleccionar Arduino Nano, nivelar mecánicamente la viga antes de iniciar y abrir el monitor serie a 115200 bit/s. Enviar `T0.7` para configurar la tolerancia de la prueba final (el código original inicia con 1,5 cm). Enviar una referencia numérica entre 0 y 75 cm.

## Integrantes

- Jose Armando Sánchez Araya
- Elizabeth Marian Nuñez Sandoval
- Jafet Agustín García Valdéz

Profesor: M.Eng.-Ing. Pablo César Rodríguez Vargas.
