# Exoesqueleto de Miembros Inferiores — Cubiertas de Protección (SARA)

Diseño mecánico de las cubiertas (carcasas) de protección para un exoesqueleto de miembros inferiores, desarrollado en dos propuestas sucesivas: **V2** (concepto inicial) y **V3** (propuesta final, priorizada), que integra las correcciones identificadas durante la evaluación de V2. El diseño cubre las zonas de cadera, muslo, rodilla, pantorrilla y tobillo, e incluye la verificación geométrica de su compatibilidad con los mecanismos de ajuste, los movimientos articulares y el recorrido del cableado del sistema.

## Contenido del repositorio

| Archivo | Descripción |
|---|---|
| `INFORME TECNICO PARA EL EXOESQUELETO.pdf` | Informe técnico completo: diseño, proceso de fabricación, verificación, comparación de propuestas, resultados, conclusiones y anexos. |
| `exoesqueleto_concepto_v3.rar` | Diseño CAD completo de la propuesta **V3** (versión priorizada y final de las cubiertas). |
| `exoesqueleto_v2.rar` | Diseño CAD de la propuesta **V2** (concepto anterior, conservado como referencia e historial de iteración). |
| `README.md` | Este archivo. |

> **Nota:** V3 es la versión completa y vigente del diseño. V2 se conserva únicamente como referencia histórica del proceso de iteración; no se recomienda fabricar a partir de ella.

## Cómo abrir el diseño

1. Descomprimir el `.rar` correspondiente (V3 para el diseño vigente).
2. Los archivos CAD pueden abrirse con cualquier software compatible con STEP (SolidWorks, Fusion 360, FreeCAD, etc.).
3. Para impresión 3D, exportar cada pieza como STL/3MF desde el software CAD, respetando las orientaciones de impresión indicadas en el informe (sección de proceso de fabricación), en PETG, con 2 paredes y 15 % de infill salvo que se indique lo contrario.

## Resumen de hallazgos (ver informe para el detalle completo)

- El borde del carenado de cadera (CL-T), evaluado como posible apoyo de brazos, **no resiste esa carga** (factores de seguridad de 0.26 vertical y 0.24 lateral); se descarta su uso con ese fin.
- Interferencia de hasta 0.6 mm en los últimos milímetros del ajuste máximo de ancho de cadera — pendiente de corrección.
- La funda exterior de pantorrilla (FPS) no es compatible, en su longitud actual, con las plataformas de impresión disponibles (requiere revisión)
- Inconsistencia en el criterio de tornillería entre la zona de rodilla (M3×8 + inserto) y el resto de las cubiertas (M3×20 directo) (requiere revisión)

## Estado del proyecto

Diseño geométricamente verificado en CAD, con lista de materiales (BOM) y hoja de trabajo de fabricación/ensamblaje incluidas en el informe. Pendiente de validación experimental (impresión y ensamblaje físico) antes de su implementación definitiva.

## Autoría

Norka Karelia Apaza Lazarte — Universidad Católica San Pablo (UCSP), Arequipa, Perú.
