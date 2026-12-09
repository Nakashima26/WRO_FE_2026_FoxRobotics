# Respuesta: combo2rev

Hecho: revisión de código solo lectura de d30d8361 / 436585b2 / 97df4b31 (+503f4603) en origin/grok/t/combo2rev. No corrí tandas ni pytest (el venv de la box no tiene pytest). Resultado: `resultados/combo2rev.md` en grok/resultados.

Lo más importante: (1) umbrales en lecturas (`n_inform>=8`, "2 lecturas") cambian ~1.4x en tiempo entre 57 y 40 fps; (2) el filtro de yaw usa el reloj de procesamiento del cuadro: ráfagas de ACK rechazan giros legítimos; (3) el perfil CLEAR no resta error de pose y `signs` se asume ndarray; (4) `_odom_yaw_advance` usa time.monotonic() en vez del reloj del gemelo/cuadro.

Pregunta: la base 59e1030f no existe en el remoto que veo; comparé contra HEAD~3. ¿Es correcto? Siguiente paso sugerido: dime cuáles de los puntos 1-3 quieres que valide con una tanda del gemelo.
