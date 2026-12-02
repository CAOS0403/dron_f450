# Pruebas de banco por Wi-Fi (sin cable Ethernet)

Mientras la laptop está en la red `dron-pi` no tiene internet: Claude no responde. Todo lo de abajo funciona sin él.

## Antes de empezar

1. Hélices quitadas. El Pixhawk conectado por USB a la Pi.
2. Enciende la Pi y espera ~1 min: arrancan la red `dron-pi`, MAVProxy y el grabador.
3. Ten a mano el pad, una cinta métrica y el radio.
4. **La nariz del dron es hacia donde apunta la flecha impresa en la Pixhawk.** La derecha es a la derecha de esa flecha, viendo el dron desde arriba con la flecha apuntando lejos de ti.

## Correr las pruebas

1. Conecta la laptop a la Wi-Fi **dron-pi**. Si NordVPN está activo, desactívalo.
2. Abre la terminal de **Ubuntu (WSL)** y corre:

   ```bash
   bash ~/dron_f450/f450_para_alberto/pruebas_wifi.sh
   ```

3. Abre el video en el navegador: **http://10.42.0.1:8000**
4. Sigue lo que pide la terminal. Con `s` saltas una prueba.

Si se cae la Wi-Fi, reconecta y vuelve a correr el mismo comando: continúa donde ibas.

## Qué pruebas hace y qué debe salir

| Prueba | Qué haces | Qué debe salir |
|---|---|---|
| A2 | Escribes la hora y con qué se alimenta la Pi (marca/modelo) | Solo se anota |
| B2 Orientación | Pad quieto 6 s en 3 lugares: centro, 20 cm delante de la flecha y 20 cm a su derecha | **B2: PASA** |
| B3 Distancias | Pad a 0.07, 0.10, 0.15, 0.20, 0.30, 0.50, 0.80 y 1.00 m, **medidos desde el lente** | La distancia que calcula la visión, cerca de la cinta |
| B4 Rendimiento | Pad a 0.8 m, 20 s | Detecciones ≥ 25 Hz |
| B5 Exposición | Solo si estás en la Flight Cage | 5 imágenes con cada ganancia (2, 4 y 6) |
| C2 Inclinación | Pad quieto en el piso. Sostienes el dron nivelado, inclinado de lado, nivelado e inclinado adelante/atrás, 6 s cada postura | **C2: PASA** |
| C3 Aterrizaje (solo observa) | Mueves el pad a mano unos 30 s | Se guarda el log de `logs_real/` |
| D2 USB | Desconectas el USB del Pixhawk 10 s y lo reconectas | **D2: PASA** |
| D4 Radio | Enciendes el radio y mueves los sticks 10 s, **sin armar** | **D4: PASA** |

## Al terminar

El script copia los resultados a `~/dron_f450/f450_para_alberto/resultados_banco/banco_NN/`. Después:

1. Regresa la laptop a tu red normal.
2. Avísale a Claude para que arme el reporte.

Si no se copiaron, vuelve a la red `dron-pi` y corre:

```bash
bash ~/dron_f450/f450_para_alberto/pruebas_wifi.sh --traer
```
