# Dron F450 – aterrizaje de precisión (laptop)

- `docs/` – brief y resumen de control para la presentación.
- `f450_sim_panel/` – simulador SITL + panel web: `bash ~/dron_f450/f450_sim_panel/simular.sh`
  (usa `~/ardupilot` y `~/venv_sitl`, que se quedan en la carpeta personal).
- `f450_para_alberto/` – entregas para Alberto (reportes, parámetros, calibración, logs, zips)
  y `pruebas_wifi.sh` para las pruebas de banco por Wi-Fi.

En el Pi (`ssh pi` por cable, `ssh pi-wifi` por Wi-Fi) el código vive en
`~/aruco`, `~/mav`, `~/grabador_vuelo`, `~/dron_f450_sim`, `~/datos_alberto`, `~/calib_20261110`.
- `dron_real_prueba/` – OTRO control (el de la simulación, `aterrizaje_pd_ff.py`) adaptado al F450:
  `instalar_en_pi.sh` lo pone en `~/dron_real` del Pi y `~/dron_real/dron_real.sh` lo lanza. Ver `dron_real_prueba/LEEME_F450.md`.
